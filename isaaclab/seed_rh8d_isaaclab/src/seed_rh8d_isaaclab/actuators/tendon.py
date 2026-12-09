"""The RH8D's tendon-driven fingers as an Isaac Lab actuator, batched on the GPU.

One actuator group covers the 15 phalanx joints of a hand. Per environment:

  flexion motors  thumb / index / middle / ring+little (ring and little share a
                  spool unless couple_ring_little is off). A motor's position
                  is a closure 0..1 - what the encoder reports. It approaches
                  its target like a servo position loop (speed ~ error /
                  response_time, capped at max_speed) and never winds past the
                  stall tension: a blocked finger stalls it, a finger dragged
                  open beyond that back-drives it.
  tendons         one pull-only tendon per finger over its three joints. With
                  L = sum_i g_i (q_i - lower) the tendon the finger takes up and
                  r = closure * travel the tendon the motor has reeled in:
                  T = k (r - L) + c (dr/dt - dL/dt) while r > L, else 0, and
                  every joint of the finger gets g_i * T.
  return springs  a preloaded spring on every phalanx joint pulls it open:
                  tau = -k_s (q - q0) - c_s dq/dt, q0 = lower - preload / k_s.

Everything is applied as an explicit joint effort, so the physics rate is
bounded by sqrt(k / armature) * dt (scripts/check_hand_sim.py): up to ~1.1 the
model follows the 1 kHz ROS simulation; above, it degrades (the ROS sim's k 20 at
400 Hz: 1.12) and then chatters (k 20 at 320 Hz: 1.40, at 250 Hz: 1.79). The
assets module's defaults, k 6 at 250 Hz, are at 0.98 (1.07 at +20 % randomized
stiffness); the actuator warns above 1.1. For coarser steps use TENDON_240HZ
(heavier armature: stable, same steady states and closing order, slower
transients).

Commands do not come through
the joint position targets (the motors are not joints): the hand's action term
sets :attr:`RH8DTendonActuator.motor_target` directly.

The same model, one hand at a time on the CPU, is ``rh8d_model.TendonMotor``
in the seed_rh8d_isaac ROS package; tests/test_tendon_actuator.py checks the
two against each other.
"""
from __future__ import annotations

import re
from collections.abc import Sequence
from dataclasses import MISSING, dataclass

import torch
import warp as wp

from isaaclab.actuators import ActuatorBase, ActuatorBaseCfg
from isaaclab.utils import configclass
from isaaclab.utils.types import ArticulationActions

FINGERS = ('thumb', 'index', 'middle', 'ring', 'little')
SEGMENTS = ('proximal', 'medial', 'distal')


@dataclass
class TendonGeometry:
    """The hand's tendon layout over a list of phalanx joints (shared by both tendon models)."""

    fingers: list            # tendon order: one tendon per finger
    motor_names: list        # flexion motors, e.g. 'ring_little_flexion_joint'
    G: torch.Tensor          # (n_tendons, n_joints) gearing: tendon take-up L = G (q - lower)
    travel: torch.Tensor     # (n_motors,) tendon reeled in at closure 1, rad of tendon
    motor_tendons: torch.Tensor  # (n_motors, 2) tendon indices per motor, -1 padded
    shared: torch.Tensor     # (n_motors,) True where one spool drives two tendons
    tendon_motor: torch.Tensor   # (n_tendons,) motor of each tendon
    where: dict              # (finger, segment) -> joint index
    k_s: torch.Tensor        # (n_joints,) return spring stiffness
    c_s: torch.Tensor        # (n_joints,) return spring damping
    q0: torch.Tensor         # (n_joints,) spring target (past the open stop, preloaded)


def tendon_geometry(joint_names, prefix, gearing, phalanx_upper, limit_margin, phalanx_lower,
                    couple_ring_little, springs, device='cpu') -> TendonGeometry:
    """Parse '<prefix><finger>_<segment>_joint' names into the tendon layout."""
    n_j = len(joint_names)
    pattern = re.compile(re.escape(prefix) + r'(\w+?)_(proximal|medial|distal)_joint$')
    where = {}
    for j, name in enumerate(joint_names):
        m = pattern.match(name)
        if m is None or m.group(1) not in FINGERS:
            raise ValueError(f'{name} is not a {prefix} phalanx joint')
        where[(m.group(1), m.group(2))] = j
    missing = [f'{f}_{s}' for f in FINGERS for s in SEGMENTS if (f, s) not in where]
    if missing:
        raise ValueError(f'RH8D tendon model lacks joints {missing}')

    fingers = list(FINGERS)
    n_t = len(fingers)
    G = torch.zeros(n_t, n_j)
    travel_t = torch.zeros(n_t)
    for t, f in enumerate(fingers):
        for s, seg in enumerate(SEGMENTS):
            G[t, where[(f, seg)]] = gearing[s]
            travel_t[t] += gearing[s] * (phalanx_upper[f][s] - limit_margin - phalanx_lower)
    groups = [('thumb',), ('index',), ('middle',)]
    groups += [('ring', 'little')] if couple_ring_little else [('ring',), ('little',)]
    idx = torch.full((len(groups), 2), -1, dtype=torch.long)
    tendon_motor = torch.empty(n_t, dtype=torch.long)
    for m, g in enumerate(groups):
        for k, f in enumerate(g):
            idx[m, k] = fingers.index(f)
            tendon_motor[fingers.index(f)] = m
    k_s, pre, c_s = torch.zeros(n_j), torch.zeros(n_j), torch.zeros(n_j)
    for (f, seg), j in where.items():
        sp = springs['thumb' if f == 'thumb' else 'fingers']
        s = SEGMENTS.index(seg)
        k_s[j], pre[j], c_s[j] = sp['stiffness'][s], sp['preload'][s], sp['damping'][s]
    return TendonGeometry(
        fingers=fingers, motor_names=['_'.join(g) + '_flexion_joint' for g in groups],
        G=G.to(device), travel=travel_t[idx[:, 0]].to(device),   # one spool per motor: its first tendon's travel
        motor_tendons=idx.to(device), shared=(idx[:, 1] >= 0).to(device), tendon_motor=tendon_motor.to(device),
        where=where, k_s=k_s.to(device), c_s=c_s.to(device),
        q0=(phalanx_lower - pre / k_s.clamp(min=1e-12)).to(device))


def motor_step(geo: TendonGeometry, position, target, L, dt, response_time, max_speed, stall_tension, k):
    """One step of the flexion motors (closure 0..1): a servo position loop (lag response_time,
    speed cap max_speed) that never winds past where its tendons pull stall_tension through a
    tendon of stiffness k. L: (E, n_tendons) tendon taken up. Returns the new position."""
    err = target.clamp(0.0, 1.0) - position
    if response_time > dt:
        err = err * (dt / response_time)
    step = max_speed * dt
    want = position + torch.maximum(torch.minimum(err, step), -step)
    s = stall_tension / k
    La = L[:, geo.motor_tendons[:, 0]]                                # (E, M)
    Lb = torch.where(geo.shared, L[:, geo.motor_tendons[:, 1].clamp(min=0)], La)
    lo, hi = torch.minimum(La, Lb), torch.maximum(La, Lb)
    one = lo + s                     # only the tendon with less take-up (lo) taut
    both = (s + lo + hi) / 2.0       # both taut: k (r - lo) + k (r - hi) = stall
    r_max = torch.where(geo.shared & (one > hi), both, one)
    return torch.minimum(want, r_max / geo.travel).clamp(0.0, 1.0)


class RH8DTendonActuator(ActuatorBase):
    """Tendon-driven phalanx joints of one RH8D hand (see the module docstring)."""

    cfg: RH8DTendonActuatorCfg

    def __init__(self, cfg: RH8DTendonActuatorCfg, joint_names: list[str], joint_ids, num_envs: int,
                 device: str, **kwargs):
        # explicit model: no PhysX drive on these joints
        kwargs.pop('stiffness', None)
        kwargs.pop('damping', None)
        super().__init__(cfg, joint_names, joint_ids, num_envs, device,
                         kwargs.get('actuator_effort_limit'), kwargs.get('actuator_velocity_limit'))
        # the physics step this model is integrated with (it runs every step)
        if cfg.dt is None:
            from isaaclab.sim import SimulationContext
            self.dt = float(SimulationContext.instance().get_physics_dt())
        else:
            self.dt = float(cfg.dt)
        geo = tendon_geometry(joint_names, cfg.prefix, cfg.gearing, cfg.phalanx_upper, cfg.limit_margin,
                              cfg.phalanx_lower, cfg.couple_ring_little, cfg.springs, device)
        self.geometry = geo
        self.fingers, self.motor_names = geo.fingers, geo.motor_names
        self._G, self._travel = geo.G, geo.travel
        self._motor_tendons, self._shared, self._tendon_motor = geo.motor_tendons, geo.shared, geo.tendon_motor
        self._k_s, self._c_s, self._q0 = geo.k_s, geo.c_s, geo.q0
        n_t, n_m = len(geo.fingers), len(geo.motor_names)
        self._check_step()

        # motor state (num_envs, n_motors)
        z = torch.zeros(num_envs, n_m, device=device)
        self.motor_target = z.clone()          # closure 0..1, set by the action term
        self.motor_position = z.clone()        # what the encoder reports
        self.motor_velocity = z.clone()        # closure / s
        self.motor_load = z.clone()            # tendon tension on the spool, N m
        self.tendon_tension = torch.zeros(num_envs, n_t, device=device)

        # per-environment model parameters (num_envs, 1), nominal from cfg; domain
        # randomization (mdp.randomize_rh8d_actuator) scales them per environment
        def per_env(v):
            return torch.full((num_envs, 1), float(v), device=device)
        self.stall_tension = per_env(cfg.stall_tension)        # N m
        self.max_speed = per_env(cfg.max_speed)                # closure / s
        self.tendon_stiffness = per_env(cfg.tendon_stiffness)  # N m / rad of tendon
        self.spring_scale = per_env(1.0)                       # return spring torque factor

    def _check_step(self):
        """Warn when the physics step is too coarse for the explicit tendon spring."""
        arm = self.cfg.armature
        arm = min(arm.values()) if isinstance(arm, dict) else arm
        if not arm or arm <= 0:
            return
        x = (self.cfg.tendon_stiffness / arm) ** 0.5 * self.dt
        if x > 1.1:
            import warnings
            warnings.warn(
                f'RH8DTendonActuator: sqrt(tendon_stiffness / armature) * dt = {x:.2f} > 1.1 at '
                f'{1.0 / self.dt:.0f} Hz - the explicit tendon will chatter (motor current at stall in free '
                f'air). Use seed_rh8d_isaaclab.assets.PHYSICS_HZ (or faster) with TENDON_STIFFNESS, or the '
                f'TENDON_240HZ overrides for coarser steps.', stacklevel=2)

    # ── API for the MDP terms ──────────────────────────────────────────────

    @property
    def motor_current(self) -> torch.Tensor:
        """Modelled motor current, mA: load * stall_current / stall_tension (a stalled
        motor reads its stall current)."""
        return self.motor_load * (self.cfg.stall_current / self.stall_tension)

    def reset(self, env_ids: Sequence[int] | slice | None = None, env_mask=None) -> None:
        sel = slice(None) if env_ids is None else env_ids
        if env_mask is not None:
            mask = env_mask if isinstance(env_mask, torch.Tensor) else wp.to_torch(env_mask)
            sel = mask.bool()
        for buf in (self.motor_target, self.motor_position, self.motor_velocity, self.motor_load,
                    self.tendon_tension):
            buf[sel] = 0.0

    # ── the model ──────────────────────────────────────────────────────────

    def compute(self, control_action: ArticulationActions, joint_pos: torch.Tensor,
                joint_vel: torch.Tensor) -> ArticulationActions:
        cfg, dt = self.cfg, self.dt
        q = joint_pos - cfg.phalanx_lower
        L = q @ self._G.T                                   # (E, T) tendon taken up
        Ld = joint_vel @ self._G.T

        # motor: servo position loop with a speed cap, never winding past the stall tension
        k = self.tendon_stiffness
        new = motor_step(self.geometry, self.motor_position, self.motor_target, L, dt, cfg.response_time,
                         self.max_speed, self.stall_tension, k)
        self.motor_velocity = (new - self.motor_position) / dt
        self.motor_position = new

        r = new[:, self._tendon_motor] * self._travel[self._tendon_motor]    # (E, T)
        rd = self.motor_velocity[:, self._tendon_motor] * self._travel[self._tendon_motor]
        taut = r > L
        T = torch.where(taut, k * (r - L) + cfg.tendon_damping * (rd - Ld), torch.zeros_like(L))
        T = torch.minimum(T.clamp(min=0.0), self.stall_tension)
        self.tendon_tension = T
        load = torch.zeros_like(self.motor_load)
        load.index_add_(1, self._tendon_motor, T)
        self.motor_load = load

        tau = T @ self._G - self.spring_scale * self._k_s * (joint_pos - self._q0) - self._c_s * joint_vel
        self.computed_effort = tau
        self.applied_effort = self._clip_effort(tau)
        control_action.joint_efforts = self.applied_effort
        control_action.joint_positions = None
        control_action.joint_velocities = None
        return control_action


@configclass
class RH8DTendonActuatorCfg(ActuatorBaseCfg):
    """The tendon-driven phalanx joints of one hand. Values: see rh8d_params."""

    class_type: type = RH8DTendonActuator
    prefix: str = MISSING                    # 'r_' or 'l_'
    joint_names_expr: list[str] = MISSING    # set by rh8d_tendon_actuator_cfg()
    couple_ring_little: bool = True
    dt: float | None = None                  # physics step, s; None: the simulation's

    gearing: tuple[float, float, float] = MISSING        # relative moment arms prox / med / dist
    tendon_stiffness: float = MISSING                    # N m / rad of tendon
    tendon_damping: float = MISSING                      # N m s / rad, while taut
    max_speed: float = MISSING                           # closure / s
    response_time: float = MISSING                       # s
    stall_tension: float = MISSING                       # N m
    stall_current: float = MISSING                       # mA
    springs: dict = MISSING                              # {'fingers'|'thumb': {stiffness, preload, damping}}
    phalanx_lower: float = MISSING
    phalanx_upper: dict = MISSING                        # finger -> (prox, med, dist)
    limit_margin: float = MISSING

    stiffness: float = 0.0                   # explicit model: no PhysX drive
    damping: float = 0.0
