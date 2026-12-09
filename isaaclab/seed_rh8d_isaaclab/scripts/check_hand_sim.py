"""Many RH8D hands on the GPU, driven only through their flexion motors.

    cd <IsaacLab> && uv run --extra ovphysx python <this> [--num_envs 64] [--hz 1000]
        [--reference reference.json]

Checks, at the given physics rate: the index finger alone closes in order
(proximal, then medial, then distal) as its motor reels the tendon in, the
motor reaches its target in free air with a settled modelled current under
the user samples' 300 mA grab threshold, and all hands agree; then all four
motors make a fist (fingers in contact with each other) and the hand opens
again, staying finite throughout.

With --reference (written by reference_trace.py from the ROS Isaac
simulation's CPU model), the index finger also runs that trace's command
sequence and must follow it: the Isaac Lab port and the ROS sim are then the
same hand.
"""
import argparse
import json
import sys
from types import SimpleNamespace

from isaaclab_ov.physics import OvPhysxCfg

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
parser.add_argument('--num_envs', type=int, default=64)
parser.add_argument('--hz', type=float, default=250.0, help='physics rate (default: the assets\' PHYSICS_HZ)')
parser.add_argument('--tendon_stiffness', type=float, default=None)
parser.add_argument('--tendon_damping', type=float, default=None)
parser.add_argument('--armature', type=float, default=None)
parser.add_argument('--reference', default='', help='reference_trace.py JSON to compare against')
parser.add_argument('--tolerance', type=float, default=0.05, help='rad, for --reference')
parser.add_argument('--pos_iters', type=int, default=None)
parser.add_argument('--vel_iters', type=int, default=None)
parser.add_argument('--bench', type=float, default=0.0, help='only time this many simulated seconds, all motors cycling')
add_launcher_args(parser)
args = parser.parse_args()

import torch  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.assets import AssetBaseCfg  # noqa: E402
from isaaclab.scene import InteractiveScene, InteractiveSceneCfg  # noqa: E402
from isaaclab.sim import SimulationContext  # noqa: E402
from isaaclab.utils import configclass  # noqa: E402

from seed_rh8d_isaaclab.assets import RH8D_RIGHT_CFG, rh8d_actuators  # noqa: E402

over = {k: v for k, v in (('tendon_stiffness', args.tendon_stiffness), ('tendon_damping', args.tendon_damping),
                          ('armature', args.armature)) if v is not None}
robot_cfg = RH8D_RIGHT_CFG.replace(prim_path='{ENV_REGEX_NS}/Robot', actuators=rh8d_actuators('r_', **over))
if args.pos_iters is not None:
    robot_cfg.spawn.articulation_props.solver_position_iteration_count = args.pos_iters
if args.vel_iters is not None:
    robot_cfg.spawn.articulation_props.solver_velocity_iteration_count = args.vel_iters


@configclass
class SceneCfg(InteractiveSceneCfg):
    # the hand is mounted with its forearm base at z = 0 and the forearm's collider reaches ~1 mm
    # below it: keep the ground clear of it (the ROS Isaac sim filters that pair instead)
    ground = AssetBaseCfg(prim_path='/World/ground', spawn=sim_utils.GroundPlaneCfg(),
                          init_state=AssetBaseCfg.InitialStateCfg(pos=(0.0, 0.0, -0.01)))
    robot = robot_cfg


# the tendon actuator is an Isaac Lab model: not executed natively by the solver
sim_cfg = sim_utils.SimulationCfg(dt=1.0 / args.hz, physics=OvPhysxCfg(), device=args.device or 'cuda:0',
                                  use_newton_actuators=False)
scene_cfg = SceneCfg(num_envs=args.num_envs, env_spacing=0.6)
failures = []


def check(ok, msg):
    print(('  PASS  ' if ok else '  FAIL  ') + msg, flush=True)
    if not ok:
        failures.append(msg)


with launch_simulation(SimpleNamespace(sim=sim_cfg, scene=scene_cfg), args):
    sim = SimulationContext(sim_cfg)
    scene = InteractiveScene(scene_cfg)
    sim.reset()
    robot = scene['robot']
    act = robot.actuators['rh8d_r_fingers']
    jid = {n: i for i, n in enumerate(robot.joint_names)}
    dt = sim.get_physics_dt()
    INDEX = act.motor_names.index('index_flexion_joint')
    print(f'{args.num_envs} hands at {1.0 / dt:.0f} Hz on {sim.device}; motors {act.motor_names}; '
          f'tendon k {act.cfg.tendon_stiffness} c {act.cfg.tendon_damping} armature {act.cfg.armature}',
          flush=True)

    def step():
        scene.write_data_to_sim()
        sim.step()
        scene.update(dt)

    def run(seconds, target, motor=None):
        """Hold one motor (or all) at target, the rest open; return the peak and the
        settled (second half) current."""
        act.motor_target[:] = target if motor is None else 0.0
        if motor is not None:
            act.motor_target[:, motor] = target
        n = int(round(seconds / dt))
        peak = torch.zeros(args.num_envs, len(act.motor_names), device=sim.device)
        settled = torch.zeros_like(peak)
        for k in range(n):
            step()
            peak = torch.maximum(peak, act.motor_current)
            if k >= n // 2:
                settled = torch.maximum(settled, act.motor_current)
        return peak, settled

    def finger(name):
        q = robot.data.joint_pos.torch
        return [q[:, jid[f'r_{name}_{s}_joint']] for s in ('proximal', 'medial', 'distal')]

    if args.bench:
        import time
        n = int(round(args.bench / dt))
        run(0.1, 0.0)
        torch.cuda.synchronize()
        t0 = time.perf_counter()
        parts = {'write': 0.0, 'step': 0.0, 'update': 0.0}
        for k in range(n):
            if k % int(round(0.5 / dt)) == 0:
                act.motor_target[:] = torch.rand_like(act.motor_target)
            for name, fn in (('write', scene.write_data_to_sim), ('step', sim.step), ('update', lambda: scene.update(dt))):
                ta = time.perf_counter()
                fn()
                torch.cuda.synchronize()
                parts[name] += time.perf_counter() - ta
        torch.cuda.synchronize()
        wall = time.perf_counter() - t0
        print('BENCH parts (ms/step): ' + ', '.join(f'{k} {1000 * v / n:.2f}' for k, v in parts.items()), flush=True)
        print(f'BENCH {args.num_envs} hands at {1.0 / dt:.0f} Hz: {n / wall:.0f} physics steps/s, '
              f'{args.bench * args.num_envs / wall:.0f} hand-seconds per second, '
              f'finite {bool(torch.isfinite(robot.data.joint_pos.torch).all())}', flush=True)
        sys.exit(0)
    run(0.5, 0.0)
    for c in (0.3, 0.6, 1.0):
        peak, settled = run(1.5, c, INDEX)
        ok = bool(torch.isfinite(robot.data.joint_pos.torch).all())
        check(ok, f'closure {c}: finite')
        if not ok:
            break
        p, m, d = (x.mean().item() for x in finger('index'))
        spread = max(x.std().item() for x in finger('index'))
        print(f'         index [prox {p:.3f} med {m:.3f} dist {d:.3f}] rad; motor '
              f'{act.motor_position[:, INDEX].mean():.3f}; current peak {peak[:, INDEX].max():.0f} settled '
              f'{settled[:, INDEX].max():.0f} mA', flush=True)
        # at 1.0 the joints reach their stops first (limit margin): the motor stalls just short
        tol = 0.02 if c < 1.0 else 0.05
        check(abs(act.motor_position[:, INDEX].mean().item() - c) < tol, f'closure {c}: index motor at its target')
        check(spread < 1e-3, f'closure {c}: all {args.num_envs} hands agree (spread {spread:.5f} rad)')
        if c < 1.0:     # at 1.0 the tendon pulls the finger onto its stops: stall by design
            check(settled[:, INDEX].max().item() < 300, f'closure {c}: settled free-air current under 300 mA '
                                                        f'({settled[:, INDEX].max():.0f})')
        if c == 0.3:
            check(p > 0.7 and m < 0.1 and d < 0.1, 'closure 0.3: proximal first')
        if c == 0.6:
            check(p > 1.45 and 0.1 < m < 1.2 and d < 0.1, 'closure 0.6: proximal at its stop, medial following')
        if c == 1.0:
            closure = (p + 0.65 * m + 0.4 * d) / (1.54 + 0.65 * 1.54 + 0.4 * 0.97)
            check(closure > 0.95, f'closure 1.0: a fist (tendon closure {closure:.3f})')
    run(1.5, 0.0)
    peak, settled = run(2.0, 1.0)                      # all motors: a fist, fingers touching
    check(bool(torch.isfinite(robot.data.joint_pos.torch).all()), 'all motors closed: finite')
    tid = [jid[n] for n in act.joint_names]
    print(f'         fist: mean phalanx angle {robot.data.joint_pos.torch[:, tid].mean():.3f} rad, '
          f'settled currents {[round(v) for v in settled.max(0).values.tolist()]} mA', flush=True)
    run(2.0, 0.0)
    worst_open = robot.data.joint_pos.torch[:, tid].abs().max().item()
    check(worst_open < 0.05, f'every finger opens again (max {worst_open:.3f} rad)')

    if args.reference and not failures:
        with open(args.reference) as f:
            ref = json.load(f)
        samples = ref['samples']
        run(1.0, 0.0)                                    # every motor and finger back at rest
        t, k_ref, worst, worst_t = 0.0, 0, 0.0, 0.0
        for closure, seconds in ref['sequence']:
            act.motor_target[:] = 0.0
            act.motor_target[:, INDEX] = closure
            for _ in range(int(round(seconds / dt))):
                step()
                t += dt
                while k_ref < len(samples) and samples[k_ref]['t'] <= t + 0.5 * dt:
                    if abs(samples[k_ref]['t'] - t) < 0.5 * dt:
                        err = max(abs(a.mean().item() - b) for a, b in zip(finger('index'), samples[k_ref]['q']))
                        if err > worst:
                            worst, worst_t = err, t
                    k_ref += 1
        check(worst < args.tolerance, f'follows the ROS sim trace ({args.reference}): worst index joint '
                                      f'difference {worst:.4f} rad at t {worst_t:.2f} s')
    print('ALL CHECKS PASSED' if not failures else f'{len(failures)} FAILURE(S)', flush=True)
sys.exit(1 if failures else 0)
