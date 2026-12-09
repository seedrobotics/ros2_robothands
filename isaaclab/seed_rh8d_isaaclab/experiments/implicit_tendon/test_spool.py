"""Feasibility: the index finger on a PhysX fixed tendon + spool joint, against the ROS sim's trace.

    uv run --extra ovphysx python test_spool.py --usd rh8d_spool_rotZ.usd --hz 240 --device cpu

Everything implicit: return springs are PhysX drives aimed past the open stop (as the ROS
sim does), the spool is a position servo with the motor's speed and stall limits, and the
tendon is solved by PhysX (one-sided through its lower length limit).
"""
import argparse
import json
import os
import sys
from types import SimpleNamespace

from isaaclab_ov.physics import OvPhysxCfg

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument('--usd', required=True)
parser.add_argument('--hz', type=float, default=240.0)
parser.add_argument('--reference', default=os.path.expanduser('~/.cache/rh8d_reference.json'))
parser.add_argument('--spool_k', type=float, default=20.0)
parser.add_argument('--spool_tau', type=float, default=0.04, help='servo time constant D/K, s')
parser.add_argument('--armature', type=float, default=1e-4)
parser.add_argument('--spool_armature', type=float, default=None)
parser.add_argument('--limit_k', type=float, default=20.0, help='tendon limit stiffness, as authored in the USD')
parser.add_argument('--motor_model', action='store_true', help='spool PD = tendon k/c, target = motor model r, rd')
add_launcher_args(parser)
args = parser.parse_args()

import torch  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.actuators import ImplicitActuatorCfg  # noqa: E402
from isaaclab.assets import AssetBaseCfg  # noqa: E402
from isaaclab.assets.articulation import ArticulationCfg  # noqa: E402
from isaaclab.scene import InteractiveScene, InteractiveSceneCfg  # noqa: E402
from isaaclab.sim import SimulationContext  # noqa: E402
from isaaclab.utils import configclass  # noqa: E402

from seed_rh8d_isaaclab.assets import NO_JOINT_FRICTION, rh8d_servo_actuator_cfg, rh8d_spawn_cfg  # noqa: E402
from seed_rh8d_isaaclab.assets.rh8d import HAND, MODEL  # noqa: E402

P = 'r_'
FINGERS = HAND['fingers']
SEG = ('proximal', 'medial', 'distal')
GEAR = MODEL['tendon']['gearing']
FM = MODEL['flexion_motor']
TRAVEL = sum(g * (HAND['phalanx_upper']['index'][i] - HAND['limit_margin'] - HAND['phalanx_lower'])
             for i, g in enumerate(GEAR))

stiff, damp, target = {}, {}, {}
for f in FINGERS:
    sp = MODEL['springs']['thumb' if f == 'thumb' else 'fingers']
    for i, s in enumerate(SEG):
        j = f'{P}{f}_{s}_joint'
        stiff[j], damp[j] = sp['stiffness'][i], sp['damping'][i]
        target[j] = HAND['phalanx_lower'] - sp['preload'][i] / sp['stiffness'][i]

robot_cfg = ArticulationCfg(
    prim_path='{ENV_REGEX_NS}/Robot',
    spawn=rh8d_spawn_cfg(os.path.abspath(args.usd)),
    init_state=ArticulationCfg.InitialStateCfg(joint_pos={'.*': 0.0}),
    actuators={
        'springs': ImplicitActuatorCfg(joint_names_expr=list(stiff), stiffness=stiff, damping=damp,
                                       armature=args.armature, joint_effort_limit=30.0, **NO_JOINT_FRICTION),
        'spool': ImplicitActuatorCfg(joint_names_expr=[f'{P}index_spool_joint'], stiffness=args.spool_k,
                                     damping=args.spool_k * args.spool_tau,
                                     armature=args.armature if args.spool_armature is None else args.spool_armature,
                                     joint_effort_limit=FM['stall_tension'],
                                     joint_velocity_limit=FM['max_speed'] * TRAVEL, **NO_JOINT_FRICTION),
        'servos': rh8d_servo_actuator_cfg(P),
    },
    soft_joint_pos_limit_factor=1.0,
)


@configclass
class SceneCfg(InteractiveSceneCfg):
    ground = AssetBaseCfg(prim_path='/World/ground', spawn=sim_utils.GroundPlaneCfg())
    robot = robot_cfg


sim_cfg = sim_utils.SimulationCfg(dt=1.0 / args.hz, physics=OvPhysxCfg(), device=args.device or 'cpu',
                                  use_newton_actuators=False)
scene_cfg = SceneCfg(num_envs=1, env_spacing=1.0)

with launch_simulation(SimpleNamespace(sim=sim_cfg, scene=scene_cfg), args):
    sim = SimulationContext(sim_cfg)
    scene = InteractiveScene(scene_cfg)
    sim.reset()
    robot = scene['robot']
    dt = sim.get_physics_dt()
    names = robot.joint_names
    jid = {n: i for i, n in enumerate(names)}
    print(f'{1 / dt:.0f} Hz; fixed tendons: {robot.num_fixed_tendons} {getattr(robot, "fixed_tendon_names", "")}; '
          f'index travel {TRAVEL:.3f} rad; joints {len(names)}', flush=True)

    tgt = robot.data.joint_pos_target.torch.clone()
    for j, v in target.items():
        tgt[:, jid[j]] = v
    S = jid[f'{P}index_spool_joint']
    idx = [jid[f'{P}index_{s}_joint'] for s in SEG]
    G = torch.tensor(GEAR)

    def state():
        q = robot.data.joint_pos.torch[0]
        qi = q[idx].cpu()
        s = q[S].item()
        L = float((G * qi).sum()) - s
        return qi.tolist(), s, L

    def spool_tau():
        return robot.actuators.applied_effort.torch[0, S].item()

    ref = json.load(open(args.reference))
    samples, ts = ref['samples'], [x['t'] for x in ref['samples']]

    def nearest(t):
        i = min(range(len(ts)), key=lambda i: abs(ts[i] - t))
        return samples[i] if abs(ts[i] - t) < 0.006 else None

    t, worst, worst_settled, rows = 0.0, 0.0, 0.0, []
    slack_violation = 0.0
    r = 0.0                                   # motor position, closure 0..1 (the explicit model's motor)
    vtgt = robot.data.joint_vel_target.torch.clone() if hasattr(robot.data, 'joint_vel_target') else torch.zeros_like(tgt)
    for closure, seconds in ref['sequence']:
        if not args.motor_model:
            tgt[:, S] = closure * TRAVEL
            robot.set_joint_position_target_index(target=tgt)
        n = int(round(seconds / dt))
        for k in range(n):
            if args.motor_model:
                # servo loop with a speed cap, never winding past the stall tension (as RH8DTendonActuator)
                _, s_now, L_now = state()
                Lf = s_now + L_now                    # tendon the finger takes up
                err = closure - r
                if FM['response_time'] > dt:
                    err *= dt / FM['response_time']
                step = FM['max_speed'] * dt
                want = r + max(-step, min(step, err))
                r_max = (Lf + FM['stall_tension'] / args.spool_k) / TRAVEL
                new = max(0.0, min(want, r_max, 1.0))
                rd = (new - r) / dt
                r = new
                tgt[:, S] = r * TRAVEL
                vtgt[:, S] = rd * TRAVEL
                robot.set_joint_position_target_index(target=tgt)
                robot.set_joint_velocity_target_index(target=vtgt)
            scene.write_data_to_sim()
            sim.step()
            scene.update(dt)
            t += dt
            qi, s, L = state()
            tension = args.limit_k * max(0.0, -L)
            if closure == 0.0 and t > 7.0:          # released: the tendon must not push the finger open
                slack_violation = max(slack_violation, tension)
            if (k + 1) % max(1, int(round(0.25 / dt))) == 0:
                x = nearest(t)
                if x is not None:
                    err = max(abs(a - b) for a, b in zip(qi, x['q']))
                    worst = max(worst, err)
                    if (k + 1) * dt >= 1.0:
                        worst_settled = max(worst_settled, err)
                    rows.append(f'  t {t:5.2f} target {closure:.1f}  ref {[round(v, 3) for v in x["q"]]}  '
                                f'implicit {[round(v, 3) for v in qi]}  spool {s / TRAVEL:.3f}  '
                                f'tension est {tension:.3f}, spool drive {spool_tau():+.3f} N m  vel {robot.data.joint_vel.torch[0, S]:+.2f}  '
                                f'diff {err:.3f}')
    print('\n'.join(rows), flush=True)
    q = robot.data.joint_pos.torch[0]
    finite = bool(torch.isfinite(q).all())
    print(f'RESULT {1 / dt:.0f} Hz: finite {finite}; worst difference {worst:.3f} rad, settled (>=1 s into a step) '
          f'{worst_settled:.3f} rad; tension while released {slack_violation:.4f} N m', flush=True)
sys.exit(0)
