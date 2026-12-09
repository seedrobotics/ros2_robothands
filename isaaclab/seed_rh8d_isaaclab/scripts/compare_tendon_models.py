"""The two tendon models side by side: explicit (actuators.tendon) and implicit (actuators.spool).

    cd <IsaacLab> && uv run --extra ovphysx [--extra viser] python <this> [--hz 500] [--device cpu]
        [--viz viser --realtime --loop N]

Two right hands in one scene - explicit at -x, implicit at +x - get identical motor commands:
each flexion motor alone to closure 0.3, 0.6, 1.0 and back to 0, then all four together (a
fist, fingers touching each other) and open. At the end of every phase both hands' finger
joint angles, their difference, the largest difference during the phase, motor positions and
currents are printed, then a per-motor summary.

Below PHYSICS_HZ the explicit hand uses the TENDON_240HZ overrides (its stability limit); the
implicit one is unchanged at any rate. With --viz viser the scene is at http://<host>:8080;
--realtime paces it to the wall clock, --loop repeats the sequence.
"""
import argparse
import json
import sys
import time
from types import SimpleNamespace

from isaaclab_ov.physics import OvPhysxCfg

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
parser.add_argument('--hz', type=float, default=250.0)
parser.add_argument('--phase', type=float, default=1.5, help='seconds per single-motor phase')
parser.add_argument('--realtime', action='store_true')
parser.add_argument('--loop', type=int, default=1)
parser.add_argument('--json', default='', help='write the phase table here')
parser.add_argument('--motors', default='', help='comma-separated subset, e.g. thumb')
parser.add_argument('--trace', type=float, default=0.0, help='print both hands every this many seconds')
parser.add_argument('--no_collision', action='store_true', help='diagnostic: collisions off on both hands')
parser.add_argument('--implicit_usd', default='', help='diagnostic: another implicit asset (build_implicit_assets.py)')
parser.add_argument('--max_speed', type=float, default=0.0, help='diagnostic: both motors capped at this closure/s')
parser.add_argument('--implicit_iters', default='', help='diagnostic: implicit hand solver iterations, "12 2"')
add_launcher_args(parser)
args = parser.parse_args()

import torch  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.assets import AssetBaseCfg  # noqa: E402
from isaaclab.scene import InteractiveScene, InteractiveSceneCfg  # noqa: E402
from isaaclab.sim import SimulationContext  # noqa: E402
from isaaclab.utils import configclass  # noqa: E402

from seed_rh8d_isaaclab.actuators.spool import RH8DImplicitHand  # noqa: E402
from seed_rh8d_isaaclab.assets import (PHYSICS_HZ, RH8D_RIGHT_CFG, RH8D_RIGHT_IMPLICIT_CFG, TENDON_240HZ,  # noqa: E402
                                       rh8d_actuators, rh8d_spawn_cfg)

P = 'r_'
SEG = ('proximal', 'medial', 'distal')
MOTOR_FINGERS = {'thumb': ['thumb'], 'index': ['index'], 'middle': ['middle'], 'ring_little': ['ring', 'little']}
explicit_over = TENDON_240HZ if args.hz < PHYSICS_HZ else {}


@configclass
class SceneCfg(InteractiveSceneCfg):
    # the hand is mounted with its forearm base at z = 0 and the forearm's collider reaches ~1 mm
    # below it: keep the ground clear of it (the ROS Isaac sim filters that pair instead)
    ground = AssetBaseCfg(prim_path='/World/ground', spawn=sim_utils.GroundPlaneCfg(),
                          init_state=AssetBaseCfg.InitialStateCfg(pos=(0.0, 0.0, -0.01)))
    explicit = RH8D_RIGHT_CFG.replace(
        prim_path='{ENV_REGEX_NS}/Explicit', actuators=rh8d_actuators(P, **explicit_over),
        init_state=RH8D_RIGHT_CFG.init_state.replace(pos=(-0.2, 0.0, 0.0)))
    implicit = RH8D_RIGHT_IMPLICIT_CFG.replace(
        prim_path='{ENV_REGEX_NS}/Implicit',
        init_state=RH8D_RIGHT_IMPLICIT_CFG.init_state.replace(pos=(0.2, 0.0, 0.0)))


sim_cfg = sim_utils.SimulationCfg(dt=1.0 / args.hz, physics=OvPhysxCfg(), device=args.device or 'cpu',
                                  use_newton_actuators=False)
scene_cfg = SceneCfg(num_envs=1, env_spacing=1.0)
if args.implicit_usd:
    _it = scene_cfg.implicit.spawn.articulation_props
    scene_cfg.implicit.spawn = rh8d_spawn_cfg(args.implicit_usd)
    scene_cfg.implicit.spawn.articulation_props = _it
if args.implicit_iters:
    _pi, _vi = (int(x) for x in args.implicit_iters.split())
    scene_cfg.implicit.spawn.articulation_props.solver_position_iteration_count = _pi
    scene_cfg.implicit.spawn.articulation_props.solver_velocity_iteration_count = _vi
if args.no_collision:
    for _r in (scene_cfg.explicit, scene_cfg.implicit):
        _r.spawn.collision_props = sim_utils.CollisionPropertiesCfg(collision_enabled=False)

phases = []
for motor in (args.motors.split(',') if args.motors else MOTOR_FINGERS):
    for c in (0.3, 0.6, 1.0, 0.0):
        phases.append((f'{motor} {c:.1f}', {motor: c}, args.phase))
if not args.motors:
    phases += [('all 1.0 (fist)', {m: 1.0 for m in MOTOR_FINGERS}, 2.0),
               ('all 0.0', {m: 0.0 for m in MOTOR_FINGERS}, 2.0)]

with launch_simulation(SimpleNamespace(sim=sim_cfg, scene=scene_cfg), args):
    sim = SimulationContext(sim_cfg)
    scene = InteractiveScene(scene_cfg)
    sim.reset()
    dt = sim.get_physics_dt()
    rob_e, rob_i = scene['explicit'], scene['implicit']
    act_e = rob_e.actuators[f'rh8d_{P}fingers']
    hand_i = RH8DImplicitHand(rob_i, P)
    print(f'{1 / dt:.0f} Hz on {sim.device}; explicit tendon k {act_e.cfg.tendon_stiffness} armature '
          f'{act_e.cfg.armature}; implicit: PhysX fixed tendons {rob_i.num_fixed_tendons}, '
          f'spool k {hand_i.k[0, 0].item()} c {hand_i.c}', flush=True)
    assert act_e.motor_names == hand_i.motor_names, (act_e.motor_names, hand_i.motor_names)
    if args.max_speed:
        act_e.max_speed[:] = args.max_speed
        hand_i.max_speed[:] = args.max_speed
    motors = [m.replace('_flexion_joint', '') for m in act_e.motor_names]

    def angles(robot, finger):
        q = robot.data.joint_pos.torch[0]
        return [q[robot.joint_names.index(f'{P}{finger}_{s}_joint')].item() for s in SEG]

    table, wall0 = [], time.time()
    sim_t = 0.0
    for loop in range(args.loop):
        for name, cmd, seconds in phases:
            for m in motors:
                c = cmd.get(m, 0.0)
                act_e.motor_target[:, motors.index(m)] = c
                hand_i.motor_target[:, motors.index(m)] = c
            worst = {f: 0.0 for m in motors for f in MOTOR_FINGERS[m]}
            for k in range(int(round(seconds / dt))):
                hand_i.step(dt)
                scene.write_data_to_sim()
                sim.step()
                scene.update(dt)
                sim_t += dt
                if args.trace and k % max(1, int(round(args.trace / dt))) == 0:
                    for m in cmd:
                        mi = motors.index(m)
                        for f in MOTOR_FINGERS[m]:
                            e, i = angles(rob_e, f), angles(rob_i, f)
                            print(f'   t {k * dt:5.2f} {name:12s} {f:6s} E [{e[0]:.3f} {e[1]:.3f} {e[2]:.3f}] '
                                  f'm {act_e.motor_position[0, mi]:.3f} {act_e.motor_current[0, mi]:5.0f}mA | '
                                  f'I [{i[0]:.3f} {i[1]:.3f} {i[2]:.3f}] m {hand_i.motor_position[0, mi]:.3f} '
                                  f'{hand_i.motor_current[0, mi]:5.0f}mA', flush=True)
                if k % 5 == 0:
                    for f in worst:
                        worst[f] = max(worst[f], max(abs(a - b) for a, b in zip(angles(rob_e, f), angles(rob_i, f))))
                if args.realtime:
                    lag = sim_t - (time.time() - wall0)
                    if lag > 0:
                        time.sleep(lag)
            if loop > 0:
                continue
            moving = [f for m in cmd for f in MOTOR_FINGERS[m]]
            for f in moving:
                e, i = angles(rob_e, f), angles(rob_i, f)
                m = next(mm for mm in motors if f in MOTOR_FINGERS[mm])
                mi = motors.index(m)
                row = dict(phase=name, finger=f, explicit=e, implicit=i,
                           settled=max(abs(a - b) for a, b in zip(e, i)), in_phase=worst[f],
                           motor=[act_e.motor_position[0, mi].item(), hand_i.motor_position[0, mi].item()],
                           current=[act_e.motor_current[0, mi].item(), hand_i.motor_current[0, mi].item()])
                table.append(row)
                print(f'{name:16s} {f:7s} explicit [{e[0]:6.3f} {e[1]:6.3f} {e[2]:6.3f}]  implicit '
                      f'[{i[0]:6.3f} {i[1]:6.3f} {i[2]:6.3f}]  settled diff {row["settled"]:.3f}  '
                      f'max in phase {row["in_phase"]:.3f}  motor {row["motor"][0]:.3f}/{row["motor"][1]:.3f}  '
                      f'current {row["current"][0]:5.0f}/{row["current"][1]:5.0f} mA', flush=True)

    print('\nper finger: worst settled / worst in-phase difference (rad), single-motor phases and the fist')
    for f in [f for m in motors for f in MOTOR_FINGERS[m]]:
        single = [r for r in table if r['finger'] == f and not r['phase'].startswith('all')]
        fist = [r for r in table if r['finger'] == f and r['phase'].startswith('all 1.0')]
        if not single:
            continue
        line = f'  {f:7s} single {max(r["settled"] for r in single):.3f} / {max(r["in_phase"] for r in single):.3f}'
        if fist:
            line += f'   fist {fist[0]["settled"]:.3f} / {fist[0]["in_phase"]:.3f}'
        print(line, flush=True)
    finite = all(bool(torch.isfinite(r.data.joint_pos.torch).all()) for r in (rob_e, rob_i))
    print(f'finite: {finite}', flush=True)
    if args.json:
        with open(args.json, 'w') as fh:
            json.dump({'hz': 1 / dt, 'rows': table}, fh, indent=1)
sys.exit(0)
