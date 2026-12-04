#!/usr/bin/env python3
"""isaac.launch.py: every argument combination builds the right actions.

Nothing is started. The launch description is loaded and its argument
declarations and OpaqueFunction are executed against a real LaunchContext
(`ros2 launch -p` only prints the description - it never runs an
OpaqueFunction, so it would not exercise this launch file at all). Then the
resulting actions are checked: what is started, with which parameters, and
the URDF handed to Isaac. Isaac Sim does not need to be installed: a fake
install directory stands in for it.
"""
import importlib.util
import itertools
import os
import stat
import sys
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.utilities import perform_substitutions
from launch_ros.actions import Node

FAILURES = []

# sensor_interface is started only where ros2_sensor_pkg (a submodule) is built
try:
    get_package_share_directory('ros2_sensor_pkg')
    SENSOR_PKG = True
except Exception:                                 # noqa: BLE001 - PackageNotFoundError
    SENSOR_PKG = False


def check(ok, message):
    if not ok:
        print('  FAIL  ' + message, flush=True)
        FAILURES.append(message)
    return ok


def load_launch():
    path = os.path.join(get_package_share_directory('seed_rh8d_isaac'),
                        'launch', 'isaac.launch.py')
    spec = importlib.util.spec_from_file_location('isaac_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def build(module, arguments):
    """Run the declarations + OpaqueFunction; return (actions, context)."""
    context = LaunchContext()
    context.launch_configurations.update(arguments)
    description = module.generate_launch_description()
    actions = []
    for entity in description.entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.visit(context)       # applies defaults, validates choices
        elif isinstance(entity, OpaqueFunction):
            actions += entity.visit(context) or []
    return actions, context


def text(context, subs):
    return perform_substitutions(context, subs) if isinstance(subs, list) else str(subs)


def node_named(actions, executable):
    return [a for a in actions if isinstance(a, Node) and a.node_executable == executable]


def params_of(node, context):
    out = {}
    for group in node._Node__parameters:          # dict(s) as given in the launch file
        if isinstance(group, dict):
            for k, v in group.items():
                key = text(context, list(k)) if isinstance(k, tuple) else str(k)
                if isinstance(v, (tuple, list)) and v and all(
                        hasattr(s, 'perform') for s in v):
                    # strings arrive as substitutions yielding a YAML scalar
                    v = yaml.safe_load(text(context, list(v)))
                out[key] = v
    return out


def main():
    print('\n=== seed_rh8d_isaac launch files ===', flush=True)
    cache = tempfile.mkdtemp(prefix='seed_rh8d_isaac_test_')
    os.environ['SEED_RH8D_ISAAC_CACHE'] = cache
    fake_isaac = tempfile.mkdtemp(prefix='fake_isaacsim_')
    python_sh = os.path.join(fake_isaac, 'python.sh')
    with open(python_sh, 'w') as f:
        f.write('#!/bin/sh\nexit 0\n')
    os.chmod(python_sh, os.stat(python_sh).st_mode | stat.S_IEXEC)

    module = load_launch()
    combos = list(itertools.product(
        ['left', 'right'], ['true', 'false'], ['true', 'false'], ['true', 'false'],
        ['true', 'false'], ['true', 'false']))
    for side, couple, driver, gui, rviz, headless in combos:
        args = dict(side=side, couple_ring_little=couple, driver_interface=driver,
                    motor_gui=gui, rviz=rviz, headless=headless, isaac_sim_dir=fake_isaac)
        label = ' '.join(f'{k}:={v}' for k, v in args.items() if k != 'isaac_sim_dir')
        try:
            actions, ctx = build(module, args)
        except Exception as e:                    # noqa: BLE001 - report any failure
            check(False, f'{label}: {type(e).__name__}: {e}')
            continue
        p = side[0] + '_'

        procs = [a for a in actions if isinstance(a, ExecuteProcess) and not isinstance(a, Node)]
        if check(len(procs) == 1, f'{label}: exactly one Isaac process'):
            cmd = [text(ctx, part) for part in procs[0].cmd]
            check(cmd[0].endswith('run_isaac.sh') and cmd[1] == fake_isaac
                  and cmd[2].endswith('rh8d_isaac_sim.py'),
                  f'{label}: started through run_isaac.sh under isaac_sim_dir ({cmd[:3]})')
            check(('--headless' in cmd) == (headless == 'true'), f'{label}: --headless flag')
            check(cmd[cmd.index('--side') + 1] == side, f'{label}: --side')
            check(cmd[cmd.index('--couple-ring-little') + 1] == couple, f'{label}: ring/little coupling')
            urdf = cmd[cmd.index('--urdf') + 1]
            if check(os.path.isfile(urdf), f'{label}: URDF written ({urdf})'):
                body = open(urdf).read()
                check('<mimic' not in body and '<ros2_control' not in body
                      and f'{p}index_distal_joint' in body and f'{p}little_distal_joint' in body,
                      f'{label}: URDF is the independent model with this side\'s prefix')
            check(os.path.isfile(cmd[cmd.index('--config') + 1]), f'{label}: default config exists')
            pkg = cmd[cmd.index('--package') + 1]
            check(pkg.startswith('seed_rh8d_description:') and
                  os.path.isdir(os.path.join(pkg.split(':', 1)[1], 'meshes')),
                  f'{label}: mesh package path ({pkg})')

        check(len(node_named(actions, 'robot_state_publisher')) == 1, f'{label}: robot_state_publisher')
        di = node_named(actions, 'driver_interface.py')
        if driver == 'true' and check(len(di) == 1, f'{label}: driver_interface started'):
            prm = params_of(di[0], ctx)
            check(prm.get('feedback') == 'motor_states' and prm.get('output') == 'motor_commands'
                  and prm.get('finger_coupling') == 'independent'
                  and prm.get('topic_prefix') == ('L_' if side == 'left' else 'R_')
                  and prm.get('joint_prefix') == p
                  and prm.get('base_id') == (40 if side == 'left' else 30)
                  and prm.get('couple_ring_little') == (couple == 'true'),
                  f'{label}: driver_interface parameters {prm}')
            # mA per N m from the servo datasheets (isaac/rh8d_model.py)
            # (the 8 bus axes: uncoupled, the ring motor speaks for ring_little)
            cur = {k.split('.')[1]: v for k, v in prm.items() if k.endswith('.current_per_effort')}
            check(len(cur) == 8 and abs(cur['index_flexion_joint'] - 1750 / 0.42) < 1e-6
                  and abs(cur['wrist_flexion_joint'] - 1600 / 0.63) < 1e-6
                  and 'ring_little_flexion_joint' in cur,
                  f'{label}: per-axis current_per_effort from the config ({len(cur)} axes)')
        if driver == 'false':
            check(not di, f'{label}: no driver_interface')
        si = node_named(actions, 'sensor_interface.py')
        if SENSOR_PKG:
            check(len(si) == 1 and params_of(si[0], ctx).get('side') == side,
                  f'{label}: sensor_interface for this side')
        else:
            check(not si and any(isinstance(a, LogInfo) and 'AllSensors' in text(ctx, a.msg)
                                 for a in actions),
                  f'{label}: no ros2_sensor_pkg - no sensor_interface, with an explanation')
        check(len(node_named(actions, 'joint_state_publisher_gui')) == (gui == 'true'),
              f'{label}: motor_gui')
        check(len(node_named(actions, 'rviz2')) == (rviz == 'true'), f'{label}: rviz')

    print(('  PASS  ' if not FAILURES else '  FAIL  ')
          + f'{len(combos)} argument combinations build the expected actions', flush=True)

    # objects:= is passed through; no Isaac install -> ROS side only + a message
    n = len(FAILURES)
    objects = os.path.join(get_package_share_directory('seed_rh8d_isaac'),
                           'config', 'objects_grab_ball.yaml')
    actions, ctx = build(module, dict(isaac_sim_dir=fake_isaac, objects=objects))
    cmd = [text(ctx, part) for a in actions if isinstance(a, ExecuteProcess)
           and not isinstance(a, Node) for part in a.cmd]
    check('--objects' in cmd and cmd[cmd.index('--objects') + 1] == objects,
          'objects:= reaches the simulator')
    actions, ctx = build(module, dict(isaac_sim_dir='/nonexistent/isaacsim'))
    check(not [a for a in actions if isinstance(a, ExecuteProcess) and not isinstance(a, Node)]
          and any(isinstance(a, LogInfo) and 'Isaac Sim not found' in text(ctx, a.msg)
                  for a in actions)
          and node_named(actions, 'driver_interface.py'),
          'missing Isaac install: ROS side only, with an explanation')
    actions, ctx = build(module, dict(isaac_sim_dir=fake_isaac, sensor_interface='false'))
    check(not node_named(actions, 'sensor_interface.py')
          and not any(isinstance(a, LogInfo) and 'AllSensors' in text(ctx, a.msg)
                      for a in actions),
          'sensor_interface:=false: no sensor_interface, no message about it')
    print(('  PASS  ' if len(FAILURES) == n else '  FAIL  ')
          + 'objects pass-through, missing Isaac install', flush=True)

    # public_ip:= reaches the simulator with livestream, is ignored (with a
    # message) without it
    n = len(FAILURES)

    def isaac_cmd(**arguments):
        actions, ctx = build(module, dict(isaac_sim_dir=fake_isaac, **arguments))
        return actions, [text(ctx, part) for a in actions if isinstance(a, ExecuteProcess)
                         and not isinstance(a, Node) for part in a.cmd]

    _, cmd = isaac_cmd(livestream='true', public_ip='100.127.24.33')
    check('--livestream' in cmd and '--public-ip' in cmd
          and cmd[cmd.index('--public-ip') + 1] == '100.127.24.33',
          f'livestream + public_ip:= reaches the simulator ({cmd[-3:]})')
    _, cmd = isaac_cmd(livestream='true')
    check('--livestream' in cmd and '--public-ip' not in cmd,
          'livestream without public_ip: no --public-ip')
    actions, cmd = isaac_cmd(public_ip='100.127.24.33')
    check('--public-ip' not in cmd and any(isinstance(a, LogInfo) for a in actions),
          'public_ip without livestream: ignored, with a message')
    print(('  PASS  ' if len(FAILURES) == n else '  FAIL  ')
          + 'public_ip pass-through', flush=True)

    for bad in (dict(side='middle'), dict(livestream='true', public_ip='my-host')):
        rejected = False
        try:
            build(module, dict(isaac_sim_dir=fake_isaac, **bad))
        except Exception:                         # noqa: BLE001
            rejected = True
        label = ' '.join(f'{k}:={v}' for k, v in bad.items())
        print(('  PASS  ' if rejected else '  FAIL  ') + f'{label} is rejected', flush=True)
        if not rejected:
            FAILURES.append(f'{label} accepted')

    print('=' * 70)
    if FAILURES:
        print(f'{len(FAILURES)} FAILURE(S)')
        return 1
    print('ALL CHECKS PASSED')
    return 0


if __name__ == '__main__':
    sys.exit(main())
