#!/usr/bin/env python3
"""hand.launch.py / view.launch.py: every argument combination builds the
right processes with the right parameters.

Nothing is started and no hardware is touched. Each launch file is dry-run
the way the launch system processes it - arguments declared and validated
(choices), conditions evaluated, the OpaqueFunction executed - but the
resulting Node actions are collected instead of executed. Every node's
parameters are then evaluated, which runs the robot_description xacro
Command, and its package / executable and any parameter files and included
launch files are checked to exist. (`ros2 launch -p` only prints the launch
tree: it neither runs an OpaqueFunction nor evaluates a condition or xacro.)
"""
import importlib.util
import itertools
import os
import sys

from ament_index_python.packages import (PackageNotFoundError, get_package_prefix,
                                         get_package_share_directory)
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

FAILURES = []


def check(ok, message):
    if not ok:
        FAILURES.append(message)
        print('  FAIL  ' + message, flush=True)
    return bool(ok)


def text(context, value):
    if value is None:
        return ''
    if isinstance(value, str):
        return value
    return perform_substitutions(context, value if isinstance(value, list) else [value])


def load(package, launch_file):
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    spec = importlib.util.spec_from_file_location(launch_file.replace('.', '_'), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class DryRun:
    """The actions a launch file would start, for one set of arguments."""

    def __init__(self, module, arguments):
        self.context = LaunchContext()
        self.context.launch_configurations.update(arguments)
        self.nodes, self.includes, self.logs = [], [], []
        self._walk(module.generate_launch_description().entities)

    def _walk(self, entities):
        for e in entities or []:
            condition = getattr(e, 'condition', None)
            if condition is not None and not condition.evaluate(self.context):
                continue
            if isinstance(e, Node):
                self.nodes.append(e)
            elif isinstance(e, ExecuteProcess):
                raise AssertionError(f'unexpected bare process {e}')
            elif isinstance(e, IncludeLaunchDescription):
                self.includes.append(e)     # another package's file: checked, not entered
            elif isinstance(e, LogInfo):
                self.logs.append(text(self.context, e.msg))
            else:                           # arguments (validated), OpaqueFunction, groups
                self._walk(e.visit(self.context))

    def named(self, executable):
        return [n for n in self.nodes if text(self.context, n.node_executable) == executable]

    def params(self, node):
        """Evaluated parameters (runs Command substitutions such as xacro)."""
        out = {}
        for item in evaluate_parameters(self.context, node._Node__parameters):
            if isinstance(item, dict):
                out.update(item)
            else:                           # a parameter file
                out.setdefault('__files__', []).append(str(item))
        return out

    def problems(self):
        """Every node's package and executable exist, its parameters evaluate
        and its parameter files exist; every included launch file exists."""
        found = []
        for n in self.nodes:
            pkg, exe = text(self.context, n.node_package), text(self.context, n.node_executable)
            try:
                lib = os.path.join(get_package_prefix(pkg), 'lib', pkg, exe)
                if not os.path.exists(lib):
                    found.append(f'{pkg}/{exe}: no such executable')
            except PackageNotFoundError:
                found.append(f'{pkg}: package not installed')
            try:
                for f in self.params(n).get('__files__', []):
                    if not os.path.isfile(f):
                        found.append(f'{pkg}/{exe}: parameter file {f} missing')
            except Exception as e:          # noqa: BLE001 - e.g. a failing xacro
                found.append(f'{pkg}/{exe}: parameters do not evaluate: {e}'.splitlines()[0])
        for inc in self.includes:
            source = inc.launch_description_source
            try:                            # evaluates the path and loads the file
                source.get_launch_description(self.context)
                path = source.location
            except Exception as e:          # noqa: BLE001
                found.append(f'included launch file does not load: {e}'.splitlines()[0])
                continue
            if not os.path.isfile(path):
                found.append(f'included launch file {path} missing')
            for k, v in inc.launch_arguments:
                if text(self.context, k) == 'config_file' and not os.path.isfile(text(self.context, v)):
                    found.append(f'included config {text(self.context, v)} missing')
        return found


def sensor_package():
    try:
        get_package_share_directory('ros2_sensor_pkg')
        return True
    except PackageNotFoundError:
        return False


def test_hand():
    module = load('seed_hand_bringup', 'hand.launch.py')
    sensors_built = sensor_package()
    configs = {'left': 'RH8D_L.yaml', 'right': 'RH8D_R.yaml', 'both': 'RH8D_RL.yaml'}
    combos = list(itertools.product(['left', 'right', 'both'], ['true', 'false'],
                                    ['true', 'false'], ['true', 'false'], ['true', 'false'],
                                    ['true', 'false']))
    n0 = len(FAILURES)
    for side, sensors, aligned, rviz, gui, plot in combos:
        if sensors == 'true' and not sensors_built:
            continue
        args = dict(side=side, use_sensors=sensors, aligned_interface=aligned,
                    rviz=rviz, motor_gui=gui, plot=plot)
        label = 'hand.launch.py ' + ' '.join(f'{k}:={v}' for k, v in args.items())
        try:
            run = DryRun(module, args)
        except Exception as e:              # noqa: BLE001 - report any failure
            check(False, f'{label}: {type(e).__name__}: {e}')
            continue
        sides = ['left', 'right'] if side == 'both' else [side]
        for problem in run.problems():
            check(False, f'{label}: {problem}')

        driver = run.named('hand_handle_node')
        if check(len(driver) == 1, f'{label}: one hand_handle_node'):
            files = run.params(driver[0]).get('__files__', [])
            check(len(files) == 1 and files[0].endswith(configs[side]),
                  f'{label}: driver config {configs[side]} ({files})')

        bridges = run.named('aligned_interface')
        if aligned == 'true':
            prefix = {'left': 'L_', 'right': 'R_', 'both': 'RL_'}[side]
            got = sorted((run.params(b)['topic_prefix'], run.params(b)['joint_prefix'])
                         for b in bridges)
            check(got == sorted((prefix, s[0] + '_') for s in sides),
                  f'{label}: one aligned_interface per hand on {prefix} ({got})')
        else:
            check(not bridges, f'{label}: no aligned_interface')

        view = (rviz == 'true' or gui == 'true')
        rsp = run.named('robot_state_publisher')
        mapper = run.named('rh8d_coupling_node.py')
        if view and side == 'both':
            check(not rsp and any('single sides only' in m or 'side:=left|right' in m
                                  for m in run.logs),
                  f'{label}: no view for two hands, with an explanation')
        elif view:
            if check(len(rsp) == 1 and len(mapper) == 1,
                     f'{label}: robot_state_publisher + motor state mapper'):
                urdf = run.params(rsp[0]).get('robot_description', '')
                check(f'{side[0]}_index_proximal_joint' in urdf and '<robot' in urdf,
                      f'{label}: robot_description is this side\'s xacro output')
                check(run.params(mapper[0]).get('prefix') == side[0] + '_',
                      f'{label}: mapper prefix')
            check(len(run.named('rviz2')) == (rviz == 'true'), f'{label}: rviz2')
            check(len(run.named('joint_state_publisher_gui')) == (gui == 'true'),
                  f'{label}: motor slider panel')
            if aligned == 'false':
                check(any('aligned interface' in m for m in run.logs),
                      f'{label}: warns that the view needs the aligned interface')
        else:
            check(not rsp and not mapper, f'{label}: no view nodes')

        adapters = run.named('sensor_wrench_adapter')
        if sensors == 'true':
            check(len(run.includes) == len(sides) and
                  sorted(run.params(a)['side'] for a in adapters) == sorted(sides) and
                  all(list(run.params(a)['axis_map']) == ['z', '-y', 'x'] for a in adapters),
                  f'{label}: one sensor driver + wrench adapter per hand')
        else:
            check(not adapters and not run.includes, f'{label}: no sensor nodes')
        check(len(run.named('plotjuggler')) == (plot == 'true'), f'{label}: plotjuggler')

    tested = len([c for c in combos if c[1] == 'false' or sensors_built])
    print(('  PASS  ' if len(FAILURES) == n0 else '  FAIL  ')
          + f'hand.launch.py: {tested} argument combinations build the expected nodes'
          + ('' if sensors_built else ' (use_sensors:=true skipped: ros2_sensor_pkg not built)'),
          flush=True)

    rejected = False
    try:
        DryRun(module, dict(side='middle'))
    except Exception:                       # noqa: BLE001
        rejected = True
    check(rejected, 'hand.launch.py side:=middle is rejected')


def test_view():
    module = load('seed_hand_bringup', 'view.launch.py')
    n0 = len(FAILURES)
    for side, gui in itertools.product(['left', 'right'], ['true', 'false']):
        label = f'view.launch.py side:={side} gui:={gui}'
        try:
            run = DryRun(module, dict(side=side, gui=gui))
        except Exception as e:              # noqa: BLE001
            check(False, f'{label}: {type(e).__name__}: {e}')
            continue
        for problem in run.problems():
            check(False, f'{label}: {problem}')
        rsp = run.named('robot_state_publisher')
        if check(len(rsp) == 1, f'{label}: robot_state_publisher'):
            urdf = run.params(rsp[0]).get('robot_description', '')
            check(f'{side[0]}_index_proximal_joint' in urdf,
                  f'{label}: robot_description is this side\'s xacro output')
        check(len(run.named('rviz2')) == 1, f'{label}: rviz2')
        check(len(run.named('joint_state_publisher_gui')) == (gui == 'true'),
              f'{label}: motor slider panel')
    print(('  PASS  ' if len(FAILURES) == n0 else '  FAIL  ')
          + 'view.launch.py: 4 argument combinations build the expected nodes', flush=True)


def main():
    print('\n=== seed_hand_bringup launch files ===', flush=True)
    test_hand()
    test_view()
    print('=' * 70, flush=True)
    if FAILURES:
        print(f'{len(FAILURES)} FAILURE(S)', flush=True)
        return 1
    print('ALL CHECKS PASSED', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
