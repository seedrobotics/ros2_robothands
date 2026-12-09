#!/usr/bin/env python3
"""seed_rh8d_description.hand_model agrees with the URDF the xacro generates.

Every node takes the hand's axes and joint limits from hand_model; this keeps
that copy equal to the model itself (both sides, both coupling modes): the
direct axes' limits, every phalanx's upper limit, the phalanx minimum (and
that the Gazebo build's dartsim slack stays below it), and the joint names
the helpers build.
"""
import os
import sys
import xml.etree.ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory

from seed_rh8d_description import hand_model as hm

FAILURES = []


def check(ok, message):
    print(('  PASS  ' if ok else '  FAIL  ') + message, flush=True)
    if not ok:
        FAILURES.append(message)
    return ok


def limits(side, coupling, gazebo):
    path = os.path.join(get_package_share_directory('seed_rh8d_description'),
                        'urdf', 'rh8d.urdf.xacro')
    mappings = {'side': side, 'finger_coupling': coupling, 'use_ros2_control': 'false'}
    if gazebo:
        mappings.update(use_gazebo='true', controllers_file='/dev/null')
    root = ET.fromstring(xacro.process_file(path, mappings=mappings).toxml())
    out = {}
    for j in root.iter('joint'):
        lim = j.find('limit')
        if j.get('type') == 'revolute' and lim is not None:
            out[j.get('name')] = (float(lim.get('lower')), float(lim.get('upper')))
    return out


def main():
    print('\n=== hand_model vs the URDF ===', flush=True)
    for side in ('right', 'left'):
        p = hm.joint_prefix(side)
        for coupling in ('mimic', 'independent'):
            label = f'{side}, {coupling}'
            urdf = limits(side, coupling, gazebo=False)
            bad = {a: (rng, urdf.get(p + a)) for a, rng in hm.PASSTHROUGH.items()
                   if p + a not in urdf or max(abs(x - y) for x, y in zip(rng, urdf[p + a])) > 1e-4}
            check(not bad, f'{label}: direct axis limits {bad or "match"}')
            bad = {}
            for f in hm.FINGERS:
                for (joint, upper) in hm.chain(f):
                    got = urdf.get(p + joint)
                    if got is None or abs(got[1] - upper) > 1e-6 or abs(got[0] - hm.PHALANX_LOWER) > 1e-9:
                        bad[joint] = ((hm.PHALANX_LOWER, upper), got)
            check(not bad, f'{label}: phalanx limits {bad or "match"} (15 joints)')
        gz = limits(side, 'independent', gazebo=True)
        low = {gz[p + j][0] for f in hm.FINGERS for j in hm.phalanx_joints(f)}
        check(all(lo < hm.PHALANX_LOWER for lo in low),
              f'{side}, Gazebo build: phalanx slack {sorted(low)} stays below {hm.PHALANX_LOWER}')

    check(hm.MOTOR_AXES == list(hm.PASSTHROUGH) + list(hm.FLEXION_MOTORS) and len(hm.MOTOR_AXES) == 8
          and hm.BUS_ORDER[0] == 'main_board',
          f'8 motor axes in bus order after the main board ({hm.MOTOR_AXES})')
    check(sorted(hm.MOTOR_OF) == sorted(hm.FINGERS)
          and hm.MOTOR_OF['little'] == hm.MOTOR_OF['ring'] == 'ring_little_flexion_joint',
          'every finger has a flexion motor; ring and little share one')
    check(hm.axis_range('index_flexion_joint') == (0.0, 1.0)
          and hm.axis_range('wrist_flexion_joint') == hm.PASSTHROUGH['wrist_flexion_joint'],
          'axis ranges: closure 0..1 for flexion axes, radians for direct axes')
    check(hm.joint_prefix('left') == 'l_' and hm.topic_prefix('right') == 'R_',
          'side prefixes')

    print('=' * 70, flush=True)
    if FAILURES:
        print(f'{len(FAILURES)} FAILURE(S)', flush=True)
        return 1
    print('ALL CHECKS PASSED', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
