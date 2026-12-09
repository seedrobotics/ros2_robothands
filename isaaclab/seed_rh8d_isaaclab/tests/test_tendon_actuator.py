"""The GPU tendon actuator computes what the ROS sim's CPU model does.

    cd <IsaacLab> && PYTHONPATH=<ws>/install/seed_rh8d_isaac/share/seed_rh8d_isaac/isaac:$PYTHONPATH \\
        uv run --extra ovphysx python -m pytest <this>          (ROS workspace sourced)

No simulator: both models get the same joint trajectory (a finger closing,
blocked, dragged open) and must produce the same motor positions, tendon
tensions and joint torques - rh8d_model.TendonMotor plus the spring law the
ROS sim drives PhysX with, against RH8DTendonActuator on torch.
"""
import math

import pytest
import torch

rh8d_model = pytest.importorskip('rh8d_model', reason='needs the ROS workspace (seed_rh8d_isaac) on PYTHONPATH')

from isaaclab.utils.types import ArticulationActions  # noqa: E402

from seed_rh8d_isaaclab.actuators import RH8DTendonActuator  # noqa: E402
from seed_rh8d_isaaclab.assets import TENDON_ROS_SIM, rh8d_tendon_actuator_cfg  # noqa: E402

pytestmark = pytest.mark.unit
DT = 1e-3
P = 'r_'
FINGERS = ('thumb', 'index', 'middle', 'ring', 'little')
SEG = ('proximal', 'medial', 'distal')
NAMES = [f'{P}{f}_{s}_joint' for f in FINGERS for s in SEG]


def make_gpu(num_envs=2):
    cfg = rh8d_tendon_actuator_cfg(P, dt=DT, **TENDON_ROS_SIM)   # the CPU model's own tendon
    return RH8DTendonActuator(cfg, NAMES, torch.arange(len(NAMES)), num_envs, 'cpu')


def make_cpu():
    m = rh8d_model.DEFAULTS
    tendons = {f: rh8d_model.Tendon(P, f, m['tendon']['gearing']) for f in FINGERS}
    fm = m['flexion_motor']
    motors = {P + axis: rh8d_model.TendonMotor(P + axis, [tendons[f] for f in fingers], m['tendon']['stiffness'],
                                           fm['max_speed'], fm['stall_tension'], m['tendon']['damping'],
                                           fm.get('response_time', 0.0))
              for axis, fingers in rh8d_model.FLEXION_MOTORS.items()}
    return motors


def springs(q, qd):
    """The ROS sim's return springs: PhysX drives (k, c) towards spring_target."""
    m = rh8d_model.DEFAULTS
    out = {}
    for f in FINGERS:
        sp = m['springs']['thumb' if f == 'thumb' else 'fingers']
        for i, s in enumerate(SEG):
            j = f'{P}{f}_{s}_joint'
            k, c = sp['stiffness'][i], sp['damping'][i]
            out[j] = k * (rh8d_model.spring_target(k, sp['preload'][i]) - q[j]) - c * qd[j]
    return out


def trajectory(steps):
    """Index closing past what the motor commands, then blocked, then dragged open."""
    for k in range(steps):
        t = k * DT
        a = min(1.0, t / 0.4) * 1.2
        q = {j: 0.0 for j in NAMES}
        qd = {j: 0.0 for j in NAMES}
        if t < 0.6:
            q[f'{P}index_proximal_joint'], qd[f'{P}index_proximal_joint'] = a, 3.0 if t < 0.4 else 0.0
            q[f'{P}index_medial_joint'] = 0.3 * a
        else:                                   # dragged open: the motor yields
            back = max(0.0, 1.2 - (t - 0.6) * 2.0)
            q[f'{P}index_proximal_joint'], qd[f'{P}index_proximal_joint'] = back, -2.0
        q[f'{P}ring_proximal_joint'] = 0.5 * min(1.0, t / 0.3)
        q[f'{P}little_proximal_joint'] = 1.4 * min(1.0, t / 0.3)    # shared spool, uneven
        yield q, qd


def test_actuator_matches_cpu_model():
    gpu, cpu = make_gpu(), make_cpu()
    targets = {'thumb_flexion_joint': 0.2, 'index_flexion_joint': 0.9, 'middle_flexion_joint': 0.0,
               'ring_little_flexion_joint': 0.7}
    for axis, v in targets.items():
        cpu[P + axis].set_target(v)
        gpu.motor_target[:, gpu.motor_names.index(axis)] = v
    worst = {'motor': 0.0, 'tension': 0.0, 'torque': 0.0}
    for q, qd in trajectory(1000):
        for m in cpu.values():
            m.step(DT, q, qd)
        tau_cpu = {j: 0.0 for j in NAMES}
        for m in cpu.values():
            for j, t in m.joint_torques().items():
                tau_cpu[j] += t
        for j, t in springs(q, qd).items():
            tau_cpu[j] += t
        qt = torch.tensor([[q[j] for j in NAMES]] * 2)
        qdt = torch.tensor([[qd[j] for j in NAMES]] * 2)
        out = gpu.compute(ArticulationActions(), qt, qdt).joint_efforts
        for axis in targets:
            mi = gpu.motor_names.index(axis)
            worst['motor'] = max(worst['motor'], abs(gpu.motor_position[0, mi].item() - cpu[P + axis].position))
            worst['tension'] = max(worst['tension'], abs(gpu.motor_load[0, mi].item() - cpu[P + axis].tension))
        worst['torque'] = max(worst['torque'], max(abs(out[0, i].item() - tau_cpu[j]) for i, j in enumerate(NAMES)))
    assert worst['motor'] < 1e-5, worst
    assert worst['tension'] < 1e-4, worst
    assert worst['torque'] < 1e-4, worst


def test_shared_spool_stalls_at_the_total():
    gpu = make_gpu(1)
    gpu.motor_target[:] = 1.0
    q = torch.zeros(1, len(NAMES))                       # every finger blocked open
    for _ in range(3000):
        gpu.compute(ArticulationActions(), q, torch.zeros_like(q))
    mi = gpu.motor_names.index('ring_little_flexion_joint')
    stall = gpu.cfg.stall_tension
    assert math.isclose(gpu.motor_load[0, mi].item(), stall, rel_tol=1e-4)
    assert math.isclose(gpu.motor_load[0, gpu.motor_names.index('index_flexion_joint')].item(), stall, rel_tol=1e-4)
