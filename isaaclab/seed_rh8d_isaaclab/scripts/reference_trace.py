"""Reference trace from the ROS Isaac simulation's model (CPU PhysX, 1 kHz).

    source the ros2_robothands workspace, then:
    ~/isaacsim/python.sh isaaclab/seed_rh8d_isaaclab/scripts/reference_trace.py > reference.json

Steps one right hand (rh8d_isaac_hand.HandSim, the model the ROS sim runs)
through a fixed motor command sequence and writes the index finger's joint
angles, tendon tension and motor position every 10 ms as JSON. The Isaac Lab
check (check_hand_sim.py --reference reference.json) runs the same sequence
on the GPU actuator and compares.
"""
import json
import os
import sys

from isaacsim import SimulationApp

app = SimulationApp({'headless': True})
from ament_index_python.packages import get_package_share_directory  # noqa: E402
from isaacsim.core.simulation_manager import SimulationManager  # noqa: E402

sys.path.insert(0, os.path.join(get_package_share_directory('seed_rh8d_isaac'), 'isaac'))
import rh8d_isaac_hand  # noqa: E402

SEQUENCE = [(0.0, 0.5), (0.3, 2.0), (0.6, 2.0), (1.0, 2.0), (0.0, 2.0)]   # (index closure, seconds)

urdf = os.path.expanduser('~/.cache/seed_rh8d_isaac/rh8d_right_independent_true.urdf')
pkgs = {'seed_rh8d_description': get_package_share_directory('seed_rh8d_description')}
usd = rh8d_isaac_hand.import_urdf(urdf, os.path.expanduser('~/.cache/seed_rh8d_isaac'), pkgs,
                                  log=lambda *a: None)
hand = rh8d_isaac_hand.HandSim({}, 'right', True, log=lambda *a: None)
hand.build_stage(usd, ground=False)
if SimulationManager.get_active_physics_engine() != 'physx':
    SimulationManager.switch_physics_engine('physx')
SimulationManager.setup_simulation(dt=hand.dt, device='cpu')
rh8d_isaac_hand.HandSim.configure_app(render=False)
hand.start()
hand.reset()

J = [f'r_index_{s}_joint' for s in ('proximal', 'medial', 'distal')]
motor = hand.motors['r_index_flexion_joint']
samples, t = [], 0.0
every = int(round(0.01 / hand.dt))
for closure, seconds in SEQUENCE:
    hand.set_motor_target('r_index_flexion_joint', closure)
    for k in range(int(round(seconds / hand.dt))):
        hand.step()
        t += hand.dt
        if k % every == 0:
            samples.append({'t': round(t, 4), 'target': closure, 'q': [hand.q[j] for j in J],
                            'tension': motor.tensions[0], 'motor': motor.position})
json.dump({'dt': hand.dt, 'sequence': SEQUENCE, 'samples': samples}, sys.stdout)
sys.stdout.flush()
app.close()
