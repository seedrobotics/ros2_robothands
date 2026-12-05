"""RH8D actuation model for the Isaac Sim simulation - no Isaac, no ROS.

Kept free of both so the Isaac-side script and the plain-python unit tests
import the same code.

The hand has 8 actuators, as on the hardware:

  direct axes   wrist rotation / adduction / flexion and thumb adduction.
                A position servo on one joint each (DirectServo).
  tendon axes   thumb / index / middle / ring+little flexion. A motor winds
                a tendon that runs over every phalanx joint of its finger
                (TendonMotor). The motor only sets how much tendon is
                reeled in; how that travel splits over the phalanges is
                left to the physics (PhysX fixed tendons + preloaded joint
                return springs), which is what makes the finger
                underactuated: a phalanx blocked by an object stops, and
                the remaining travel flows to the joints distal of it.

The tendon is pull-only, like the real one. With q the phalanx angles,
g the per-joint gearing (relative moment arm) and lower the open stop,

    L = sum g_i * (q_i - lower_i)          tendon length taken up by flexion
    T = k * (r - L) + c * (dr/dt - dL/dt)  while r > L, else 0
    tau_i = g_i * T                        torque on every joint of the finger

with r the tendon reeled in by the motor and k, c the tendon + servo
stiffness and damping. The finger may close further than the motor demands
(pushed by an object, the tendon goes slack) but can't open past it. Every
joint of the finger feels the same tension (a frictionless tendon); where
the travel ends up is decided by the physics - return springs, joint limits
and contacts - not by this model. T is also what the motor reports as its
load.

Units on the ROS side are the aligned units shared with the rest of the
workspace (rh8d_coupling_node, aligned_interface, driver_interface): flexion
axes take a closure fraction 0 (open) .. 1 (closed), direct axes radians.
Closure 1.0 reels in `travel` = sum g_i * (upper_i - margin - lower_i), so a
fully closed finger in free air stops `limit_margin` short of every upper
limit, the same convention as the coupling node.
"""
import copy
import math

# ── Parameters ──────────────────────────────────────────────────────────────
# Defaults; config/rh8d_isaac.yaml overrides any of these (deep_merge). Here
# rather than in rh8d_isaac_hand so isaac.launch.py can read them too.
#
# Motors, from the Hitec datasheets at 7.4 V (the supply the hand's boards
# drive them at is not confirmed; at 6.0 V torque is ~20 % and speed ~30 %
# lower). Values at the joint assume a transmission ratio of 1 - finger
# joint moment arms equal to the spool radius, wrist linkages 1:1 - until
# the CAD gives the real ratios:
#   fingers + thumb  HS-5087MH  4.3 kg cm = 0.42 N m stall, 1750 mA stall,
#                               0.13 s/60 deg = 8.1 rad/s no-load
#   wrist            HS-7245MH  6.4 kg cm = 0.63 N m stall, 1600 mA stall,
#                               0.11 s/60 deg = 9.5 rad/s no-load
#   thumb adduction  assumed HS-5087MH
# Current is modelled as load * stall_current / stall torque (the motor's
# linear torque-current line through stall; its ~200 mA no-load running
# current is not modelled). Free-air closing must stay under the 300 mA the
# Seed user samples use to tell free motion from a grasp, so the return
# springs are limited to ~10 % of the stall torque at full closure.

DEFAULTS = {
    'physics': {
        # The tendon force is applied explicitly (one step late), so its
        # stiffness/damping and this rate go together - see 'tendon'.
        'hz': 1000.0,
        'position_iterations': 32,
        'velocity_iterations': 4,
        # kg m^2 on every phalanx DOF: reflected motor/tendon inertia. Also
        # what keeps the explicit tendon spring stable: needs
        # sqrt(3 * stiffness / armature) / hz < ~1.5.
        'armature': 1.0e-4,
    },
    'tendon': {
        # N m / rad of tendon length: tendon + servo compliance. Stable with
        # explicit application while damping > stiffness / hz / 2 (the step
        # of delay acts as negative damping) and
        # damping * 3 / armature / hz < ~1 (explicit damping limit).
        'stiffness': 20.0,
        'damping': 0.02,             # N m s / rad, only while taut
        # Relative moment arms proximal / medial / distal. Not from the CAD
        # (pending): chosen so a finger touching an object with its medial
        # phalanx keeps its proximal joint flexed and wraps, as the real hand
        # does. With equal arms the distal torque pushes the proximal back
        # open ("ejection") and only the fingertips end up on the object.
        'gearing': [1.0, 0.65, 0.4],
    },
    'flexion_motor': {               # HS-5087MH
        # closure / s. NOT from the datasheet: needs the servo rotation per
        # closure (ticks 0..4095 in degrees) - or time a full close.
        'max_speed': 2.0,
        # s: the servo's position loop - speed ~ error / response_time.
        # Smooths stepwise command streams; not measured.
        'response_time': 0.04,
        'stall_tension': 0.42,       # N m at the joint (ratio 1 assumed)
        'stall_current': 1750.0,     # mA
    },
    'springs': {                     # per segment proximal / medial / distal
        # A joint flexes once gearing x tension beats its preload, so the
        # closing order comes from preload / gearing rising proximal ->
        # distal (8, 20, 32 mN m of tension). Scaled so a closed finger
        # needs ~10 % of the stall tension (~180 mA, under the 300 mA grab
        # threshold). Stiffness also scales with the gearing, damping with
        # its square root (keeps the damping ratio against the armature;
        # too little lets open fingers swing when the wrist moves). Not
        # measured.
        'fingers': {'stiffness': [0.01, 0.0065, 0.004],       # N m / rad
                    'preload': [0.008, 0.013, 0.0128],        # N m at the open stop
                    'damping': [0.0052, 0.0021, 0.00082]},    # N m s / rad
        'thumb': {'stiffness': [0.01, 0.0065, 0.004],
                  'preload': [0.008, 0.013, 0.0128],
                  'damping': [0.0052, 0.0021, 0.00082]},
    },
    'servos': {                      # direct axes, without the joint prefix
        # max_effort N m and max_speed rad/s at the joint (ratio 1 assumed);
        # stiffness / damping: the PhysX drive's position loop.
        'wrist_rotation_joint': {'stiffness': 100.0, 'damping': 4.0, 'max_effort': 0.63,
                                 'max_speed': 9.5, 'stall_current': 1600.0},
        'wrist_adduction_joint': {'stiffness': 100.0, 'damping': 4.0, 'max_effort': 0.63,
                                  'max_speed': 9.5, 'stall_current': 1600.0},
        'wrist_flexion_joint': {'stiffness': 100.0, 'damping': 4.0, 'max_effort': 0.63,
                                'max_speed': 9.5, 'stall_current': 1600.0},
        'thumb_adduction_joint': {'stiffness': 6.0, 'damping': 0.15, 'max_effort': 0.42,
                                  'max_speed': 8.1, 'stall_current': 1750.0},
    },
    'contact': {
        'friction_links': 1.2,
        'friction_pads': 1.5,        # rubber sensor pads
        'rest_offset': 0.0,
        'contact_offset': 0.002,
        # The palm is concave (the fingers curl into it) and a dynamic body,
        # so PhysX needs it as convex pieces; the forearm (the fork the palm
        # swings in) gets the same decomposition. The default decomposition (10 %
        # error, 32 hulls) fills the cup in; this one puts the contact of a
        # curled index tip where the exact mesh (SDF) does.
        'palm_decomposition': {'error_percentage': 2.0, 'max_hulls': 64,
                               'voxel_resolution': 2000000, 'shrink_wrap': True},
    },
    'palm_ir': {
        'min_range': 0.003,          # m - as the real sensor (3..254 mm)
        'max_range': 0.254,
        'no_echo': 0.255,            # what the hardware reports for "nothing"
    },
}


def deep_merge(base, override):
    out = copy.deepcopy(base)
    for k, v in (override or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = deep_merge(out[k], v)
        else:
            out[k] = v
    return out


def current_per_effort(cfg):
    """Bus motor axis -> mA per N m of load, from a (merged) parameter set:
    the stall current over the stall torque, as driver_interface's
    calib.<axis>.current_per_effort. Always the hand's 8 bus axes (with
    couple_ring_little off the ring motor speaks for ring_little there)."""
    fm = cfg['flexion_motor']
    flexion = float(fm['stall_current']) / float(fm['stall_tension'])
    out = {axis: float(s['stall_current']) / float(s['max_effort'])
           for axis, s in cfg['servos'].items()}
    out.update({axis: flexion for axis in FLEXION_MOTORS})
    return out


# ── Model ranges ────────────────────────────────────────────────────────────
# Keep in sync with rh8d_coupling_node, aligned_interface, driver_interface
# and urdf/rh8d_finger.xacro.

PASSTHROUGH = {  # direct axis -> (rad_min, rad_max)
    'wrist_rotation_joint': (-1.5708, 1.5708),
    'wrist_adduction_joint': (-0.7854, 0.7854),
    'wrist_flexion_joint': (-0.7854, 0.7854),
    'thumb_adduction_joint': (-0.6, 0.7854),
}

PHALANX_LOWER = 0.0        # urdf/rh8d_finger.xacro: a finger can't bend back past straight
LIMIT_MARGIN = 0.03        # closure 1.0 stops this far short of each upper limit
FINGERS = ('thumb', 'index', 'middle', 'ring', 'little')
SEGMENTS = ('proximal', 'medial', 'distal')
UPPER = {
    'thumb': (0.8, 1.57, 0.4),
    'index': (1.57, 1.57, 1.0),
    'middle': (1.57, 1.57, 1.0),
    'ring': (1.57, 1.57, 1.0),
    'little': (1.57, 1.57, 1.0),
}
# flexion motor axis -> fingers whose tendons it winds
FLEXION_MOTORS = {
    'thumb_flexion_joint': ('thumb',),
    'index_flexion_joint': ('index',),
    'middle_flexion_joint': ('middle',),
    'ring_little_flexion_joint': ('ring', 'little'),
}
# all eight motor axes in bus order (driver YAMLs: main board, then these)
MOTOR_AXES = list(PASSTHROUGH) + list(FLEXION_MOTORS)


def clamp(v, lo, hi):
    return min(max(v, lo), hi)


def phalanx_joints(prefix, finger):
    return [f'{prefix}{finger}_{s}_joint' for s in SEGMENTS]


def finger_of(joint, prefix):
    """'r_index_medial_joint' -> ('index', 1); None for non-phalanx joints."""
    if not joint.startswith(prefix):
        return None
    parts = joint[len(prefix):].split('_')
    if len(parts) == 3 and parts[0] in FINGERS and parts[1] in SEGMENTS \
            and parts[2] == 'joint':
        return parts[0], SEGMENTS.index(parts[1])
    return None


# ── Tendons ─────────────────────────────────────────────────────────────────

class Tendon:
    """One fixed tendon over the three phalanx joints of a finger."""

    def __init__(self, prefix, finger, gearing=(1.0, 1.0, 1.0),
                 lower=PHALANX_LOWER, margin=LIMIT_MARGIN):
        self.finger = finger
        self.name = f'{finger}_flexion'
        self.joints = phalanx_joints(prefix, finger)
        self.gearing = [float(g) for g in gearing]
        self.lower = float(lower)
        self.upper = UPPER[finger]
        self.travel = sum(g * (u - margin - self.lower)
                          for g, u in zip(self.gearing, self.upper))

    def length(self, q):
        """Tendon taken up by the finger's flexion; q: joint -> rad."""
        return sum(g * (q[j] - self.lower) for g, j in zip(self.gearing, self.joints))

    def rate(self, qd):
        return sum(g * qd[j] for g, j in zip(self.gearing, self.joints))


def spool_limit(lengths, stiffness, max_tension):
    """Largest reel-in r with sum k*max(0, r - L_j) <= max_tension.

    Several tendons on one spool (ring + little) share the motor torque.
    """
    budget = max_tension / stiffness
    ls = sorted(lengths)
    acc = 0.0
    for n, l_n in enumerate(ls, start=1):
        acc += l_n
        r = (budget + acc) / n
        if n == len(ls) or r <= ls[n]:
            return r
    return ls[-1] + budget  # unreachable, kept for clarity


class TendonMotor:
    """Flexion motor: a speed-limited position servo winding 1+ tendons.

    position is the shaft position in closure units - what the encoder (and
    so the driver's present_position) reports. It approaches the target like
    a servo's position loop - speed proportional to the remaining error
    (time constant response_time), capped at max_speed - so a stream of
    small target steps (a ramp sent at 50 Hz) becomes smooth motion instead
    of a full-speed jerk per step. It never winds the tendons past
    stall_tension: a blocked
    finger stalls the motor short of its target, and an external force that
    pulls the tendons harder than that back-drives it, like an overloaded
    servo.
    """

    def __init__(self, name, tendons, stiffness, max_speed, stall_tension,
                 damping=0.0, response_time=0.0):
        self.name = name
        self.tendons = tendons
        self.stiffness = float(stiffness)
        self.damping = float(damping)
        self.max_speed = float(max_speed)
        self.response_time = float(response_time)   # s; 0 = bang-bang at max_speed
        self.stall_tension = float(stall_tension)
        self.travel = tendons[0].travel     # one spool: same reel-in for all
        self.position = 0.0
        self.target = 0.0
        self.velocity = 0.0
        self.tensions = [0.0] * len(tendons)

    @property
    def tension(self):
        return sum(self.tensions)

    def set_target(self, closure):
        self.target = clamp(float(closure), 0.0, 1.0)

    def reset(self, closure=0.0):
        self.position = self.target = clamp(float(closure), 0.0, 1.0)
        self.velocity = 0.0
        self.tensions = [0.0] * len(self.tendons)

    def step(self, dt, q, qd=None):
        """Advance the servo by dt against the measured joint state.

        q / qd: joint -> position / velocity. Updates position, velocity and
        the tendon tensions to apply over the next physics step.
        """
        lengths = [t.length(q) for t in self.tendons]
        rates = [t.rate(qd) if qd is not None else 0.0 for t in self.tendons]
        step = self.max_speed * dt
        error = self.target - self.position
        if self.response_time > dt:
            error *= dt / self.response_time
        want = self.position + clamp(error, -step, step)
        r_max = spool_limit(lengths, self.stiffness, self.stall_tension)
        new = clamp(min(want, r_max / self.travel), 0.0, 1.0)
        self.velocity = (new - self.position) / dt if dt > 0 else 0.0
        self.position = new
        r, rdot = new * self.travel, self.velocity * self.travel
        self.tensions = []
        for l, ldot in zip(lengths, rates):
            if r > l:   # taut; a slack tendon pushes nothing
                t = self.stiffness * (r - l) + self.damping * (rdot - ldot)
                self.tensions.append(clamp(t, 0.0, self.stall_tension))
            else:
                self.tensions.append(0.0)

    def joint_torques(self):
        """joint -> tendon torque (gearing x tension) for the next step."""
        out = {}
        for tendon, tension in zip(self.tendons, self.tensions):
            for g, j in zip(tendon.gearing, tendon.joints):
                out[j] = g * tension
        return out


class DirectServo:
    """Wrist / thumb-adduction servo: the drive target follows the command
    at up to max_speed, like the servo's profile velocity; the joint itself
    tracks it through the PhysX drive."""

    def __init__(self, name, lower, upper, max_speed, stiffness, damping, max_effort):
        self.name = name
        self.lower, self.upper = float(lower), float(upper)
        self.max_speed = float(max_speed)
        self.stiffness = float(stiffness)
        self.damping = float(damping)
        self.max_effort = float(max_effort)
        self.target = 0.0
        self.command = 0.0          # rate-limited drive target

    def set_target(self, value):
        self.target = clamp(float(value), self.lower, self.upper)

    def reset(self, value=0.0):
        self.target = self.command = clamp(float(value), self.lower, self.upper)

    def step(self, dt):
        step = self.max_speed * dt
        self.command += clamp(self.target - self.command, -step, step)

    def effort(self, q, qd):
        return clamp(self.stiffness * (self.command - q) - self.damping * qd,
                     -self.max_effort, self.max_effort)


# ── Joint return springs ────────────────────────────────────────────────────

def spring_target(stiffness, preload, lower=PHALANX_LOWER):
    """Drive target that presses a joint onto its open stop with `preload`.

    A joint resting on its lower limit is pushed there with preload
    (N m); it starts to flex only once the tendon torque exceeds that.
    Staggered preloads (proximal < medial < distal) give the real finger's
    proximal-first closing order without any scripted sequencing.
    """
    if stiffness <= 0:
        return lower
    return lower - preload / stiffness


# ── Command parsing ─────────────────────────────────────────────────────────

def trajectory_targets(prefix, joint_names, positions):
    """hand_controller/joint_trajectory point -> {motor axis: value}.

    Same semantics as seed_hand_driver's aligned_interface: motor-axis names
    are taken as they are; phalanx joint names (mimic leaders or the full
    independent set) are folded into a closure estimate
    sum(position) / sum(upper limit) over the chain joints present. Ring and
    little both feed the shared ring_little motor.
    """
    axes = {prefix + a for a in MOTOR_AXES}
    targets = {}
    closure = {}   # motor axis -> [sum positions, sum uppers]
    motor_of = {f: m for m, fs in FLEXION_MOTORS.items() for f in fs}
    for name, pos in zip(joint_names, positions):
        if name in axes:
            targets[name] = pos
            continue
        hit = finger_of(name, prefix)
        if hit is None:
            continue
        finger, seg = hit
        s = closure.setdefault(prefix + motor_of[finger], [0.0, 0.0])
        s[0] += max(0.0, pos)
        s[1] += UPPER[finger][seg]
    for axis, (pos_sum, upper_sum) in closure.items():
        if axis not in targets and upper_sum > 0:
            targets[axis] = pos_sum / upper_sum
    return targets


def motor_panel_urdf(prefix, couple_ring_little=True, margin=LIMIT_MARGIN):
    """Slider-panel URDF, one revolute joint per motor axis (no geometry).

    Same shape as the one rh8d_coupling_node latches on motor_description,
    so joint_state_publisher_gui offers the same panel against Isaac.
    """
    joints = [(prefix + a, (lo + margin, hi - margin))
              for a, (lo, hi) in PASSTHROUGH.items()]
    flex = list(FLEXION_MOTORS)
    if not couple_ring_little:
        flex = flex[:-1] + ['ring_flexion_joint', 'little_flexion_joint']
    joints += [(prefix + a, (0.0, 1.0)) for a in flex]
    parts = ['<robot name="rh8d_motors">', '<link name="motors"/>']
    for name, (lo, hi) in joints:
        parts += [f'<link name="{name}_pos"/>',
                  f'<joint name="{name}" type="revolute">',
                  f'<parent link="motors"/><child link="{name}_pos"/>',
                  '<axis xyz="0 0 1"/>',
                  f'<limit lower="{lo}" upper="{hi}" effort="1" velocity="1"/>',
                  '</joint>']
    parts.append('</robot>')
    return '\n'.join(parts)


# ── Frame pacing ────────────────────────────────────────────────────────────

class RenderPacer:
    """When to draw a frame in a loop that steps physics in fixed chunks.

    Frames are due on a fixed grid of 1/rate, not "a period after the last
    frame": the loop only looks once per chunk (10 ms), so the latter rounds
    every frame interval up to whole chunks - 30 fps came out as 25. While the
    simulation lags real time by more than a frame, frames are skipped so it
    can catch up, but never for longer than 1/min_rate.
    """

    def __init__(self, rate, min_rate=5.0):
        self.period = 1.0 / rate
        self.max_gap = 1.0 / min_rate
        self.next = None
        self.last = None

    def due(self, now, lag=0.0):
        """now: wall time (s); lag: how far the simulation is behind real time
        (s, <= 0 when on time). True means draw a frame now."""
        if self.next is None:
            self.next = now
            self.last = now - self.max_gap
        if now < self.next:
            return False
        if lag > self.period and now - self.last < self.max_gap:
            return False                  # let the simulation catch up first
        self.last = now
        self.next += self.period
        if self.next < now - self.period:  # far off the grid (stalls): restart it
            self.next = now + self.period
        return True


# ── Geometry helpers ────────────────────────────────────────────────────────

def quat_rotate_inverse(q_xyzw, v):
    """Rotate world vector v into the frame with orientation q (x, y, z, w)."""
    x, y, z, w = q_xyzw
    # v' = R^T v, R from the unit quaternion
    vx, vy, vz = v
    # t = 2 * cross(-q.xyz, v)
    tx = 2.0 * (-y * vz + z * vy)
    ty = 2.0 * (-z * vx + x * vz)
    tz = 2.0 * (-x * vy + y * vx)
    return (vx + w * tx + (-y * tz + z * ty),
            vy + w * ty + (-z * tx + x * tz),
            vz + w * tz + (-x * ty + y * tx))


def quat_rotate(q_xyzw, v):
    x, y, z, w = q_xyzw
    return quat_rotate_inverse((-x, -y, -z, w), v)


def norm(v):
    return math.sqrt(sum(c * c for c in v))
