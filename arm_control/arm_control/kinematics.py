"""Forward / inverse kinematics for the 4-DOF robotic arm (Lab 3).

Pure Python (no ROS imports), so it can be tested on its own.

Geometry, in metres (from arm.urdf.xacro and the Lab 3 PDF)
------------------------------------------------------------
    base_link ──joint1 (Z, yaw)──► shoulder
    shoulder  ──joint2 (Y)──► L2 (0.128) ──joint3 (Y)──► L3 (0.07)
              ──joint4 (Y)──► gripper body (0.11) ──► tool tip

    * joint1 sits BASE_H = 0.071 above the ground, joint2 sits L1 = 0.10
      above joint1, so the shoulder (joint2) is at height 0.171.
    * With all joints at 0 the arm points straight up, tip at z = 0.479.

Joint order everywhere:  q = [joint1, joint2, joint3, joint4]  (radians)
The gripper joint is NOT part of the kinematics (it does not move the tip).
"""
import math

# ---------------------------------------------------------------- dimensions
BASE_H = 0.071      # base height
L1 = 0.10           # joint1 -> joint2 (vertical offset)
L2 = 0.128          # joint2 -> joint3
L3 = 0.07           # joint3 -> joint4
L_GRIP = 0.11       # joint4 -> tool tip
SHOULDER_Z = BASE_H + L1

JOINT_LIMIT = 1.5708    # +-90 deg, same as the URDF
EPS = 1e-9

# Modified DH parameters (Craig convention, the one used in the Lab 3 PDF):
#   T(i-1 -> i) = Rot_x(alpha_{i-1}) * Trans_x(a_{i-1}) * Rot_z(theta_i) * Trans_z(d_i)
# Each row: (alpha_{i-1}, a_{i-1}, d_i, theta_offset_i); theta_i = q_i + offset
DH_TABLE = [
    (0.0,           0.0, SHOULDER_Z, 0.0),            # joint1: yaw about Z
    (-math.pi / 2,  0.0, 0.0,        -math.pi / 2),   # joint2: pitch (axis -> Y)
    (0.0,           L2,  0.0,        0.0),            # joint3: pitch
    (0.0,           L3,  0.0,        0.0),            # joint4: pitch
]
# Fixed transform from frame 4 to the tool tip: a translation of L_GRIP along x4
TOOL_DH = (0.0, L_GRIP, 0.0, 0.0)


# ------------------------------------------------------------- matrix helpers
def _matmul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)]
            for i in range(4)]


def dh_transform(alpha, a, d, theta):
    """4x4 homogeneous transform for one modified-DH row."""
    ca, sa = math.cos(alpha), math.sin(alpha)
    ct, st = math.cos(theta), math.sin(theta)
    return [
        [ct,      -st,      0.0,  a],
        [st * ca,  ct * ca, -sa,  -sa * d],
        [st * sa,  ct * sa,  ca,   ca * d],
        [0.0,      0.0,      0.0,  1.0],
    ]


def _wrap(angle):
    """Wrap an angle to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


# ------------------------------------------------------------------------ FK
def fk_matrix(q):
    """T_total = T01 T12 T23 T34 T4E  (4x4, base frame -> tool tip)."""
    if len(q) != 4:
        raise ValueError('q must have 4 joint angles')
    T = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    for (alpha, a, d, offset), qi in zip(DH_TABLE, q):
        T = _matmul(T, dh_transform(alpha, a, d, qi + offset))
    return _matmul(T, dh_transform(*TOOL_DH))


def fk(q):
    """Joint angles (rad) -> tool-tip position (x, y, z) in metres."""
    T = fk_matrix(q)
    return T[0][3], T[1][3], T[2][3]


def fk_pose(q):
    """Like fk() but also returns phi = q2+q3+q4, the gripper pitch measured
    from the vertical (0 = pointing up, pi/2 = horizontal, pi = pointing down).
    Returns (x, y, z, phi)."""
    x, y, z = fk(q)
    return x, y, z, q[1] + q[2] + q[3]


# ------------------------------------------------------------------------ IK
# Gripper pitches to try when the caller does not fix one. Ordered by closeness
# to pi (gripper pointing straight down), the natural pose for picking.
PHI_SWEEP = [math.radians(d) for d in
             sorted(range(-90, 271, 5), key=lambda d: abs(d - 180))]


def ik_all(x, y, z, phi, yaw_hint=0.0):
    """All joint solutions for tool tip (x, y, z) with gripper pitch `phi`.

    Geometry: joint1 gives the heading (atan2(y, x)); the remaining three
    pitch joints live in one vertical plane, which is a planar 3-link problem:
        1. remove the gripper (length L_GRIP, pitch phi) -> wrist point,
        2. solve the 2-link arm (L2, L3) to reach the wrist point (law of
           cosines) -> q3 has two values: elbow-up / elbow-down,
        3. q4 = phi - q2 - q3.
    Only solutions inside +-JOINT_LIMIT are returned ([] if unreachable).
    """
    solutions = []
    radius = math.hypot(x, y)
    zc = z - SHOULDER_Z                       # height relative to the shoulder

    if radius < 1e-6:                         # target on the base axis:
        yaw_options = [(yaw_hint, 0.0)]       # singularity, yaw is free
    else:
        yaw = math.atan2(y, x)
        # second option: face away and let the arm lean backwards (r < 0)
        yaw_options = [(yaw, radius), (_wrap(yaw + math.pi), -radius)]

    for q1, r in yaw_options:
        if abs(q1) > JOINT_LIMIT + EPS:
            continue
        # wrist point (position of joint4) in the arm plane (r, z)
        pr = r - L_GRIP * math.sin(phi)
        pz = zc - L_GRIP * math.cos(phi)
        c3 = (pr * pr + pz * pz - L2 * L2 - L3 * L3) / (2.0 * L2 * L3)
        if c3 > 1.0 + 1e-9 or c3 < -1.0 - 1e-9:
            continue                          # wrist point out of reach
        c3 = max(-1.0, min(1.0, c3))
        for sign in (1.0, -1.0):
            q3 = sign * math.acos(c3)
            if sign < 0 and abs(q3) < 1e-9:
                continue                      # same solution twice
            q2 = (math.atan2(pr, pz)
                  - math.atan2(L3 * math.sin(q3), L2 + L3 * math.cos(q3)))
            q2 = _wrap(q2)
            q4 = _wrap(phi - q2 - q3)
            q = [q1, q2, q3, q4]
            if all(abs(v) <= JOINT_LIMIT + EPS for v in q):
                solutions.append([max(-JOINT_LIMIT, min(JOINT_LIMIT, v))
                                  for v in q])
    return solutions


def ik(x, y, z, phi=None, seed=None):
    """Tool-tip position (x, y, z) in metres -> joint angles [q1..q4] (rad).

    phi  : fix the gripper pitch; None = try PHI_SWEEP (pointing down first).
    seed : current joint angles; among several solutions the closest one wins
           (smooth motion). Without a seed the smallest total motion from the
           home pose wins.
    Returns None when the point cannot be reached (out of workspace / joint
    limits) so the caller can abort the goal.
    """
    yaw_hint = seed[0] if seed is not None else 0.0
    for p in ([phi] if phi is not None else PHI_SWEEP):
        sols = ik_all(x, y, z, p, yaw_hint)
        if sols:
            ref = seed if seed is not None else [0.0] * 4
            return min(sols, key=lambda s: sum(abs(a - b)
                                               for a, b in zip(s, ref)))
    return None


def is_singular(q, tol=1e-3):
    """True near a singularity: arm fully stretched/folded (sin q3 ~ 0), or the
    tip right above the base axis (heading joint1 undefined)."""
    x, y, _ = fk(q)
    return abs(math.sin(q[2])) < tol or math.hypot(x, y) < 1e-3


def distance(p, q):
    """Euclidean distance between two (x, y, z) points."""
    return math.sqrt(sum((a - b) ** 2 for a, b in zip(p, q)))
