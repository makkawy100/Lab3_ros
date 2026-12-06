"""Forward and inverse kinematics for the 4-DOF arm of Lab 3. Pure Python, no ROS.

Geometry (metres, Figure 1 of the Lab 3 brief):
    base 0.071 | L1 0.100 | L2 0.128 | L3 0.070 | gripper 0.110

joint1 turns about the vertical Z axis. joint2, joint3 and joint4 turn about the
horizontal Y axis, so L2, L3 and the gripper move in one vertical plane. A positive
pitch rotation tilts the link downward, as in arm.urdf.
"""
import math

BASE_H, L1, L2, L3, L_TOOL = 0.071, 0.100, 0.128, 0.070, 0.110
SHOULDER_Z = BASE_H + L1            # height of the joint2 axis above the working plane
LIMIT = math.pi / 2                 # +/- 90 degrees on every joint, as in the URDF
SINGULAR_MARGIN = 1e-3              # wrist-centre distance closer than this to full stretch

# Standard (distal) DH table: frame i-1 -> frame i, [a, alpha, d, theta_offset]
DH = [
    (0.0, math.pi / 2, SHOULDER_Z, 0.0),   # joint1: yaw about Z
    (L2,  0.0,         0.0,        0.0),   # joint2: pitch, link length L2
    (L3,  0.0,         0.0,        0.0),   # joint3: pitch, link length L3
    (L_TOOL, 0.0,      0.0,        0.0),   # joint4: pitch, gripper length to the tip
]
# theta_i = sign_i * q_i + offset. The DH y-axes of frames 1-3 point opposite to the URDF
# pitch axis, hence the sign flips for joints 2..4 (see docs/LAB3_KINEMATICS.md).
SIGN = (1.0, -1.0, -1.0, -1.0)


class IKError(ValueError):
    """Target cannot be reached; the message says why."""


def dh_matrix(a, alpha, d, theta):
    ct, st, ca, sa = math.cos(theta), math.sin(theta), math.cos(alpha), math.sin(alpha)
    return [[ct, -st * ca,  st * sa, a * ct],
            [st,  ct * ca, -ct * sa, a * st],
            [0.0,      sa,       ca,      d],
            [0.0,     0.0,      0.0,    1.0]]


def matmul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def fk_matrix(q):
    """T_total = T01 T12 T23 T34 (the last DH row already ends at the gripper tip)."""
    T = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    for (a, alpha, d, off), s, qi in zip(DH, SIGN, q):
        T = matmul(T, dh_matrix(a, alpha, d, s * qi + off))
    return T


def fk(q):
    """Joint angles (rad) -> gripper tip position (x, y, z) in metres."""
    T = fk_matrix(q)
    return (T[0][3], T[1][3], T[2][3])


def fk_closed_form(q):
    """Planar closed form used to cross-check the DH chain in the unit tests."""
    q1, q2, q3, q4 = q
    r = L2 * math.cos(q2) + L3 * math.cos(q2 + q3) + L_TOOL * math.cos(q2 + q3 + q4)
    z = SHOULDER_Z - L2 * math.sin(q2) - L3 * math.sin(q2 + q3) - L_TOOL * math.sin(q2 + q3 + q4)
    return (r * math.cos(q1), r * math.sin(q1), z)


def link_points(q):
    """Positions of base top, shoulder, elbow, wrist and tip, for drawing."""
    q1, q2, q3, q4 = q
    c, s = math.cos(q1), math.sin(q1)
    pts = [(0, 0, 0), (0, 0, BASE_H), (0, 0, SHOULDER_Z)]
    r = z = 0.0
    z = SHOULDER_Z
    for length, ang in ((L2, q2), (L3, q2 + q3), (L_TOOL, q2 + q3 + q4)):
        r += length * math.cos(ang)
        z -= length * math.sin(ang)
        pts.append((r * c, r * s, z))
    return pts


def _within_limits(q):
    return all(abs(v) <= LIMIT + 1e-9 for v in q)


def ik_all(x, y, z, pitch):
    """Both elbow solutions for one tool pitch (rad, positive = tool tilted down).

    Returns a list of (q1, q2, q3, q4) that satisfy the geometry; limits not applied.
    """
    q1 = math.atan2(y, x)
    r = math.hypot(x, y)
    # Wrist centre: step back from the tip along the tool direction.
    rw = r - L_TOOL * math.cos(pitch)
    zw = z + L_TOOL * math.sin(pitch) - SHOULDER_Z      # measured from the shoulder axis
    D = math.hypot(rw, zw)
    if D > L2 + L3 + 1e-12 or D < abs(L2 - L3) - 1e-12:
        return []
    cos_q3 = max(-1.0, min(1.0, (D * D - L2 * L2 - L3 * L3) / (2 * L2 * L3)))
    out = []
    for q3 in (math.acos(cos_q3), -math.acos(cos_q3)):
        # Pitch of link 2 so that L2 and L3 together reach (rw, zw).
        q2 = -(math.atan2(zw, rw) + math.atan2(L3 * math.sin(q3), L2 + L3 * math.cos(q3)))
        q4 = pitch - q2 - q3
        out.append((q1, q2, q3, q4))
    return out


def ik(x, y, z, preferred_pitch=math.pi / 2):
    """Target tip position -> joint angles.

    The tool pitch is not part of the brief's goal (position only), so it is a free
    parameter. The solver tries the preferred pitch (gripper pointing straight down)
    first and then tilts the gripper in 1 degree steps until a solution exists that
    respects every joint limit. Among the two elbow solutions the elbow-up one is
    preferred. Raises IKError for unreachable or singular targets.
    """
    if not all(math.isfinite(v) for v in (x, y, z)):
        raise IKError('target contains NaN or infinity')
    r = math.hypot(x, y)
    if r < 1e-6:
        raise IKError('target lies on the base axis (joint1 undefined)')
    reach_max = L2 + L3 + L_TOOL
    if math.sqrt(r * r + (z - SHOULDER_Z) ** 2) > reach_max + 1e-9:
        raise IKError('target outside workspace: farther than %.0f mm from the shoulder' % (reach_max * 1000))
    if z < 0.0:
        raise IKError('target below the working plane')
    saw_singular = False
    for step in range(0, 181):
        delta = math.radians(step)
        for pitch in ((preferred_pitch,) if step == 0 else (preferred_pitch - delta, preferred_pitch + delta)):
            if _stretched(x, y, z, pitch):
                saw_singular = True
                continue
            # q3 > 0 is the elbow-up solution and is listed first.
            for q in sorted(ik_all(x, y, z, pitch), key=lambda c: -c[2]):
                if _within_limits(q):
                    return q
    raise IKError('singular configuration (arm fully stretched)' if saw_singular
                  else 'no joint-limit-respecting solution (workspace boundary)')


def _stretched(x, y, z, pitch):
    r = math.hypot(x, y)
    rw = r - L_TOOL * math.cos(pitch)
    zw = z + L_TOOL * math.sin(pitch) - SHOULDER_Z
    return L2 + L3 - math.hypot(rw, zw) < SINGULAR_MARGIN


def distance_mm(p, q_target_xyz):
    return 1000.0 * math.dist(p, q_target_xyz)
