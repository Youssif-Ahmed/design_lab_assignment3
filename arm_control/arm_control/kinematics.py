"""Forward and inverse kinematics for the Lab 3 arm (arm_lab3.urdf.xacro). No ROS imports.

Zero pose = every link straight up. joint1 = yaw (z), joint2..joint4 = pitch (y).
Standard DH table (H = base_h + l1 = height of the shoulder):

    i   theta       d   a    alpha
    1   q1          H   0    -pi/2
    2   q2 - pi/2   0   L2   0
    3   q3          0   L3   0
    4   q4          0   0    0
    E   0           0   EE   0        (fixed: wrist -> gripper tip)

    T = T01 * T12 * T23 * T34 * T4E
"""
import math
import numpy as np

BASE_H = 0.071
L1 = 0.10
L2 = 0.128
L3 = 0.07
EE = 0.11
H = BASE_H + L1
LIM = 1.5708
LIMITS = [(-LIM, LIM)] * 4
PHI_DOWN = math.pi   # gripper angle from vertical (q2 + q3 + q4): pi = pointing down


class UnreachableError(ValueError):
    pass


def dh(theta, d, a, alpha):
    ct, st, ca, sa = math.cos(theta), math.sin(theta), math.cos(alpha), math.sin(alpha)
    return np.array([[ct, -st * ca, st * sa, a * ct],
                     [st, ct * ca, -ct * sa, a * st],
                     [0.0, sa, ca, d],
                     [0.0, 0.0, 0.0, 1.0]])


def transforms(q):
    q1, q2, q3, q4 = q
    return [dh(q1, H, 0.0, -math.pi / 2), dh(q2 - math.pi / 2, 0.0, L2, 0.0),
            dh(q3, 0.0, L3, 0.0), dh(q4, 0.0, 0.0, 0.0), dh(0.0, 0.0, EE, 0.0)]


def fk(q):
    """Gripper tip (x, y, z) in metres."""
    T = np.eye(4)
    for Ti in transforms(q):
        T = T @ Ti
    return float(T[0, 3]), float(T[1, 3]), float(T[2, 3])


def above_floor(q):
    """True if no joint and not the tip is below z = 0."""
    T = np.eye(4)
    for Ti in transforms(q):
        T = T @ Ti
        if T[2, 3] < -1e-9:
            return False
    return True


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def ik_phi(x, y, z, phi):
    """All solutions with gripper angle phi: yaw, wrist point, 2-link law of cosines, wrist."""
    r = math.hypot(x, y)
    yaws = [(0.0, 0.0)] if r < 1e-6 else [(math.atan2(y, x), r),
                                          (wrap(math.atan2(y, x) + math.pi), -r)]
    sols = []
    for q1, rr in yaws:
        u = rr - EE * math.sin(phi)            # wrist point: horizontal
        v = z - H - EE * math.cos(phi)         # wrist point: height above shoulder
        D = (u * u + v * v - L2 * L2 - L3 * L3) / (2 * L2 * L3)
        if abs(D) > 1.0:
            continue
        for s in (1, -1):                      # elbow up first, then elbow down
            q3 = s * math.acos(D)
            q2 = wrap(math.atan2(u, v) - math.atan2(L3 * math.sin(q3), L2 + L3 * math.cos(q3)))
            q = [q1, q2, q3, wrap(phi - q2 - q3)]
            if all(lo - 1e-9 <= a <= hi + 1e-9 for a, (lo, hi) in zip(q, LIMITS)):
                sols.append(q)
    return sols


def ik(x, y, z, current=None, step_deg=1.0):
    """Joint angles for tip at (x, y, z). Tries gripper down first, then tilts 1 deg at a time."""
    if z < 0.0:
        raise UnreachableError(f'z={z:.3f} m is below the floor')
    reach = math.hypot(math.hypot(x, y), z - H)
    if reach > L2 + L3 + EE:
        raise UnreachableError(f'{reach * 1000:.0f} mm from the shoulder, max is '
                               f'{(L2 + L3 + EE) * 1000:.0f} mm')
    phis = [PHI_DOWN]
    for k in range(1, int(round(180 / step_deg)) + 1):
        d = math.radians(k * step_deg)
        phis += [PHI_DOWN - d, PHI_DOWN + d]
    for phi in phis:
        sols = [q for q in ik_phi(x, y, z, phi) if above_floor(q)]
        if sols:
            if current is not None:
                sols.sort(key=lambda q: sum((a - b) ** 2 for a, b in zip(q, current)))
            return sols[0]
    raise UnreachableError(f'no solution for ({x:.3f}, {y:.3f}, {z:.3f}) within the joint limits')


def distance_mm(p, q):
    return 1000.0 * math.dist(p, q)
