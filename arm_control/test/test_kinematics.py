"""FK/IK checks. Run: python3 src/arm_control/test/test_kinematics.py  (or pytest)."""
import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from arm_control import kinematics as k  # noqa: E402


def fk_geometric(q):
    """FK written straight from the URDF (angles from vertical), independent of DH."""
    a2, a3, a4 = q[1], q[1] + q[2], q[1] + q[2] + q[3]
    r = k.L2 * math.sin(a2) + k.L3 * math.sin(a3) + k.EE * math.sin(a4)
    z = k.H + k.L2 * math.cos(a2) + k.L3 * math.cos(a3) + k.EE * math.cos(a4)
    return r * math.cos(q[0]), r * math.sin(q[0]), z


def close(a, b, tol=1e-6):
    return all(abs(x - y) < tol for x, y in zip(a, b))


def test_home_pose():
    assert close(k.fk([0, 0, 0, 0]), (0.0, 0.0, 0.479))   # 7.1 + 10 + 12.8 + 7 + 11 cm


def test_dh_matches_urdf():
    rnd = random.Random(1)
    for _ in range(500):
        q = [rnd.uniform(-1.5, 1.5) for _ in range(4)]
        assert close(k.fk(q), fk_geometric(q))


def test_ik_of_fk():
    rnd = random.Random(2)
    checked = 0
    for _ in range(2000):
        q = [rnd.uniform(-1.5, 1.5) for _ in range(4)]
        if not k.above_floor(q):
            continue
        p = k.fk(q)
        assert k.distance_mm(k.fk(k.ik(*p)), p) < 0.01
        checked += 1
    assert checked > 500


def test_ik_same_angles_for_same_gripper_angle():
    rnd = random.Random(3)
    for _ in range(500):
        q = [rnd.uniform(-1.5, 1.5) for _ in range(4)]
        if k.above_floor(q):
            assert any(close(s, q) for s in k.ik_phi(*k.fk(q), q[1] + q[2] + q[3]))


def test_example_goals():
    for t in [(0.1, 0.0, 0.2), (0.2, 0.1, 0.05)]:
        assert k.distance_mm(k.fk(k.ik(*t)), t) < 0.01


def test_unreachable():
    for t in [(0.6, 0.0, 0.1), (0.1, 0.0, -0.01)]:
        try:
            k.ik(*t)
        except k.UnreachableError:
            continue
        raise AssertionError(f'{t} should be unreachable')


if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            fn()
            print('ok  ', name)
    for t in [(0.1, 0.0, 0.2), (0.2, 0.1, 0.05)]:
        print(t, '->', [round(math.degrees(a), 1) for a in k.ik(*t)])
