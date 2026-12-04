"""Unit tests for kinematics.py (no ROS needed):  pytest test/"""
import math
import random

import pytest

from arm_control import kinematics as kin


def test_home_pose_is_straight_up():
    x, y, z = kin.fk([0, 0, 0, 0])
    assert (x, y) == pytest.approx((0.0, 0.0), abs=1e-12)
    assert z == pytest.approx(0.071 + 0.10 + 0.128 + 0.07 + 0.11)   # 0.479


def test_fk_known_pose_shoulder_90deg():
    # joint2 = +90 deg: L2 + L3 + gripper lie horizontally along +x
    x, y, z = kin.fk([0, math.pi / 2, 0, 0])
    assert x == pytest.approx(0.128 + 0.07 + 0.11)
    assert y == pytest.approx(0.0, abs=1e-12)
    assert z == pytest.approx(0.171)


def test_fk_yaw_rotates_about_z():
    x, y, z = kin.fk([math.pi / 2, math.pi / 2, 0, 0])
    assert (x, y) == pytest.approx((0.0, 0.308), abs=1e-9)
    assert z == pytest.approx(0.171)


def test_ik_of_fk_returns_the_same_angles():
    random.seed(0)
    for _ in range(500):
        q = [random.uniform(-1.5, 1.5) for _ in range(4)]
        x, y, z, phi = kin.fk_pose(q)
        sols = kin.ik_all(x, y, z, phi)
        assert any(max(abs(a - b) for a, b in zip(s, q)) < 1e-6 for s in sols)


def test_fk_of_ik_hits_the_target():
    random.seed(1)
    for _ in range(500):
        p = (random.uniform(0.05, 0.25), random.uniform(-0.15, 0.15),
             random.uniform(0.05, 0.30))
        q = kin.ik(*p)
        if q is not None:
            assert kin.distance(kin.fk(q), p) < 1e-9
            assert all(abs(v) <= kin.JOINT_LIMIT + 1e-9 for v in q)


@pytest.mark.parametrize('p', [(0.1, 0.0, 0.2), (0.2, 0.1, 0.05)])
def test_pdf_sample_poses_are_reachable(p):
    q = kin.ik(*p)
    assert q is not None
    assert kin.distance(kin.fk(q), p) < 1e-9


@pytest.mark.parametrize('p', [(0.5, 0.0, 0.2), (0.1, 0.0, -0.2), (0.0, 0.6, 0.2)])
def test_unreachable_targets_return_none(p):
    assert kin.ik(*p) is None


def test_seed_picks_the_closest_solution():
    # an upright pose has two IK solutions (elbow forward / elbow back)
    x, y, z, phi = kin.fk_pose([0.3, 0.2, -0.4, 0.3])
    sols = kin.ik_all(x, y, z, phi)
    assert len(sols) == 2
    for s in sols:
        assert kin.ik(x, y, z, phi=phi, seed=s) == pytest.approx(s)


def test_singularity_detection():
    assert kin.is_singular([0, 0.5, 0.0, 0.0])        # arm fully stretched
    assert not kin.is_singular([0.3, 0.5, 0.8, 0.4])
