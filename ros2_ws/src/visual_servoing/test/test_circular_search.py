"""Exercise circular search coverage and progression without Gazebo."""

import math

import numpy as np
import pytest

from visual_servoing.circular_search import CircularSearch, RADII_M
from visual_servoing.ibvs_core import Arm, Camera, camera_position_xy, camera_rotation


ARM = Arm(l1=0.5, l2=0.5, q_limits=((-1e6, 1e6), (-3.14159, 3.14159)))
CAMERA = Camera.from_hfov(1280, 720, 87.0)
DEPTH = 0.357


@pytest.mark.parametrize('sign', [-1, 1])
def test_sweep_covers_target_region(sign):
    """Sample every ring and confirm full coverage for either elbow."""
    start_q1 = 7.0
    search = CircularSearch(ARM, [start_q1, sign])
    poses = []
    for ring, radius in enumerate(RADII_M):
        start, end = list(search.waypoints)[2 * ring:2 * ring + 2]
        assert start[1] == end[1] == pytest.approx(sign * 2 * math.acos(radius))
        assert start[0] == pytest.approx(start_q1 + ring * math.tau)
        assert end[0] == pytest.approx(start_q1 + (ring + 1) * math.tau)
        for q1 in np.linspace(start[0], end[0], 145):
            q = np.array([q1, start[1]])
            poses.append((q, camera_position_xy(q, ARM), camera_rotation(q, ARM)[:2, :2]))

    for radius in (0.15, 0.25, 0.475, 0.725, 0.95):
        for heading in np.linspace(-math.pi, math.pi, 24, endpoint=False):
            target = radius * np.array([math.cos(heading), math.sin(heading)])
            assert any(
                search.can_handoff(q, rotate.T @ (target - position) * CAMERA.f_px / DEPTH
                                   + [CAMERA.cx, CAMERA.cy], CAMERA, DEPTH)
                for q, position, rotate in poses
            ), (radius, heading)


def test_sweep_resumes_and_reports_exhaustion_or_stall():
    """Check progress, stall detection, and the end of the sweep."""
    position = np.array([0.0, 1.0])
    search = CircularSearch(ARM, position)
    command, outcome = search.update(position, position, 0.1, 0.0)
    assert outcome is None
    assert np.max(np.abs(command - position)) == pytest.approx(0.05)
    assert search.update(position, command, 0.1, 5.0) == (None, 'stalled')

    search.resume_from(position)
    np.testing.assert_array_equal(search.waypoints[0], position)
    for waypoint in list(search.waypoints):
        command, outcome = search.update(waypoint, waypoint, 0.1, 10.0)
    assert (command, outcome) == (None, 'exhausted')


def test_fixed_elbow_branch_overrides_negative_reset_residual():
    """Begin a batch search on the positive side even if joint 2 is below zero."""
    measured = np.array([math.tau, -0.01])
    search = CircularSearch(ARM, measured, elbow_sign=1)
    manual = CircularSearch(ARM, measured)

    assert all(waypoint[1] > 0 for waypoint in search.waypoints)
    assert all(waypoint[1] < 0 for waypoint in manual.waypoints)
    command, outcome = search.update(measured, measured, 0.1, 0.0)
    assert outcome is None
    assert command[0] == pytest.approx(measured[0])
    assert command[1] > measured[1]


def test_limit_retry_checks_the_other_end_once():
    """Exercise the retry behavior with a deliberately bounded joint."""
    arm = Arm(l1=0.5, l2=0.5, q_limits=((-3.14159, 3.14159), ARM.q_limits[1]))
    search = CircularSearch(arm, [0.0, -1.0])
    lo, hi = arm.q_limits[0]
    elbow = search.elbow_at_radius(0.15)
    entry = np.array([lo + 0.02, elbow])
    pixel = (CAMERA.cx, CAMERA.cy)
    assert search.can_handoff(entry, pixel, CAMERA, DEPTH)
    assert search.retry_from_limit(lo, entry)
    np.testing.assert_allclose(list(search.waypoints)[:2], [[lo, elbow], [hi, elbow]])
    assert not search.can_handoff(entry, pixel, CAMERA, DEPTH)
    away_from_limit = np.array([lo + 0.5, elbow])
    offset = camera_position_xy(entry, arm) - camera_position_xy(away_from_limit, arm)
    rotation = camera_rotation(away_from_limit, arm)[:2, :2]
    observed = rotation.T @ offset * CAMERA.f_px / DEPTH + pixel
    assert not search.can_handoff(away_from_limit, observed, CAMERA, DEPTH)
    assert search.can_handoff(np.array([hi - 0.02, elbow]), pixel, CAMERA, DEPTH)
    assert not search.retry_from_limit(lo, entry)


def test_resume_moves_past_the_failed_sighting_before_reacquiring():
    """Avoid handing off again at the position of the failed sighting."""
    entry = np.array([0.0, 1.0])
    later = np.array([-0.2, 1.0])
    search = CircularSearch(ARM, entry)
    pixel = (CAMERA.cx, CAMERA.cy)
    search.resume_from(entry)
    assert not search.can_handoff(later, pixel, CAMERA, DEPTH)
    search.update(entry, entry, 0.1, 0.0)
    assert not search.can_handoff(entry, pixel, CAMERA, DEPTH)
    assert search.can_handoff(later, pixel, CAMERA, DEPTH)
