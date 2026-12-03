"""Circular camera sweeps and the geometric check for a servo handoff."""

from collections import deque
import math

import numpy as np

if __package__:
    from .ibvs_core import camera_position_xy, camera_rotation
else:
    from ibvs_core import camera_position_xy, camera_rotation


RADII_M = (0.85, 0.60, 0.35, 0.15)
SWEEP_SPEED = 0.5
WAYPOINT_TOL = 0.02
MAX_TRACKING_LEAD = 0.12
MIN_PROGRESS = 0.01
STALL_TIMEOUT = 5.0
IMAGE_MARGIN = 0.12
CONFIRMATION_FRAMES = 3
LIMIT_RETRY_MARGIN = 0.4
REACQUIRE_TRAVEL = 0.12
SWEEP_DIRECTION = 1.0  # Positive joint-1 rotation for every ring.


class CircularSearch:
    """Plan and follow successive rings around the arm base."""

    def __init__(self, arm, start, elbow_sign=0):
        self.arm = arm
        forward = arm.l2 + arm.cam_offset[0]
        left = arm.cam_offset[1]
        self.length = math.hypot(forward, left)
        if not (arm.l1 > 0 and self.length > 0):
            raise ValueError('Circular search requires two nonzero effective link lengths')
        self.offset_angle = math.atan2(left, forward)
        if elbow_sign not in (-1, 0, 1):
            raise ValueError('Elbow sign must be -1, 0 (automatic), or 1')
        self.elbow_sign = elbow_sign or (1 if start[1] + self.offset_angle >= 0 else -1)

        self.waypoints = deque()
        self.rejoin_waypoint = None
        self.last_lost_position = None
        self.rejected_limits = set()
        q1 = float(start[0])
        for radius in RADII_M:
            elbow = self.elbow_at_radius(radius)
            if elbow is None:
                raise ValueError(f'Circular search radius {radius:.2f} m is unreachable')
            # Hold the base angle while moving to this ring, then complete one
            # full revolution in the same direction. The continuous base joint
            # can accumulate angle across all four rings without unwinding.
            self.waypoints.extend([
                np.array([q1, elbow]),
                np.array([q1 + SWEEP_DIRECTION * math.tau, elbow]),
            ])
            q1 += SWEEP_DIRECTION * math.tau
        self.reset_progress()

    def elbow_at_radius(self, radius):
        """Solve the elbow angle on the current branch for a camera radius."""
        first = self.arm.l1
        cosine = (radius ** 2 - first ** 2 - self.length ** 2) / (2 * first * self.length)
        if not -1 <= cosine <= 1:
            return None
        elbow = self.elbow_sign * math.acos(cosine) - self.offset_angle
        lo, hi = self.arm.q_limits[1]
        return elbow if lo <= elbow <= hi else None

    def can_handoff(self, q, pixel, camera, depth):
        """Test whether the servo can center this feature on the current branch."""
        if self.rejoin_waypoint is not None:
            return False
        if (self.last_lost_position is not None
                and np.max(np.abs(q - self.last_lost_position)) < REACQUIRE_TRAVEL):
            return False
        u, v = pixel
        margin = IMAGE_MARGIN
        if not (margin * camera.width <= u <= (1 - margin) * camera.width
                and margin * camera.height <= v <= (1 - margin) * camera.height):
            return False
        if any(abs(q[0] - limit) < LIMIT_RETRY_MARGIN for limit in self.rejected_limits):
            return False
        elbow_now = q[1] + self.offset_angle
        if self.elbow_sign * math.sin(elbow_now) < 0.05:
            return False

        offset = np.array([u - camera.cx, v - camera.cy]) * depth / camera.f_px
        target = camera_position_xy(q, self.arm) + camera_rotation(q, self.arm)[:2, :2] @ offset
        elbow = self.elbow_at_radius(np.linalg.norm(target))
        if elbow is None:
            return False
        elbow += self.offset_angle
        heading = math.atan2(target[1], target[0])
        first_joint = heading - math.atan2(
            self.length * math.sin(elbow), self.arm.l1 + self.length * math.cos(elbow)
        )
        # Lift the equivalent IK angle to the turn nearest the measured joint
        # angle. This preserves the continuous joint's unwrapped position.
        first_joint = q[0] + math.remainder(first_joint - q[0], math.tau)
        lo, hi = self.arm.q_limits[0]
        if any(abs(first_joint - limit) < LIMIT_RETRY_MARGIN for limit in self.rejected_limits):
            return False
        return lo - 1e-5 <= first_joint <= hi + 1e-5

    def reset_progress(self):
        """Clear the progress timer for the current waypoint."""
        self.best_distance = math.inf
        self.last_progress = None

    def resume_from(self, position):
        """Rejoin the sweep where tracking began."""
        if self.waypoints:
            self.rejoin_waypoint = position.copy()
            self.waypoints.appendleft(self.rejoin_waypoint)
        self.last_lost_position = position.copy()
        self.reset_progress()

    def retry_from_limit(self, limit, entry):
        """Try the same ring from the failed end toward the opposite seam."""
        if limit in self.rejected_limits:
            return False
        self.rejected_limits.add(limit)
        lo, hi = self.arm.q_limits[0]
        other_limit = hi if limit == lo else lo
        elbow = min((self.elbow_at_radius(radius) for radius in RADII_M),
                    key=lambda angle: abs(angle - entry[1]))
        self.waypoints.appendleft(np.array([other_limit, elbow]))
        self.waypoints.appendleft(np.array([limit, elbow]))
        self.reset_progress()
        return True

    def update(self, measured, command, dt, now):
        """Advance toward the current waypoint and detect exhaustion or a stall."""
        while self.waypoints:
            waypoint = self.waypoints[0]
            distance = np.max(np.abs(waypoint - measured))
            if distance > WAYPOINT_TOL:
                break
            if waypoint is self.rejoin_waypoint:
                self.rejoin_waypoint = None
            self.waypoints.popleft()
            self.reset_progress()
        else:
            return None, 'exhausted'

        if distance <= self.best_distance - MIN_PROGRESS:
            self.best_distance = distance
            self.last_progress = now
        elif now - self.last_progress >= STALL_TIMEOUT:
            return None, 'stalled'

        step = SWEEP_SPEED * dt
        reference = np.clip(command, measured - MAX_TRACKING_LEAD, measured + MAX_TRACKING_LEAD)
        delta = np.clip(waypoint - reference, -step, step)
        return reference + delta, None
