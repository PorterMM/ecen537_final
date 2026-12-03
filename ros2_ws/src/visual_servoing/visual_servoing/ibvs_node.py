#!/usr/bin/env python3
"""
Servo the planar arm toward a purple dot using the downward camera.

Subscribes:  image (sensor_msgs/Image), camera_info (sensor_msgs/CameraInfo),
             joint_states (sensor_msgs/JointState)
Publishes:   one std_msgs/Float64 position command per joint
             /ibvs/debug_image (sensor_msgs/Image)  -- annotated view for tuning

After building and sourcing the workspace, run:
    ros2 run visual_servoing ibvs_node --ros-args \
      --params-file $(ros2 pkg prefix --share visual_servoing)/config/ibvs_params.yaml

This node is intended to drive the Gazebo JointPositionController plugins in
two_link_arm.urdf through ros_gz_bridge. The optional search mode sweeps the
camera until it sees a purple dot and then hands over to the IBVS controller.
"""
import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Float64

try:  # Works as a ROS package module or as a standalone downloaded file.
    from .ibvs_core import (Arm, Camera, camera_position_xy, ibvs_qdot,
                            detect_purple, pick_mount_yaw)
    from .circular_search import CircularSearch, CONFIRMATION_FRAMES
except ImportError:
    from ibvs_core import (Arm, Camera, camera_position_xy, ibvs_qdot,
                           detect_purple, pick_mount_yaw)
    from circular_search import CircularSearch, CONFIRMATION_FRAMES

CAL_WAIT, CAL_JOG, CAL_SETTLE, RUN = 'CAL_WAIT', 'CAL_JOG', 'CAL_SETTLE', 'RUN'
SEARCH_START_DWELL = 0.15
SEARCH_LIMIT_DWELL = 0.5


def image_msg_to_bgr(msg):
    """sensor_msgs/Image -> HxWx3 BGR uint8 (no cv_bridge needed). None if unsupported."""
    enc = msg.encoding.lower()
    ch = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}.get(enc)
    if ch is None:
        return None
    buf = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    img = buf[:, : msg.width * ch].reshape(msg.height, msg.width, ch)
    code = {
        'rgb8': cv2.COLOR_RGB2BGR,
        'rgba8': cv2.COLOR_RGBA2BGR,
        'bgra8': cv2.COLOR_BGRA2BGR,
    }.get(enc)
    return cv2.cvtColor(img, code) if code is not None else np.ascontiguousarray(img)


def bgr_to_image_msg(img, header):
    """Create a ROS image message with the original frame header."""
    m = Image()
    m.header = header
    m.height, m.width = img.shape[:2]
    m.encoding = 'bgr8'
    m.step = m.width * 3
    m.data = img.tobytes()
    return m


class IBVSNode(Node):
    """Run visual servoing and optionally search for the target first."""

    def __init__(self):
        super().__init__('ibvs_node')
        P = self.declare_parameter
        # topics
        P('image_topic', '/camera/image_raw')
        P('camera_info_topic', '/camera/camera_info')
        P('joint_state_topic', '/joint_states')
        P('command_topics', ['/joint1/position_cmd', '/joint2/position_cmd'])
        P('joint_names', ['joint1', 'joint2'])
        # geometry
        P('link1', 0.50)
        P('link2', 0.50)
        P('depth_m', 0.357)  # Lens to target surface [m].
        P('cam_offset_forward', 0.0)  # Offset from the tip, in the link-2 frame [m].
        P('cam_offset_left', 0.0)
        P('mount_yaw_deg', 0.0)
        P('joint1_limits', [-1e6, 1e6])  # Software guard for the continuous joint.
        P('joint2_limits', [-3.14159, 3.14159])
        # camera fallback intrinsics (replaced by camera_info when it arrives)
        P('image_width', 1280)
        P('image_height', 720)
        P('hfov_deg', 87.0)
        # control
        P('rate_hz', 30.0)
        P('gain', 0.5)
        P('damping', 20.0)
        P('qdot_max', 0.25)
        P('tol_px', 1.5)
        P('lost_timeout_s', 0.5)
        P('enabled', False)
        P('search_enabled', False)
        P('search_elbow_sign', 0)
        # calibration
        P('calibrate_yaw', False)
        P('jog_speed', 0.15)                           # rad/s on joint 1
        P('jog_time_s', 0.6)
        P('settle_time_s', 0.8)

        def g(name):
            return self.get_parameter(name).value

        self.joint_names = list(g('joint_names'))
        self.command_topics = list(g('command_topics'))
        if len(self.command_topics) != 2 or len(self.joint_names) != 2:
            raise ValueError('Provide two joint names and one ROS command topic per joint')
        self.depth = float(g('depth_m'))
        self.arm = Arm(l1=g('link1'), l2=g('link2'),
                       cam_offset=(g('cam_offset_forward'), g('cam_offset_left')),
                       mount_yaw=np.radians(g('mount_yaw_deg')),
                       q_limits=(tuple(g('joint1_limits')), tuple(g('joint2_limits'))))
        self.cam = Camera.from_hfov(g('image_width'), g('image_height'), g('hfov_deg'))
        self.dt = 1.0 / float(g('rate_hz'))
        self.ctrl = {name: g(name) for name in ('gain', 'damping', 'qdot_max', 'tol_px')}
        self.lost_timeout = float(g('lost_timeout_s'))
        self.search_enabled = g('search_enabled')
        self.search_elbow_sign = g('search_elbow_sign')
        if self.search_enabled and g('calibrate_yaw'):
            raise ValueError('Circular search requires a configured mount yaw')
        if self.search_enabled and (not np.isfinite(self.depth) or self.depth <= 0):
            raise ValueError('Circular search requires a positive depth_m')

        self.q = None
        self.q_cmd = None
        self.det = None
        self.det_time = -1e9
        self.image_time = self.joint_time = -1e9
        self.got_info = False
        self.warned_enc = False
        self.state = CAL_WAIT if g('calibrate_yaw') else RUN
        self.cal = {}
        self.done_logged = False
        self.search = None
        self.search_finished = False
        self.search_paused = False
        self.confirmed_frames = 0
        self.tracking_entry = None
        self.lost_since = None
        self.limit_since = None

        self.create_subscription(Image, g('image_topic'), self.on_image, qos_profile_sensor_data)
        self.create_subscription(
            CameraInfo, g('camera_info_topic'), self.on_info, qos_profile_sensor_data
        )
        self.create_subscription(JointState, g('joint_state_topic'), self.on_joints, 10)
        self.cmd_pubs = [self.create_publisher(Float64, topic, 10)
                         for topic in self.command_topics]
        self.dbg_pub = self.create_publisher(Image, '/ibvs/debug_image', 1)
        self.create_timer(self.dt, self.on_timer)
        self.get_logger().info(f'IBVS node up. state={self.state} depth={self.depth} m. '
                               'Waiting for image + joint_states...')

    # ------------------------------------------------------------------ helpers
    def now(self):
        """Return the node clock in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    def fresh_det(self):
        """Check whether the latest image yielded a recent target detection."""
        return self.det is not None and (self.now() - self.det_time) < self.lost_timeout

    def recent(self, timestamp, now):
        """Check whether a timestamp is within the feedback timeout."""
        return 0 <= now - timestamp < self.lost_timeout

    def pose_details(self):
        """Format measured joint angles and camera XY for experiment logs."""
        camera_xy = camera_position_xy(self.q, self.arm)
        return (f'q=[{self.q[0]:.6f},{self.q[1]:.6f}] '
                f'camera_xy=[{camera_xy[0]:.6f},{camera_xy[1]:.6f}]')

    # ---------------------------------------------------------------- callbacks
    def on_info(self, msg):
        """Update the camera model from valid calibration data."""
        if msg.width == 0 or msg.height == 0 or not np.isfinite(msg.k).all() or msg.k[0] <= 0:
            return
        self.cam = Camera.from_camera_info_k(msg.width, msg.height, msg.k)
        if not self.got_info:
            self.got_info = True
            self.get_logger().info(
                f'Using camera_info: f={self.cam.f_px:.1f}px '
                f'c=({self.cam.cx:.1f},{self.cam.cy:.1f}) {msg.width}x{msg.height}'
            )

    def on_joints(self, msg):
        """Record the two measured joint positions in controller order."""
        try:
            positions = np.array(
                [msg.position[msg.name.index(name)] for name in self.joint_names], dtype=float
            )
            if np.isfinite(positions).all():
                self.q = positions
                self.joint_time = self.now()
        except (ValueError, IndexError):
            self.get_logger().warning(
                f'joint_states missing positions for {self.joint_names}', throttle_duration_sec=5.0
            )

    def on_image(self, msg):
        """Detect the dot and publish an annotated image when requested."""
        img = image_msg_to_bgr(msg)
        if img is None:
            if self.search_enabled:
                self.det = None
                self.confirmed_frames = 0
            if not self.warned_enc:
                self.get_logger().error(
                    f"Unsupported image encoding '{msg.encoding}' (need rgb8/bgr8/rgba8/bgra8)"
                )
                self.warned_enc = True
            return
        det = detect_purple(img)
        self.det = det
        now = self.now()
        if det is not None:
            self.det_time = now
        if self.search_enabled:
            self.observe_search_image(img, now)
        # annotated debug image
        if self.dbg_pub.get_subscription_count() > 0:
            dbg = img.copy()
            center = (int(self.cam.cx), int(self.cam.cy))
            cv2.drawMarker(dbg, center, (0, 255, 0), cv2.MARKER_CROSS, 24, 2)
            if det is not None:
                centroid = (int(det[0]), int(det[1]))
                cv2.circle(dbg, centroid, 6, (0, 255, 255), 2)
                cv2.line(dbg, center, centroid, (0, 255, 255), 1)
            self.dbg_pub.publish(bgr_to_image_msg(dbg, msg.header))

    def observe_search_image(self, img, now):
        """Count consecutive detections usable for the handoff."""
        if not self.got_info or img.shape[:2] != (self.cam.height, self.cam.width):
            self.det = None
            self.confirmed_frames = 0
            return
        self.image_time = now
        if (self.search is None or self.search_paused or self.search_finished
                or self.tracking_entry is not None):
            return
        if (self.det is not None and self.recent(self.joint_time, now)
                and self.search.can_handoff(self.q, self.det[:2], self.cam, self.depth)):
            self.confirmed_frames += 1
        else:
            self.confirmed_frames = 0

    # ------------------------------------------------------------------ output
    def send(self, qdot):
        """Integrate joint velocities into position setpoints."""
        if self.q_cmd is not None:
            self.send_position(self.q_cmd + np.asarray(qdot, float) * self.dt)

    def send_position(self, target):
        """Publish setpoints clamped to the configured joint limits."""
        lo = np.array([self.arm.q_limits[0][0], self.arm.q_limits[1][0]])
        hi = np.array([self.arm.q_limits[0][1], self.arm.q_limits[1][1]])
        # The URDF has position controllers, not a velocity controller.
        self.q_cmd = np.clip(target, lo, hi)
        for pub, position in zip(self.cmd_pubs, self.q_cmd):
            msg = Float64()
            msg.data = float(position)
            pub.publish(msg)

    # -------------------------------------------------------------- main loop
    def on_timer(self):
        """Run one control step in the active mode."""
        if self.search_enabled:
            self.update_search()
            return
        if self.q is None:
            return
        if self.q_cmd is None:
            self.q_cmd = self.q.copy()
        if not self.get_parameter('enabled').value:
            self.send(np.zeros(2))
            return
        t = self.now()

        if self.state == CAL_WAIT:
            self.send(np.zeros(2))
            if self.fresh_det():
                self.cal = {'q0': self.q.copy(), 'p0': np.array(self.det[:2]), 't0': t}
                self.get_logger().info('Calibrating mount yaw: jogging joint 1 slightly...')
                self.state = CAL_JOG
            else:
                self.get_logger().warning(
                    'Calibration waiting: purple circle not visible', throttle_duration_sec=2.0
                )

        elif self.state == CAL_JOG:
            jog = float(self.get_parameter('jog_speed').value)
            self.send(np.array([jog, 0.0]))
            if t - self.cal['t0'] > float(self.get_parameter('jog_time_s').value):
                self.cal['t0'] = t
                self.state = CAL_SETTLE

        elif self.state == CAL_SETTLE:
            self.send(np.zeros(2))
            if t - self.cal['t0'] > float(self.get_parameter('settle_time_s').value):
                if not (self.fresh_det() and self.det_time > self.cal['t0']):
                    self.get_logger().error(
                        'Calibration failed: circle left the view during the jog. '
                        'Move the circle nearer the image centre and retry. '
                        'Using mount_yaw_deg as given.'
                    )
                    self.state = RUN
                    return
                dq = self.q - self.cal['q0']
                dp = np.array(self.det[:2]) - self.cal['p0']
                if np.linalg.norm(dq) < 0.01 or np.linalg.norm(dp) < 5.0:
                    self.get_logger().error(
                        'Calibration failed: not enough motion '
                        f'(|dq|={np.linalg.norm(dq):.3f} rad, '
                        f'|dp|={np.linalg.norm(dp):.1f}px). Is the arm responding to commands?'
                    )
                    self.state = RUN
                    return
                yaw, _, conf = pick_mount_yaw(
                    self.cal['q0'], dq, dp, self.cal['p0'], self.depth, self.arm, self.cam
                )
                self.arm.mount_yaw = yaw
                self.get_logger().info(
                    f'Calibration: mount_yaw = {np.degrees(yaw):.0f} deg '
                    f'(confidence x{conf:.1f}). '
                    f'Put mount_yaw_deg:={np.degrees(yaw):.0f} in your params file.'
                )
                if conf < 2.0:
                    self.get_logger().warning(
                        'Low calibration confidence -- check camera orientation / depth_m / hfov.'
                    )
                self.state = RUN

        elif self.state == RUN:
            if not self.fresh_det():
                self.send(np.zeros(2))
                self.get_logger().warning(
                    'No purple circle in view -- holding still', throttle_duration_sec=2.0
                )
                return
            self.track_target()

    def track_target(self):
        """Servo toward the current target and report the centering event."""
        qdot, e, done = ibvs_qdot(
            self.q, np.array(self.det[:2]), self.depth, self.arm, self.cam, **self.ctrl
        )
        self.send(qdot)
        if done and not self.done_logged:
            self.get_logger().info(
                f'Centred over circle (error {np.linalg.norm(e):.1f}px). '
                f'TRIAL_EVENT CENTERED {self.pose_details()} '
                f'error_px={np.linalg.norm(e):.3f}')
            self.done_logged = True
        elif not done:
            self.done_logged = False
            self.get_logger().info(
                f'err=({e[0]:.0f},{e[1]:.0f})px qdot={np.round(qdot, 3)}',
                throttle_duration_sec=1.0,
            )
        return qdot

    def update_search(self):
        """Advance the sweep or hand off to servoing when the dot is visible."""
        now = self.now()
        joints_fresh = self.recent(self.joint_time, now)
        if not self.get_parameter('enabled').value:
            if self.search is not None and joints_fresh:
                self.send_position(self.q)
            self.search = None
            self.search_finished = False
            self.q_cmd = None
            return
        if self.search_finished:
            return
        if not joints_fresh or not self.recent(self.image_time, now):
            self.pause_search(joints_fresh)
            return

        if self.search is None:
            try:
                self.search = CircularSearch(self.arm, self.q, elbow_sign=self.search_elbow_sign)
            except ValueError as error:
                self.send_position(self.q)
                self.search_finished = True
                self.get_logger().error(str(error))
                return
            self.search_started = now
            self.confirmed_frames = 0
            self.tracking_entry = None
            self.lost_since = None
            self.limit_since = None
            self.done_logged = False
            self.search_paused = False
            self.send_position(self.q)
            self.get_logger().info(
                f'Circular search started. TRIAL_EVENT SEARCH_STARTED {self.pose_details()}')
        elif self.search_paused:
            self.search_paused = False
            self.q_cmd = self.q.copy()
            self.lost_since = None
            self.limit_since = None
            self.search.reset_progress()
            self.get_logger().info('Fresh feedback restored, continuing')

        if self.tracking_entry is not None:
            self.update_search_tracking(now)
            return
        if self.confirmed_frames >= CONFIRMATION_FRAMES and self.fresh_det():
            self.tracking_entry = self.q.copy()
            self.q_cmd = self.q.copy()
            pixel = np.asarray(self.det[:2], float)
            self.get_logger().info(
                'Purple target confirmed, engaging visual servo. '
                f'TRIAL_EVENT TARGET_FOUND {self.pose_details()} '
                f'pixel=[{pixel[0]:.2f},{pixel[1]:.2f}]')
            self.track_target()
            return
        if now - self.search_started < SEARCH_START_DWELL:
            return

        target, outcome = self.search.update(self.q, self.q_cmd, self.dt, now)
        if outcome is None:
            self.send_position(target)
        else:
            self.send_position(self.q)
            self.search_finished = True
            self.get_logger().warning(
                f'Circular search {outcome}, holding position. '
                f'TRIAL_EVENT SEARCH_FAILED outcome={outcome} {self.pose_details()}')

    def pause_search(self, joints_fresh):
        """Pause search motion when camera or joint feedback is stale."""
        if self.search is None or self.search_paused:
            return
        self.search_paused = True
        self.confirmed_frames = 0
        if joints_fresh:
            self.send_position(self.q)
        self.get_logger().warning('Stale camera or joint feedback, pausing circular search')

    def update_search_tracking(self, now):
        """Track a detected dot and resume the sweep after sustained loss."""
        if self.fresh_det():
            self.lost_since = None
            qdot = self.track_target()
            self.check_tracking_limit(qdot[0], now)
            return
        self.limit_since = None
        if self.lost_since is None:
            self.lost_since = now
            self.send_position(self.q)
            self.get_logger().warning('Purple target lost, holding position')
        elif now - self.lost_since >= self.lost_timeout:
            self.search.resume_from(self.tracking_entry)
            self.resume_search()

    def check_tracking_limit(self, first_joint_speed, now):
        """Retry the ring when tracking persistently pushes against a limit."""
        # A partially occluded dot can make a sighting appear reachable from the
        # wrong end of joint 1. Once tracking presses against the stop, sweep
        # that ring again and allow reacquisition at the opposite end.
        lo, hi = self.arm.q_limits[0]
        limit = lo if first_joint_speed < 0 else hi
        if first_joint_speed == 0 or abs(self.q_cmd[0] - limit) > 1e-4:
            self.limit_since = None
            return
        if self.limit_since is None:
            self.limit_since = now
        elif now - self.limit_since >= SEARCH_LIMIT_DWELL:
            self.send_position(self.q)
            if self.search.retry_from_limit(limit, self.tracking_entry):
                self.get_logger().warning(
                    'Servo reached a joint limit, checking the opposite end of the sweep'
                )
                self.resume_search()
            else:
                self.search_finished = True
                self.get_logger().warning(
                    'Servo remains blocked at a joint limit, holding position'
                )

    def resume_search(self):
        """Clear tracking state and return to the saved sweep."""
        self.tracking_entry = None
        self.lost_since = None
        self.limit_since = None
        self.confirmed_frames = 0
        self.done_logged = False
        self.get_logger().info('Resuming circular search')


def main():
    """Run the controller until ROS receives a shutdown signal."""
    rclpy.init()
    node = None
    try:
        node = IBVSNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
