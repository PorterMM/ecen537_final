#!/usr/bin/env python3
"""
ibvs_node.py -- ROS 2 node: image-based visual servoing of a planar 2-DoF arm
toward a purple circle, using a downward-looking camera on link 2.

Subscribes:  image (sensor_msgs/Image), camera_info (sensor_msgs/CameraInfo),
             joint_states (sensor_msgs/JointState)
Publishes:   one std_msgs/Float64 position command per joint
             /ibvs/debug_image (sensor_msgs/Image)  -- annotated view for tuning

After building and sourcing the workspace, run:
    ros2 run visual_servoing ibvs_node --ros-args \
      --params-file $(ros2 pkg prefix --share visual_servoing)/config/ibvs_params.yaml

This node is intended to drive the Gazebo JointPositionController plugins in
two_link_arm.urdf through ros_gz_bridge. The current repository has no camera,
joint-state publisher, or bridge configuration, so those topics must be
provided before enabling motion.
"""
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo, JointState
from std_msgs.msg import Float64

try:  # Works as a ROS package module or as a standalone downloaded file.
    from .ibvs_core import (Arm, Camera, ibvs_qdot, detect_purple, pick_mount_yaw)
except ImportError:
    from ibvs_core import (Arm, Camera, ibvs_qdot, detect_purple, pick_mount_yaw)

IDLE, CAL_WAIT, CAL_JOG, CAL_SETTLE, RUN = "IDLE", "CAL_WAIT", "CAL_JOG", "CAL_SETTLE", "RUN"


def image_msg_to_bgr(msg):
    """sensor_msgs/Image -> HxWx3 BGR uint8 (no cv_bridge needed). None if unsupported."""
    enc = msg.encoding.lower()
    ch = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4}.get(enc)
    if ch is None:
        return None
    buf = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    img = buf[:, : msg.width * ch].reshape(msg.height, msg.width, ch)
    code = {"rgb8": cv2.COLOR_RGB2BGR, "rgba8": cv2.COLOR_RGBA2BGR, "bgra8": cv2.COLOR_BGRA2BGR}.get(enc)
    return cv2.cvtColor(img, code) if code is not None else np.ascontiguousarray(img)


def bgr_to_image_msg(img, header):
    m = Image()
    m.header = header
    m.height, m.width = img.shape[:2]
    m.encoding = "bgr8"
    m.step = m.width * 3
    m.data = img.tobytes()
    return m


class IBVSNode(Node):
    def __init__(self):
        super().__init__("ibvs_node")
        P = self.declare_parameter
        # topics
        P("image_topic", "/camera/image_raw")
        P("camera_info_topic", "/camera/camera_info")
        P("joint_state_topic", "/joint_states")
        P("command_topics", ["/joint1/position_cmd", "/joint2/position_cmd"])
        P("joint_names", ["joint1", "joint2"])
        # geometry
        P("link1", 0.50)
        P("link2", 0.50)
        P("depth_m", 0.115)                            # lens to target-centre depth [m]
        P("cam_offset_forward", 0.0)                   # camera offset from link-2 tip [m], link-2 frame
        P("cam_offset_left", 0.0)
        P("mount_yaw_deg", 0.0)                        # camera mount yaw (use calibrate_yaw to find it)
        P("joint1_limits", [-3.14159, 3.14159])
        P("joint2_limits", [-3.14159, 3.14159])
        # camera fallback intrinsics (replaced by camera_info when it arrives)
        P("image_width", 640)
        P("image_height", 480)
        P("hfov_deg", 87.0)                            # placeholder until sensor is added
        # control
        P("rate_hz", 30.0)
        P("gain", 0.5)
        P("damping", 20.0)
        P("qdot_max", 0.25)
        P("tol_px", 3.0)
        P("lost_timeout_s", 0.5)
        P("enabled", False)
        # calibration
        P("calibrate_yaw", False)
        P("jog_speed", 0.15)                           # rad/s on joint 1
        P("jog_time_s", 0.6)
        P("settle_time_s", 0.8)

        g = lambda n: self.get_parameter(n).value
        self.joint_names = list(g("joint_names"))
        self.command_topics = list(g("command_topics"))
        if len(self.command_topics) != 2:
            raise ValueError("command_topics must contain one ROS topic per joint")
        self.depth = float(g("depth_m"))
        self.arm = Arm(l1=g("link1"), l2=g("link2"),
                       cam_offset=(g("cam_offset_forward"), g("cam_offset_left")),
                       mount_yaw=np.radians(g("mount_yaw_deg")),
                       q_limits=(tuple(g("joint1_limits")), tuple(g("joint2_limits"))))
        self.cam = Camera.from_hfov(int(g("image_width")), int(g("image_height")), float(g("hfov_deg")))
        self.dt = 1.0 / float(g("rate_hz"))
        self.ctrl = dict(gain=g("gain"), damping=g("damping"), qdot_max=g("qdot_max"), tol_px=g("tol_px"))
        self.lost_timeout = float(g("lost_timeout_s"))

        self.q = None
        self.q_cmd = None
        self.det = None
        self.det_time = -1e9
        self.got_info = False
        self.warned_enc = False
        self.state = CAL_WAIT if g("calibrate_yaw") else RUN
        self.cal = {}
        self.done_logged = False

        self.create_subscription(Image, g("image_topic"), self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, g("camera_info_topic"), self.on_info, qos_profile_sensor_data)
        self.create_subscription(JointState, g("joint_state_topic"), self.on_joints, 10)
        self.cmd_pubs = [self.create_publisher(Float64, topic, 10)
                         for topic in self.command_topics]
        self.dbg_pub = self.create_publisher(Image, "/ibvs/debug_image", 1)
        self.create_timer(self.dt, self.on_timer)
        self.get_logger().info(f"IBVS node up. state={self.state} depth={self.depth} m. "
                               "Waiting for image + joint_states...")

    # ------------------------------------------------------------------ helpers
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def fresh_det(self):
        return self.det is not None and (self.now() - self.det_time) < self.lost_timeout

    # ---------------------------------------------------------------- callbacks
    def on_info(self, msg):
        if msg.width == 0 or msg.k[0] == 0.0:
            return
        self.cam = Camera.from_camera_info_k(msg.width, msg.height, msg.k)
        if not self.got_info:
            self.got_info = True
            self.get_logger().info(f"Using camera_info: f={self.cam.f_px:.1f}px "
                                   f"c=({self.cam.cx:.1f},{self.cam.cy:.1f}) {msg.width}x{msg.height}")

    def on_joints(self, msg):
        try:
            self.q = np.array([msg.position[msg.name.index(n)] for n in self.joint_names], float)
        except ValueError:
            self.get_logger().warn(f"joint_states missing one of {self.joint_names}; has {list(msg.name)}",
                                   throttle_duration_sec=5.0)

    def on_image(self, msg):
        img = image_msg_to_bgr(msg)
        if img is None:
            if not self.warned_enc:
                self.get_logger().error(f"Unsupported image encoding '{msg.encoding}' (need rgb8/bgr8/rgba8/bgra8)")
                self.warned_enc = True
            return
        det = detect_purple(img)
        self.det = det
        if det is not None:
            self.det_time = self.now()
        # annotated debug image
        if self.dbg_pub.get_subscription_count() > 0:
            dbg = img.copy()
            cv2.drawMarker(dbg, (int(self.cam.cx), int(self.cam.cy)), (0, 255, 0), cv2.MARKER_CROSS, 24, 2)
            if det is not None:
                cv2.circle(dbg, (int(det[0]), int(det[1])), 6, (0, 255, 255), 2)
                cv2.line(dbg, (int(self.cam.cx), int(self.cam.cy)), (int(det[0]), int(det[1])), (0, 255, 255), 1)
            self.dbg_pub.publish(bgr_to_image_msg(dbg, msg.header))

    # ------------------------------------------------------------------ output
    def send(self, qdot):
        qdot = np.asarray(qdot, float)
        lo = np.array([self.arm.q_limits[0][0], self.arm.q_limits[1][0]])
        hi = np.array([self.arm.q_limits[0][1], self.arm.q_limits[1][1]])
        if self.q_cmd is None:
            return
        # The URDF has position controllers, not a velocity controller.
        # Integrate the IBVS velocity into bounded position setpoints.
        self.q_cmd = np.clip(self.q_cmd + qdot * self.dt, lo, hi)
        for pub, position in zip(self.cmd_pubs, self.q_cmd):
            msg = Float64()
            msg.data = float(position)
            pub.publish(msg)

    # -------------------------------------------------------------- main loop
    def on_timer(self):
        if self.q is None:
            return
        if self.q_cmd is None:
            self.q_cmd = self.q.copy()
        if not self.get_parameter("enabled").value:
            self.send(np.zeros(2))
            return
        t = self.now()

        if self.state == CAL_WAIT:
            self.send(np.zeros(2))
            if self.fresh_det():
                self.cal = dict(q0=self.q.copy(), p0=np.array(self.det[:2]), t0=t)
                self.get_logger().info("Calibrating mount yaw: jogging joint 1 slightly...")
                self.state = CAL_JOG
            else:
                self.get_logger().warn("Calibration waiting: purple circle not visible", throttle_duration_sec=2.0)

        elif self.state == CAL_JOG:
            jog = float(self.get_parameter("jog_speed").value)
            self.send(np.array([jog, 0.0]))
            if t - self.cal["t0"] > float(self.get_parameter("jog_time_s").value):
                self.cal["t0"] = t
                self.state = CAL_SETTLE

        elif self.state == CAL_SETTLE:
            self.send(np.zeros(2))
            if t - self.cal["t0"] > float(self.get_parameter("settle_time_s").value):
                if not (self.fresh_det() and self.det_time > self.cal["t0"]):
                    self.get_logger().error("Calibration failed: circle left the view during the jog. "
                                            "Move the circle nearer the image centre and retry. Using mount_yaw_deg as given.")
                    self.state = RUN
                    return
                dq = self.q - self.cal["q0"]
                dp = np.array(self.det[:2]) - self.cal["p0"]
                if np.linalg.norm(dq) < 0.01 or np.linalg.norm(dp) < 5.0:
                    self.get_logger().error(f"Calibration failed: not enough motion (|dq|={np.linalg.norm(dq):.3f} rad, "
                                            f"|dp|={np.linalg.norm(dp):.1f}px). Is the arm responding to commands?")
                    self.state = RUN
                    return
                yaw, res, conf = pick_mount_yaw(self.cal["q0"], dq, dp, self.cal["p0"], self.depth, self.arm, self.cam)
                self.arm.mount_yaw = yaw
                self.get_logger().info(f"Calibration: mount_yaw = {np.degrees(yaw):.0f} deg "
                                       f"(confidence x{conf:.1f}). Put mount_yaw_deg:={np.degrees(yaw):.0f} in your params file.")
                if conf < 2.0:
                    self.get_logger().warn("Low calibration confidence -- check camera orientation / depth_m / hfov.")
                self.state = RUN

        elif self.state == RUN:
            if not self.fresh_det():
                self.send(np.zeros(2))
                self.get_logger().warn("No purple circle in view -- holding still", throttle_duration_sec=2.0)
                return
            u, v, area = self.det
            qdot, e, done = ibvs_qdot(self.q, np.array([u, v]), self.depth, self.arm, self.cam, **self.ctrl)
            self.send(qdot)
            if done and not self.done_logged:
                self.get_logger().info(f"Centred over circle (error {np.linalg.norm(e):.1f}px). q={np.round(self.q, 3)}")
                self.done_logged = True
            elif not done:
                self.done_logged = False
                self.get_logger().info(f"err=({e[0]:.0f},{e[1]:.0f})px qdot={np.round(qdot, 3)}", throttle_duration_sec=1.0)


def main():
    rclpy.init()
    node = IBVSNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.send(np.zeros(2))     # stop the arm on exit
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
