,"""
ibvs_core.py -- Image-Based Visual Servoing for a horizontal 2-DoF planar arm
with a downward-looking camera on the end of link 2.

Pure numpy + OpenCV. No ROS, no Toolbox needed, so it can be unit-tested and
reused unchanged in the ROS 2 node.

Geometry / conventions
----------------------
* World: z up. Both joint axes are vertical (+z). Base at the origin.
* Joint angles q = [q1, q2] (rad). Link-2 heading theta = q1 + q2.
* Camera sits at the tip of link 2 (plus an optional offset), `cam_height` m
  above the table, looking straight down.
* Camera (optical) frame: z forward (= world -z), x = image right (+u),
  y = image down (+v).  The camera's x axis points along the link-2 direction
  rotated by `mount_yaw`. With mount_yaw = 0: image-right points along link 2.
* Pixel coordinates: (u, v), origin top-left.

Control law (Corke, Robotic Vision & Control, Eq. 15.9 and 15.14):
    pdot = J_img(p, Z) @ nu            nu = camera spatial velocity (6,)
    nu   = J_cam(q) @ qdot             J_cam is 6x2 (arm Jacobian, camera frame)
    =>   qdot = lambda * pinv(J_img @ J_cam) @ (p_star - p)
Here J_img @ J_cam is 2x2 (one point feature, two joints).
"""

from dataclasses import dataclass, field
import numpy as np
import cv2


# --------------------------------------------------------------------------
# Parameters
# --------------------------------------------------------------------------
@dataclass
class Camera:
    """Pinhole camera with square pixels. f_px = focal length in pixels."""
    width: int = 640
    height: int = 480
    f_px: float = 337.0
    cx: float = 320.0
    cy: float = 240.0

    @staticmethod
    def from_hfov(width, height, hfov_deg):
        """Build intrinsics from a Gazebo-style horizontal field of view."""
        f = (width / 2.0) / np.tan(np.radians(hfov_deg) / 2.0)
        return Camera(width, height, f, width / 2.0, height / 2.0)

    @staticmethod
    def from_camera_info_k(width, height, K):
        """K = sensor_msgs/CameraInfo.k (row-major 3x3, length 9)."""
        return Camera(width, height, float(K[0]), float(K[2]), float(K[5]))


@dataclass
class Arm:
    """Planar 2R arm with a downward camera."""
    l1: float = 0.30            # link lengths [m]
    l2: float = 0.25
    cam_height: float = 0.30    # camera height above the table [m]
    cam_offset: tuple = (0.0, 0.0)  # camera offset from link-2 tip, (forward, left) in link-2 frame [m]
    mount_yaw: float = 0.0      # rotation of camera x-axis relative to link-2 heading [rad]
    q_limits: tuple = ((-np.pi, np.pi), (-2.8, 2.8))  # joint limits [rad]


# --------------------------------------------------------------------------
# Arm kinematics (camera pose and Jacobian)
# --------------------------------------------------------------------------
def camera_position_xy(q, arm: Arm):
    """Horizontal position of the camera in the world."""
    q1, q2 = q
    th = q1 + q2
    e_f = np.array([np.cos(th), np.sin(th)])     # link-2 forward
    e_l = np.array([-np.sin(th), np.cos(th)])    # link-2 left
    return (arm.l1 * np.array([np.cos(q1), np.sin(q1)])
            + arm.l2 * e_f
            + arm.cam_offset[0] * e_f
            + arm.cam_offset[1] * e_l)


def camera_rotation(q, arm: Arm):
    """R_wc: columns are the camera x (right), y (down), z (forward=down) axes in world."""
    ang = q[0] + q[1] + arm.mount_yaw
    c, s = np.cos(ang), np.sin(ang)
    x_c = np.array([c, s, 0.0])
    y_c = np.array([s, -c, 0.0])
    z_c = np.array([0.0, 0.0, -1.0])
    return np.column_stack([x_c, y_c, z_c])


def arm_jacobian_camera_frame(q, arm: Arm):
    """6x2 Jacobian: qdot -> camera spatial velocity (vx,vy,vz,wx,wy,wz) in the CAMERA frame."""
    q1, q2 = q
    r = camera_position_xy(q, arm)                       # from base
    r1 = arm.l1 * np.array([np.cos(q1), np.sin(q1)])      # elbow position
    # d(pos)/dq_i = z_hat x (r - joint_i position)
    dp1 = np.array([-r[1], r[0]])
    dp2 = np.array([-(r[1] - r1[1]), r[0] - r1[0]])
    J_lin_w = np.zeros((3, 2))
    J_lin_w[0:2, 0] = dp1
    J_lin_w[0:2, 1] = dp2
    J_ang_w = np.zeros((3, 2))
    J_ang_w[2, :] = 1.0                                   # both joints rotate about +z
    R = camera_rotation(q, arm)
    return np.vstack([R.T @ J_lin_w, R.T @ J_ang_w])


# --------------------------------------------------------------------------
# Image Jacobian (Corke Eq. 15.9 -- same as CentralCamera.visjac_p)
# --------------------------------------------------------------------------
def image_jacobian_point(p, Z, cam: Camera):
    """2x6 image Jacobian for a point feature at pixel p=(u,v), depth Z [m]."""
    ub = p[0] - cam.cx
    vb = p[1] - cam.cy
    f = cam.f_px
    return np.array([
        [-f / Z, 0.0, ub / Z, ub * vb / f, -(f * f + ub * ub) / f, vb],
        [0.0, -f / Z, vb / Z, (f * f + vb * vb) / f, -ub * vb / f, -ub],
    ])


# --------------------------------------------------------------------------
# The controller
# --------------------------------------------------------------------------
def ibvs_qdot(q, p, Z, arm: Arm, cam: Camera, p_star=None,
              gain=0.5, damping=20.0, qdot_max=1.0, tol_px=3.0):
    """
    One IBVS step.

    q       : current joint angles (2,)
    p       : current pixel position of the circle centroid (u, v)
    Z       : depth = camera height above the circle's plane [m]
    p_star  : desired pixel (default: image centre => camera directly above circle)
    gain    : lambda [1/s]; start 0.3-0.8
    damping : damped-least-squares term in px/rad (keeps things sane near singularities)
    qdot_max: max |joint speed| [rad/s]; the whole vector is scaled, preserving direction
    tol_px  : deadband; return zeros when pixel error is below this

    returns (qdot (2,), error_px (2,), done (bool))
    """
    if p_star is None:
        p_star = np.array([cam.cx, cam.cy])
    e = np.asarray(p_star, float) - np.asarray(p, float)
    if np.linalg.norm(e) < tol_px:
        return np.zeros(2), e, True

    J = image_jacobian_point(p, Z, cam) @ arm_jacobian_camera_frame(q, arm)   # 2x2
    # Damped least squares: J^T (J J^T + mu^2 I)^-1
    Jinv = J.T @ np.linalg.inv(J @ J.T + damping ** 2 * np.eye(2))
    qdot = gain * Jinv @ e

    m = np.max(np.abs(qdot))
    if m > qdot_max:
        qdot *= qdot_max / m
    return qdot, e, False


def clamp_to_limits(q, arm: Arm):
    return np.array([np.clip(q[0], *arm.q_limits[0]), np.clip(q[1], *arm.q_limits[1])])


# --------------------------------------------------------------------------
# Camera mount-yaw calibration (the #1 source of sign errors)
# --------------------------------------------------------------------------
def pick_mount_yaw(q0, dq, dp, p0, Z, arm: Arm, cam: Camera):
    """
    Given one small jog test -- joints moved by dq (2,) from q0 and the circle
    centroid moved by dp (2,) pixels from p0 -- decide which camera mount yaw
    (0, +90, 180, -90 deg) best explains the observation.

    returns (best_yaw, residuals_px dict, confidence = second_best/best residual)
    """
    J_img = image_jacobian_point(p0, Z, cam)
    res = {}
    for yaw in (0.0, np.pi / 2, np.pi, -np.pi / 2):
        a = Arm(**{**arm.__dict__, "mount_yaw": yaw})
        pred = J_img @ arm_jacobian_camera_frame(q0, a) @ np.asarray(dq, float)
        res[yaw] = float(np.linalg.norm(pred - np.asarray(dp, float)))
    ordered = sorted(res.items(), key=lambda kv: kv[1])
    best, second = ordered[0], ordered[1]
    conf = second[1] / max(best[1], 1e-9)
    return best[0], res, conf


# --------------------------------------------------------------------------
# Purple circle detector (OpenCV)
# --------------------------------------------------------------------------
# OpenCV hue range is 0-179. Pure purple (128,0,128) is hue ~150.
PURPLE_LO = np.array([125, 70, 40])
PURPLE_HI = np.array([165, 255, 255])


def detect_purple(img, lo=PURPLE_LO, hi=PURPLE_HI, min_area_px=80, bgr=True):
    """
    Find the largest purple blob.  img: HxWx3 uint8 (BGR by default, RGB if bgr=False).
    returns (u, v, area_px) or None.
    """
    conv = cv2.COLOR_BGR2HSV if bgr else cv2.COLOR_RGB2HSV
    hsv = cv2.cvtColor(img, conv)
    mask = cv2.inRange(hsv, lo, hi)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return None
    c = max(cnts, key=cv2.contourArea)
    area = cv2.contourArea(c)
    if area < min_area_px:
        return None
    m = cv2.moments(c)
    if m["m00"] <= 0:
        return None
    return m["m10"] / m["m00"], m["m01"] / m["m00"], float(area)
