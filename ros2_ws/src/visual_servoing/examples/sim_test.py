"""
Exercise the visual servo controller without Gazebo.

Simulates the planar arm + downward camera + purple circle entirely in Python:
  1. Finite-difference check of the full Jacobian (catches frame/sign bugs)
  2. Mount-yaw calibration picker works for all four 90-degree mounts
  3. Closed loop: render a camera image -> detect purple -> IBVS -> move arm
     (with and without deliberately wrong depth / mount yaw)
  4. Optionally saves a plot with --output

    python3 ros2_ws/src/visual_servoing/examples/sim_test.py
    (after building and sourcing the ROS workspace)
"""
import argparse
from dataclasses import replace

import cv2
import numpy as np
from visual_servoing.ibvs_core import (
    Arm,
    arm_jacobian_camera_frame,
    Camera,
    camera_position_xy,
    camera_rotation,
    clamp_to_limits,
    detect_purple,
    ibvs_qdot,
    image_jacobian_point,
    pick_mount_yaw,
)

CAM = Camera.from_hfov(1280, 720, 87.0)
CIRCLE_R = 0.015
REPO_TARGET = np.array([0.6, 0.4, 0.010])   # top surface of the disk


def project(P_w, q, arm, cam):
    """Ground-truth pinhole projection of a world point -> pixel (u, v), depth."""
    pc = np.append(camera_position_xy(q, arm), arm.cam_height)
    Pc = camera_rotation(q, arm).T @ (np.asarray(P_w, float) - pc)
    return np.array([cam.cx + cam.f_px * Pc[0] / Pc[2],
                     cam.cy + cam.f_px * Pc[1] / Pc[2]]), Pc[2]


def render(P_w, q, arm, cam):
    """Synthetic BGR camera image of a purple disk on a grey table."""
    img = np.full((cam.height, cam.width, 3), 160, np.uint8)
    p, Z = project(P_w, q, arm, cam)
    if Z > 0:
        r = max(1, int(round(cam.f_px * CIRCLE_R / Z)))
        cv2.circle(img, (int(round(p[0])), int(round(p[1]))), r, (128, 0, 128), -1)  # BGR purple
    return img


# ----------------------------------------------------------------------------
def test_jacobian():
    """Compare the analytic Jacobian with finite differences."""
    print('\n[1] Finite-difference Jacobian check')
    worst = 0.0
    rng = np.random.default_rng(0)
    for yaw in (0.0, np.pi / 2, np.pi, -np.pi / 2):
        arm = Arm(mount_yaw=yaw, cam_offset=(0.02, -0.01))
        for _ in range(20):
            q = np.array([rng.uniform(0.2, 1.2), rng.uniform(0.6, 2.0)])
            # place a table point so it lands somewhere in view
            pc = camera_position_xy(q, arm)
            P = np.array([pc[0] + rng.uniform(-.1, .1), pc[1] + rng.uniform(-.1, .1), 0.0])
            p0, Z = project(P, q, arm, CAM)
            J = image_jacobian_point(p0, Z, CAM) @ arm_jacobian_camera_frame(q, arm)
            h = 1e-6
            Jn = np.zeros((2, 2))
            for i in range(2):
                dq = np.zeros(2)
                dq[i] = h
                p_plus = project(P, q + dq, arm, CAM)[0]
                p_minus = project(P, q - dq, arm, CAM)[0]
                Jn[:, i] = (p_plus - p_minus) / (2 * h)
            worst = max(worst, np.max(np.abs(J - Jn)) / np.max(np.abs(Jn)))
    print(f'    worst relative error analytic vs numeric: {worst:.2e}')
    assert worst < 1e-4, 'Jacobian mismatch -- frame/sign bug'
    print('    PASS')


def test_yaw_picker():
    """Check the yaw estimate for the four cardinal mounts."""
    print('\n[2] Mount-yaw calibration picker')
    for true_yaw in (0.0, np.pi / 2, np.pi, -np.pi / 2):
        true_arm = Arm(mount_yaw=true_yaw)
        believed = Arm(mount_yaw=0.0)           # we start not knowing the mount
        q0 = np.array([0.5, 1.2])
        pc = camera_position_xy(q0, true_arm)
        P = np.array([pc[0] + 0.05, pc[1] - 0.04, 0.0])
        p0, Z = project(P, q0, true_arm, CAM)
        dq = np.array([0.08, 0.0])               # the jog the node performs
        p1, _ = project(P, q0 + dq, true_arm, CAM)
        yaw, res, conf = pick_mount_yaw(q0, dq, p1 - p0, p0, Z, believed, CAM)
        ok = abs(np.angle(np.exp(1j * (yaw - true_yaw)))) < 1e-6
        print(f'    true {np.degrees(true_yaw):6.1f} deg -> picked {np.degrees(yaw):6.1f} deg '
              f"(confidence x{conf:.1f}) {'OK' if ok else 'WRONG'}")
        assert ok


def run_closed_loop(
    q0, P, arm_true, arm_model, Z_model, dt=1 / 30, T=12.0, gain=0.5, noise_px=0.0, seed=0
):
    """Simulate controller convergence and return the image and joint histories."""
    rng = np.random.default_rng(seed)
    q = np.array(q0, float)
    log_p, log_q = [], []
    for k in range(int(T / dt)):
        img = render(P, q, arm_true, CAM)
        det = detect_purple(img)
        if det is None:
            return None, np.array(log_p), np.array(log_q), 'lost target'
        p = np.array(det[:2]) + rng.normal(0, noise_px, 2)
        qdot, _, done = ibvs_qdot(q, p, Z_model, arm_model, CAM, gain=gain)
        log_p.append(p)
        log_q.append(q.copy())
        if done:
            break
        q = clamp_to_limits(q + qdot * dt, arm_true)
    # final ground-truth pixel error
    p_final, _ = project(P, q, arm_true, CAM)
    err = np.linalg.norm(p_final - [CAM.cx, CAM.cy])
    return err, np.array(log_p), np.array(log_q), f'{k * dt:.2f}s'


def test_closed_loop():
    """Check centering, calibration error tolerance, and stability outside reach."""
    print('\n[3] Closed loop (image render -> detect -> IBVS -> move)')
    arm = Arm(l1=0.5, l2=0.5, cam_height=0.367)
    Zt = arm.cam_height - REPO_TARGET[2]
    # Start near the inverse-kinematics solution with the target in view.
    starts = [(-0.25, 1.50), (-0.10, 1.55), (-0.25, 1.60)]
    results = []
    for yaw_true in (0.0, np.pi / 2):
        arm_true = replace(arm, mount_yaw=yaw_true)
        for q0 in starts:
            P = REPO_TARGET.copy()
            err, lp, lq, info = run_closed_loop(q0, P, arm_true, arm_true, Zt, noise_px=0.5)
            assert err is not None, f'Yaw {yaw_true}, start {q0}: {info}'
            print(
                f'    yaw={np.degrees(yaw_true):4.0f} start={q0}: '
                f'final error {err:5.2f}px ({info})'
            )
            assert err < 5.0
            results.append((lp, lq))

    print('  -- robustness: 2x or 0.5x modeled depth, or 15 deg of mount yaw error')
    arm_true = arm
    q0 = (-0.18, 1.53)
    P = REPO_TARGET.copy()
    cases = [
        ('Z x2', arm_true, 2 * Zt),
        ('Z x0.5', arm_true, 0.5 * Zt),
        ('yaw +15deg', replace(arm, mount_yaw=np.radians(15)), Zt),
    ]
    for label, model, Zm in cases:
        err, *_, info = run_closed_loop(
            q0, P, arm_true, model, Zm, noise_px=0.5, gain=0.4, T=40.0
        )
        assert err is not None, f'{label}: {info}'
        print(f'    {label:12s}: final error {err:5.2f}px ({info})')
        assert err < 5.0

    print('  -- unreachable circle (beyond arm reach): must stay stable, not diverge')
    q0 = (0.1, 0.1)
    pc = camera_position_xy(q0, arm_true)
    P = np.array([pc[0] * 1.04 / np.linalg.norm(pc),
                  pc[1] * 1.04 / np.linalg.norm(pc), REPO_TARGET[2]])
    err, _, lq, info = run_closed_loop(q0, P, arm_true, arm_true, Zt)
    assert err is not None and err > 3.0, f'Unreachable target: {info}'
    print(f'    final error {err:.1f}px (expected: nonzero), joints finite & within limits: '
          f'{bool(np.all(np.isfinite(lq)))}, final q = {lq[-1].round(3)}')
    assert np.all(np.isfinite(lq)) and abs(lq[-1][1]) < 0.15  # arm stays near full extension

    return results


def save_plot(results, path):
    """Write the controller histories to the requested path."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.5))
    for lp, lq in results:
        ax[0].plot(lp[:, 0], lp[:, 1], lw=1)
        ax[0].plot(lp[0, 0], lp[0, 1], 'o', ms=4)
        ax[1].plot(np.arange(len(lq)) / 30, lq[:, 0], lw=1)
        ax[1].plot(np.arange(len(lq)) / 30, lq[:, 1], '--', lw=1)
    ax[0].plot(CAM.cx, CAM.cy, 'k*', ms=14)
    ax[0].set_xlim(0, CAM.width)
    ax[0].set_ylim(CAM.height, 0)
    ax[0].set_title('Circle centroid in image (start=o, goal=*)')
    ax[0].set_xlabel('u [px]')
    ax[0].set_ylabel('v [px]')
    ax[1].set_title('Joint angles (solid q1, dashed q2)')
    ax[1].set_xlabel('t [s]')
    ax[1].set_ylabel('rad')
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    print(f'\nSaved {path}')


def test_detector():
    """Check the detected centroid and rejection of distracting colors."""
    print('\n[0] Purple detector')
    img = np.full((480, 640, 3), 160, np.uint8)
    cv2.circle(img, (200, 310), 25, (128, 0, 128), -1)
    cv2.circle(img, (500, 100), 40, (0, 0, 200), -1)        # red distractor
    cv2.circle(img, (400, 400), 30, (200, 100, 20), -1)     # blue distractor
    u, v, a = detect_purple(img)
    print(f'    found ({u:.1f}, {v:.1f}) area {a:.0f}  (truth 200, 310)')
    assert abs(u - 200) < 1 and abs(v - 310) < 1
    assert detect_purple(np.full((480, 640, 3), 160, np.uint8)) is None
    print('    PASS (and returns None on empty scene)')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument('--output', help='Optional path for the result plot')
    args = parser.parse_args()
    test_detector()
    test_jacobian()
    test_yaw_picker()
    res = test_closed_loop()
    if args.output:
        save_plot(res, args.output)
    print('\nALL TESTS PASSED')
