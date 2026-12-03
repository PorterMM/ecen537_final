import random
import math
import subprocess
import sys

# Robot dimensions (meters)
L1 = 0.5
L2 = 0.5

# Target placement limits
MIN_RADIUS = 0.15
MAX_RADIUS = L1 + L2 - 0.05
TARGET_Z = 0.005


def random_target(seed=None):

    if seed is not None:
        random.seed(seed)

    # Generate a random position within the workspace
    theta = random.uniform(0, 2 * math.pi)

    r = math.sqrt(random.uniform(
        MIN_RADIUS**2,
        MAX_RADIUS**2
    ))

    x = r * math.cos(theta)
    y = r * math.sin(theta)

    # Gazebo position request
    request = (
        f'name: "purple_target", '
        f'position: {{x: {x}, y: {y}, z: {TARGET_Z}}}, '
        f'orientation: {{w: 1}}'
    )

    # Move the existing target
    command = [
        "gz", "service",
        "-s", "/world/arm_world/set_pose",
        "--reqtype", "gz.msgs.Pose",
        "--reptype", "gz.msgs.Boolean",
        "--timeout", "3000",
        "--req", request
    ]

    result = subprocess.run(
        command,
        capture_output=True,
        text=True
    )

    if result.returncode == 0 and "data: true" in result.stdout:
        print("Target successfully repositioned!")
        if seed is not None:
            print(f"Seed: {seed}")
        print(f"X: {x:.4f} m")
        print(f"Y: {y:.4f} m")
        print(f"Distance from base: {r:.4f} m")
    else:
        print("Failed to move target.", file=sys.stderr)
        print(result.stdout, file=sys.stderr)
        print(result.stderr, file=sys.stderr)
        raise SystemExit(result.returncode or 1)


if __name__ == "__main__":
    seed = int(sys.argv[1]) if len(sys.argv) > 1 else None
    random_target(seed)
