import random
import math
import subprocess

# Joint limits in degrees
JOINT1_MIN = -180
JOINT1_MAX = 180

JOINT2_MIN = -180
JOINT2_MAX = 180


def set_joint_angle(joint_name, angle):

    topic = f"/model/two_link_arm/joint/{joint_name}/0/cmd_pos"

    command = [
        "gz", "topic",
        "-t", topic,
        "-m", "gz.msgs.Double",
        "-p", f"data: {angle}"
    ]

    subprocess.run(command, check=True)


def randomize_joints():

    # Generate random joint angles in degrees
    q1_deg = random.uniform(JOINT1_MIN, JOINT1_MAX)
    q2_deg = random.uniform(JOINT2_MIN, JOINT2_MAX)

    # Convert degrees to radians
    q1 = math.radians(q1_deg)
    q2 = math.radians(q2_deg)

    # Send commands to Gazebo
    set_joint_angle("joint1", q1)
    set_joint_angle("joint2", q2)

    print("Random joint commands sent!")
    print(f"Joint 1: {q1_deg:.2f} degrees")
    print(f"Joint 2: {q2_deg:.2f} degrees")


if __name__ == "__main__":
    randomize_joints()