#!/usr/bin/env bash
set -Eeuo pipefail

# Run repeatable random-target / circular-search / IBVS trials.
usage() {
    echo "Usage: $0 [--headless] [trial_count]" >&2
}

gazebo_args=()
if [[ "${1:-}" == --headless ]]; then
    gazebo_args=('gazebo_options:=-s --headless-rendering' 'show_camera_ray:=false')
    shift
fi
TRIALS="${1:-5}"
if [[ $# -gt 1 || ! "$TRIALS" =~ ^[1-9][0-9]*$ ]]; then
    usage
    exit 2
fi

SEARCH_TIMEOUT_SECONDS="${SEARCH_TIMEOUT_SECONDS:-120}"
if [[ ! "$SEARCH_TIMEOUT_SECONDS" =~ ^[1-9][0-9]*$ ]]; then
    echo "SEARCH_TIMEOUT_SECONDS must be a positive integer." >&2
    exit 2
fi
SENSOR_WAIT_SECONDS="${SENSOR_WAIT_SECONDS:-180}"
TRIAL_HOLD_SECONDS="${TRIAL_HOLD_SECONDS:-0}"
if [[ ! "$TRIAL_HOLD_SECONDS" =~ ^([0-9]+([.][0-9]*)?|[.][0-9]+)$ ]]; then
    echo "TRIAL_HOLD_SECONDS must be a nonnegative number of seconds." >&2
    exit 2
fi

ROS_SETUP="/opt/ros/jazzy/setup.bash"
if [[ ! -f "$ROS_SETUP" ]]; then
    echo "ROS Jazzy is missing. Run ./scripts/dev.sh up and ./scripts/dev.sh shell from the host checkout." >&2
    exit 1
fi
if [[ "${ROS_DISTRO:-jazzy}" != jazzy ]]; then
    echo "This runner requires ROS Jazzy. Open a clean Jazzy shell before running it." >&2
    exit 1
fi

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd -- "$SCRIPT_DIR/../../.." && pwd)"
REPO_ROOT="$(cd -- "$WORKSPACE_ROOT/.." && pwd)"
TARGET_SCRIPT="$SCRIPT_DIR/random_target.py"
WORKSPACE_SETUP="$WORKSPACE_ROOT/install/setup.bash"
if [[ ! -f "$WORKSPACE_SETUP" ]]; then
    echo "Built workspace setup file not found: $WORKSPACE_SETUP" >&2
    printf 'Inside the Jazzy shell, run: cd %q && colcon build --base-paths src --symlink-install\n' "$WORKSPACE_ROOT" >&2
    exit 1
fi

# ROS setup scripts may reference unset variables, so source them with nounset
# temporarily disabled even though the rest of this script uses strict mode.
set +u
source "$ROS_SETUP"
source "$WORKSPACE_SETUP"
set -u
cd "$WORKSPACE_ROOT"

if pgrep -f '(^|[ /])ros2 launch two_link_arm arm_camera\.launch\.py([[:space:]]|$)' >/dev/null ||
    pgrep -f '[/]visual_servoing/ibvs_node([[:space:]]|$)' >/dev/null ||
    [[ "$(timeout 3s gz service -l 2>/dev/null || true)" == *'/world/arm_world/create'* ]]; then
    echo "An arm simulation or servo is already running. Stop it before starting the batch." >&2
    echo "For a Docker demo, exit this shell and run this from the host checkout:" >&2
    echo "./scripts/dev.sh down && ./scripts/dev.sh up && ./scripts/dev.sh shell" >&2
    exit 1
fi

DEPTH_M="${DEPTH_M:-0.357}"
SEED_BASE="${SEED_BASE:-$(date +%s)}"
if [[ ! "$SEED_BASE" =~ ^-?[0-9]+$ ]]; then
    echo "SEED_BASE must be a decimal integer." >&2
    exit 2
fi
if ! servo_prefix="$(ros2 pkg prefix visual_servoing)"; then
    echo "Build visual_servoing with colcon build --base-paths src --symlink-install." >&2
    exit 1
fi
PARAMS_FILE="$servo_prefix/share/visual_servoing/config/ibvs_params.yaml"
SERVO_EXE="$servo_prefix/lib/visual_servoing/ibvs_node"
if [[ ! -f "$PARAMS_FILE" || ! -x "$SERVO_EXE" ]]; then
    echo "Build visual_servoing with colcon build --base-paths src --symlink-install." >&2
    exit 1
fi
RUN_ID="$(date +%Y%m%d_%H%M%S)_$$"
RESULTS_ROOT="${RESULTS_DIR:-$REPO_ROOT/search_results}"
RUN_DIR="$RESULTS_ROOT/$RUN_ID"
mkdir -p "$RUN_DIR"
CSV_FILE="$RUN_DIR/trials.csv"
GAZEBO_LOG="$RUN_DIR/gazebo.log"
GAZEBO_PID=""
NODE_PID=""

cat >"$RUN_DIR/run_info.txt" <<EOF
Started: $(date --iso-8601=seconds)
ROS distribution: $ROS_DISTRO
Trials requested: $TRIALS
Search timeout per trial: ${SEARCH_TIMEOUT_SECONDS} s
Viewing pause after successful centering: ${TRIAL_HOLD_SECONDS} s
Depth estimate: $DEPTH_M m
Neutral pose: joint1 angle equivalent to 0 rad (nearest full turn), joint2=0 rad
Target sampler: random area-uniform in radii 0.15 m to 0.95 m
IBVS parameters: $PARAMS_FILE
EOF

echo "trial,seed,target_x_m,target_y_m,start_camera_x_m,start_camera_y_m,start_distance_m,search_time_to_find_s,found_camera_x_m,found_camera_y_m,distance_at_find_m,time_to_center_s,center_camera_x_m,center_camera_y_m,camera_displacement_m,final_distance_m,final_offset_x_mm,final_offset_y_mm,center_error_px,result,log_file" >"$CSV_FILE"

stop_node() {
    if [[ -z "$NODE_PID" ]]; then
        return
    fi
    kill -TERM "$NODE_PID" 2>/dev/null || true
    for _ in {1..20}; do
        if ! kill -0 "$NODE_PID" 2>/dev/null; then
            break
        fi
        sleep 0.25
    done
    kill -KILL "$NODE_PID" 2>/dev/null || true
    wait "$NODE_PID" 2>/dev/null || true
    NODE_PID=""
}

stop_gazebo_launch() {
    if [[ -z "$GAZEBO_PID" ]]; then
        return
    fi

    # Let ROS launch shut down its children gracefully. If it has already
    # exited or fails to stop them, signal the whole group we created.
    kill -INT "$GAZEBO_PID" 2>/dev/null || true
    for _ in {1..40}; do
        if ! kill -0 "$GAZEBO_PID" 2>/dev/null; then
            break
        fi
        sleep 0.25
    done
    if kill -0 -- "-$GAZEBO_PID" 2>/dev/null; then
        kill -TERM -- "-$GAZEBO_PID" 2>/dev/null || true
        for _ in {1..12}; do
            if ! kill -0 -- "-$GAZEBO_PID" 2>/dev/null; then
                break
            fi
            sleep 0.25
        done
        kill -KILL -- "-$GAZEBO_PID" 2>/dev/null || true
    fi
    wait "$GAZEBO_PID" 2>/dev/null || true
    GAZEBO_PID=""
}

cleanup() {
    stop_node
    stop_gazebo_launch
}
trap cleanup EXIT
trap 'exit 130' INT TERM

echo "Starting Gazebo. Results and logs: $RUN_DIR"
setsid env --default-signal=INT,QUIT ros2 launch two_link_arm arm_camera.launch.py "${gazebo_args[@]}" >"$GAZEBO_LOG" 2>&1 &
GAZEBO_PID=$!

check_joint_feedback() {
    python3 - "$@" <<'PY'
import math
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.wait_for_message import wait_for_message
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64


def wait_for_joints(node, timeout, reset):
    deadline = time.monotonic() + timeout
    publishers = []
    if reset:
        publishers = [
            node.create_publisher(Float64, f'/{name}/position_cmd', 10)
            for name in ('joint1', 'joint2')
        ]
    goal = None
    next_publish = 0.0
    settled = 0
    while (remaining := deadline - time.monotonic()) > 0:
        received, state = wait_for_message(
            JointState, node, '/joint_states', qos_profile=qos_profile_sensor_data,
            time_to_wait=remaining,
        )
        if not received:
            break
        try:
            angles = tuple(state.position[state.name.index(name)] for name in ('joint1', 'joint2'))
        except (ValueError, IndexError):
            settled = 0
            continue
        if not all(map(math.isfinite, angles)):
            settled = 0
            continue
        if not reset:
            return
        if not all(pub.get_subscription_count() for pub in publishers):
            settled = 0
            continue
        if goal is None:
            goal = (math.tau * round(angles[0] / math.tau), 0.0)
            print(f'Reset command in radians: joint1={goal[0]:.9f}, joint2={goal[1]:.9f}')
        if next_publish and max(abs(angle - target) for angle, target in zip(angles, goal)) <= 0.02:
            settled += 1
            if settled == 3:
                print(f'Neutral pose confirmed: joint1={angles[0]:.9f}, joint2={angles[1]:.9f}')
                return
        else:
            settled = 0
        now = time.monotonic()
        if now >= next_publish:
            for pub, target in zip(publishers, goal):
                pub.publish(Float64(data=target))
            next_publish = now + 0.2
    sys.exit('Timed out waiting for valid joint feedback at the requested pose.')


rclpy.init(args=[])
try:
    node = rclpy.create_node('trial_reset_feedback')
    try:
        wait_for_joints(node, float(sys.argv[1]), reset='--reset' in sys.argv[2:])
    finally:
        node.destroy_node()
finally:
    rclpy.try_shutdown()
PY
}

echo "Waiting for joint-state feedback..."
if ! check_joint_feedback 90 >/dev/null; then
    echo "No /joint_states message arrived. Check $GAZEBO_LOG" >&2
    exit 1
fi
echo "Waiting for camera image and calibration data..."
if ! timeout 90s ros2 topic echo /camera/camera_info sensor_msgs/msg/CameraInfo \
    --qos-reliability best_effort --once >/dev/null 2>&1; then
    echo "No /camera/camera_info message arrived. Check $GAZEBO_LOG" >&2
    exit 1
fi
echo "Camera calibration received; waiting for camera images..."
if ! timeout "${SENSOR_WAIT_SECONDS}s" ros2 topic echo /camera/image_raw sensor_msgs/msg/Image \
    --qos-reliability best_effort --once --no-arr >/dev/null 2>&1; then
    echo "No /camera/image_raw message arrived. Check $GAZEBO_LOG" >&2
    exit 1
fi
echo "Camera image received. Starting trials shortly..."

reset_to_neutral() {
    local reset_log="$RUN_DIR/trial_${1}_reset.log"
    if ! check_joint_feedback 30 --reset >"$reset_log" 2>&1; then
        echo "Trial $1: the arm failed to settle at the neutral pose. Check $reset_log." >&2
        return 1
    fi
}

for ((trial = 1; trial <= TRIALS; trial++)); do
    seed="$(python3 -c 'import sys; print(int(sys.argv[1]) + int(sys.argv[2]) - 1)' "$SEED_BASE" "$trial")"
    trial_log="$RUN_DIR/trial_${trial}_ibvs.log"
    target_log="$RUN_DIR/trial_${trial}_target.log"

    echo "Trial $trial/$TRIALS: resetting arm to the neutral physical pose..."
    reset_to_neutral "$trial"

    echo "Trial $trial: randomizing target (seed $seed)..."
    if ! target_output="$(python3 "$TARGET_SCRIPT" "$seed" 2>&1)"; then
        printf '%s\n' "$target_output" | tee "$target_log" >&2
        echo "Target randomization failed; stopping the run." >&2
        exit 1
    fi
    printf '%s\n' "$target_output" | tee "$target_log"
    target_x="$(awk -F: '$1 == "X" {gsub(/[[:space:]m]/, "", $2); print $2}' <<<"$target_output")"
    target_y="$(awk -F: '$1 == "Y" {gsub(/[[:space:]m]/, "", $2); print $2}' <<<"$target_output")"
    if [[ -z "$target_x" || -z "$target_y" ]]; then
        echo "Could not read target coordinates from random_target.py output." >&2
        exit 1
    fi

    echo "Trial $trial: starting circular search and IBVS..."
    : >"$trial_log"
    "$SERVO_EXE" --ros-args \
        --params-file "$PARAMS_FILE" \
        -p "depth_m:=$DEPTH_M" \
        -p search_enabled:=true \
        -p search_elbow_sign:=1 \
        -p enabled:=true >"$trial_log" 2>&1 &
    NODE_PID=$!

    trial_started="$(date +%s)"
    result="timeout"
    while (( $(date +%s) - trial_started < SEARCH_TIMEOUT_SECONDS )); do
        if grep -Fq "TRIAL_EVENT CENTERED" "$trial_log"; then
            result="centered"
            break
        fi
        if grep -Fq "TRIAL_EVENT SEARCH_FAILED" "$trial_log"; then
            result="search_failed"
            break
        fi
        if ! kill -0 "$NODE_PID" 2>/dev/null; then
            result="node_exited"
            break
        fi
        sleep 0.25
    done

    if [[ "$result" == "centered" && "$TRIAL_HOLD_SECONDS" == *[1-9]* ]]; then
        echo "Target centered; holding pose for ${TRIAL_HOLD_SECONDS} s."
        sleep "$TRIAL_HOLD_SECONDS"
    elif [[ "$result" == "node_exited" ]]; then
        echo "IBVS node exited unexpectedly. Last log lines:"
        tail -n 15 "$trial_log"
    fi

    stop_node
    echo "Trial $trial result: $result"

    python3 - "$trial_log" "$target_x" "$target_y" "$result" "$trial" "$seed" "$CSV_FILE" <<'PY'
import csv
import math
import re
import sys

log_path, target_x, target_y, result, trial, seed, csv_path = sys.argv[1:]
target = (float(target_x), float(target_y))
text = open(log_path, encoding="utf-8", errors="replace").read().splitlines()

def event(tag):
    for line in text:
        if f"TRIAL_EVENT {tag}" not in line:
            continue
        stamp = re.search(r"\[[A-Z]+\]\s+\[([0-9]+(?:\.[0-9]+)?)\]", line)
        camera = re.search(r"camera_xy=\[([-+0-9.eE]+),\s*([-+0-9.eE]+)\]", line)
        if stamp is None or camera is None:
            continue
        return {
            "time": float(stamp.group(1)),
            "camera": (float(camera.group(1)), float(camera.group(2))),
            "error_px": (float(re.search(r"error_px=([-+0-9.eE]+)", line).group(1))
                         if re.search(r"error_px=([-+0-9.eE]+)", line) else None),
        }
    return None

started = event("SEARCH_STARTED")
found = event("TARGET_FOUND")
centered = event("CENTERED")

def distance(a, b):
    if a is None or b is None:
        return ""
    return f"{math.hypot(a[0] - b[0], a[1] - b[1]):.6f}"

start_xy = started["camera"] if started else None
found_xy = found["camera"] if found else None
center_xy = centered["camera"] if centered else None
offset_x_mm = (target[0] - center_xy[0]) * 1000.0 if center_xy else None
offset_y_mm = (target[1] - center_xy[1]) * 1000.0 if center_xy else None
row = [
    trial, seed, f"{target[0]:.6f}", f"{target[1]:.6f}",
    f"{start_xy[0]:.6f}" if start_xy else "",
    f"{start_xy[1]:.6f}" if start_xy else "",
    distance(target, start_xy),
    f"{found['time'] - started['time']:.3f}" if found and started else "",
    f"{found_xy[0]:.6f}" if found_xy else "",
    f"{found_xy[1]:.6f}" if found_xy else "",
    distance(target, found_xy),
    f"{centered['time'] - started['time']:.3f}" if centered and started else "",
    f"{center_xy[0]:.6f}" if center_xy else "",
    f"{center_xy[1]:.6f}" if center_xy else "",
    distance(start_xy, center_xy),
    distance(target, center_xy),
    f"{offset_x_mm:.3f}" if offset_x_mm is not None else "",
    f"{offset_y_mm:.3f}" if offset_y_mm is not None else "",
    f"{centered['error_px']:.3f}" if centered and centered["error_px"] is not None else "",
    result,
    log_path,
]
with open(csv_path, "a", newline="", encoding="utf-8") as stream:
    csv.writer(stream).writerow(row)
PY
done

python3 - "$CSV_FILE" "$RUN_DIR/summary.txt" <<'PY'
import csv
import statistics
import sys

csv_path, summary_path = sys.argv[1:]
with open(csv_path, newline="", encoding="utf-8") as stream:
    rows = list(csv.DictReader(stream))
successes = [row for row in rows if row["result"] == "centered"]
find_times = [float(row["search_time_to_find_s"]) for row in successes if row["search_time_to_find_s"]]
center_times = [float(row["time_to_center_s"]) for row in successes if row["time_to_center_s"]]
final_distances = [float(row["final_distance_m"]) for row in successes if row["final_distance_m"]]
initial_distances = [float(row["start_distance_m"]) for row in rows if row["start_distance_m"]]
found_distances = [float(row["distance_at_find_m"]) for row in rows if row["distance_at_find_m"]]
camera_displacement = [float(row["camera_displacement_m"]) for row in successes if row["camera_displacement_m"]]
center_errors = [float(row["center_error_px"]) for row in successes if row["center_error_px"]]
offset_x = [abs(float(row["final_offset_x_mm"])) for row in successes if row["final_offset_x_mm"]]
offset_y = [abs(float(row["final_offset_y_mm"])) for row in successes if row["final_offset_y_mm"]]

lines = [
    f"Trials: {len(rows)}",
    f"Centered successfully: {len(successes)} ({100 * len(successes) / len(rows):.1f}%)" if rows else "Centered successfully: 0",
    f"Mean time to target detection: {statistics.mean(find_times):.3f} s" if find_times else "Mean time to target detection: n/a",
    f"Mean time to center target: {statistics.mean(center_times):.3f} s" if center_times else "Mean time to center target: n/a",
    f"Mean final camera-to-target distance: {statistics.mean(final_distances):.4f} m" if final_distances else "Mean final camera-to-target distance: n/a",
    f"Mean absolute ground-plane X offset: {statistics.mean(offset_x):.2f} mm" if offset_x else "Mean absolute ground-plane X offset: n/a",
    f"Mean absolute ground-plane Y offset: {statistics.mean(offset_y):.2f} mm" if offset_y else "Mean absolute ground-plane Y offset: n/a",
    f"Mean initial camera-to-target distance: {statistics.mean(initial_distances):.4f} m" if initial_distances else "Mean initial camera-to-target distance: n/a",
    f"Mean camera-to-target distance at detection: {statistics.mean(found_distances):.4f} m" if found_distances else "Mean camera-to-target distance at detection: n/a",
    f"Mean camera displacement at centering: {statistics.mean(camera_displacement):.4f} m" if camera_displacement else "Mean camera displacement at centering: n/a",
    f"Mean final image-centering error: {statistics.mean(center_errors):.2f} px" if center_errors else "Mean final image-centering error: n/a",
    f"Median time to target detection: {statistics.median(find_times):.3f} s" if find_times else "Median time to target detection: n/a",
]
with open(summary_path, "w", encoding="utf-8") as stream:
    stream.write("\n".join(lines) + "\n")
print("\n".join(lines))
PY

echo "CSV results: $CSV_FILE"
echo "Summary:     $RUN_DIR/summary.txt"
echo "Full logs:   $RUN_DIR"
