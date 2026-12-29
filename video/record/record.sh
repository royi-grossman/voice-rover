#!/usr/bin/env bash
# Records one take for the film. Runs inside the simulator container, from the repository root:
#
#   docker compose -f compose.yaml -f compose.gpu.yaml run --rm dev \
#       bash video/record/record.sh video/runs/take1 [variant]
#
# Writes <run>/run.mcap (rosbag), state.jsonl (poses for film_render), report.json and launch.log.
set -eo pipefail
RUN=${1:?usage: record.sh video/runs/<name> [variant]}
VARIANT=${2:-0}
SEED=$((VARIANT + 1)) # the seed the scenario uses for this variant
[ -e "$RUN/run.mcap" ] && { echo "$RUN already holds a recording"; exit 1; }
mkdir -p "$RUN"

colcon build --base-paths src --build-base /colcon/build --install-base /colcon/install \
    --symlink-install >"$RUN/build.log"
source /colcon/install/setup.bash
LAYOUT="$(ros2 pkg prefix --share rover_gazebo)/config/warehouse.yaml"

PIDS=()
finish() {
    # In reverse order: the recorders close their files before the simulation goes away.
    for ((i = ${#PIDS[@]} - 1; i >= 0; i--)); do
        kill -INT -- "-${PIDS[i]}" 2>/dev/null || true
        sleep 3
    done
    wait || true
}
trap finish EXIT
set -m # each background job gets its own process group

ros2 launch rover_bringup rover.launch.py headless:=true ground_truth:=true \
    arm:=true world_quality:=high seed:="$SEED" >"$RUN/launch.log" 2>&1 &
PIDS+=($!)
# PACE=0.6: at most this much of real time, for a computer on which the robot's programs would
# otherwise fall behind the simulation. The film plays in simulated time either way.
if [ -n "${PACE:-}" ]; then
    for ((i = 0; i < 60; i++)); do
        gz service -s /world/warehouse/set_physics --reqtype gz.msgs.Physics \
            --reptype gz.msgs.Boolean --timeout 2000 \
            --req "max_step_size: 0.004, real_time_factor: $PACE" 2>/dev/null |
            grep -q "data: true" && break
        sleep 1
    done
fi
ros2 run rover_gazebo film_record "$LAYOUT" "$RUN/state.jsonl" >"$RUN/film_record.log" 2>&1 &
PIDS+=($!)
ros2 bag record --storage mcap --use-sim-time --output "$RUN/run.mcap" --topics \
    /clock /tf /tf_static /scan /map /map_updates /plan /places /mission/status \
    /voice/audio_in /voice/audio_out /voice/transcript /voice/text_in /voice/command /voice/say \
    /camera/image_raw/compressed /camera/camera_info /detections /odometry/filtered /cmd_vel \
    >"$RUN/bag.log" 2>&1 &
PIDS+=($!)

ros2 run rover_benchmark scenario --attach --input audio --variant "$VARIANT" --out "$RUN"
