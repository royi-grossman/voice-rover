#!/bin/bash
# Records one real run of the scripted demo for the project page. Run it inside the container, from /ws:
#
#   site/film/record.sh out/film [variant]
#
# <out>/scenario       what the benchmark judged (report.json, launch.log)
# <out>/bag            what the robot itself knew: its map, plans, places, people, words (rosbag2, MCAP)
# <out>/poses.jsonl    where the robot and the people really were, for film_render only
# <out>/graph.txt      the nodes that were running
set -eo pipefail
set -m # background jobs get a process group of their own and do not ignore Ctrl+C
out=${1:?usage: record.sh <out> [variant]}
variant=${2:-0}
mkdir -p "$out"

ros2 bag record --storage mcap --use-sim-time --output "$out/bag" --topics \
    /camera/image_raw/compressed /map /mission/status /people/detections /people/tracks /places \
    /plan /scan /tf /tf_static /voice/audio_in /voice/audio_out /voice/command /voice/say \
    /voice/transcript > "$out/bag.log" 2>&1 &
bag=$!
ros2 run rover_gazebo film_record src/rover_gazebo/config/warehouse.yaml "$out/poses.jsonl" &
poses=$!
(sleep 120; ros2 node list > "$out/graph.txt" 2> /dev/null) &

status=0
ros2 run rover_benchmark scenario --out "$out/scenario" --variant "$variant" --input audio --quality high || status=$?
kill -INT -- "-$bag" "-$poses" || true
wait "$bag" "$poses" || true
exit $status
