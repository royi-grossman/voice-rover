#!/bin/bash
# Records two robots at the narrow aisle for the clip. Run it inside the container, from /ws:
#
#   site/film/record_fleet.sh out/fleet_film
#
# <out>/check        what the benchmark judged
# <out>/bag          what the robots published
# <out>/poses.jsonl  where robots and people really were, for film_render only
set -eo pipefail
set -m
out=${1:?usage: record_fleet.sh <out>}
mkdir -p "$out"
robot_topics=()
for robot in robot_1 robot_2; do
    for topic in place_on_map plan mission/status; do robot_topics+=("/$robot/$topic"); done
done
ros2 bag record --storage mcap --use-sim-time --output "$out/bag" --topics "${robot_topics[@]}" \
    /voice/text_in /voice/say > "$out/bag.log" 2>&1 &
bag=$!
ros2 run rover_gazebo film_record src/rover_gazebo/config/warehouse_large.yaml "$out/poses.jsonl" &
poses=$!
status=0
ros2 run rover_benchmark fleet_check --steps 1 2 3 --first robot_1 --out "$out/check" || status=$?
kill -INT -- "-$bag" "-$poses" || true
wait "$bag" "$poses" || true
exit $status
