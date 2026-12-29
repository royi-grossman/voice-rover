#!/usr/bin/env bash
# Films the other runs that the edit quotes. Runs inside the simulator container, from the
# repository root, after a colcon build:
#
#   docker compose -f compose.yaml -f compose.gpu.yaml run --rm dev \
#       bash video/record/extras.sh video/runs/take1 [delivery|follow|fleet ...]
#
# Each lands in <run>/extra/<name>/: clip.mp4, clip.json (its moments), perhaps sound.wav.
#   delivery   a spoken order for a box, filmed live by one camera (one_take)
#   follow     "follow me" with somebody crossing (follow_check), rendered from its recorded poses
#   fleet      two robots sent into one narrow aisle (fleet_check), rendered from recorded poses
set -eo pipefail
RUN=${1:?usage: extras.sh video/runs/<name> [delivery|follow|fleet ...]}
shift
source /colcon/install/setup.bash
[ $# -gt 0 ] || set -- delivery follow fleet
for name in "$@"; do
    out="$RUN/extra/$name"
    mkdir -p "$out"
    case $name in
        delivery)
            ros2 run rover_benchmark one_take --start -3.2 -6.55 -1.5708 --out "$out" \
                >"$out/console.log" 2>&1
            # The picture without the band of words and clock: the film has its own.
            mv "$out/raw.mp4" "$out/clip.mp4"
            ;;
        follow)
            rm -f "$out/layout.yaml"
            ros2 run rover_benchmark follow_check --walk aisle --seed 1 --arm --out "$out" \
                >"$out/console.log" 2>&1 &
            check=$!
            until [ -s "$out/layout.yaml" ]; do sleep 0.5; done
            sleep 1
            ros2 run rover_gazebo film_record "$out/layout.yaml" "$out/state.jsonl" &
            wait $check
            pkill -INT -f film_record || true
            window=$(python3 video/py/extras.py window "$out")
            # shellcheck disable=SC2086
            ros2 run rover_gazebo film_render "$out/state.jsonl" "$out/film" --arm --cameras chase \
                --layout "$out/layout.yaml" $window
            mv "$out/film/chase.mp4" "$out/clip.mp4"
            ;;
        fleet)
            layout="$(ros2 pkg prefix --share rover_gazebo)/config/warehouse_large.yaml"
            ros2 run rover_gazebo film_record "$layout" "$out/state.jsonl" &
            ros2 run rover_benchmark fleet_check --steps 1 2 3 --quality high --out "$out" \
                >"$out/console.log" 2>&1
            pkill -INT -f film_record || true
            window=$(python3 video/py/extras.py window "$out")
            # shellcheck disable=SC2086
            ros2 run rover_gazebo film_render "$out/state.jsonl" "$out/film" \
                --cameras narrow_aisle --layout "$layout" $window
            mv "$out/film/narrow_aisle.mp4" "$out/clip.mp4"
            ;;
    esac
    python3 video/py/extras.py describe "$out"
done
