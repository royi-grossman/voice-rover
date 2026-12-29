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
#   fleet      the committed clip of two robots at a narrow aisle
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
            ros2 run rover_benchmark one_take --start -3.1 -6.75 -1.5708 --out "$out" \
                >"$out/console.log" 2>&1
            # The picture without the band of words and clock: the film has its own.
            mv "$out/raw.mp4" "$out/clip.mp4"
            ;;
        follow)
            rm -f "$out/layout.yaml"
            ros2 run rover_benchmark follow_check --walk aisle --seed 1 --out "$out" \
                >"$out/console.log" 2>&1 &
            check=$!
            until [ -s "$out/layout.yaml" ]; do sleep 0.5; done
            sleep 1
            ros2 run rover_gazebo film_record "$out/layout.yaml" "$out/state.jsonl" &
            wait $check
            pkill -INT -f film_record || true
            window=$(python3 video/py/extras.py window "$out")
            # shellcheck disable=SC2086
            ros2 run rover_gazebo film_render "$out/state.jsonl" "$out/film" --cameras chase \
                --layout "$out/layout.yaml" $window
            mv "$out/film/chase.mp4" "$out/clip.mp4"
            ;;
        fleet) cp docs/images/fleet/narrow-aisle.mp4 "$out/clip.mp4" ;;
    esac
    python3 video/py/extras.py describe "$out"
done
