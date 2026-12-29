# Demo video

One recorded run in, one film out: 1080p30 H.264 + AAC (-16 LUFS, faststart), a cut under 10 MB, a
poster frame and an SRT file. Nothing on screen is staged, and no time is typed by hand.

## Honesty rules

- All robot footage is one recorded run of the released code. Camera passes are re-rendered from
  its pose log; no pose or obstacle is ever placed by hand.
- Every speed-up shows its factor. Speech is only played in real time shots.
- Console footage is the real console, fed with that run's messages on a controlled clock.
- Numbers on screen come from committed result files (the build refuses otherwise). The stop
  reaction is the run's own measurement.
- A synthetic (dry) run carries a marker in its bag: every frame made from it says PLACEHOLDER.

## Parts

| File | Does |
|---|---|
| `edit.ts` | The edit: shots, sources, in/out moments, speed, captions, labels, result cards |
| `py/extract.py` | Bag and pose log to events, named moments, speech wavs, console feed, robot frames |
| `py/synth.py` | A synthetic run for trying the pipeline |
| `src/timeline.ts` | Moments to frames, sim time, audio and caption timing, SRT |
| `src/console.ts` | Console frames: fake WebSocket, frozen browser clock |
| `src/page/` | Compositor: titles, captions, badges, labels, diagram, results, end card |
| `src/audio.ts` | Voices over an ambient bed synthesised here (no third party music), ducked |
| `src/film.ts` | `make`, `plan`, `stills` |
| `record/record.sh` | Records a take |

## Setup (once)

```bash
cd console && npm ci && npm run build && cd ../video
npm ci && npx playwright install chromium
python -m venv .venv && .venv/Scripts/python -m pip install -r requirements.txt
docker compose build dev          # its ffmpeg is used; or set FILM_FFMPEG
npm test
```

## Dry run

```bash
.venv/Scripts/python py/synth.py runs/dry --stills <folder with P4b-*.png stills>
node src/film.ts stills runs/dry      # contact sheets in build/dry, under a minute
node src/film.ts make runs/dry        # the whole film
```

Without `--stills` the camera panes have nothing to show and the build stops.

## The real film

On an otherwise idle machine. From the repository root (Git Bash: `export MSYS_NO_PATHCONV=1`):

**1. Record** (10 to 20 minutes, mostly exploring):

```bash
docker compose -f compose.yaml -f compose.gpu.yaml run --rm dev \
    bash video/record/record.sh video/runs/take1 0
```

Variant 0 of `rover_benchmark scenario` speaks everything itself: "go to area c" (never seen),
"go to area a" then "stop" on the way, "go to area a", "pause", "carry on", "remember this spot as
the coffee corner", "go back home", "go to the coffee corner". The film uses the first two commands,
the stop and the return home.

Recorded topics: `/clock /tf /tf_static /scan /map /map_updates /plan /places /mission/status
/voice/{audio_in,audio_out,transcript,text_in,command,say} /camera/image_raw/compressed
/camera/camera_info /detections /odometry/filtered /cmd_vel`, plus `state.jsonl` from
`film_record` and the scenario's `report.json`. The scenario runner records none of them itself.

**2. Check the take:**

```bash
video/.venv/Scripts/python video/py/extract.py video/runs/take1
```

It prints the moments found. The film needs `aisle.pass`, `go.*`, `pallet.pass`, `person.pass`,
`stop.*` and `home.*`, and a report with no collision.

**3. Publish the numbers:** copy `video/runs/take1/report.json` to `video/results/run-report.json`
and commit it.

**4. Render the cameras** (about 12 to 20 minutes on the GPU, about 8 passes):

```bash
node video/src/film.ts plan video/runs/take1
GPU=1 bash video/runs/take1/cameras/render.sh
```

The plan renders exactly the frames the edit shows (a sped-up shot at 30/speed frames per simulated
second): chase camera for hook, command, explore, arrive, pallet, person, stop and return. The sign
shot uses the robot's own camera from the bag, with apriltag's detection drawn on it. To use another
camera for a shot (`overview`, `aisle`, `dock`, `sign`), change the pane's `source` in `edit.ts`
and plan again.

**5. Make the film** (about 20 minutes at the default one core; `FILM_CORES=0 FILM_CPUS=4` when
the machine is free):

```bash
node video/src/film.ts stills video/runs/take1   # look at build/take1/sheet-*.jpg first
node video/src/film.ts make video/runs/take1
```

Output: `video/build/take1/voice-rover.mp4`, `voice-rover-small.mp4`, `poster.jpg`, `film.srt`.

## Making the wanted moments likely, without staging

- **Low pallet:** `pallet_1` lies 4 m east of the start, on the way to areas B and C and back home.
  Variant 0 passes there; if `pallet.pass` is missing, the other low obstacles count too.
- **Person crossing:** one walks y = -3.4 between x = -2 and 6, across the southern route to area C.
  Timing is up to chance: check `person.pass`, and record another take if it is missing or weak.
- **Stop on command:** scripted, said once the robot has driven 1.5 m.
- **A visible search:** area C is at the far end from the start, so exploring comes first.

A take is used whole or not at all. Choosing a variant (destinations, voice, seed) or repeating the
take is fine; moving anything by hand or splicing runs is not. Say in the release notes how many
takes were recorded.
