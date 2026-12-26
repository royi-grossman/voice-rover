# Project page

One static page, no build step and nothing loaded from other hosts. To look at it:

```bash
python3 -m http.server 8000 --directory site   # then http://localhost:8000
```

`python3 -m http.server` cannot jump within a film in every browser; any host for static files can.

The page plays one real run of the simulator. The film was rendered afterwards from the recorded
positions of robot and people (`film_render`). The map beside it is drawn in the browser from what the
robot published during the run, so nothing on that side knows the true positions.

Two runs were recorded, both with `rover_benchmark scenario --variant 0`: the first passed 5 of 6 steps ("go to area A"
misheard), the second, after that was improved, 6 of 6. The page shows the second.

To make it from a new run, inside the development container (`make shell`):

```bash
site/film/record.sh out/film                    # about 15 minutes on 4 cores without a graphics card
python3 site/film/extract.py out/film site/run --start 4.5 --duration 125 --speed 6
ros2 run rover_gazebo film_render out/film/poses.jsonl out/hero --cameras chase --fps 5 --start 4.5 --duration 125
```

A film at six times real speed: `ffmpeg -i out/hero/chase.mp4 -vf "setpts=PTS/6,fps=30,scale=1280:-2"
-an -crf 27 -movflags +faststart site/media/run.mp4`.

`node site/film/check.mjs` opens the page at three widths and fails on errors, and
`node site/film/capture.mjs` films its top for the README. Both need Playwright.

The clip for the README is `docs/images/project-page/go-to-area-c.webp`, made from the captured frames with
`ffmpeg -framerate 12 -i out/film/frames/%05d.png -c:v libwebp_anim -q:v 55 -loop 0`. Say with it: one real run in the
simulator, 6 times real speed, film rendered afterwards from the recorded positions.
