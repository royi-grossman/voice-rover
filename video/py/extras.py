"""Moments of the extra films, for the edit.

python3 video/py/extras.py window <run>/extra/follow     film_render's --start and --duration
python3 video/py/extras.py describe <run>/extra/<name>   writes clip.json
"""

import json
import subprocess
import sys
from pathlib import Path

FOLLOW_SECONDS = 6.0


def crossing(lines: list[dict]) -> float:
    """Seconds into the recording at which the passer-by is between the robot and the leader."""
    start = lines[0]["t"]
    best, when = float("inf"), None
    for line in lines:
        poses = line["poses"]
        robot = next((p for n, p in poses.items() if n.startswith("rover")), None)
        leader, other = poses.get("leader"), poses.get("passer_by")
        if not (robot and leader and other):
            continue
        dx, dy = leader[0] - robot[0], leader[1] - robot[1]
        along = ((other[0] - robot[0]) * dx + (other[1] - robot[1]) * dy) / (dx * dx + dy * dy)
        if not 0.05 < along < 0.95:
            continue
        beside = (
            abs((other[0] - robot[0]) * dy - (other[1] - robot[1]) * dx) / (dx**2 + dy**2) ** 0.5
        )
        if beside < best:
            best, when = beside, line["t"] - start
    if when is None or best > 0.3:
        raise SystemExit("nobody crossed between the robot and the person it follows")
    return when


def video(path: Path) -> tuple[float, float]:
    out = subprocess.run(
        ["ffprobe", "-v", "error", "-select_streams", "v", "-show_entries",
         "stream=r_frame_rate,nb_frames", "-of", "json", str(path)],
        check=True, capture_output=True, text=True,
    ).stdout  # fmt: skip
    stream = json.loads(out)["streams"][0]
    top, bottom = stream["r_frame_rate"].split("/")
    fps = int(top) / int(bottom)
    return fps, int(stream["nb_frames"]) / fps


def describe(folder: Path) -> dict:
    fps, seconds = video(folder / "clip.mp4")
    clip = {"fps": fps, "moments": {"start": 0.0, "end": round(seconds, 3)}}
    take = folder / "take.json"
    if take.exists():
        report = json.loads(take.read_text())
        if not report["delivered"] or report["collisions"]:
            raise SystemExit(f"{take}: a failed delivery is not for the film")
        clip["moments"] |= report["moments"]
        clip["words"] = report["words"]
    check = folder / "report.json"
    if check.exists() and not json.loads(check.read_text())["passed"]:
        raise SystemExit(f"{check}: a failed run is not for the film")
    return clip


def main() -> None:
    command, folder = sys.argv[1], Path(sys.argv[2])
    if command == "window":
        lines = [json.loads(line) for line in (folder / "state.jsonl").open()]
        start = crossing(lines) - FOLLOW_SECONDS / 2
        print(f"--start {start:.2f} --duration {FOLLOW_SECONDS}")
    else:
        (folder / "clip.json").write_text(json.dumps(describe(folder), indent=1) + "\n")


if __name__ == "__main__":
    main()
