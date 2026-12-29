"""Moments of the extra films, for the edit.

python3 video/py/extras.py window <run>/extra/follow     film_render's --start and --duration
python3 video/py/extras.py describe <run>/extra/<name>   writes clip.json
"""

import json
import subprocess
import sys
from pathlib import Path

FOLLOW_SECONDS = 6.0
FLEET_SECONDS = 30.0  # shown three times as fast
AISLE = {"x": (-5.0, -3.2), "y": (1.5, 8.0)}  # between racks 1 and 2 of the large hall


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


def handover(lines: list[dict]) -> float:
    """Seconds into the recording at which one robot has left the narrow aisle and the other enters."""

    def inside(pose) -> bool:
        return all(low < v < high for v, (low, high) in zip(pose, AISLE.values(), strict=False))

    start, left = lines[0]["t"], {}
    before = {}
    for line in lines:
        now = {n: inside(p) for n, p in line["poses"].items() if n.startswith("rover")}
        for name, is_in in now.items():
            if before.get(name) and not is_in:
                left[name] = line["t"]
            others = [t for n, t in left.items() if n != name]
            if is_in and not before.get(name, True) and others and line["t"] - max(others) < 30:
                return line["t"] - start
        before = now
    raise SystemExit("no robot went into the aisle after the other one had left it")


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
        if folder.name == "fleet":
            start, seconds = handover(lines) - FLEET_SECONDS * 0.75, FLEET_SECONDS
        else:
            start, seconds = crossing(lines) - FOLLOW_SECONDS / 2, FOLLOW_SECONDS
        print(f"--start {start:.2f} --duration {seconds}")
    else:
        (folder / "clip.json").write_text(json.dumps(describe(folder), indent=1) + "\n")


if __name__ == "__main__":
    main()
