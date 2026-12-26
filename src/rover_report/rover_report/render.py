# ruff: noqa: E501  (the page template)
"""A run as one HTML page that needs nothing else, and one summary picture."""

from __future__ import annotations

import base64
import html
import io
import math

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from rover_report import core

UNKNOWN, FREE, WALL = (20, 26, 34), (52, 66, 82), (214, 224, 236)
PATH, START, END, PERSON = (245, 183, 74), (61, 214, 198), (255, 122, 112), (232, 121, 249)


def map_picture(grid: np.ndarray, resolution: float, origin, run: core.Run, width: int = 1000):
    """The map with the driven path, cut down to what is known. `grid` has row 0 at the bottom."""
    colours = np.full((*grid.shape, 3), UNKNOWN, np.uint8)
    colours[(grid >= 0) & (grid < 50)] = FREE
    colours[grid >= 50] = WALL
    known = np.argwhere(grid >= 0)
    (r0, c0), (r1, c1) = (known.min(0), known.max(0)) if len(known) else ((0, 0), grid.shape)
    cut = colours[r0 : r1 + 1, c0 : c1 + 1][::-1]
    scale = width / cut.shape[1]
    image = Image.fromarray(cut).resize(
        (width, max(1, round(cut.shape[0] * scale))), Image.Resampling.NEAREST
    )
    draw = ImageDraw.Draw(image)

    def at(x: float, y: float) -> tuple[float, float]:
        col = (x - origin[0]) / resolution - c0
        row = (y - origin[1]) / resolution - r0
        return col * scale, image.height - row * scale

    for _, people in run.people[::5]:
        for x, y in people:
            u, v = at(x, y)
            draw.ellipse((u - 3, v - 3, u + 3, v + 3), fill=PERSON)
    path = [at(x, y) for _, x, y in run.poses]
    if len(path) > 1:
        draw.line(path, fill=PATH, width=4, joint="curve")
    for point, colour in zip((path[:1] + path[-1:]), (START, END), strict=False):
        u, v = point
        draw.ellipse((u - 9, v - 9, u + 9, v + 9), fill=colour)
    return image


def chart(series, total: float, width: int = 1000, height: int = 220) -> str:
    """Distance to the nearest person over time, as SVG."""
    left, bottom = 46, 26
    top = max(5.0, math.ceil(max((d for _, d in series), default=0)))
    w, h = width - left - 8, height - bottom - 8
    parts = [f'<svg viewBox="0 0 {width} {height}" role="img" aria-label="Distance to people">']
    for metres in range(0, int(top) + 1, 1 if top <= 8 else 2):
        y = 8 + h * (1 - metres / top)
        parts.append(f'<line x1="{left}" x2="{width - 8}" y1="{y:.1f}" y2="{y:.1f}" class="g"/>')
        parts.append(f'<text x="{left - 8}" y="{y + 4:.1f}" text-anchor="end">{metres} m</text>')
    for share in (0, 0.25, 0.5, 0.75, 1):
        x = left + w * share
        anchor = "end" if share == 1 else "middle"
        parts.append(f'<text x="{x:.0f}" y="{height - 6}" text-anchor="{anchor}">')
        parts.append(f"{total * share:.0f} s</text>")
    for t, d in series:
        x = left + w * (t / total if total else 0)
        y = 8 + h * (1 - min(d, top) / top)
        near = ' class="near"' if d < 1.0 else ""
        parts.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="2.5"{near}/>')
    parts.append("</svg>")
    return "".join(parts)


def _png(image: Image.Image) -> str:
    buffer = io.BytesIO()
    image.save(buffer, "PNG")
    return base64.b64encode(buffer.getvalue()).decode()


def _metres(value) -> str:
    return "no person seen" if value is None else f"{value:.2f} m"


def page(name: str, run: core.Run, picture: Image.Image | None) -> str:
    s = core.summary(run)
    start = run.poses[0][0] if run.poses else 0.0
    cells = [
        ("Length", f"{s['seconds']:.0f} s"),
        ("Driven", f"{s['metres']:.1f} m"),
        ("Driving", f"{s['driving_seconds']:.0f} s"),
        ("Closest to a person", _metres(s["closest"])),
        ("Closest while moving", _metres(s["closest_moving"])),
    ]
    tiles = "".join(f"<div><b>{v}</b><span>{k}</span></div>" for k, v in cells)
    rows = "".join(
        f"<tr><td>{leg.start - start:.0f} s</td><td>{html.escape(', '.join(leg.places)) or 'exploring'}</td>"
        f'<td class="{leg.outcome.replace(" ", "-")}">{leg.outcome}</td>'
        f"<td>{leg.metres:.1f} m</td><td>{leg.end - leg.start:.0f} s</td></tr>"
        for leg in core.legs(run)
    )
    stops = "".join(
        f"<li>at {t - start:.0f} s: "
        + ("did not stand before the recording ended" if r is None else f"stood after {r:.1f} s")
        + "</li>"
        for t, r in core.stop_reactions(run)
    )
    talk = "".join(
        f"<li><span>{t - start:.0f} s</span> {who}: {html.escape(text)}</li>"
        for t, who, text in run.words
    )
    series = [(t - start, d) for t, d in core.gaps(run)]
    shown = (
        f'<img alt="Map with the driven path" src="data:image/png;base64,{_png(picture)}">'
        if picture
        else "<p>The recording holds no map.</p>"
    )
    return f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><title>Run {html.escape(name)}</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
body{{font:14px system-ui,sans-serif;background:#0f1620;color:#d7dee6;max-width:1040px;margin:auto;padding:16px}}
img,svg{{width:100%;border-radius:8px}} svg{{background:#0b1016}} text{{fill:#93a1b0;font-size:12px}}
.g{{stroke:#2a3441}} circle{{fill:#3dd6c6}} circle.near{{fill:#ff7a70}}
.tiles{{display:flex;flex-wrap:wrap;gap:8px}} .tiles div{{background:#151f2b;border-radius:8px;padding:10px 16px}}
.tiles b{{display:block;font-size:20px}} span,.note{{color:#93a1b0}} ul{{list-style:none;padding:0}}
table{{width:100%;border-collapse:collapse}} td,th{{text-align:left;padding:4px;border-bottom:1px solid #2a3441}}
.done{{color:#5ad19a}} .failed{{color:#ff7a70}}
</style></head><body>
<h1>Run {html.escape(name)}</h1>
<p class="note">Simulated robot. Everything here is the robot's own estimate: its position, and people
as it tracked them. Distances are from the robot's centre.</p>
<div class="tiles">{tiles}</div>
<h2>Where it drove</h2>{shown}
<p class="note">Turquoise: start. Red: end. Violet: where it saw people.</p>
<h2>Distance to the nearest person it saw</h2>{chart(series, s["seconds"])}
<h2>What it was doing</h2>
<table><tr><th>Start</th><th>Goal</th><th>Ended</th><th>Driven</th><th>Took</th></tr>{rows}</table>
<h2>Stop while driving</h2><ul>{stops or "<li>Nobody said stop while it drove.</li>"}</ul>
<h2>What was said</h2><ul>{talk}</ul>
</body></html>
"""


def summary_picture(run: core.Run, picture: Image.Image) -> Image.Image:
    """The map with a line of numbers under it, for a README."""
    s = core.summary(run)
    out = Image.new("RGB", (picture.width, picture.height + 56), (15, 22, 32))
    out.paste(picture, (0, 0))
    text = (
        f"{s['metres']:.0f} m in {s['seconds']:.0f} s. Closest to a tracked person while moving: "
        f"{_metres(s['closest_moving'])}. Simulated, the robot's own estimates."
    )
    ImageDraw.Draw(out).text(
        (16, picture.height + 16), text, fill=(215, 222, 230), font=ImageFont.load_default(size=20)
    )
    return out
