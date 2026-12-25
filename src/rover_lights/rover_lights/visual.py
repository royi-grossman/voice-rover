"""The request that colours one lamp, as a gz.msgs.Visual."""

from __future__ import annotations


def message(visual, lamp: str, colour: tuple[float, float, float]):
    """Fills `visual`. The lamp is its own link with one visual, addressed by both names."""
    visual.name = f"{lamp}_link_visual"
    visual.parent_name = f"{lamp}_link"
    for part in (visual.material.ambient, visual.material.diffuse, visual.material.emissive):
        part.r, part.g, part.b = colour
        part.a = 1.0
    return visual
