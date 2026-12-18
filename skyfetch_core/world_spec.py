"""World `skyfetch_lab` layout (docs/design.md §9.1, docs/heldout_mission_format.md §2-§3). Pure Python, no ROS.

Single source for the layout used by the held-out checker now and the world generator later (S3).
"""
from __future__ import annotations

import math

WORLD = "skyfetch_lab"
SIZE = 8.0                                   # inner area x, y in [0, SIZE]
CEILING_M = 2.5
ROOMS = {"A": (0.0, 4.0, 0.0, 4.0), "B": (4.0, 8.0, 0.0, 4.0),     # name: (x0, x1, y0, y1)
         "C": (4.0, 8.0, 4.0, 8.0), "D": (0.0, 4.0, 4.0, 8.0)}
# doors: name -> (axis of the wall line, wall coordinate, span lo, span hi); width 1.0 m, height 2.0 m
DOORS = {"A-B": ("x", 4.0, 1.5, 2.5), "B-C": ("y", 4.0, 5.5, 6.5),
         "C-D": ("x", 4.0, 5.5, 6.5), "D-A": ("y", 4.0, 1.5, 2.5)}
DOOR_ZONE_ACROSS_M = 0.6
DOOR_ZONE_ALONG_M = 0.2
PAD = (1.0, 1.0)
PAD_SIZE_M = 0.6
HOME = (1.0, 3.0)
HOME_RADIUS_M = 0.3

SMALL = {   # pickable: class -> (colours available as models, mass kg)  (gurdy3 models + brain/fetch/catalog.py)
    "can": (("blue", "green", "red", "silver", "yellow"), 0.06),
    "small_box": (("blue", "green", "purple", "red", "yellow"), 0.05),
    "mini_cone": (("blue", "lime", "orange", "pink"), 0.03),
    "mini_extinguisher": (("blue", "dark_green", "red"), 0.08),
    "mini_toolbox": (("blue", "orange", "red", "yellow"), 0.08),
}
LARGE = ("box", "toolbox", "fire_extinguisher", "traffic_cone", "barrel", "chair")   # never pickable
PERSON = "mannequin"


def dist(a: tuple[float, float], b: tuple[float, float]) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def room_of(x: float, y: float) -> str | None:
    for name, (x0, x1, y0, y1) in ROOMS.items():
        if x0 < x < x1 and y0 < y < y1:
            return name
    return None


def wall_clearance(x: float, y: float) -> float:
    """Distance from (x, y) to the nearest wall centre line of its room (negative / 0 outside every room)."""
    r = room_of(x, y)
    if r is None:
        return 0.0
    x0, x1, y0, y1 = ROOMS[r]
    return min(x - x0, x1 - x, y - y0, y1 - y)


def door_zone(name: str) -> tuple[float, float, float, float]:
    axis, c, lo, hi = DOORS[name]
    a, s = DOOR_ZONE_ACROSS_M, DOOR_ZONE_ALONG_M
    if axis == "x":
        return (c - a, c + a, lo - s, hi + s)
    return (lo - s, hi + s, c - a, c + a)


def in_door_zone(x: float, y: float) -> bool:
    return any(x0 <= x <= x1 and y0 <= y <= y1 for x0, x1, y0, y1 in map(door_zone, DOORS))


def door_centre(name: str) -> tuple[float, float]:
    axis, c, lo, hi = DOORS[name]
    m = (lo + hi) / 2
    return (c, m) if axis == "x" else (m, c)
