"""DEMO ONLY (flags demo_film, demo_detector_frames; README film, user 2027-01-01). ROS-free parts of the film:
  * follow-camera pose (smoothed target point, fixed view direction from the south, look-at orientation),
  * the phase timeline, read from the run's OWN logs (explore.json state_log, hexapod.json phases/events),
  * the caption / inset composition of one output frame (Pillow).
Nothing here feeds the mission: the camera only renders, the labels come after the run."""
from __future__ import annotations

import bisect
import json
import math
from dataclasses import dataclass
from pathlib import Path

BANNER = "Gazebo + PX4 SITL · dev scenario d1 · not an exam"

# follow camera: above the 2.5 m walls (no ceiling in skyfetch_lab), a fixed direction from the south so the picture
# never spins; steep enough that a robot > ~0.7 m from the camera-side wall stays visible
CAM_HEIGHT_M = 4.2
CAM_BACK_M = 1.4
LOOK_Z_M = 0.3
SMOOTH_TAU_S = 0.7
BOUNDS = (-1.0, 9.0, -2.0, 9.0)          # x0, x1, y0, y1 of the camera position


@dataclass
class Follow:
    """Exponentially smoothed look-at point; pose() gives the camera position + quaternion (x, y, z, w)."""
    x: float | None = None
    y: float | None = None

    def update(self, tx: float, ty: float, dt: float) -> None:
        if self.x is None:
            self.x, self.y = tx, ty
            return
        a = 1.0 - math.exp(-max(dt, 0.0) / SMOOTH_TAU_S)
        self.x += a * (tx - self.x)
        self.y += a * (ty - self.y)

    def pose(self):
        lx, ly = self.x, self.y
        cx = min(max(lx, BOUNDS[0]), BOUNDS[1])
        cy = min(max(ly - CAM_BACK_M, BOUNDS[2]), BOUNDS[3])
        return (cx, cy, CAM_HEIGHT_M), look_at((cx, cy, CAM_HEIGHT_M), (lx, ly, LOOK_Z_M))


def look_at(cam, tgt):
    """Quaternion (x, y, z, w) turning the camera's +x axis from cam towards tgt (roll 0). Pitch > 0 = looking down."""
    dx, dy, dz = tgt[0] - cam[0], tgt[1] - cam[1], tgt[2] - cam[2]
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(-dz, math.hypot(dx, dy))
    cy, sy, cp, sp = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    return (-sy * sp, cy * sp, sy * cp, cy * cp)


def rotate(q, v):
    """v rotated by the unit quaternion q = (x, y, z, w) (used by the tests)."""
    x, y, z, w = q
    tx, ty, tz = 2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])
    return (v[0] + w * tx + y * tz - z * ty, v[1] + w * ty + z * tx - x * tz, v[2] + w * tz + x * ty - y * tx)


# ---- phase timeline from the run's own logs ----------------------------------------------------------------------
DRONE_LABELS = {"TAKEOFF": "Drone: take-off", "EXPLORE_PLAN": "Drone: explore + map (lidar)",
                "EXPLORE_GO": "Drone: explore + map (lidar)", "EXPLORE_LOOK": "Drone: explore + map (lidar)",
                "CONFIRM": "Drone: object seen by YOLO, confirming", "RETURN": "Drone: flying back to the pad",
                "LAND_APPROACH": "Drone: flying back to the pad", "LANDING": "Drone: landing", "DONE": "Drone: landed"}
# design.md §12.19: the approach is TELEPORT steps (set_pose), only the carry home walks for real -> said on screen
HEX_LABELS = {"nav_out": "Hexapod: to the drone's estimate (teleport steps, not walking)",
              "servo": "Hexapod: wrist-camera servo (body steps = teleport)", "grasp": "Hexapod: grasp",
              "carry": "Hexapod: carrying it home (real walking, RL policy)", "held_check": "Hexapod: held check",
              "put_down": "Hexapod: put down"}


def drone_timeline(explore: dict) -> list:
    """[(sim_t, label)] from explore.json state_log (consecutive equal labels merged)."""
    out = []
    for t, s in explore.get("state_log") or []:
        lab = DRONE_LABELS.get(s, f"Drone: {s.lower()}")
        if not out or out[-1][1] != lab:
            out.append((float(t), lab))
    return out


def hexapod_timeline(hexa: dict) -> list:
    """[(sim_t, label)] from hexapod.json: phases carry start_s (added for the film) and sim_s; the result at the end."""
    ch = hexa.get("chain") or {}
    out, end = [], None
    for p in ch.get("phases") or []:
        if "start_s" not in p:
            raise ValueError("hexapod.json phases have no start_s (run recorded before the film change)")
        out.append((float(p["start_s"]), HEX_LABELS.get(p["phase"], f"Hexapod: {p['phase']}")))
        end = float(p["start_s"]) + float(p["sim_s"])
    if end is not None and ch.get("result"):
        out.append((end, f"Hexapod: {ch['result']}"))
    return out


def label_at(timeline: list, t: float) -> str | None:
    i = bisect.bisect_right([a for a, _ in timeline], t) - 1
    return timeline[i][1] if i >= 0 else None


def frame_index(stamps: list, t: float) -> int | None:
    """Index of the newest frame with stamp <= t (stamps sorted), None before the first."""
    i = bisect.bisect_right(stamps, t) - 1
    return i if i >= 0 else None


def read_det_log(path: Path) -> list:
    """demo_detector_frames jsonl -> [{t, file, boxes}] sorted by t."""
    rows = [json.loads(l) for l in Path(path).read_text().splitlines() if l.strip()]
    return sorted(rows, key=lambda r: r["t"])


def stamp_of(name: str) -> float:
    """film frame file name '<sim seconds>.jpg' -> sim seconds."""
    return float(Path(name).stem)


# ---- composition ------------------------------------------------------------------------------------------------
def _font(size: int):
    from PIL import ImageFont
    for p in ("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"):
        if Path(p).exists():
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def draw_boxes(img, boxes: list):
    """The detector's own boxes on its 320x240 input frame (x1, y1, x2, y2 in its pixels)."""
    from PIL import ImageDraw
    d = ImageDraw.Draw(img)
    f = _font(11)
    for b in boxes:
        x1, y1, x2, y2 = b["box"]
        d.rectangle([x1, y1, x2, y2], outline=(255, 230, 0), width=2)
        txt = f"{b['name']}{' ' + b['colour'] if b.get('colour') else ''} {b['score']:.2f}"
        d.rectangle([x1, max(0, y1 - 13), x1 + 7 * len(txt), y1], fill=(0, 0, 0))
        d.text((x1 + 2, max(0, y1 - 13)), txt, fill=(255, 230, 0), font=f)
    return img


def compose(main, phase: str | None, sim_t: float, speed: float, inset=None, inset_note: str | None = None,
            extra: str | None = None):
    """One output frame: main render + top banner + phase + sim time / speed + optional drone-camera inset."""
    from PIL import ImageDraw
    img = main.convert("RGB").copy()
    W, H = img.size
    d = ImageDraw.Draw(img, "RGBA")
    fb, fs = _font(max(14, H // 36)), _font(max(12, H // 48))
    d.rectangle([0, 0, W, H // 14], fill=(0, 0, 0, 170))
    d.text((12, 6), BANNER, fill=(255, 255, 255), font=fs)
    tt = f"sim t {sim_t:6.1f} s · {speed:g}x"
    d.text((W - 12 - fs.getlength(tt), 6), tt, fill=(255, 255, 255), font=fs)
    if phase:
        d.rectangle([0, H - H // 11, W, H], fill=(0, 0, 0, 170))
        d.text((12, H - H // 11 + 8), phase, fill=(255, 255, 255), font=fb)
    if extra:
        d.text((W - 12 - fs.getlength(extra), H - H // 11 + 10), extra, fill=(220, 220, 220), font=fs)
    if inset is not None:
        iw = W // 4
        ih = int(inset.size[1] * iw / inset.size[0])
        x0, y0 = W - iw - 12, H // 14 + 10
        img.paste(inset.convert("RGB").resize((iw, ih)), (x0, y0))
        d.rectangle([x0 - 1, y0 - 1, x0 + iw, y0 + ih], outline=(255, 255, 255), width=2)
        d.rectangle([x0, y0 + ih, x0 + iw, y0 + ih + 20], fill=(0, 0, 0, 170))
        d.text((x0 + 4, y0 + ih + 3), inset_note or "drone camera + YOLO boxes", fill=(255, 255, 255), font=_font(12))
    return img


def card(size, lines: list):
    """A plain text card (the phase-split cut)."""
    from PIL import Image, ImageDraw
    img = Image.new("RGB", size, (25, 25, 30))
    d = ImageDraw.Draw(img)
    f = _font(max(16, size[1] // 30))
    y = size[1] // 2 - len(lines) * f.size
    for ln in lines:
        d.text(((size[0] - f.getlength(ln)) / 2, y), ln, fill=(240, 240, 240), font=f)
        y += int(f.size * 1.6)
    return img
