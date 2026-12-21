"""S4 A7 measurement: ground truth per camera frame and scoring of the detector (user-approved S4 plan, 2026-12-21).

visible():   objects whose centre point projects inside the image (4 px margin) within the camera range, with no wall
             cell on the 2D line of sight (truth grid) and no large object (chair, ...) box crossing the 3D sight line.
score_frame(): a detection matches a visible object when its class is right and the object's projected centre lies in
             its box expanded by 25 %; each object once. Unmatched detections are false positives (class confusion
             when the box holds a visible object of another class). Position error = the detection back-projected with
             its depth from the exact camera pose, horizontal distance to the true object position.
summary():   recall per class and distance band, false positives per frame, confusions, colour accuracy, position error.
"""
from __future__ import annotations

import math

from skyfetch_core import grid as G
from skyfetch_core.geocam import POINT_H

LARGE_BOX = {"chair": (0.42, 0.42, 0.925)}         # occluder sizes (sim/models/objects/chair_brown: back top 0.925 m)
LARGE_POINT_H = {"chair": 0.46}                     # seat height: the point we expect the detector box around
BANDS = ((0.5, 1.5), (1.5, 2.5), (2.5, 3.5), (3.5, 4.5))
MARGIN_PX = 4.0


def objects(spec: list) -> list:
    out = []
    for o in spec:
        h = POINT_H.get(o["class"], LARGE_POINT_H.get(o["class"], 0.25))
        out.append(dict(o, h=h, large=o["class"] in LARGE_BOX))
    return out


def _band(d: float) -> str:
    for a, b in BANDS:
        if a <= d < b:
            return f"{a}-{b}"
    return "<0.5" if d < BANDS[0][0] else ">=4.5"


def occluded(cam_xyz, target_xyz, objs, skip=None) -> bool:
    """3D segment camera -> target crosses a large object's box (slab test), other than `skip`."""
    for o in objs:
        if o is skip or o["class"] not in LARGE_BOX:
            continue
        sx, sy, sz = LARGE_BOX[o["class"]]
        lo = (o["x"] - sx / 2, o["y"] - sy / 2, 0.0)
        hi = (o["x"] + sx / 2, o["y"] + sy / 2, sz)
        t0, t1 = 0.0, 1.0
        ok = True
        for k in range(3):
            d = target_xyz[k] - cam_xyz[k]
            if abs(d) < 1e-12:
                if not lo[k] <= cam_xyz[k] <= hi[k]:
                    ok = False
                    break
                continue
            a, b = (lo[k] - cam_xyz[k]) / d, (hi[k] - cam_xyz[k]) / d
            t0, t1 = max(t0, min(a, b)), min(t1, max(a, b))
            if t0 > t1:
                ok = False
                break
        if ok and t1 > 1e-6 and t0 < 1.0 - 1e-6:
            return True
    return False


def visible(cam, objs, body_pos, yaw, truth: G.Grid):
    """[(object, (u, v, depth))] for the frame."""
    occ = [v == G.OCC for v in truth.cells]
    c = cam.mounted(body_pos, yaw)
    out = []
    for o in objs:
        p = (o["x"], o["y"], o["h"])
        pr = cam.project(p, body_pos, yaw)
        if pr is None:
            continue
        u, v, d = pr
        if not (MARGIN_PX <= u < cam.width - MARGIN_PX and MARGIN_PX <= v < cam.height - MARGIN_PX):
            continue
        if not G.line_clear(truth, occ, (c[0], c[1]), (o["x"], o["y"])):
            continue
        if occluded(c, p, objs, skip=o):
            continue
        out.append((o, pr))
    return out


def _inside(box, u, v, grow=0.25):
    x1, y1, x2, y2 = box
    gx, gy = (x2 - x1) * grow / 2, (y2 - y1) * grow / 2
    return x1 - gx <= u <= x2 + gx and y1 - gy <= v <= y2 + gy


def score_frame(cam, objs, vis, dets, body_pos, yaw) -> dict:
    c = cam.mounted(body_pos, yaw)
    used = set()
    hits, misses, confusions = [], [], []
    for o, (u, v, _d) in vis:
        dist = math.hypot(o["x"] - c[0], o["y"] - c[1])
        cand = [i for i, dt in enumerate(dets) if i not in used and dt["name"] == o["class"] and _inside(dt["box"], u, v)]
        if not cand:
            misses.append({"class": o["class"], "dist": round(dist, 3)})
            other = [i for i, dt in enumerate(dets) if i not in used and dt["name"] != o["class"] and _inside(dt["box"], u, v)]
            for i in other[:1]:
                used.add(i)
                confusions.append((o["class"], dets[i]["name"]))
            continue
        i = max(cand, key=lambda k: dets[k]["score"])
        used.add(i)
        dt = dets[i]
        err = None
        if dt.get("depth"):
            p = cam.backproject(dt["u"], dt["v"], dt["depth"], body_pos, yaw)
            err = round(math.hypot(p[0] - o["x"], p[1] - o["y"]), 4)
        hits.append({"class": o["class"], "dist": round(dist, 3),
                     "colour_ok": None if o.get("color") is None else dt.get("colour") == o["color"],
                     "err_xy": err, "score": round(dt["score"], 3)})
    false_pos = [{"name": dets[i]["name"], "score": round(dets[i]["score"], 3)} for i in range(len(dets)) if i not in used]
    return {"hits": hits, "misses": misses, "false_pos": false_pos, "confusions": confusions}


def summary(recs: list) -> dict:
    recall: dict = {}
    for r in recs:
        for h in r["hits"]:
            b = recall.setdefault(h["class"], {}).setdefault(_band(h["dist"]), {"hit": 0, "visible": 0})
            b["hit"] += 1
            b["visible"] += 1
        for m in r["misses"]:
            b = recall.setdefault(m["class"], {}).setdefault(_band(m["dist"]), {"hit": 0, "visible": 0})
            b["visible"] += 1
    errs = sorted(h["err_xy"] for r in recs for h in r["hits"] if h["err_xy"] is not None)
    col = [h["colour_ok"] for r in recs for h in r["hits"] if h["colour_ok"] is not None]
    conf: dict = {}
    for r in recs:
        for a, b in r["confusions"]:
            conf[f"{a}->{b}"] = conf.get(f"{a}->{b}", 0) + 1
    fps = [f["name"] for r in recs for f in r["false_pos"]]
    return {"frames": len(recs), "recall": recall,
            "false_pos_per_frame": round(len(fps) / len(recs), 4) if recs else None,
            "false_pos_by_class": {k: fps.count(k) for k in sorted(set(fps))},
            "confusions": conf, "colour_accuracy": {"ok": sum(col), "n": len(col)},
            "err_xy": {"n": len(errs), "mean": round(sum(errs) / len(errs), 4) if errs else None,
                       "median": errs[len(errs) // 2] if errs else None, "max": errs[-1] if errs else None}}


def viewpoints(objs, truth: G.Grid, cam, dists=(0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5), bearings: int = 8,
               n_random: int = 40, seed: int = 0, z: float = 1.0) -> list:
    """Rig poses {"pos": (x, y, z) of the drone BODY, "yaw", "aim": object index or None, "dist"}: for every object,
    the camera at each horizontal distance and bearing, facing it; plus n_random seeded poses (false positives).
    Valid = body inside 0.3-7.7, >= 0.35 m from walls, >= 0.5 m from any large object; camera inside the same bounds."""
    import random
    from skyfetch_core import world_spec as W

    def ok(x, y):
        if not (0.3 <= x <= 7.7 and 0.3 <= y <= 7.7) or W.dist_to_walls(x, y) < 0.35:
            return False
        return all(math.hypot(x - o["x"], y - o["y"]) >= 0.5 for o in objs if o["class"] in LARGE_BOX)

    out = []
    mx = cam.mount[0]
    for i, o in enumerate(objs):
        for d in dists:
            for k in range(bearings):
                a = 2 * math.pi * k / bearings                        # direction from the object to the camera
                cx, cy = o["x"] + d * math.cos(a), o["y"] + d * math.sin(a)
                yaw = math.atan2(o["y"] - cy, o["x"] - cx)
                bx, by = cx - mx * math.cos(yaw), cy - mx * math.sin(yaw)   # body behind the camera
                if ok(bx, by) and ok(cx, cy):
                    out.append({"pos": (round(bx, 4), round(by, 4), z), "yaw": round(yaw, 6), "aim": i, "dist": d})
    rng = random.Random(seed)
    n = 0
    while n < n_random:
        x, y, yaw = rng.uniform(0.3, 7.7), rng.uniform(0.3, 7.7), rng.uniform(-math.pi, math.pi)
        c = cam.mounted((x, y, z), yaw)
        if ok(x, y) and ok(c[0], c[1]):
            out.append({"pos": (round(x, 4), round(y, 4), z), "yaw": round(yaw, 6), "aim": None, "dist": None})
            n += 1
    # the stored yaw is rounded; recompute the aimed distance exactly from the stored pose
    for v in out:
        if v["aim"] is not None:
            o = objs[v["aim"]]
            c = cam.mounted(v["pos"], v["yaw"])
            v["yaw"] = math.atan2(o["y"] - c[1], o["x"] - c[0])
            c = cam.mounted(v["pos"], v["yaw"])
            v["dist"] = math.hypot(o["x"] - c[0], o["y"] - c[1])
    return out
