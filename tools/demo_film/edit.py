#!/usr/bin/env python3
"""DEMO ONLY: cut the README film from ONE dev chain run recorded with DEMO_FILM=true DEMO_DET_FRAMES=true.
   python3 tools/demo_film/edit.py RUN_DIR OUT_DIR [--speed 2] [--gif-mb 4.0]
Inputs (all from the run itself): drone/film/*.jpg + hexapod/film/*.jpg (render-only follow camera, named by sim time),
drone/film_det/{det_*.jpg, detections.jsonl} (the detector's input frames + its own boxes), drone/explore.json
state_log, hexapod/hexapod.json phases/events, chain_report.json. Labels come from these logs, nothing is invented.
Outputs: demo_film.mp4 (h264), demo_film.gif (< --gif-mb, else exit 3), stills still_{takeoff,yolo,grasp,carry}.jpg,
film_manifest.json (what went in). Needs Pillow, ffmpeg, gifsicle."""
import argparse
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from skyfetch_core import film as F  # noqa: E402

FPS = 15


def frames(d: Path):
    fs = sorted(d.glob("*.jpg"), key=lambda p: F.stamp_of(p.name))
    return fs, [F.stamp_of(p.name) for p in fs]


def segment(files, stamps, t0, t1, speed):
    """Output-frame sim times from t0 to t1 at `speed`, each with the newest recorded frame <= t."""
    out, t = [], t0
    while t <= t1:
        i = F.frame_index(stamps, t)
        if i is not None:
            out.append((t, files[i]))
        t += speed / FPS
    return out


DEV_SUITES = ("s5c_dev_v1",)      # the film is cut from DEV runs only, never a held-out / regression suite (user)


def check_dev(run: Path) -> None:
    import yaml
    suite = yaml.safe_load((run / "scenario.yaml").read_text()).get("suite")
    if suite not in DEV_SUITES or "heldout" in str(run.resolve()):
        raise SystemExit(f"refused: suite {suite!r} is not a dev suite {DEV_SUITES}")


def plan(run: Path, speed: float):
    """Drone + hexapod segments [(sim t, frame file)] and the two timelines. Raises if a needed log is missing."""
    check_dev(run)
    ex = json.loads((run / "drone/explore.json").read_text())
    hx = json.loads((run / "hexapod/hexapod.json").read_text())
    dtl, htl = F.drone_timeline(ex), F.hexapod_timeline(hx)
    if not dtl or not htl:
        raise SystemExit("no phase timeline in the run logs")
    dfiles, dst = frames(run / "drone/film")
    hfiles, hst = frames(run / "hexapod/film")
    if not dfiles or not hfiles:
        raise SystemExit("no film frames (run not recorded with DEMO_FILM=true?)")
    take = next(t for t, l in dtl if "take-off" in l)
    landed = ex.get("px4_landed_at") or dtl[-1][0]
    d0, d1 = max(take - 2.0, dst[0]), min(landed + 3.0, dst[-1])
    h0, h1 = max(htl[0][0] - 2.0, hst[0]), min(htl[-1][0] + 3.0, hst[-1])
    return ex, hx, dtl, htl, segment(dfiles, dst, d0, d1, speed), segment(hfiles, hst, h0, h1, speed)


def asked(run: Path) -> dict:
    """The mission's ask (class, color) from the run's scenario.yaml (a DEV scenario)."""
    import yaml
    return yaml.safe_load((run / "scenario.yaml").read_text())["scenarios"][0]["ask"]


def det_at(dets, stamps, t, max_age=1.0):
    i = F.frame_index(stamps, t)
    if i is None or t - dets[i]["t"] > max_age:
        return None
    return dets[i]


def render(run: Path, out: Path, speed: float):
    from PIL import Image
    ex, hx, dtl, htl, dseg, hseg = plan(run, speed)
    ddir = run / "drone/film_det"
    dets = F.read_det_log(ddir / "detections.jsonl") if (ddir / "detections.jsonl").exists() else []
    dstamps = [d["t"] for d in dets]
    ask = asked(run)
    chain = (json.loads((run / "chain_report.json").read_text()) if (run / "chain_report.json").exists() else {})
    tmp = Path(tempfile.mkdtemp(prefix="film_", dir=out))
    n, man = 0, {"run": run.name, "speed": speed, "fps": FPS, "drone_frames": len(dseg), "hexapod_frames": len(hseg),
                 "det_frames": len(dets), "stills": {}}
    size = None
    inset_t = []

    def put(img):
        nonlocal n
        img.save(tmp / f"{n:06d}.png")
        n += 1

    for t, f in dseg:
        main = Image.open(f)
        size = main.size
        d = det_at(dets, dstamps, t)
        inset = F.draw_boxes(Image.open(ddir / d["file"]).convert("RGB"), d["boxes"]) if d else None
        if d and d["boxes"]:
            inset_t.append(t)
        put(F.compose(main, F.label_at(dtl, t), t, speed, inset=inset))
    card = F.card(size, ["Phase split (design.md §12.18): the drone has landed.",
                         "The hexapod phase is a NEW Gazebo run at 1 ms physics,",
                         "started from the drone phase's end state."])
    for _ in range(int(2.5 * FPS)):
        put(card)
    for t, f in hseg:
        put(F.compose(Image.open(f), F.label_at(htl, t), t, speed))
    mp4 = out / "demo_film.mp4"
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(FPS), "-i", str(tmp / "%06d.png"),
                    "-c:v", "libx264", "-crf", "23", "-preset", "slow", "-pix_fmt", "yuv420p", str(mp4)], check=True)
    man["mp4_bytes"] = mp4.stat().st_size
    man["stills"] = stills(run, out, ex, hx, dtl, htl, dseg, hseg, dets, dstamps, speed)
    man["chain_result"] = (chain.get("result") or (hx.get("chain") or {}).get("result"))
    man["asked"] = [ask.get("class"), ask.get("color")]
    shutil.rmtree(tmp)
    return mp4, man


def stills(run, out, ex, hx, dtl, htl, dseg, hseg, dets, dstamps, speed):
    """still_takeoff (first take-off moment >= 0.5 m true height, from the trace), still_yolo (the detector frame with the most confident box of the confirmed
    class, upscaled 2x), still_grasp (1 s before the 'grasped' event), still_carry (middle of the carry phase)."""
    from PIL import Image
    res = {}

    def near(seg, t):
        return min(seg, key=lambda p: abs(p[0] - t))

    # the first TAKEOFF trace row with ground-truth height >= 0.5 m (PX4 arms and spins up for ~13 s on the pad first;
    # the follow camera looks down, so an earlier frame shows a drone still on its pad)
    up = [r[0] for r in ex.get("trace") or [] if r[1] == "TAKEOFF" and len(r) > 7 and r[7] >= 0.5]
    i = next(k for k, (_, l) in enumerate(dtl) if "take-off" in l)
    take_t = up[0] if up else ((dtl[i][0] + dtl[i + 1][0]) / 2 if i + 1 < len(dtl) else dtl[i][0] + 3.0)
    t, f = near(dseg, take_t)
    F.compose(Image.open(f), F.label_at(dtl, t), t, speed).save(out / "still_takeoff.jpg", quality=90)
    res["takeoff"] = t
    a = asked(run)
    cand = [(b["score"], d) for d in dets for b in d["boxes"]
            if b["name"] == a.get("class") and (b.get("colour") or None) == (a.get("color") or None)]
    if cand:
        _, d = max(cand, key=lambda c: c[0])
        im = F.draw_boxes(Image.open(run / "drone/film_det" / d["file"]).convert("RGB"), d["boxes"])
        im = im.resize((im.size[0] * 2, im.size[1] * 2), Image.NEAREST)
        F.compose(im, "Drone camera: the detector's own boxes", d["t"], 1.0).save(out / "still_yolo.jpg", quality=92)
        res["yolo"] = d["t"]
    ev = {k: t for t, k, _ in (hx.get("chain") or {}).get("events") or []}
    if "grasped" in ev:
        t, f = near(hseg, ev["grasped"] - 1.0)
        F.compose(Image.open(f), F.label_at(htl, t), t, speed).save(out / "still_grasp.jpg", quality=90)
        res["grasp"] = t
    carry = [(a, b) for (a, la), (b, _) in zip(htl, htl[1:]) if "carrying" in la]
    if carry:
        t, f = near(hseg, (carry[0][0] + carry[0][1]) / 2)
        F.compose(Image.open(f), F.label_at(htl, t), t, speed).save(out / "still_carry.jpg", quality=90)
        res["carry"] = t
    return res


GIF_TRIES = [(480, 8, 80), (440, 7, 100), (400, 6, 120), (360, 5, 140)]   # width, fps, gifsicle lossy


def gif(mp4: Path, out: Path, limit_mb: float, speedup: float = 2.0):
    """GIF from the MP4 at `speedup` more (written on screen in the MP4 already as the film speed; the README caption
    says the GIF adds this). Tries smaller settings until < limit_mb."""
    g = out / "demo_film.gif"
    for w, fps, lossy in GIF_TRIES:
        pal = out / "palette.png"
        vf = f"setpts=PTS/{speedup},fps={fps},scale={w}:-1:flags=lanczos"
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(mp4), "-vf", vf + ",palettegen=max_colors=128:stats_mode=diff",
                        str(pal)], check=True)
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(mp4), "-i", str(pal), "-lavfi",
                        vf + " [x]; [x][1:v] paletteuse=dither=bayer:bayer_scale=4", str(g)], check=True)
        subprocess.run(["gifsicle", "-O3", f"--lossy={lossy}", "-b", str(g)], check=True)
        pal.unlink()
        mb = g.stat().st_size / 1e6
        print(f"gif {w}px {fps} fps lossy {lossy}: {mb:.2f} MB")
        if mb < limit_mb:
            return g, {"width": w, "fps": fps, "lossy": lossy, "mb": round(mb, 2), "extra_speedup": speedup}
    raise SystemExit(3)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("--speed", type=float, default=2.0)
    ap.add_argument("--gif-mb", type=float, default=4.0)
    ap.add_argument("--stills-only", action="store_true", help="only the stills (Pillow, no ffmpeg)")
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    if a.stills_only:
        ex, hx, dtl, htl, dseg, hseg = plan(a.run, a.speed)
        ddir = a.run / "drone/film_det"
        dets = F.read_det_log(ddir / "detections.jsonl") if (ddir / "detections.jsonl").exists() else []
        print(json.dumps(stills(a.run, a.out, ex, hx, dtl, htl, dseg, hseg, dets, [d["t"] for d in dets], a.speed)))
        return
    mp4, man = render(a.run, a.out, a.speed)
    _, man["gif"] = gif(mp4, a.out, a.gif_mb)
    (a.out / "film_manifest.json").write_text(json.dumps(man, indent=1))
    print(json.dumps(man))


if __name__ == "__main__":
    main()
