#!/usr/bin/env python3
"""S7 config freeze (as RoboForge's config/rag.frozen; user 2026-12-22).

  write --user-ok "<decision text>"   -> config/s7.frozen (only after the user's OK: the flag is required)
  check                                -> exit 0 if the tree matches the freeze, else exit 1 with the reasons

The freeze lists sha256 of every config, world, model tree, run script and the two git-ignored weight files (hashes
only, the files are never committed), plus the code commit, the Docker image id and the forced held-out flag set.
`check` refuses on: any hash differs, a frozen file is missing, the git tree is dirty (results/ is git-ignored),
HEAD is not the frozen commit, or the image id differs. Run scripts call it when HELDOUT=true."""
from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FROZEN = Path("config/s7.frozen")
IMAGE = "skyfetch/px4:jazzy-v1.17.0"
FILES = ["config/flags.yaml", "config/mission.yaml", "config/safety.yaml", "config/px4_params.yaml", "config/px4_params_slow_landing.yaml",
         "config/review_poses.json", "sim/worlds/skyfetch_lab.sdf", "sim/worlds/skyfetch_lab_1ms.sdf",
         "scripts/s5c_chain.sh", "scripts/s3_run.sh", "scripts/s5c_hexapod.sh", "scripts/s5c_hexapod.py",
         "scripts/s5a_grasp.py", "models/detector/det_v32_s.onnx", "models/detector/det_v32_s.json",
         "models/policy/terrain_dr2_15M.onnx", "models/policy/terrain_dr2_15M.json"]
TREES = ["sim/models", "skyfetch_core", "third_party", "ros2_ws/src"]
# held-out procedure (design.md §12.20-12.22): forced ON by scripts/s5c_chain.sh
FORCED = ["yolo_detector", "low_obstacle_layer", "door_align_crossing", "surface_clearance_planning",
          "slam_mapping_only", "door_passage_edges", "vision_heading_detections", "yaw_rate_cap",
          "detector_stop_on_return", "explore_until_hexapod_path", "keepout_exact_check",
          "ugv_fetch_chain", "ugv_door_crossing", "ugv_wrist_yaw", "held_check_per_class", "ugv_unknown_blocked",
          "ugv_lidar_stop_guard", "people_input", "held_check_fingers_first", "slow_final_descent", "landing_rate_guard", "wrist_yaw_square", "grip_width_regrasp", "confirm_class_vote", "handoff_own_position", "abort_lands",
          "search_blocked_reason", "put_down_settle", "explore_stall_blacklist"]


def sha(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def tree_sha(root: Path, rel: str) -> str:
    h = hashlib.sha256()
    base = root / rel
    for p in sorted(x for x in base.rglob("*") if x.is_file() and "__pycache__" not in x.parts
                    and x.suffix != ".pyc"):
        h.update(str(p.relative_to(root)).encode() + b"\0" + sha(p).encode() + b"\n")
    return h.hexdigest()


def git(root: Path, *a) -> str:
    return subprocess.run(["git", "-C", str(root), *a], capture_output=True, text=True, check=True).stdout.strip()


def image_id(image: str = IMAGE) -> str:
    r = subprocess.run(["docker", "image", "inspect", image, "--format", "{{.Id}}"], capture_output=True, text=True)
    return r.stdout.strip() if r.returncode == 0 else "MISSING"


def entries(root: Path) -> dict:
    out = {}
    for f in FILES:
        p = root / f
        out[f] = sha(p) if p.exists() else "MISSING"
    for t in TREES:
        out[t + "/"] = tree_sha(root, t) if (root / t).exists() else "MISSING"
    return out


def write(root: Path, decision: str, image: str | None = None) -> Path:
    if git(root, "status", "--porcelain"):
        raise SystemExit("refused: the git tree is dirty (commit first)")
    e = entries(root)
    missing = [k for k, v in e.items() if v == "MISSING"]
    if missing:
        raise SystemExit(f"refused: missing {missing}")
    head = git(root, "rev-parse", "HEAD")
    lines = [f"{v}  {k}" for k, v in e.items()]
    lines += [f"# FROZEN {dt.date.today().isoformat()} for S7. User decision: {decision}",
              f"# commit {head}", f"# image {IMAGE} {image or image_id()}", f"# forced_flags {','.join(FORCED)}"]
    (root / FROZEN).write_text("\n".join(lines) + "\n")
    return root / FROZEN


def check(root: Path, image: str | None = None) -> list[str]:
    f = root / FROZEN
    if not f.exists():
        return ["no freeze file (config/s7.frozen): held-out runs need the user's freeze first"]
    want, meta = {}, {}
    for ln in f.read_text().splitlines():
        if ln.startswith("# "):
            k, _, v = ln[2:].partition(" ")
            meta[k] = v
        elif ln.strip():
            h, _, name = ln.partition("  ")
            want[name] = h
    bad = []
    have = entries(root)
    for k, h in want.items():
        if have.get(k) != h:
            bad.append(f"changed since the freeze: {k}")
    dirty = [ln for ln in git(root, "status", "--porcelain").splitlines() if not ln.endswith(str(FROZEN))]
    if dirty:
        bad.append(f"git tree dirty ({len(dirty)} entries)")
    head = git(root, "rev-parse", "HEAD")
    frozen_commit = meta.get("commit", "")
    if head != frozen_commit and git(root, "diff", "--name-only", frozen_commit, head).splitlines() != [str(FROZEN)]:
        bad.append(f"HEAD {head[:10]} is not the frozen commit {frozen_commit[:10]}")
    img = meta.get("image", " ").split(" ", 1)[1]
    now = image or image_id()
    if now != img:
        bad.append(f"image id differs ({now[:19]} vs frozen {img[:19]})")
    return bad


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    w = sub.add_parser("write")
    w.add_argument("--user-ok", required=True, help="the user's decision text (required: only after the user's OK)")
    sub.add_parser("check")
    a = ap.parse_args(argv)
    if a.cmd == "write":
        print(write(ROOT, a.user_ok))
        return 0
    bad = check(ROOT)
    for b in bad:
        print("FREEZE CHECK FAILED:", b)
    if not bad:
        print("freeze check OK")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
