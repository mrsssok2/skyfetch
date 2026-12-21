# S5b: wrist-camera visual servo + top-down grasp, dev runs (2026-12-21) — GATE

**Kind of evidence:** GAZEBO, hexapod + arm only, `skyfetch_lab` at the 1 ms step, wrist RGB-D rendered (container with the GPU), under the GPU lock.
**Run:** `results/s5a/grasp_servo_20261221T102348` (code `7e3d6c1`), n = 5 per object per mode.
- Objects as S5a (user positions), each alone: yellow can (2.8, 2.6), red mini_extinguisher (6.0, 2.9).
- Flags `ugv_topdown_grasp` + `ugv_visual_servo` (both default OFF).

**Method**
- The robot is teleported so the ESTIMATED object position (true + offset) is at our top-down zone. The servo then (gurdy3 `visual_servo` + `object3d` + `low_obstacles`, unchanged copies, driven by `skyfetch_core/servo.py`):
  - moves the arm to the class view pose;
  - takes triggered wrist depth frames, estimates the object, and teleport-steps the body (≤ 6 cm per step, ≤ 3 steps) until aligned;
  - then hands its estimate to the S5a top-down grasp (pre-grasp, descent, −3 N contact grip, 5 cm lift, 5 s hold).
- Mode B: 2 cm offsets (5 directions, as S5a). Mode C: 7 cm offsets (the drone's real error scale).

## Results

| Object | Mode B (2 cm) | Mode C (7 cm) |
|---|---|---|
| yellow can | **5/5 success**, 0 knocked | **5/5 success**, 0 knocked |
| red mini_extinguisher | **5/5 success**, 0 knocked | **5/5 success**, 0 knocked |

| Measure | Can B | Can C | Extinguisher B | Extinguisher C |
|---|---|---|---|---|
| Servo body steps | 0 ×5 | 1, 2, 1, 2, 1 | 0, 1, 0, 0, 0 | 2, 2, 2, 1, 1 |
| Servo result | ALIGNED / ALIGNED_ARM | ALIGNED / ALIGNED_ARM | ALIGNED / ALIGNED_ARM | ALIGNED ×5 |
| **Servo estimate vs truth** (max) | **3.7 mm** | **3.8 mm** | **4.0 mm** | **4.2 mm** |
| Servo time (sim) | 0.2 s | 2.3–4.6 s | 0.2–2.3 s | 2.3–4.9 s |

- Lift 4.42–4.77 cm, hold sink ≤ 0.01 cm.
- Fingers at 0.033 m (can) / 0.025 m (extinguisher): the object is between them.

**Compared with S5a, without the servo, same objects / positions / offsets:**
- mode B: can 1/5, extinguisher 0/5;
- now 10/10 (B) and 10/10 (C).

**Other measures**

| Measure | Value |
|---|---|
| RTF | 0.386 (1 ms + wrist camera) |
| RAM | WSL peak 2493 MB, available min 5449 MB; container peak 604 MiB |
| Wall time | 1418 s for 20 tries |
| Spawn fold | SUCCEEDED |

**Runs not counted:** smoke run (`N=1`, B and C: 4/4 success, servo estimate errors 2.9–3.9 mm).

## Changes from gurdy3 (all in `skyfetch_core/servo.py`; the copies are byte-identical, tested)
- **Grasp-zone targets:** ours (top-down, can 0.2525 / extinguisher 0.2225 m behind base_link) instead of gurdy3's side-grasp zones (0.35 m).
- **View poses** per class, searched on synthetic wrist frames:
  - can [0, 2.15, −2.05, −1.2, 0], extinguisher [0, 2.25, −2.2, −1.2, 0];
  - object detected at the zone ± 7 cm, fully in view within ± 2 cm, 0.05 rad inside every joint limit;
  - gurdy3's `servo_view` cut the extinguisher, and `servo_view_far` missed it.

## Not run / limits
- **Not run:**
  - body steps are TELEPORTS, not walking (walking RTF < 0.5, design.md §12.6);
  - the whole fetch chain (drone estimate → hexapod → servo → grasp → carry home);
  - other classes (small_box, mini_toolbox, mini_cone);
  - distractors near the object;
  - offsets > 7 cm.
- n = 5 per object per mode (dev), not a held-out result.

## Gate (user decision)
- Next per the S5b plan: the full fetch chain, as its own plan.
