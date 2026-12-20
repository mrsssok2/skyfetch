# S3 steps 3–4: exploration dev run 4 (2026-12-20)

**Kind of evidence:** GAZEBO + PX4 SITL v1.17.0, headless, 4 ms physics, drone only, one container, under the GPU lock.
**n = 1 run** (`results/s3/explore_20261220T184711`, code `589ed0d`). Flags **ON for this run only**: `door_align_crossing`, `surface_clearance_planning`.

**Outcome: STOPPED, mission failed.** Explored 156 s, NOT_FOUND, then RETURN. While crossing A-B home: `no_path_home` at (5.18, 1.94) in room B, landed in place, **4.31 m from the pad** (PX4 detected the landing, disarmed).
- Cause of `no_path_home`: **the SLAM map was corrupted**. Room B holds phantom occupied cells (x 4.4–5.5, y 0.5–3.5, open floor in truth) around the drone. The A-B wall at x 4.0 is only partly mapped (10 of 30 cells).
- With the OLD clearance the same map has no path home either (replayed on the saved snapshot), so the new clearance mask is not the cause of `no_path_home`.
- Why SLAM broke: **NOT found.** The drone's pose was correct throughout (PX4 vs ground truth max 0.040 m), so this is mapping, not flight.
  - Hypothesis (not confirmed): a wrong scan match or loop closure in slam_toolbox. The four rooms and doors are identical, loop search window 8 m, scan matching ON although odometry is ground truth.
  - The signals that would decide it were not saved (map→odom transform over time, maps over time, loop-closure logs). Nothing else in `slam.log` (only queue drops before takeoff / after landing).
  - Yaw rates were not higher than in run 3 (max 3.50 vs 3.35 rad/s; time > 1.5 rad/s 18.8 vs 27.3 s).
- No incident logged (no confirmed root cause).
- No safety violation, 0 wall contacts (positive control after the flight: 0 → 966).

## Door crossings (ground truth)

| t (s) | Door | Direction | Max off-centre | Min prop–wall gap | Contacts | Too tight |
|---|---|---|---|---|---|---|
| 82.1 | D-A | A→D | 0.0141 | 0.1068 | 0 | no |
| 110.6 | C-D | D→C | 0.0160 | 0.1040 | 0 | no |
| 142.3 | B-C | C→B | 0.0283 | 0.0997 | 0 | no |

- n = 3 crossings, 0.014–0.028 m. In run 3 the range was 0.020–0.052 m, plus the 0.093 m yaw-step crossing.
- B-C C→B is the direction that failed in run 3 (INC-11); here it was 0.028 m.
- Door A-B was measured (161 s) but not crossed: the mission landed before.
- Door-zone visits without a crossing (exploring next to a door), as in run 3: D-A from D 0.283 / gap 0.202; B-C from C 0.090 / 0.305 and 0.288 / 0.164.

## Door centre: live scan vs truth

| t (s) | Door | Lateral error | Along error |
|---|---|---|---|
| 76.65 | D-A | 0.007 | 0.000 |
| 105.45 | C-D | 0.003 | 0.026 |
| 138.65 | B-C | 0.018 | 0.000 |
| 160.85 | A-B | 0.013 | 0.025 |

- One plan-time refusal: at 132.5 s, `door_align_failed` "plan: no leg to the approach of door (6.02, 4.03)". The door was closed for that plan only; the next plan (133.95 s) crossed it aligned.

## Prop–wall gap everywhere (user 2026-12-20)

| Where | Minimum gap | Position | t |
|---|---|---|---|
| Door zones | 0.100 m | (6.02, 3.93), during the B-C C→B crossing | 145.0 s |
| **Open space** | **0.183 m** | (5.47, 4.61), room C beside the B-C wall | 127.25 s |

- Run 3 had 0.055 m in open space (old clearance), n = 1 each.
- Open-space minimum 0.183 m vs expected ≥ 0.15 (0.53 − 0.38).

## Other measurements (n = 1)

| Measure | Value |
|---|---|
| Map: free known / walls known / false occupied | 83.3 % / 44.3 % / **744** cells (run 3: 275) |
| Rooms explored | A 92.9, B 83.5, **C 61.3**, D 95.3 % |
| Floor seen | 90.4 % |
| Landing | 4.31 m from the pad (room B, no path home); PX4 landed 169.6 s |
| Touchdown | 0.249 m/s (n = 90 samples below 0.10 m) |
| Descent profile (ground truth, by height) | 1.0–0.5 m: mean 0.205, max 0.315 (start of descent); 0.5–0.25: 0.247 / 0.249; 0.25–0.10: 0.250 / 0.251; < 0.10: max 0.249 m/s |
| PX4 vs ground truth, max | 0.040 m |
| RTF | mean 0.992 (min 0.801, max 1.008, n = 27) |
| RAM | WSL used peak 2252 MB, available min 5689 MB; container peak 773 MiB; gz 539 MB RSS, mission_node 97 MB |
| GPU memory, whole GPU, peak | 705 MiB |

- The 0.315 m/s is at h 0.5–1.0 m at the start of the descent (the PX4 speed overshoot, also seen in run 3 at 0.93 m), not at touchdown.

## Not run / open
- Why the SLAM map broke (above). To decide it, the next run must record the map→odom transform, maps every ~10 s and the slam_toolbox scan/loop-closure decisions.
- Door A-B not crossed; return + pad landing not tested with the new clearance.
- Effect of `surface_clearance_planning` on coverage: room C 61 % is confounded by the broken map (n = 1).
