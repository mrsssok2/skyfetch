# S3 explore run 5: SLAM diagnostic run (2026-12-20)

**Kind of evidence:** GAZEBO + PX4 SITL v1.17.0, headless, 4 ms physics, drone only, under the GPU lock.
**n = 1 run** (`results/s3/explore_20261220T190517`, code `4263e5a` = run 4's flight code + recording).
- Flags ON for the run only: `door_align_crossing`, `surface_clearance_planning`.
- slam_toolbox `debug_logging` on.
- Recording: map→uav/odom every 0.5 s and the 0.05 m map every 10 s, in `explore.json` → `slam_diag`.

**Correction (2026-12-20, INC-2026-12-20-15):** "mission complete" below is wrong for the search. The mission REPORTED NOT_FOUND, but the search was incomplete: room C 63.5 % known, 16 frontier cells left inside the geofence. With the INC-15 fix this would be SEARCH_INCOMPLETE.

**Outcome:** flight complete (the search was not: see the correction). Explore, NOT_FOUND, return, then landed and disarmed **0.034 m from the pad** (PX4 landing detected at 204.3 s). No safety violation, 0 contacts (probe 0 → 979). Map again corrupted (670 false occupied cells), room C 63.5 %.

## SLAM cause: CONFIRMED wrong match (INC-2026-12-20-12)
The odometry is exact (PX4 EV = simulator ground truth), so map→uav/odom should stay at zero. The measurements:

| Sim t (s) | map→odom x, y (m) | Yaw (deg) | Drone (ground truth) |
|---|---|---|---|
| 44.55 | 0.000, 0.000 | 0.0 | on the pad |
| 67.05 | 0.084, −0.155 | 7.4 | room A (1.44, 0.87) |
| 115.55 | −0.333, 0.189 | −4.3 | room D (2.34, 4.86) |
| 138.1 | 0.492, −0.341 | 4.3 | room C (5.11, 6.16) |
| 155.25 | −0.419, 0.607 | −5.6 | room C (6.04, 5.15) |
| 176.35 | 0.054, −0.116 | 0.8 | room B |
| **177.35** | **−3.974, 0.271** | −2.7 | **room B (5.42, 2.21)** |
| 180.35 – 194.35 | −4.11 … −4.02, ~0 | ±0.5 | returning, landing |

- **A 4.0 m jump = one room width.** It is the only loop-closure solve in `slam.log`: the first Ceres call is at sim ≈ 176.8 s (wall 19:08:27.8, 29.5 s before the result at sim 206.3, RTF 1.0). Loop closure matched room B to the identical room A.
- Before that, scan matching moved the map by up to 0.49 m and 7.4°, back and forth.
- Every scan is drawn at the shifted pose, so walls get smeared and copied: phantom walls.
- Run 4 had the same symptom. It had no recording, so its cause is the same mechanism by symptom only.
- The return still worked here: the jump came at 177 s, when the explorer was done and the way home was already mapped.

## Fix (host only, tests first, NOT flown yet)
- New flag **`slam_mapping_only`** (default OFF). An overlay `uav_slam_mapping_only.yaml` sets `use_scan_matching: false` and `do_loop_closing: false`: slam_toolbox only draws the map at the external-vision pose.
- `s3_run.sh` reads both values back from the running slam_toolbox and does not fly unless both are False.
- **Limit (design.md R14):** the pose comes from the simulator. A real drone would need VIO / visual odometry, and then scan matching / loop closure again, with a guard against the 4 identical rooms.

## Door crossings (ground truth)

| t (s) | Door | Direction | Max off-centre | Min prop–wall gap | Contacts |
|---|---|---|---|---|---|
| 101.35 | D-A | A→D | 0.0128 | 0.1122 | 0 |
| 130.6 | C-D | D→C | 0.0113 | 0.1113 | 0 |
| 162.45 | B-C | C→B | 0.0085 | 0.1130 | 0 |
| 184.75 | A-B | B→A | 0.0292 | 0.0993 | 0 |

- n = 4, all ≤ 0.03 m, all 4 doors crossed. B-C C→B was 0.0085 (INC-11 fix, second flight).
- Door-zone visits without a crossing (exploring next to a door): D-A 0.284 / gap 0.204; B-C 0.223 / 0.236 and 0.231 / 0.226.

**Live-scan door centre vs truth (lateral / along, m):** D-A 0.011 / 0.006, C-D 0.014 / 0.000, B-C 0.007 / 0.000, A-B 0.020 / 0.025. Aligned at 0.036–0.040.

## Prop–wall gap everywhere

| Where | Minimum gap | Position | t |
|---|---|---|---|
| Door zones | 0.099 m | (3.97, 2.02), A-B crossing | 187.35 s |
| Open space | **0.146 m** | (4.58, 7.00), room C | 140.45 s |

- The open-space minimum is 0.004 m under the 0.15 m the new clearance aims at (0.53 − 0.38).
- At 140.45 s the map was shifted by ~0.1–0.4 m (scan matching, see the table), so the plan was made on a shifted map. Not separated further.

## Touchdown (user watch item: > 0.25 m/s → cause from the ulog)
- Measured **0.251 m/s** (ground truth, 87 samples below 0.10 m). PX4's own estimate is 0.251 too.
- **Cause (ulog):** PX4's land task commands `MPC_LAND_SPEED` = 0.250 m/s down to contact.
  - Its velocity controller tracks it with a steady 0.001 m/s error.
  - There is no slow-down near the floor, because `MPC_LAND_CRWL` 0.30 is above the land speed.
  - So 0.251 = the commanded speed + tracking error; not a fault.
- Limit 0.3 m/s unchanged.

## Other measurements (n = 1)

| Measure | Value |
|---|---|
| Map: free known / walls known / false occupied | 85.2 % / 47.4 % / 670 |
| Rooms explored | A 93.4, B 88.4, **C 63.5**, D 95.6 % |
| Floor seen | 91.3 % |
| PX4 vs ground truth, max | 0.086 m |
| RTF | mean 1.000 (0.991–1.034, n = 32) |
| RAM | WSL peak 2244 MB, available min 5697 MB; container peak 751 MiB |
| GPU memory, whole GPU, peak | 738 MiB |

## Open
- **Room C only ~62 % in runs 4 and 5** (run 3, old clearance: 96 %). The cause is not separated: corrupted map vs the stricter open-space clearance. The mapping-only run will tell.
