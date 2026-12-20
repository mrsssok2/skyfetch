# S3 explore run 8 (2026-12-20)

**Kind of evidence:** GAZEBO + PX4 SITL v1.17.0, headless, 4 ms physics, drone only, under the GPU lock.
**n = 1 run** (`results/s3/explore_20261220T210956`, code `7a23423`).
- Flags ON for the run only: `door_align_crossing`, `surface_clearance_planning`, `slam_mapping_only` (slam_toolbox confirmed both off), `door_passage_edges`.
- Pose from the simulator (design.md R14).

**Outcome: mission COMPLETE, no stop rule triggered.**
- Explore, search complete (0 frontier cells inside the geofence, no unreached room), NOT_FOUND (correct: no target in the world), return, landed and disarmed **0.030 m from the pad**.
- PX4 landing detected (279.35 s).
- No safety violation, 0 contacts (probe 0 → 975). No too-tight crossing.

## Door crossings (ground truth)

| t (s) | Door | Direction | Max off-centre | Min prop–wall gap | Contacts |
|---|---|---|---|---|---|
| 103.7 | D-A | A→D | 0.0265 | 0.0974 | 0 |
| 137.0 | D-A | D→A | 0.0286 | 0.0981 | 0 |
| 151.15 | A-B | A→B | 0.0059 | 0.1183 | 0 |
| 183.85 | A-B | B→A | 0.0105 | 0.1172 | 0 |
| 198.15 | D-A | A→D | 0.0178 | 0.1062 | 0 |
| 214.8 | C-D | D→C | 0.0074 | 0.1155 | 0 |
| 245.55 | C-D | C→D | 0.0303 | 0.0899 | 0 |
| 259.95 | D-A | D→A | 0.0233 | 0.0995 | 0 |

- n = 8, **0.0059–0.0303 m** (limit 0.07).
- Every crossing went through its door edge: measured on the live scan, aligned at 0.026–0.039 m. 0 retries, 0 door_align_failed, 0 align timeouts.
- B-C was not crossed (C was reached through C-D).
- Door-zone visits without a crossing (room D next to D-A): 0.284 / gap 0.201 and 0.353 / gap 0.167. These are counted the same way as in runs 3–7; they are not crossings.

## Door centre: live scan vs truth (lateral / along, m)

| t (s) | Door | Lateral | Along |
|---|---|---|---|
| 98.25 | D-A | 0.021 | 0.000 |
| 132.05 | D-A | 0.016 | 0.025 |
| 147.65 | A-B | 0.011 | 0.027 |
| 178.45 | A-B | 0.005 | 0.002 |
| 194.85 | D-A | 0.018 | 0.025 |
| 209.45 | C-D | 0.011 | 0.000 |
| 240.45 | C-D | 0.018 | 0.002 |
| 256.45 | D-A | 0.027 | 0.025 |

- Lateral 0.005–0.027 m (n = 8).

## Prop–wall gap everywhere

| Where | Minimum gap | Position | t |
|---|---|---|---|
| Door zones | 0.090 m | (4.04, 6.03), C-D crossing | 247.8 s |
| Open space | **0.175 m** | (4.6, 1.43), room B | 160.4 s |

- Open space ≥ 0.15 m (0.53 − 0.38).

## Search outcome (INC-15 check)
- `search_complete` at 235.15 s: "no reachable goal", with 0 frontier cells inside the geofence and every room interior camera-seen ≥ 0.90 (the mission's own check).
- Truth-based map coverage per room: A 94.9, B 94.9, C 96.8, D 97.3 %.

## Other measurements (n = 1)

| Measure | Value |
|---|---|
| Map: free known / walls known / false occupied | **96.0 %** / **80.2 %** / 249 cells (best so far) |
| Floor seen | 92.4 % |
| SLAM map→odom | 0.000 m / 0.0° (453 samples) |
| PX4 vs ground truth, max | 0.058 m |
| Touchdown | 0.250 m/s |
| Descent profile (ground truth, by height) | 0.5–0.25 m: max 0.251; 0.25–0.10 m: max 0.251; < 0.10 m: max 0.250 m/s |
| RTF | mean 1.000 (0.993–1.008, n = 46) |
| RAM | WSL peak 2371 MB, available min 5570 MB; container peak 830 MiB; gz 557 MB, mission_node 104 MB |
| GPU memory, whole GPU, peak | 1060 MiB |
| Mission time | sim 226.8 s from takeoff to the end of the result (wall 231 s) |

- Touchdown is not > 0.25, so no new ulog check is needed (cause known: `MPC_LAND_SPEED`).

## Not run / open
- n = 1: one clean run, not a rate.
- Not measured or logged: the INC-14 start escape. The node does not log escapes, so whether one happened is unknown.
- Not crossed: B-C, in either direction, with door edges.
- Not run: SEARCH_INCOMPLETE in Gazebo.
- The pose comes from the simulator (R14).
- The camera "floor seen" is geometric; YOLO is NOT used in S3.
