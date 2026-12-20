# S3 explore run 6: SLAM mapping-only dev run (2026-12-20)

**Kind of evidence:** GAZEBO + PX4 SITL v1.17.0, headless, 4 ms physics, drone only, under the GPU lock.
**n = 1 run** (`results/s3/explore_20261220T191229`, code `aec42b3`).
- Flags ON for the run only: `door_align_crossing`, `surface_clearance_planning`, **`slam_mapping_only`**.
- slam_toolbox reported `use_scan_matching: False` and `do_loop_closing: False` (read back before takeoff).
- Pose from the simulator (design.md R14).

**Outcome: STOPPED, mission failed, new cause (not SLAM).**
- Takeoff, room A, door A-B crossed A→B (0.0265 m off-centre, 0 contacts), room B explored.
- Then at 118.7 s: `no_path_home` at (5.42, 2.99). Landed in room B, **4.82 m from the pad** (PX4 landing detected, disarmed).
- No safety violation, 0 contacts (probe 0 → 991).

## The SLAM fix works
- map→uav/odom stayed at **0.000 m / 0.000°** for the whole flight (161 samples; 8 failed lookups before SLAM published `map`, last at 48.35 s).
- False occupied cells: **260** (runs 4 / 5: 744 / 670; run 3: 275).
- Walls known 51.8 %, the highest so far.

## Root cause of `no_path_home`: FOUND (not yet fixed, so not yet in the incident log)
**Door throats have no margin in the 0.1 m mission map.**
- **Downsampling:** the mission plans on a 0.1 m grid made from SLAM's 0.05 m map. A 0.1 m cell is occupied if *any* 0.05 m cell inside it is occupied (`occupancy.fill_grid`). That costs up to half a coarse cell at each door jamb.
- **One extra jamb cell:** seen from room B at 109.7 s, one more 0.05 m cell on the A-B jamb face was marked occupied (y 2.45, x 4.025; from the maps saved every 10 s).
- **Exactly at the clearance:** A-B in the 0.1 m map is then free only for y 1.6–2.4 (0.8 m). The occupied cell centres are 0.45 m from the centre line, which equals `wall_clearance_m` 0.45, and the planner blocks ≤ 0.45. The door is closed for planning.
- **Not the new clearance:** the old mask blocks it too, even with unknown cells counted as free. On the final map, doors **A-B and B-C are blocked; C-D and D-A are open**.
- **Consequence:** from room B the explorer reached no frontier (room C 53 %, only seen through the door; D 78 %), the mission finished exploring, and there was no path home.
- **What changed:** before (runs 1–5) the jamb cells moved around with the scan-matching shifts, so doors were sometimes plannable and sometimes not (possibly also run 1's room-D landing, INC-08: not checked). With an exact map the zero margin shows every time a jamb is seen from both sides.

## Door crossings (ground truth)

| t (s) | Door | Direction | Max off-centre | Min prop–wall gap | Contacts |
|---|---|---|---|---|---|
| 96.25 | A-B | A→B | 0.0265 | 0.0942 | 0 |

- Live-scan door centre: lateral 0.028 / along 0.026 m. Aligned at 0.028.

## Prop–wall gap everywhere

| Where | Minimum gap | Position | t |
|---|---|---|---|
| Door zone | 0.094 m | (4.04, 2.03), the A-B crossing | 98.8 s |
| Open space | **0.205 m** | (4.6, 2.3), room B | 105.45 s |

## Other measurements (n = 1)

| Measure | Value |
|---|---|
| Map: free known / walls known / false occupied | 80.3 % / 51.8 % / 260 |
| Rooms explored | A 94.8, B 95.3, C 53.4, D 77.7 % |
| Floor seen | 51.6 % (only A and B were visited) |
| Touchdown | 0.246 m/s (91 samples below 0.10 m) |
| PX4 vs ground truth, max | 0.048 m |
| RTF | mean 1.000 (0.996–1.007, n = 16) |
| RAM | WSL peak 2237 MB, available min 5705 MB; container peak 657 MiB; gz 534 MB, mission_node 98 MB |
| GPU memory, whole GPU, peak | 815 MiB |

## Not run / open
- C-D, D-A, B-C crossings and the pad landing with mapping-only.
- Whether room C's ~62 % in runs 4 / 5 had the same door cause (the maps there were shifted as well).
- The fix needs a user decision (the planner margin at doors), see the report.
