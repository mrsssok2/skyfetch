# S3 explore run 7: doors as passage edges (2026-12-20)

**Kind of evidence:** GAZEBO + PX4 SITL v1.17.0, headless, 4 ms physics, drone only, under the GPU lock.
**n = 1 run** (`results/s3/explore_20261220T201721`, code `cc54eec`).
- Flags ON for the run only: `door_align_crossing`, `surface_clearance_planning`, `slam_mapping_only` (slam_toolbox confirmed both off), `door_passage_edges`.
- Pose from the simulator (R14).

**Outcome: STOPPED, mission failed, new cause.**
- Room A, D-A crossed A→D through its door edge (**0.0094 m** off-centre, gap 0.112 m, 0 contacts), then room D explored.
- At 125.9 s the explorer reported the search complete with rooms B / C not visited, and the plan home failed (`no_path_home` at (2.32, 4.56)). Landed there, **3.70 m from the pad**: on the room-D side of door D-A, inside its door zone (0.52 m from the wall line).
- No safety violation, 0 contacts (probe 0 → 990).

## Root cause: start inside the clearance band (INC-2026-12-20-14, fixed + tested, NOT flown)
- The explorer sent the drone to view points beside door D-A. The LOOK turn in place drifted it to (2.32, 4.56): prop–wall gap 0.145 m, inside the 0.53 m band but within the 0.15 m tracking margin.
- The planners unblock only the start cell; 7 of its 8 neighbours were blocked. So the explorer found no goal (search "complete"), and the home plan found no path.
- The nearest passable cell was **0.111 m** away; from there home plans through the D-A edge (replayed on the saved map).
- **Fix:** `escape_start`. A start inside the band first moves straight to the nearest passable cell within `start_escape_max_m` 0.3 m, never across an occupied cell. Used by the door-edge planner and the explorer. No clearance changed.

## The door-edge planning itself (as flown)
- Doors found on the live map at the end: D-A, A-B, C-D (+ one false "door" outside the world at (5.56, −0.10) in the south outer wall line, which got no edge).
- Edges: D-A, A-B, C-D.
- One crossing (D-A A→D): edge → approach → live scan (lateral error 0.008 m) → aligned 0.040 → crossed 0.0094 m.

## Door crossings and door-zone visits (ground truth)

| t (s) | Door | Direction | Max off-centre | Min prop–wall gap | Contacts |
|---|---|---|---|---|---|
| 107.45 | D-A | A→D | 0.0094 | 0.1121 | 0 |
| 116.65 – 129.6 | D-A | D side, no crossing (4 visits: LOOK near the door, landing) | 0.200 – 0.330 | 0.138 – 0.233 | 0 |

## Prop–wall gap everywhere

| Where | Minimum gap | Position | t |
|---|---|---|---|
| Door zones | 0.112 m | (1.99, 3.94), D-A crossing | 109.55 s |
| Open space | 0.191 m | (1.35, 0.57), room A | 78.85 s |

- Door-zone visits without crossing went down to 0.138 m (beside D-A, during LOOK and landing).

## Other measurements (n = 1)

| Measure | Value |
|---|---|
| Map: free known / walls known / false occupied | 82.7 % / 60.2 % / 273 |
| Rooms explored | A 94.9, B 86.1 (seen through A-B), C 54.2, D 95.6 % |
| SLAM map→odom | 0.000 m / 0.0° (163 samples) |
| Touchdown | 0.245 m/s |
| PX4 vs ground truth, max | 0.086 m |
| RTF | mean 0.998 (0.993–1.001, n = 16) |
| RAM | WSL peak 2313 MB, available min 5628 MB; container peak 793 MiB; gz 533 MB, mission_node 100 MB |
| GPU memory, whole GPU, peak | 855 MiB |

## Not run / open
- The escape fix in flight; crossings through A-B, B-C, C-D edges; the pad landing with door edges.
- The false door outside the world: it gets no edge, but its blocked disc reaches y ≈ 0.58 next to the south wall of room B (≈ 0.05 m beyond the surface band there). Observation only.
