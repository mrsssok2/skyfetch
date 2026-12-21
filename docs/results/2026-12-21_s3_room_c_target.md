# S3 room-C target dev run (2026-12-21)

**Kind of evidence:** GAZEBO + PX4 SITL v1.17.0, headless, 4 ms physics, drone only, under the GPU lock.
**n = 1 run** (`results/s3/explore_20261221T070202`, code `7a820c1`).
- Flags ON for the run only: `door_align_crossing`, `surface_clearance_planning`, `slam_mapping_only` (confirmed by slam_toolbox), `door_passage_edges`.
- Pose from the simulator (R14).

## Target (dev position chosen by the user)
- **Object:** yellow `mini_toolbox` at (5.2, 7.2), room C.
- **Placement rules** (`docs/heldout_mission_format.md` §3/§5): the checker found no violation. Negative control: the same object in the C-D door zone was rejected.
- **Spawned** in Gazebo as a static 0.12 × 0.07 × 0.08 m yellow box. The size is our choice; the brief only says "small case". Gazebo read-back: (5.200, 7.200, 0.040).
- **Camera: geometric, no YOLO, nothing rendered.** `skyfetch_core/geocam.py`:
  - the toolbox centre (0.04 m) is projected from the drone's TRUE pose;
  - 90 % detection probability, 1 px / 2 cm noise, no sight through walls;
  - the mission locates the target with its own PX4 pose.

## Outcome: FOUND, reported correctly
- The mission asked for the yellow mini_toolbox and reported **FOUND**. It returned and landed and disarmed **0.027 m from the pad**; PX4 landing detected at 155.25 s.
- **First seen:** 124.5 s, from **room D**: drone at (2.341, 4.906, 1.012), PX4 pose (2.328, 4.911, 1.011).
  - Looked **through door C-D**: the sight line crosses x = 4 at y 6.24 (door span 5.5–6.5), 3.67 m away (camera range 4 m).
  - Single-frame estimate (5.218, 7.175).
- **Confirmed:** 125.55 s at (2.68, 5.29) in room D, outside every door zone (no deferral needed). 4 detections in total.
- **Estimate vs true:** (5.194, 7.181) vs (5.200, 7.200): **error 0.020 m**.
- The drone never entered room C. The search stopped at the confirmation, as designed. The mission's own search status at the end: incomplete (rooms B, C not covered, 75 frontier cells). That is expected when the target is found early, and nothing claims the search was complete.
- No safety violation, 0 contacts (probe 0 → 979). No too-tight crossing.

## Door crossings (ground truth)

| t (s) | Door | Direction | Max off-centre | Min prop–wall gap | Contacts |
|---|---|---|---|---|---|
| 111.3 | D-A | A→D | 0.0184 | 0.1017 | 0 |
| 135.6 | D-A | D→A | 0.0175 | 0.1131 | 0 |

- Live-scan door centre lateral error: 0.019 (106.05 s) and 0.004 m (132.05 s). Aligned at 0.039 / 0.032.
- One door-zone visit without a crossing (room D next to D-A): 0.282 / gap 0.200.

## Prop–wall gap everywhere

| Where | Minimum gap |
|---|---|
| Door zones | 0.102 m (D-A crossing) |
| Open space | 0.213 m |

## Other measurements (n = 1)

| Measure | Value |
|---|---|
| Takeoff → DONE | 63.3 → 157.25 s (sim) |
| Touchdown | 0.250 m/s (max below 0.10 m) |
| SLAM map→odom | 0.000 m / 0.0° |
| PX4 vs ground truth, max | 0.071 m |
| RTF | mean 0.996 (0.958–1.008, n = 19) |
| RAM | WSL peak 2405 MB, available min 5537 MB; container peak 797 MiB; gz 536 MB, mission_node 100 MB |
| GPU memory, whole GPU, peak | 788 MiB |

## Before the run (mock, not physics)
- The drone-only mock with this target found INC-2026-12-21-01: the target was confirmed mid-door, held in the throat, and there was no path home. Fixed: confirmation deferred to the exit point.
- In this Gazebo run the deferral was not needed (the target was confirmed in room D), so it is **NOT tested in Gazebo**.

## Not run / limits
- **Not run:**
  - the YOLO detector (S4);
  - the deferred-confirmation path in Gazebo;
  - a target seen only after entering room C.
- n = 1.
