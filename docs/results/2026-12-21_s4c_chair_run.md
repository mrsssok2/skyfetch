# S4 chair run + offboard-stream fixes in flight (2026-12-21)

**Kind of evidence:** GAZEBO + PX4 SITL v1.17.0, 4 ms physics, drone only, under the GPU lock.
**n = 1 run** (`results/s3/explore_20261221T100001`, code `e236763`).
- All six flags ON for the run: `yolo_detector` (tiling), `low_obstacle_layer`, `door_align_crossing`, `surface_clearance_planning`, `slam_mapping_only`, `door_passage_edges`.
- First flight of the detector thread (INC-2026-12-21-03) and the stream guard (INC-2026-12-21-04).

**Scenario** (`tests/dev/s4c_chair_v1.yaml`, positions chosen by the user, checker: no violations):
- chair (1.6, 2.4) in room A, on the path pad → door D-A;
- target red mini_toolbox (2.8, 5.2) in room D;
- nothing else.

## Outcome: FOUND, reported correctly
- **FOUND, estimate (2.800, 5.176) vs true (2.8, 5.2): error 0.024 m.**
- Landed and disarmed 0.058 m from the pad (touchdown 0.247 m/s). 0 contacts (probe 0 → 968), no safety stop, no never-event.
- **First true sight:** 153.8 s, from room A at (1.90, 1.57) (red mini_toolbox, score 0.615, single-frame estimate (2.817, 5.159)).
- **Deferred confirmation flew in Gazebo** (INC-2026-12-21-01 fix): `target_confirm_deferred` at 156.55 s during the D-A crossing; confirmed at 168.75 s at (2.01, 4.93), past the door zone (y ≤ 4.6).

**Crossings**

| Door | Direction | Off-centre | Gap | Contacts | Live-scan lateral error |
|---|---|---|---|---|---|
| D-A | A→D | 0.009 m | 0.117 m | 0 | 0.002 m |
| D-A | D→A | 0.017 m | 0.119 m | 0 | 0.003 m |

## Chair clearance
- Closest horizontal distance to chair parts reaching above the drone's lowest point (the 0.925 m backrest): **0.567 m**, at 186.8 s (RETURN, drone at (2.00, 2.61, 1.00)). Possible contact: **no** (< 0.38 m would be).
- Closest distance to the whole chair footprint: 0.187 m (beside the 0.47 m seat, which the gear at ~0.75 m clears).
- **Low-obstacle layer:**
  - 46 cells recorded, 16 blocking;
  - **10 blocking cells = the chair backrest** (x 1.35–1.45, y 2.15–2.65, height 0.92 m; true backrest x 1.39–1.43);
  - 6 = room A's east wall near the SE corner (real wall, not yet in the lidar map);
  - no false block.
- **Not shown:** that the layer CAUSED the clearance. There is no layer-off Gazebo run, and in the mock the route stayed 0.78 m from the backrest with or without the layer.

## Offboard stream (PX4 log, only while in OFFBOARD)

| Run | Heartbeat max gap | Setpoint max gap | Gaps > 0.3 s |
|---|---|---|---|
| **This run** (worker + guard) | **0.16 s** | **0.28 s** | **0** |
| S4b (detector in the control thread) | 0.896 s | 0.896 s | 46 / 55 |
| S3 run 8 (no detector) | 0.608 s | 0.608 s | 12 / 13 |

- The guard re-sent 37 times. The control thread's longest stall was **0.601 s** (planning / maps). PX4 did not see it.
- The whole-log setpoint gap of 1.604 s at 100.18 s was before takeoff, on the ground (nav_state 4), so it is irrelevant. The report now gives the in-offboard numbers.

## Detections (det_v32_s with tiling, in the worker thread: 150 frames, 465 ms median / 707 ms max per frame)

| | Count |
|---|---|
| Detections | 260 |
| True | 52 |
| False | 208 |

False by class: traffic_cone 130, mini_toolbox 20 (not red / not at the target), can 18, mini_cone 18, chair 11, box 4, toolbox 3, small_box 2, mini_extinguisher 2.

- **No false detection of the asked class + colour** (red mini_toolbox).

## Other measurements (n = 1)

| Measure | Value |
|---|---|
| PX4 vs ground truth, max | 0.055 m |
| Open-space min prop–wall gap | 0.159 m |
| Door-zone min prop–wall gap | 0.117 m |
| RTF | mean 0.986 (0.965–0.998, n = 16) |
| RAM | WSL peak 2663 MB, available min 5278 MB; container peak 962 MiB |
| GPU memory, whole GPU, peak | 733 MiB |

## Not run / open
- A layer-off Gazebo comparison.
- The search stopped at FOUND (rooms B, C not visited).
