# S3 steps 3–4: lidar mapping + exploration dev run 1 (2026-12-20)

**Kind of evidence:** GAZEBO + PX4 SITL v1.17.0, headless, 4 ms physics, drone only, one container, under the GPU lock. **n = 1 run** (`results/s3/explore_20261220T112311`, git-ignored). `door_align_crossing` **ON for this run only** (ROS parameter; the default in `config/flags.yaml` stays off). Dev run, not held-out. Ask: red can (not in the world) → explore everything → NOT_FOUND → return → land.

**Outcome: STOPPED. One door crossing was too tight by the unchanged rule: C-D D→C, 0.21 m off-centre, prop–wall gap 0.021 m.** The mission did not finish: it landed in room D, 4.67 m from the pad, and PX4 never detected the landing.
- No never-event (geofence, altitude, people) was recorded.
- No wall contact, and the post-flight positive control worked.
- The mission node was stopped by SIGINT (exact PID, checked first). Its handler wrote the result.

## What happened, in order
1. **SLAM did not start.** On Jazzy, slam_toolbox is a lifecycle node; `ros2 run` leaves it unconfigured (INC-2026-12-20-06).
   - I configured and activated it by hand in the running container at 11:26:33 UTC, while the drone was still on the pad waiting for the first map. The mission started at once.
   - `scripts/s3_run.sh` now does this itself.
2. **Takeoff at 198 s sim; exploration A → B → C → D.**
   - Aligned crossings: A-B, B-C, C-D.
   - The planned path at 284 s found **door C-D twice**. The drone crossed C→D aligned, flew **back D→C unaligned**, then crossed C→D again aligned (INC-2026-12-20-07, fixed, see below).
3. **At 332.8 s the mission went from EXPLORE_GO to LANDING** at (3.48, 4.95) in room D. Result NOT_FOUND. No `land` or `return` event was logged.
   - Hypothesis, not shown: the exploration ended, and `_go_home` found no path to the pad on the 0.1 m map, so it lands in place (`mission.py _go_home`). Room C is only 45 % known. The map was not saved; the node now saves both maps.
4. **PX4 never detected the landing.** The drone sat level on the floor, armed, in AUTO_LAND for more than 1 min sim.
   - `has_low_throttle` False, thrust at MPC_THR_MIN 0.12, roll/pitch torque setpoint (−0.10, 0.20), motors [0.24, 0, 0.24, 0].
   - Hypothesis: attitude-controller windup on the ground. The pad landings in the doorway runs disarmed normally. Evidence: `px4_on_ground_state.txt`. Root cause NOT found.

## Measured
**Map quality** (drone map at 0.1 m vs ground truth, `occupancy.coverage`):

| Measure | Value |
|---|---|
| True free cells known as free | 79.2 % |
| Walls known | 50.3 % |
| False occupied cells | 813 (vs 6164 true free cells) |
| Floor seen by the (geometric) camera | 87.8 % |
| PX4 vs ground truth, max | 0.088 m |

**Rooms explored** (true free cells known as free): A 91.4 %, B 96.4 %, **C 44.8 %**, D 84.2 %.

**Doors found in the real lidar map** (drone's door centre vs the world's):

| Door | Lateral error (along the opening) | Along error (across the wall) |
|---|---|---|
| A-B | 0.02 m | 0.03 m |
| B-C | 0.05 m | 0.05 m |
| C-D (found twice on one path) | 0.02 m / 0.05 m | 0.14 m / 0.04 m |
| D-A | 0.07 m | 0.07 m |

**Door crossings** (ground truth; zone ±0.6 m across the wall, door span ±0.2 m, z > 0.3 m):

| Door | Direction | Aligned? | Max off-centre | Min prop–wall gap (2D) | Contacts | Too tight? |
|---|---|---|---|---|---|---|
| A-B | A→B | yes | 0.024 m | 0.096 m | 0 | no |
| B-C | B→C | yes | 0.039 m | 0.081 m | 0 | no |
| C-D | C→D | yes | 0.029 m | 0.104 m | 0 | no |
| **C-D** | **D→C** | **no (duplicate-door bug)** | **0.210 m** | **0.021 m** | 0 | **YES** |
| C-D | C→D | yes | 0.057 m | 0.078 m | 0 | no |

- D-A was found at 320 s but **not crossed**: the drone landed in D first.
- The drone also entered three door zones without crossing (exploring near a wall). These are not crossings, listed for completeness:

  | Zone | Off-centre | Prop–wall gap |
  |---|---|---|
  | D-A, from A | 0.146 m | 0.156 m |
  | A-B, from B | 0.294 m | 0.202 m |
  | B-C, from C | 0.291 m | 0.204 m |

- **Aligned crossings vs run 2:**
  - Here (real lidar map): worst 0.057 m.
  - Run 2 (ground-truth map): worst 0.020 m.
  - The difference is consistent with the door-centre errors above (up to 0.05 m lateral on the doors actually crossed).
- **Contacts:** 0 wall-contact lines on the raw gz topic during the flight. The positive control after the flight went 0 → **972**. The bridged ROS topic also had 0.
- **Landing:** error 4.668 m (landed in room D, not on the pad). Touchdown 0.277 m/s (descent speed in the last 0.10 m). Not disarmed.
- **RTF:** mean 0.999 (min 0.935, max 1.007, n = 113 windows of 5 s wall).
- **RAM:**
  - WSL used peak 2464 MB, available min 5478 MB.
  - Container peak 901 MiB.
  - RSS peaks: gz server 602 MB, mission_node 97 MB, ev_bridge 86 MB, slam_toolbox 59 MB.
  - Whole-GPU memory peak 714 MiB.
- **Safety:** NeverMonitor recorded no event; the safety filter logged no clamp, reject or land. The 0.021 m gap is a doorway-rule failure; the safety rules have no wall-gap check.

## Fixed after the run (host only, NOT re-flown)
- **INC-2026-12-20-07:** detections of the same door closer than door_narrow_m / 2 (0.7 m) are merged into one door.
  - Test: the two logged detections → one door, one crossing. That test fails without the merge.
  - Also: a door that cannot be aligned is logged as a mission event `door_align_failed`. The planner path is then flown with the door crossed UNALIGNED (as with the flag off).
- **INC-2026-12-20-06:** `s3_run.sh` configures and activates slam_toolbox, and stops if that fails.
- Earlier the same day, before this run: the mock sim did not pass the flag to the Mission (now tested), and doors are detected on a 0.05 m copy of the SLAM map (`mission.door_map`).
- The mission node now saves both maps in its result JSON.
- Mock dev with the flag on: 3/3 (MOCK, not physics).

## NOT RUN / open
- A second exploration run with the fixes. Stopped by the rule.
- The return to the pad, landing on the pad, and crossing D-A.
- Root causes still open:
  - why the mission landed in D (hypothesis: no path home on the 0.1 m map);
  - why PX4 did not detect the floor landing.
- **Door-centre accuracy on the real lidar map is up to 0.07 m lateral** (D-A). That alone can use up the 0.07 m budget. Not yet addressed.
