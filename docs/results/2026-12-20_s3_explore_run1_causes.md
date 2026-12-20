# S3 explore run 1: the two open causes, from the saved run files (2026-12-20)

**Kind of evidence:** analysis of the saved files of `results/s3/explore_20261220T112311` (GAZEBO, n = 1) plus
PX4 v1.17.0 source read from our image (`skyfetch/px4:jazzy-v1.17.0`, `/opt/px4/src`). **No new flight** (user).

## 1. Landing in room D: mechanism FOUND, map reason NOT shown (INC-2026-12-20-08, partial)
- Logged: states `[320.3, EXPLORE_GO]`, `[332.8, LANDING]`; result `NOT_FOUND`.
  - The complete event list has no `return`, `land` or `explore_timeout` event.
  - The drone stood at (3.48, 4.95) in room D, 1 m above the floor.
- In `mission.py`, the only ways from EXPLORE_GO to LANDING without one of those events:
  1. `_s_explore_plan` ends the search (`next_goal` None, or more than 20 failed plans). This sets NOT_FOUND.
  2. `_end_search` calls `_go_home`, where `_fly_to(PAD)` returns False: the planner finds no path.
  3. `_land_at(current xy)` then lands in place, without logging anything.
  - A short RETURN between them (the trace samples every 0.5 s) would also have needed `_fly_to(PAD)` to fail.
- **Why the 0.1 m mission map had no path to the pad is NOT shown:** the map was not saved.
  - The route home crosses door D-A, or C-D then C then B. At 0.45 m planner clearance, a 1.0 m door leaves about 0.1 m of passable width, so one wrongly occupied cell in a doorway closes it.
  - The run had 813 false-occupied cells, and room C was only 45 % known. This fits, but it is a hypothesis.
- **Fixed for the next run:**
  - Event `no_path_home` plus a snapshot of both maps and the keep-outs at that moment.
  - The node saves all events (it kept only the last 40) and every state change at the control rate.

## 2. PX4 did not detect the floor landing: NOT found from run 1's files → FOUND in run 2's ulog (INC-2026-12-20-09)
**Update after explore run 2:** the ulog shows our node's offboard hover setpoints (vz NaN) kept arriving on PX4's `trajectory_setpoint` during AUTO_LAND and reset the land detector's `in_descend`; hypothesis (a)/(b) below were wrong. See `2026-12-20_s3_explore_run2.md`.

**Saved** (`px4_on_ground_state.txt`, one snapshot at PX4 time about 565 s; touchdown was at 337.3 s):
- `vehicle_land_detected`:
  - ground_contact False, has_low_throttle **False**;
  - in_descend True, vertical_movement False, horizontal_movement False;
  - close_to_ground_or_skipped_check True, rotational_movement False.
- Thrust setpoint 0.12 (= `MPC_THR_MIN`). Torque setpoint (−0.105, 0.203, 0). Motors [0.24, 0, 0.24, 0].
- `px4.log` shows "Landing detected / Disarmed by landing" at an unknown time after that (log lines have no timestamps).

**PX4 v1.17.0 source** (`src/modules/land_detector/MulticopterLandDetector.cpp`):
- Ground contact requires: close_to_ground ∧ has_low_throttle ∧ in_descend ∧ ¬horizontal ∧ ¬vertical. Every term except **has_low_throttle** was satisfied, so that is the one blocker.
- `has_low_throttle` = thrust ≤ MPC_THR_MIN + (hover − MPC_THR_MIN) · k, with k = 0.3, or 0.6 with a valid hover-thrust estimate.
- hover = `MPC_THR_HOVER`, which the x500 airframe sets to 0.60, or the hover-thrust estimate. The estimate is clamped to at least MPC_THR_HOVER − HTE_THR_RANGE = 0.40.
- So the threshold is at least 0.20, and a thrust of 0.12 should have counted as low. **That contradicts the saved snapshot.**
- The deciding inputs were **not saved:**
  - the thrust setpoint over time (the snapshot is a single sample);
  - the hover-thrust estimate;
  - the ulog (it stayed in the container, which was removed).

**Hypotheses (not shown):**
- (a) The thrust setpoint was not steady at 0.12. Something like the tilted-torque saturation pushing collective thrust up would keep resetting the ground-contact hysteresis.
- (b) The land detector's inputs differed from what `listener` showed.

**Captured in the next run** (`scripts/s3_run.sh`):
- the land-detector inputs at the end, including `hover_thrust_estimate`, `actuator_motors` and `control_allocator_status`;
- the **ulog copied out of the container**.
- The mission node ends the run itself after 60 s at rest on the floor, armed (`why: px4_landing_not_detected`). It does not override PX4.
