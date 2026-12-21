# Part B step 10: arm fold ABORTED at spawn (R13) — cause found (2026-12-21)

**Kind of evidence:** host analysis of the S2 logs + GAZEBO A/B check, hexapod + arm only (no drone), under the GPU lock.
**Run:** `results/partb/fold_20261221T080630` (`scripts/partb_arm.sh`, `scripts/partb_fold.py`). n = 1 spawn fold + 3 repeated folds (ready → folded, 2 s each) per physics step. The two worlds are identical except the step: PX4 `default.sdf` 0.004 s vs `sim/worlds/default_1ms.sdf` 0.001 s.

## S2 logs (host)
- Every S2 run at the 4 ms step aborted the spawn fold: 8 runs (6 drone + hexapod, 2 early walk runs), each "goal_time_tolerance exceeding by 1.000–1.004 s".
- The one S2c walk run at 1 ms succeeded.

## A/B check

| Step | Folds | Result | Arm at the deadline (error, rad) | Next 1 s (goal_time window) |
|---|---|---|---|---|
| **4 ms** | spawn + 3 | **4/4 ABORTED** (1.004 s over) | within 0.015 | shoulder / elbow / wrist_pitch peak 1.8–4.8 rad/s; velocity sign flips on 80 of 82 sample intervals; position stays within −0.011…+0.029 of the pose; never all < 0.05 rad/s |
| **1 ms** | spawn + 3 | **4/4 SUCCEEDED** | within 0.012 | smooth (11 / 11 / 1 sign changes); all joints < 0.05 rad/s at 2.04–2.17 s after sending |

- RAM: WSL peak 2453 / 2463 MB, container peak 806 / 790 MiB (4 ms / 1 ms).

## Root cause (confirmed by the A/B check)
- At PX4's 4 ms physics step the arm joints (position command interface through gz_ros2_control, controller at 100 Hz) **chatter** around the commanded pose: tiny position amplitude, high velocity, the sign flipping every sample.
- arm_controller (copied from gurdy3) has no position goal tolerances, only `stopped_velocity_tolerance` 0.05 rad/s with `goal_time` 1.0 s. With the chatter the joints never count as stopped, so it aborts exactly ~1 s after the deadline.
- At 1 ms the same controller and gains settle.
- The arm does reach the pose at 4 ms; it does not come to rest.
- Not verified: the exact mechanism inside gz_ros2_control (how its position interface turns the command into a velocity at the physics step). It is not needed for the decision.

## Consequence for design.md §12.7 (can held-out with teleport walking run at 4 ms?)
- As is: **no for anything that uses the arm**. A chattering arm will not grasp reliably.
- The grasp test (step 11) was NOT run.

## Fix options (all change gurdy3's arm control: the user's decision; no incident logged until a fix is chosen and made)
1. **Arm runs only at 1 ms** (the hexapod already needs 1 ms to walk, S2c). No code change. The held-out mission then runs the hexapod part at 1 ms (RTF ~0.42, R1).
2. **Effort control with PD gains** (`arm.yaml` already has `control: effort` + `pd_gains` from gurdy3), tuned and tested at 4 ms.
3. **Tune gz_ros2_control's position_proportional_gain** for 4 ms.

Options 2 and 3 need their own A/B check (same script).

## Step 11 (grasp test at 4 ms vs 1 ms): NOT started, scope larger than planned
gurdy3's grasp test needs:
- `scripts/grasp_test.py` (814 lines, ROS runner);
- `gurdy_core/grasp_test.py` (391), `arm.py` (458), `visual_servo`, `wrist_yaw`, `demo_recorder`, `vla_eval`;
- a lab4 world generator;
- a wrist camera on the arm;
- by default MoveIt (only in gurdy3's own image; `MOVEIT=off` exists).

That is a port of several thousand lines that changes nothing in gurdy3 but needs its own plan.
