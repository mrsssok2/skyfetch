# S5c full fetch chain (2026-12-21) — results so far

Plan approved by the user 2026-12-21 (design.md §12.18). Flag `ugv_fetch_chain` (default OFF), forced on for the runs.
Dev scenarios = the user's positions (`tests/dev/s5c_dev_v1.yaml`).

## 1. MOCK (host, seconds; NOT physics)
`skyfetch_mock/chain.py`, `tests/test_fetch_chain.py` (13 tests): phase split drone (mission without a ground robot,
hexapod at home) -> handoff -> hexapod (`skyfetch_core/fetch_chain.py`, kinematic port).
- d1 can, d2 mini_extinguisher, d3 small_box (+ can distractor): FETCHED, put down 0.000 m from home (kinematic).
- d4 chair: REFUSED, hexapod never moved, nothing picked.
- the hexapod never moves unless the drone is landed + disarmed (test); a drop is detected from the fingers and not claimed (test);
  d3 routes keep >= 0.45 m (centre) from the can the drone's depth camera recorded.

## 2. Carry-slip probe (GAZEBO, 1 ms, can, n = 1 per step size)
S5b rig (`scripts/s5a_grasp.sh` SERVO=probe): servo + grasp the yellow can at (2.8, 2.6), then teleport the robot 1 m
(+ a 0.5 rad turn) in steps of the given size, physics running step / 0.08 m/s between steps; object pose in the base
frame from ground truth after each step; stop at > 3 cm.

| run | step | steps done | slip after step 1, 2, 3, 4 | end |
|---|---|---|---|---|
| 1 (`grasp_probe_..._123146`), z = nominal 0.115 | 5 cm | 1 | 6.9 cm | can on the floor |
| | 2 cm | 1 | 5.1 cm | on the floor |
| | 1 cm | 1 | 5.1 cm | |
| | 0.5 cm | 4 | 1.7, 1.8, 2.9, 4.5 cm | |
| 2 (`..._123812`), z = measured 0.1075 | 2 cm | 1 | 5.2 cm | on the floor |
| | 1 cm | 2 | 0.7, 4.8 cm | |
| | 0.5 cm | 4 | 0.5, 1.0, 1.0, 4.1 cm | |

- Every grasp before the carry succeeded (lift 4.75-4.76 cm, servo error <= 3.4 mm).
- Run 1 cause (measured): the teleport set the body to the nominal 0.115 m while it stands at 0.1075 m: a 7.5 mm lift
  every step. Fixed (teleport at the measured height), run 2.
- Run 2: after each step the can lags the gripper by about the step length (0.5 cm steps: 0.5, 1.0 cm): a teleport moves
  the robot with no velocity, so grip friction does not drag the held object; after ~2 cm it falls out. Smaller steps do
  not change this. **Carrying a held object by teleport walking does not work in this simulation.**
- The finger check did NOT notice the drop: the can fell back onto the floor between the fingers, which stayed apart
  (sum 0.063 m > 0.033 threshold). A drop detector from the fingers alone is not enough.
- RAM: WSL peak 2767 / 2689 MB, container 769 / 586 MiB; RTF 0.40.

Needs the user's decision (the plan forbids re-attaching or teleporting the object).

## 3. small_box grasp check (GAZEBO, 1 ms, n = 5 per offset; S7 readiness)
`tests/dev/s5c_small_box_v1.yaml`, purple small_box (5.3, 2.9) alone; `results/s5a/grasp_servo_s5c_small_box_v1_20261221T124317`.
- Grasp height 3.5 cm (the gurdy3 rule's 3.0 cm leaves the finger tips 4 mm above the floor, under the unchanged 5 mm margin).
- View pose [0, 1.9, -2.0, -1.2, 0] (searched on synthetic frames like S5b).
- **2 cm offset 5/5, 7 cm offset 5/5**, 0 knocked, lifted 5.01-5.02 cm; servo estimate error 0.4-1.7 mm; steps 0 (2 cm), 1-2 (7 cm).
- RTF 0.425, WSL peak 2645 MB, container 587 MiB, 652 s wall.

## 4. Chain runs (GAZEBO)
- **d4 chair** (`results/s5c/d4_chair_refused_20261221T125559`): REFUSED before takeoff; PX4 log has no arming;
  drone on the pad (1.001, 1.000), disarmed; nothing picked; scored PASS. WSL peak 2697 MB, container 756 MiB.
  First try did not start: a null colour gave `-p ask_color:=` which rcl refuses (fixed: 'none').
- **d1 yellow can** (`results/s5c/d1_can_20261221T125835`), scored **FAIL: FAILED_DROPPED** (no false claim):
  - Drone phase (4 ms, six flags + hexapod stand-in at home): FOUND, estimate error 0.034 m, confirmed at 25.3 s after
    takeoff; whole drone mission 39.2 s sim; pad 0.048 m, touchdown 0.245 m/s, landed + disarmed; **min drone-hexapod
    distance while airborne 1.932 m** (>= 1.5); 0 wall contacts; never-events none; RTF 0.998.
    In offboard: max heartbeat gap 0.176 s, setpoint gap 0.300 s, 0 gaps > 0.3 s.
    Detections: 27 (8 true, 19 false: traffic_cone 11, can 5, small_box 2, mannequin 1), 0 false of the asked class + colour.
    RAM WSL peak 2772 MB, container 792 MiB; 109 s wall.
  - Hexapod phase (1 ms, only the handoff): nav out 1.585 m teleport-walked, 26.3 s sim; servo ALIGNED_ARM, 0 steps, 3.2 s;
    grasp 8.2 s, lifted (fingers apart); carry: dropped after 3 steps of 1 cm (GT slip 5.1 cm), this time detected by
    the fingers (closed) at 2.8 s -> FAILED_DROPPED. The can lies at (2.787, 2.600), upright, 1.83 m from home.
    Min footprint-to-wall clearance (truth) 0.61 m. RTF 0.389, WSL peak 2549 MB, container 556 MiB, 104 s wall.
- d2, d3: **NOT RUN** (they would stop at the same carry step; waiting for the user's decision on the carry).

## 5. After the user's carry decision (design.md §12.19: the carry walks; FETCHED only on the robot's own evidence)

### 5.1 Walk probe (GAZEBO, 1 ms, n = 1 per object; `results/s5a/grasp_walk_s5a_dev_v1_20261221T132223`)
S5b rig + hexapod IMU + gurdy2 `terrain_dr2_15M` policy node: servo + grasp, then walk 1 m (world -x, heading held)
with `skyfetch_core/walk_follow.py`, commanded 0.08 m/s (= safety.yaml ugv_carry_max_mps, unchanged); ground-truth
slip / tilt of the object in the base frame every ~0.4 s sim (report only).

| object | walked (net of 1 m) | mean speed | object slip max / final | object tilt max | body tilt max | RTF |
|---|---|---|---|---|---|---|
| yellow can | ~0.42 m in 59 s (timeout) | 0.013 m/s | 5.7 / 1.1 cm | 0.19 rad | 0.042 rad | 0.33 |
| red mini_extinguisher | ~0.37 m in 59 s (timeout) | 0.010 m/s | 5.6 / 0.8 cm | 0.28 rad | 0.068 rad | 0.33 |

- **The object stays in the gripper while walking** (fingers apart throughout; it swings up to ~5.7 cm and settles back).
- **The walk is ~6-8x slower than commanded.** gurdy2 documents a minimum start speed of 0.09 m/s for this policy
  (`gurdy_core/rl_command.py` MIN_LINEAR_SPEED); our carry limit is 0.08 m/s. The limit was NOT changed; the walk
  timeout now allows 0.006 m/s (`fetch_chain.carry_walk_min_mps`). Decision for the user (see the summary).
- RAM WSL peak 2827 MB, container 904 MiB (hexapod sensors on: IMU + body camera present); 650 s wall.

### 5.2 Drop check from the robot's own sensors (`skyfetch_core/held_check.py`, tests first)
Wrist depth frames in the probe (centre 60 x 60 px): a held object is inside the 7 cm near clip -> no depth there.

| frame | can: centre blank / nearer than floor | extinguisher |
|---|---|---|
| held | 1.00 / 0 | 0.75 / 0 |
| held after the walk | 0.99 / 0 | 1.00 / 0 |
| dropped below the gripper | 0.65 / 0.092 | 0.00 / 0.463 |
| empty | 0.00 / 0 | 0.00 / 0 |

Rule: held = fingers apart AND centre blank >= 0.5 AND <= 1 % of the centre nearer than the floor - 3 cm. On these 8
real frames (fingers forced "apart", the worst case) the camera part classifies all 8 correctly. Dev-tuned, n = 1 per
case, 2 classes; small_box / mini_cone / mini_toolbox frames NOT measured.
After the put-down: arm to the class view pose, one gurdy3 observation (`servo.observe`); confirmed only if the object
is seen within 4 cm of where it was put AND inside the home zone by the robot's own pose. Else FAILED_UNCONFIRMED.
