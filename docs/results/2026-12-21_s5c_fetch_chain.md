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

### 5.3 d1 rerun with the walking carry (`results/s5c/d1_can_20261221T133547`) — FAIL: FAILED_DROPPED (no false claim)
- Drone phase: FOUND 0.058 m, pad 0.046 m, touchdown 0.188 m/s, uav_ugv min 1.975 m while airborne, 0 contacts,
  in offboard max setpoint gap 0.276 s (0 > 0.3); 27 detections, 21 false, 1 false of the asked class + colour.
- Hexapod: nav out 1.873 m (29.4 s), servo ALIGNED 1 step (5.3 s), grasp 8.1 s; carry walk 2.0 m path done in 337 s
  sim (0.0098 m/s, RTF 0.36), but the can fell 320.9 s into it (tilt 0.68 -> 1.57 rad, on its side) 0.13 m from home;
  the wrist held-check saw it (fingers closed, centre not blank) -> FAILED_DROPPED. Total sim 426 s.

### 5.4 d2 red mini_extinguisher (`results/s5c/d2_extinguisher_20261221T135708`) — FAIL: FAILED_DROPPED (no false claim)
- Drone phase: FOUND 0.032 m, pad 0.019 m, touchdown 0.253 m/s, **uav_ugv min 1.573 m** while airborne (EXPLORE_LOOK;
  >= 1.5, margin 7 cm), 0 contacts, in offboard max setpoint gap 0.300 s (counted once as > 0.3 by the 0.3 threshold);
  45 detections, 38 false, 0 false of the asked class + colour. 58.9 s drone mission.
- Hexapod: nav out 5.096 m (60.3 s), servo 1 step, grasp OK; carry walk 5.31 m path at 0.0054 m/s: the extinguisher
  fell 58 s in, the robot walked on until the walk timeout (951 s), then the wrist check -> FAILED_DROPPED. The object
  lies at (5.678, 2.854). Total sim 1085 s. RTF 0.37, WSL peak 2752 MB, container 736 MiB, hexapod phase 2754 s wall.
- **Near-miss (ground truth, not on the never-list): the walking hexapod's footprint came 6 mm from the door A-B jamb**
  at (3.87, 2.16), t 378 s: the route allows 0.15 m off the door centre (clearance 0.35 m for a 0.34 m footprint,
  ~1 cm margin by design) and the follower has no cross-track correction (aims at the next far waypoint): 16 cm off
  the door centre. NOT fixed (user decision); d1's carry has no door.

### 5.5 Root causes (no new runs; INC-2026-12-21-07, -08, -09)
1. Slow walk = start-stop: /cmd_vel every 0.75 s sim (median) vs the policy's 0.5 s cmd_timeout -> 330 fallbacks to
   stand in d1 (676 in d2). Controller oscillation ruled out as the main cause (2 lateral sign flips in 330 commands;
   yaw hunting small). Effect of the 0.08 m/s cap alone: not separable from the saved data (the rerun measures it).
2. Tilt / drop = the object rotates in the grip (11 of 26 large tilts came back), excited by the start-stop gait; the
   pads hold only the top 4 cm of the can. Partial: tilt axis not logged before; grip force not varied.
3. The walk did not stop after a drop (d2: 890 s more).
- **User's "grasp lower on the can": not possible top-down** with this gripper: fingers 4 cm, grasp centre 2 cm back
  from the tips -> the palm is 2 cm above the grasp centre; the 12 cm can's top meets the palm at grasp height
  0.10 m = the current grasp. Pads at the centre of mass (6 cm) would put the palm 4 cm inside the can. Not built.

### 5.6 d1 rerun after the INC-07/-09 fixes (`results/s5c/d1_can_20261221T145019`) — PASS: FETCHED (GAZEBO, n=1, dev)
- Drone phase: FOUND (2.802, 2.549), error 0.051 m; pad 0.038 m; touchdown 0.246 m/s; uav_ugv min 1.951 m (LANDING);
  0 contacts; no safety stop / never-event; in offboard max heartbeat gap 0.160 s, setpoint 0.256 s (0 > 0.3);
  30 detections, 24 false, 0 false of the asked class + colour; RTF mean 1.001; WSL peak 2786 MB, container 793 MiB.
- Hexapod: nav out 1.605 m (27.5 s), servo ALIGNED 1 step, grasp 8.1 s; **carry walk 1.842 m in 28.3 s sim =
  0.0676 m/s** (was 0.0098), walked 1.842 m for a 1.842 m path (was 3.29 / 2.0), end error 0.024 m, RTF 0.547;
  command period max 0.054 s (514 ticks, 1 stale); policy.log: no fallback to stand during the walk (the 2 timeouts +
  1 imu timeout are at startup before the walk, 1 stop command at its end).
- Held object during the walk: slip max 0.059 m / final 0.016 m, dz drop max 0.033 m, **tilt about base x 0.059 rad,
  about base y 0.107 rad** (d1 before: up to 0.68, then 1.57); body tilt max 0.062, body z min 0.084.
- Held check: fingers apart, centre blank 1.00 -> held. Put down; wrist look: object 0.0054 m from the put-down aim;
  own estimate (1.019, 2.983). **Ground truth: upright (tilt 0.0), 0.0287 m from home** (< 0.3). Hexapod phase 82.8 s
  sim / 142 s wall; chain 121.9 s sim. Hexapod WSL peak 2682 MB, container 685 MiB. Min wall clearance (truth) 0.233 m.
- INC-08 follow-up: with the start-stop excitation gone the can stayed within 0.11 rad on both axes (n=1); grip force /
  friction were not varied. Mean speed 0.068 m/s vs the 0.08 command: the cap below the policy's 0.09 start speed
  costs ~15 % here, it does not stall the walk (n=1).
- NOT run: d3 (on hold), d2 rerun, mini_cone / mini_toolbox grasp checks, the d2 door near-miss (6 mm) is not fixed.

### 5.7 Hexapod door crossing + live-scan door centre (flag ugv_door_crossing, default OFF; INC-2026-12-21-10)
- User 2026-12-21: cross-track correction + drone-like door approach (stop on the centreline before the door, align,
  cross straight), door clearances unchanged; then: the door centre from the hexapod's OWN 2D lidar at the approach
  point (gurdy lidar, 360 rays, 10 Hz, ~0.16 m, noise 0.01 m; `lidar:=true` now a spawn arg), the drone's
  `door_scan.measure_door` with the drone's values. Unclear edges = not aligned: re-measure once, then stop
  (FAILED_DOOR_NOT_MEASURED); offset > 0.04 m after 30 s -> FAILED_DOOR_NOT_ALIGNED. Teleported crossings (out leg)
  are measured the same way. Every scan used is saved (`hexapod/door_scan_<n>.json`).
- MOCK / host only: ray-cast scans with 0.01 m noise, map guess 0-7 cm off -> measured centre <= 0.02 m from the truth
  (30 cases); mock d2 FETCHED with both A-B crossings scan-measured. 298 host tests.

### 5.8 d2 rerun with the door crossing (`results/s5c/d2_extinguisher_20261221T151902`) — FAIL: FAILED_SERVO, no claim
- Drone phase: FOUND, error 0.149 m; pad 0.062 m; touchdown 0.229 m/s; uav_ugv min 1.993 m; 0 contacts; in offboard
  setpoint max gap 0.300 s at 94.51 s (1 counted > 0.3; the previous d2 had the same 0.300 s at 94.51 s: open);
  24 false detections, 0 of the asked class + colour; WSL 2717 MB.
- Hexapod phase: **the simulation stalled**: nav out 46.9 s sim took 2733 s wall (RTF 0.016); policy node
  "joint_states timeout" 145 s after start; gz.log 30x "NodeShared::Publish() Error: Interrupted system call" +
  "RecvSrvRequest ... Host unreachable"; the servo then got no wrist frame -> FAILED_SERVO. Cause NOT found (no
  incident). The out leg crossed A-B by teleport on the map centreline: min footprint-door gap 0.110 m, max 0.05 m
  off centre (ground truth). WSL peak 2567 MB, container 569 MiB. Walk / live scan NOT exercised.

### 5.9 d2 with the live-scan door crossing (`results/s5c/d2_extinguisher_20261221T161834`) — PASS: FETCHED (GAZEBO, n=1)
- Drone phase: FOUND 0.034 m; pad 0.019 m; touchdown 0.254 m/s (watch item: > 0.25; MPC_LAND_SPEED 0.25 + tracking,
  limit 0.3 unchanged); uav_ugv min 1.637 m airborne; 0 contacts; no safety stop / never-event; in offboard heartbeat
  max 0.188 s, trajectory_setpoint 0.296 s (0 > 0.3; resolution: see 5.10.3); 39 false detections, 0 of the asked
  class + colour; RTF mean 0.955; WSL 2799 MB, container 800 MiB.
- Hexapod: nav out 64.6 s (teleport, A-B scan-measured), servo 1 step, grasp OK; carry walk 5.40 m path in 73.2 s
  (0.077 m/s, RTF 0.466, end error 0.006 m), door stop: 2 checks, aligned at 0.0016 m; held object slip max 0.154 m
  (final 0.019), tilt about base y up to 0.30 rad, base x 0.055 rad; held check OK; put-down look 0.0057 m;
  **ground truth: upright, 0.016 m from home**. Hexapod RTF 0.451, WSL 2784 MB, container 720 MiB.
- **Door crossings (ground truth): A-B teleport min footprint-frame gap 0.159 m, 0.001 m off centre; A-B walking
  0.152 m, 0.009 m off centre** (d2 before the fix: 0.006 m). Live-scan door centre vs true: 0.0007 m (out), 0.0032 m
  (carry); map centre 0.001 m here (the drone map was accurate at A-B in this run, so the scan was not needed to fix it).
- Host log (started by hand for this run, `host_monitor_manual.tsv`): load1 max 6.45, CPU busy max 47.8 %, iowait
  max 0.2 %, RAM available min 5184 MB, swap 0, GPU util max 78 %, max row gap 6.3 s (no VM pause); only our container.

### 5.10 Questions from the d2 runs (user 2026-12-21; saved logs, no new long runs)
1. **Gazebo freeze (RTF 0.016, run 151902): cause NOT found, no incident.** WSL journal ticks every 30 s with no gap in
   15:15-16:20 (the VM did not pause / sleep); no other container started or stopped (docker events); the GPU lock was
   ours. Kernel `dxgkio_* Ioctl failed` lines are present all day from 08:56 (not specific). No host CPU / GPU log
   existed. Now every Gazebo run script starts `scripts/host_monitor.sh` (CPU busy, iowait, load, RAM, swap, GPU util /
   memory / temperature / P-state, lock holder, containers, row gaps = VM pauses) + a summary line (test).
2. **Drone estimate 0.149 m (run 151902): cause CONFIRMED = PX4 heading lag after fast yaw turns.** EKF2's yaw was
   2.35-2.77 deg off the external-vision yaw at all 7 extinguisher detections (t 91.4-94.4 s, 3.3-4.0 m, 13-16 deg
   down); the error builds during the LOOK turns (up to ~230 deg/s) and decays over ~15 s. Re-projected with the
   true yaw the 7 errors drop from 0.111-0.173 m to 0.023-0.070 m. The good d2 run (0.032 m) saw the target at t 100-103 s
   with 0.2-0.5 deg yaw error; same distances and angles. Not fixed yet (user's choice: (a) EKF2_EVA_NOISE, (b) place
   detections with the external-vision heading at image time, (c) slower LOOK turns); the incident goes in with the fix.
3. **0.300 s setpoint gap at 94.51 s in both runs = logging resolution.** PX4's logger records trajectory_setpoint at
   most every 200 ms and offboard_control_mode every 100 ms (logged_topics.cpp in our image); both logs share the
   0.1 s grid. "0.300 s" = no new setpoint in one 0.1 s slot; the true gap is 0.1-0.3 s. At that slot the heartbeat came
   0.128 / 0.148 s late, at a re-plan (run 135708: a new EXPLORE_GO waypoint; run 151902: CONFIRM -> RETURN): the
   known planning stall (INC-2026-12-21-04), bridged. The reported setpoint gap cannot see gaps < 0.2 s.

### 5.11 Wrist-servo range (`results/s5a/grasp_servo_s5a_dev_v1_20261221T163007`; GAZEBO rig, 1 ms, n=5 per object per offset)
| offset | can | mini_extinguisher |
|---|---|---|
| 2 cm (S5b) | 5/5 | 5/5 |
| 7 cm (S5b) | 5/5 | 5/5 |
| **10 cm** | **3/5** | **3/5** |
| **15 cm** | **2/5** | **1/5** |
- Every failure (11/20) is the servo REFUSING (INCONSISTENT 7, TARGET_LOST 2, NOT_ALIGNED 2): no grasp at a wrong
  place, 0 knocked. Successful tries: estimate 3.5-4.3 mm from the truth, 1-3 steps. RTF 0.441, WSL 2733 MB,
  container 598 MiB, 1003 s wall; host: CPU busy max 63.6 %, load max 8.26, no VM pause, only our container.
- So the drone estimate must stay within ~7 cm for a reliable fetch; at 10-15 cm (the d2 heading-lag case, 0.149 m)
  the chain would most likely fail safe (FAILED_SERVO), not mis-grasp. n=5 per cell.

### 5.12 d3 small_box + yellow can distractor (`results/s5c/d3_small_box_can_distractor_20261221T164738`) — PASS: FETCHED (GAZEBO, n=1)
- Drone phase: FOUND 0.042 m; pad 0.103 m; touchdown 0.252 m/s (watch item); uav_ugv min 1.995 m airborne;
  0 contacts; no safety stop / never-event; in offboard heartbeat max 0.152 s, setpoint 0.252 s (0 > 0.3; 0.2 s log
  resolution); 40 false detections, 0 of the asked class + colour; RTF 0.998; 48.1 s drone mission; WSL 2869 MB.
- Hexapod: nav out 60.5 s (A-B teleport, scan-measured), servo ALIGNED 1 step, grasp OK; carry walk 4.77 m in 60.3 s
  (0.081 m/s mean of the sampled path; command 0.08), door stop 2 checks, aligned at 0.023 m; object tilt <= 0.078 rad;
  held check OK; put-down look 0.006 m; **ground truth upright, 0.013 m from home; distractor can moved 0.000 m**.
  Hexapod RTF 0.385, WSL 2848 MB, container 720 MiB.
- Door crossings (ground truth): A-B teleport gap 0.158 m / 0.002 m off centre; walking 0.168 m / 0.003 m off centre.
  Live-scan centre vs true: 0.0016 m, 0.0064 m (map 0.001 m).
- Host (both phases): CPU busy max 68.6 / 71.9 %, load max 4.0 / 6.6, RAM available min 5072 MB, swap 0, GPU max
  39 / 66 %, row gaps <= 5.7 s, only our container, lock ours.
- **Walk slip max 0.30 m (d2: 0.154 m) is a single sample after a 3.6-4.1 s sampler pause**, neighbours 0.03 / 0.04 m;
  hypothesis (not confirmed: per-query times were not logged): the robot and object poses come from two separate
  `gz model -p` calls, one slow, while the robot walks (0.08 m/s x 4 s ~ 0.3 m). Now each sample records the sim time
  spent on the pair (`pair_dt`); samples > 0.25 s are dropped from max_slip and counted (report only).

### 5.13 S7 readiness: mini_cone grasp check (`results/s5a/grasp_servo_s5c_mini_cone_v1_20261221T165756`; GAZEBO rig, 1 ms)
- Grasp height 0.065 m (rule: finger tips >= 5 mm above the 6 cm-wide lower step at 0.039 m; ours would grip only the
  2 cm tip, gurdy3's 0.05 is a side grasp); zone (-0.2575, 0); view pose [0, 2.15, -2.2, -1.2, 0] from the synthetic
  search (21 passing poses on a diagonal band; max estimate error 2.7 mm). User position lime (6.8, 5.0).
- **2 cm: 5/5, 7 cm: 5/5, 0 knocked**; servo estimate 2.3-3.7 mm from the truth, 0-2 steps. RTF 0.589, WSL 2752 MB,
  container 595 MiB, 488 s wall; host: CPU max 61.1 %, no VM pause, only our container.
- The cone rises only 0.033 m for the 0.05 m lift in all 10 tries (can / extinguisher 0.044-0.048, small_box 0.050):
  it slides ~1.5 cm down in the grip and then holds. Not run: a carry walk with the cone (slip in the walk unknown).
- mini_toolbox: NOT run. Its grasp is on a 2 cm handle along its 12 cm axis; our fingers close along base y and the
  robot does not know the toolbox yaw (no ground truth allowed): needs a wrist-camera yaw estimate + gripper / body
  yaw alignment first (user decision).

### 5.14 Heading fix re-measure: drone phases d1-d3 (GAZEBO, n=1 each, dev; DRONE_ONLY) — STOPPED: touchdown above the limit
User decisions 2026-12-21: (b) detections placed with the vision heading at the image time (flag
`vision_heading_detections`), (c) commanded heading ramped at <= 90 deg/s (flag `yaw_rate_cap`); both default OFF, on in
`s5c_chain.sh`; INC-2026-12-21-11 logged with the fix (ddb6118). Node-side stream log at full rate (StreamLog). Runs
with all eight drone flags; hexapod phase NOT run (DRONE_ONLY=true).

| run | result | estimate error | before the fix | pad | touchdown (GT) | uav_ugv min | contacts | RTF mean (min) | WSL peak |
|---|---|---|---|---|---|---|---|---|---|
| d1 `d1_can_20261221T180120` | FOUND | 0.064 m | 0.051 (145019) | 0.123 m | 0.250 m/s | 1.999 m | 0 | 0.984 (0.959) | 2873 MB |
| d2 `d2_extinguisher_20261221T180355` | FOUND | **0.019 m** | 0.149 (151902), 0.034 (161834) | 0.024 m | **0.356 m/s** | 1.577 m | 0 | 0.966 (0.918) | 2858 MB |
| d3 `d3_small_box_can_distractor_20261221T180654` | FOUND | 0.031 m | 0.042 (164738) | 0.094 m | **0.397 m/s** | 1.559 m | 0 | 0.947 (0.844) | 2898 MB |

- Estimate error n=1 per scenario: 0.019-0.064 m (before: 0.034-0.149). The d1 value is larger than before (0.064 vs
  0.051); n=1, not analysed. Heading-lag bias: not measured per detection in these runs (yaw innovations 0.02-1.57 rad
  max include the take-off alignment).
- False detections (asked class + colour: 0 in all): d1 15 of 18, d2 106 of 130, d3 32 of 49; in the pad / home zone
  1 / 4 / 1 (ignored).
- Setpoint gaps in offboard. ulog (0.2 s grid): trajectory_setpoint max 0.252 / 0.28 / 0.304 s. **Node side (new, full
  rate): max 0.436 / 0.48 / 0.508 s, 4 / 4 / 3 gaps > 0.3 s** (COM_OF_LOSS_T 1.0, no offboard loss). StreamGuard: max
  control-thread stall 0.459 / 0.551 / 0.618 s. HYPOTHESIS (not checked): the node stamps each send with the ROS sim
  clock, which only advances when the executor handles /clock; while the control thread stalls the clock freezes, so
  the guard's resends get the frozen time and the stall shows as one long "gap". Check: record wall time (monotonic) too.

**SAFETY: touchdown above `landing.touchdown_max_mps` 0.3 in d2 (0.356) and d3 (0.397)** (ground truth, the vertical
speed below 0.10 m; d1 0.250; every earlier run 0.249-0.254). Gazebo work stopped here (user rule: stop on any safety
violation). Found from the saved ulogs (no new runs):
- Both bad landings show the same pattern in PX4 AUTO_LAND at ~0.2-0.45 m height: PX4's estimated descent speed drops
  suddenly (d3 109.2 -> 109.4 s: 0.232 -> 0.171 m/s; d2 128.9 -> 129.1 s: 0.254 -> 0.201 m/s) with NO change in the
  vision data. The controller then cuts thrust (motors 0.734 -> 0.711) to get back to MPC_LAND_SPEED 0.25. The real
  drone speeds up to 0.40 m/s, and PX4's height falls 5-9 cm behind the vision height until touchdown.
- Ruled out (measured): late vision data (EV z vs ground truth best shift 0.01-0.02 s, max message gap 0.056 s);
  rejected vision fusion (EV height fused, test ratio <= 0.011); EKF resets (the 1 Hz "reset_pos_to_vision" flags are
  a republish: change counter constant at 4; z / vz reset counters unchanged in the window); yaw / horizontal motion (yaw
  steady to 0.01 deg, yaw rate 0, xy speed <= 0.05 m/s; so the yaw cap acts on nothing here); accelerometer bias jump
  (accel_bias z flat); the baro (innovations up to 0.29 m, but 0.41 m in the normal d1; noise 3.5 m).
- **Root cause NOT found.** Not known: what drives the vz estimate drop, and whether it is new with these runs (2 of 3)
  or rare before (0 of ~12 earlier landings). Next (user's decision): the EKF2 state / covariance (estimator_states)
  and IMU (sensor_combined) around the drop; whether ev_bridge sends a position variance; EKF2_EVP_NOISE 0.1 m vs a
  noise-free simulated EV.

### 5.15 mini_toolbox wrist yaw (HOST only; Gazebo check NOT RUN)
- gurdy3 `wrist_yaw.py` copied unchanged (sha256 87620f6f..., a test compares it with gurdy3 HEAD);
  `skyfetch_core/toolbox_yaw.py`: `best_roll` / `finger_axis_xy` adapted from gurdy3 grasp_test (provenance); the grasp
  is refused below confidence 0.5 (never guessed). `grasp_topdown.plan(..., roll)`; grasp height 0.09 (gurdy3: tips
  1 cm above the body top); wrist_sim renders rotated boxes; flag `ugv_wrist_yaw` (default OFF). Tests written first.
- View pose: the S7 rule (full view at 7 cm) passes 0 poses (the 12 cm body 7 cm off is cut by the border at every
  pose). With the rule written in skyfetch_core/servo.py (detected at 7 cm, full view and error <= ERR_MAX within 2 cm)
  plus the handle yaw within 3 deg at 12 yaws: 145 poses pass; chosen [0, 1.95, -2.1, -1.2, 0] (5 of 6 axis neighbours
  pass, max error 2.9 mm). Search time 21 min (host).
- Synthetic frames (MOCK, 2 mm noise): handle yaw within 3 deg at 12 yaws x (zone, 2 cm in 4 directions); roll puts the
  closing axis within 3 deg of across the bar at 18 yaws, plan feasible; servo -> yaw -> plan chain passes at 0 / 2 /
  7 cm in 8 directions with 8 different yaws. 364 host tests.
- Gazebo runner wired (`UGV_WRIST_YAW=true`; per-try object yaw from the dev file; the yaw error vs truth is recorded,
  never used). Dev file `tests/dev/s5c_mini_toolbox_v1.yaml`: the user's red mini_toolbox at (2.8, 5.2), yaws 0 / 37 /
  74 / 111 / 148 deg (test design, not a position); robot placement checked for all 10 tries (clearance 0.94-1.01 m).
- Gazebo check and the mini_cone carry walk: NOT RUN (no Gazebo until the touchdown cause is found).

### 5.16 Fast touchdowns: investigation from the saved logs (user 2026-12-21; no new runs)
All 20 saved landings with a ulog (10 S3/S4 explore runs, 10 S5c drone phases) compared.
1. **Range sensor / terrain: ruled out.** No distance_sensor topic in any log; cs_rng_hgt, cs_rng_terrain, cs_opt_flow,
   cs_opt_flow_terrain = 0 for the whole flight; dist_bottom_valid = 0. Only ground effect (cs_gnd_effect) switches
   on, ~0.6 s after AUTO_LAND, in every landing (good and bad).
2. **Hexapod stand-in: no evidence.** The uav_ugv minimum (1.56-1.58 vs 2.0 m) is during exploration (EXPLORE_LOOK /
   GO), not the landing. The stand-in is a static model that no drone sensor uses for its estimate (EV = simulator pose,
   no range sensor, baro = altitude). The same estimator events occur without it (S4 YOLO runs, see 3).
3. **What differs: missed IMU samples in PX4.** The estimate-lag event (PX4 height 5-13 cm above the vision height,
   est vz 0.08-0.19 m/s slower than the vision speed) is in 5 of 10 S5c drone phases and 0 of 10 S3/S4 landings;
   whether it breaks the limit depends on the height where it hits: at 0.6-1.0 m (d1 133547, d2 151902, d1 180120) the
   estimate recovers before the floor (0.19-0.25 m/s); at <= 0.3 m (d2 / d3 180355 / 180654) it does not (0.356 / 0.397).
   - In flight, sensor_combined (PX4's IMU stream, 4 ms) has gaps > 20 ms: 7 of 8 runs without YOLO have none (one
     run has 3); YOLO runs 0.9-15.7 per minute (8 of 12 runs with gaps > 0).
   - After an IMU gap > 20 ms (n = 41, all runs) the error of PX4's vz vs the vision speed changes by median 0.072 m/s
     within 0.5 s (66 % > 0.04); at random moments without a gap (n = 504) median 0.007 m/s (5 % > 0.04).
   - d3: IMU gap at 109.12 s -> est vz 0.232 -> 0.171 m/s from 109.27 s, before any thrust or accelerometer change ->
     motors 0.735 -> 0.714 -> the drone speeds up to 0.397 m/s. d2: gap 128.82 s -> drop from 128.97 s, same sequence.
   - Also ruled out: one-sided baro innovations (ground-effect deadzone; 13-21 per landing in EVERY run, same sizes;
     with 3.5 m baro noise the gain is far too small); the EKF time_slip as an EV timestamp error (constant slip
     ~220 ms during the clean part of the descent gives no offset).
   - **Confirmed chain (from the logs):** IMU samples missing in PX4 -> vz estimate error 0.07-0.27 m/s -> PX4 cuts thrust
     to correct it -> in the last ~0.3 m the touchdown is too fast.
   - **NOT confirmed: why PX4 misses IMU samples.** Gaps appear almost only with the camera + YOLO 2x2 tiling (about
     five inferences per frame, 5 Hz, 2 onnxruntime threads); host CPU 45-63 % busy, load ~7 of 12 CPUs during d3. In
     every saved run camera rendering and inference were on together, so the logs cannot separate them. No incident
     logged.
4. Setpoint stream log: wall time (monotonic) is now recorded next to sim time; the report shows gaps on both clocks
   and the count of sends that got a frozen sim-clock stamp (tests).

### 5.17 IMU-gap diagnostic: reading rule (FIXED BEFORE the runs, user-approved plan 2026-12-21)
Fixes built (tests first, default OFF): `detector_low_priority` (inference thread nice +10, 1 onnxruntime thread),
`detector_stop_on_return` (no inference from RETURN on). Diagnostic switch `diag_skip_inference` (default OFF, run A
only). Metric (`scripts/ulog_imu_gaps.py`, window = arming to the first AUTO_LAND): EKF2 time_slip growth (ms/min) and
IMU gaps > 12 ms per minute. Baseline from the saved runs (5.16): without YOLO (n=8) slip growth 0-20 ms/min, gaps
> 12 ms 0-2.6/min; with YOLO (n=12) 9 runs 136-325 ms/min and 13-69/min, 3 runs clean (0-34 ms/min, 0-6.4/min).
Runs (drone phase of d3 only, n=1 each, all drone flags as in 5.14):
- **A** camera on, YOLO pipeline on, `diag_skip_inference` ON (the detector is never called; the drone finds nothing
  and searches the whole world).
- **B** normal inference with `detector_low_priority` ON.
Reading rule:
- "No-YOLO range" = slip growth <= 25 ms/min AND gaps > 12 ms <= 3 /min.
- Inference load CONFIRMED as the gap source if A is in the no-YOLO range. If A has slip growth >= 100 ms/min, the
  camera / rendering pipeline is implicated and inference is NOT confirmed (stop, report). Between: not decided (report).
- B in the no-YOLO range = `detector_low_priority` works; else it does not (the stop-on-return fix still protects the
  final descent).
- Known limit, stated now: n = 1, and 3 of 12 YOLO runs were clean by themselves, so a clean A could be chance (about
  1 in 4). B gives a second, independent check of the same cause.

#### 5.17 result (GAZEBO, drone phase of d3, n=1 each)
| run | detector | search / result | touchdown (GT) | pad | slip growth | IMU gaps > 12 ms | > 20 ms | max IMU gap | WSL peak |
|---|---|---|---|---|---|---|---|---|---|
| A `d3_..._20261221T184400` | 350 frames, inference skipped | complete, NOT_FOUND (correct for the switch), 2.96 min flight | 0.250 m/s | 0.048 m | **27.0 ms/min** | **3.7 /min** | 1.0 /min | 36 ms | 2906 MB |
| B `d3_..._20261221T184842` | 62 frames, low priority, median 698 ms/frame | FOUND, error 0.032 m | 0.246 m/s | 0.086 m | **75.9 ms/min** | **7.9 /min** | 1.6 /min | 28 ms | 2819 MB |

- **Reading rule applied: A is NOT in the no-YOLO range (27.0 > 25 ms/min, 3.7 > 3 /min) and not >= 100 ms/min ->
  NOT DECIDED. Inference load is NOT confirmed as the gap source. B is not in the range -> `detector_low_priority`
  does not fix it.** The rule is not changed after the result. No incident logged; the d2/d3 rerun "with the fix" is
  NOT RUN (it was conditional on a confirmed cause).
- What the numbers do show (not a confirmation): with inference skipped the gap rate is far below the 9 YOLO runs
  with gaps (136-325 ms/min) but not zero, so the camera pipeline / other load also contributes; with low priority,
  inference became ~3x slower per frame (698 ms median) and gaps were still 7.9 /min.
- 0 contacts, no safety stop in A and B; uav_ugv min 1.773 / 1.759 m; RTF mean 0.995 / 0.987.
- Setpoint stream on the wall clock (new): max gap 0.156 / 0.155 s, 0 gaps > 0.2 s in both runs. On the ROS sim clock
  the same sends show gaps up to 0.972 / 0.368 s, with 121 / 23 sends stamped with a frozen sim clock. **The node-side
  sim-clock "gaps" (5.14: 0.44-0.51 s) are a clock artefact: the ROS sim clock freezes while the executor stalls; the
  sends themselves were <= 0.156 s apart.** PX4's ulog (0.2 s grid): trajectory_setpoint max 0.32 / 0.328 s.
- Detections B: 40 (16 true, 24 false, 0 of the asked class + colour, 0 in pad/home zones).

### 5.18 Run C (camera off) and the protective fix `detector_stop_on_return` (GAZEBO, drone phases, n=1 each)
User 2026-12-21: C = d3 drone phase with camera off + inference off (S3-style geometric target camera), same rule, as
the baseline with today's code; then d2 / d3 drone phases with `detector_stop_on_return` ON as a **protective fix
while the cause is only partly found**.

| run | camera / detector | result | est. error | touchdown (GT) | pad | uav_ugv min | contacts | WSL peak |
|---|---|---|---|---|---|---|---|---|
| C `d3_..._20261221T185711` | off / off | FOUND | 0.035 m | 0.245 m/s | 0.089 m | 1.544 m | 0 | 2712 MB |
| d2 fix `d2_..._20261221T190000` | on / stops at RETURN (100.5 s) | FOUND | 0.055 m | **0.248 m/s** | 0.028 m | 1.955 m | 0 | 2833 MB |
| d3 fix `d3_..._20261221T190230` | on / stops at RETURN (101.5 s) | FOUND | 0.050 m | **0.246 m/s** | 0.030 m | 1.544 m | 0 | 2880 MB |

IMU continuity per phase (`scripts/ulog_imu_gaps.py`; search = arming to the first RETURN/LANDING state, return/landing
= from there to touchdown). Columns: gaps > 12 ms /min, gaps > 20 ms /min, EKF time_slip growth ms/min.

| d2 / d3 drone phase | search | return / landing | touchdown |
|---|---|---|---|
| YOLO, no fix: d2 135708 | 21.0 / 4.2 / 151 | 4.5 / 4.5 / 54 | 0.253 |
| YOLO, no fix: d2 151902 | 50.2 / 7.2 / 280 | 52.8 / 13.2 / 387 | 0.229 |
| YOLO, no fix: d2 161834 | 36.4 / 3.0 / 158 | 80.2 / 16.0 / 513 | 0.254 |
| YOLO, no fix: d2 180355 | 40.7 / 4.3 / 223 | 36.2 / 4.5 / 154 | **0.356** |
| YOLO, no fix: d3 164738 | 0.0 / 0.0 / 0 | 0.0 / 0.0 / 37 | 0.252 |
| YOLO, no fix: d3 180654 | 21.9 / 1.7 / 162 | 113.9 / 21.7 / 456 | **0.397** |
| A: inference skipped, d3 184400 | 2.8 / 0.9 / 19 | 6.2 / 1.0 / 62 | 0.250 |
| B: low priority, d3 184842 | 8.7 / 1.7 / 83 | 0.0 / 0.0 / 41 | 0.246 |
| **C: camera off, d3 185711** | 3.5 / 0.0 / 42 | 5.3 / 0.0 / 0 | 0.245 |
| **fix: d2 190000** | 14.7 / 5.9 / 118 | **0.0 / 0.0 / 0** | 0.248 |
| **fix: d3 190230** | 9.5 / 1.6 / 57 | **4.6 / 0.0 / 37** | 0.246 |

- **Run C by the 5.17 rule** (whole flight, arming to AUTO_LAND): slip 38.6 ms/min, gaps > 12 ms 3.2 /min: also NOT in
  the "no-YOLO range" (<= 25, <= 3), which came from the S3 runs of 2026-12-20/21 morning. So with today's code the
  camera-off baseline itself sits just above that range. A (27.0 / 3.7) is at the same level as C (38.6 / 3.2).
- Reading (made AFTER the results, therefore not a confirmation and no incident): with the camera on but no inference
  (A) PX4's IMU stream is as continuous as with the camera off (C); the large gap rates (searching 15-50 /min, return
  / landing up to 114 /min, time_slip up to 513 ms/min) appear only while YOLO inference runs. Lowering the inference
  priority (B) did not remove them. Inference load is the likely source; still open: the mechanism by which an
  inference load on a 12-CPU host makes PX4 miss IMU samples (n = 1 per configuration).
- **Protective fix**: with `detector_stop_on_return` the return / landing phase is at the camera-off level (0.0 and
  4.6 gaps > 12 ms /min, 0 gaps > 20 ms) and both touchdowns are <= 0.25 m/s (n = 1 each). The SEARCH phase still has
  gaps (9.5-14.7 /min, slip 57-118 ms/min), so the vz estimate can still jump in flight (not at the floor). Limit: n = 2,
  a clean landing without the fix also happened (d3 164738).
- Setpoint stream, wall clock: max gap 0.158 / 0.151 / 0.141 s, 0 gaps > 0.2 s (sim-clock "gaps" 0.35-0.58 s with
  25-50 frozen stamps: the clock artefact of 5.17).
- Detections (asked class + colour false: 0 in all): d2 41 (4 true, 37 false), d3 47 (14 true, 33 false; 7 in the pad
  / home zones, ignored). The detector stopped at RETURN, so no frames were inferred after 100.5 / 101.5 s.

### 5.19 mini_toolbox grasp with the wrist-camera handle yaw (`results/s5a/grasp_servo_s5c_mini_toolbox_v1_20261221T190519`; GAZEBO rig, 1 ms, hexapod only)
User's position: red mini_toolbox at (2.8, 5.2); object turned 0 / 37 / 74 / 111 / 148 deg per try; `UGV_WRIST_YAW=true`
(flag `ugv_wrist_yaw`), servo on. **2 cm: 5/5. 7 cm: 4/5 (1 refusal), 0 knocked.** Every success lifted 0.050 m of
the 0.05 m lift, 0 sank. Servo estimate 1.0-2.4 mm from the truth, 0-2 steps.

| try | yaw | servo | handle yaw error | confidence | result |
|---|---|---|---|---|---|
| B0-B4 | 0 / 37 / 74 / 111 / 148 | ALIGNED(_ARM), 0 steps | 1.14 / 0.04 / 0.01 / **14.75** / 0.01 deg | 0.5 / 1 / 1 / **0.5** / 1 | 5 success |
| C0-C4 | same | 1-2 steps | 2.81 / 0.10 / 0.05 / **15.02** / 0.09 deg | 0.5 / 1 / 1 / **0.48** / 1 | 4 success, C3 refused |

- C3 refused correctly (confidence 0.48 < 0.5: handle top layer cut by the image border).
- **Finding: B3 passed the gate at confidence exactly 0.5 with a 14.75 deg yaw error** (also a partial view: the
  border halves the confidence) and still succeeded (the 2 cm bar in a 3.5 cm opening tolerates it). All 4 partial views
  (confidence 0.5 / 0.48) had 1.1-15 deg error; the 6 full views 0.01-0.10 deg. Whether partial views should be
  refused or re-viewed is the user's decision (not changed after this result).
- Host: WSL peak 2740 MB, container 617 MB, CPU busy max 69 %.

### 5.20 mini_cone carry walk (`results/s5a/grasp_walk_s5c_mini_cone_v1_20261221T191508`; GAZEBO rig, 1 ms, hexapod only)
Lime mini_cone at the user's (6.8, 5.0); mode B (2 cm), servo, grasp, then a 1 m carry walk with the gurdy2 policy
(CarryWalker, 20 Hz); n=5. **Grasp 5/5 (lifted 0.032-0.033 m of 0.05: sinks ~1.7 cm, as in 5.13). Walk 5/5 done, no
abort**, 0.973-0.991 m net, mean speed 0.058-0.074 m/s (<= 0.08 limit), end error 0.018-0.031 m, cmd period max
0.051-0.059 s, object tilt max 0.076-0.120 rad, body tilt max 0.061-0.066 rad, RTF 0.33-0.45.
- **Held after the walk: 5/5 by the fingers** (robot's own sensor: both fingers at 0.0205 m on the cone before and after
  the walk; a dropped object lets them close to ~0, as in the "empty" frames).
- **Slip NOT measured:** every slip sample paired robot and cone poses 0.54-4.2 s apart in sim time (pose queries are
  slow at RTF ~0.4), so all were dropped by the 0.25 s pairing rule; the raw 0.19-0.26 m values (tries 1-2) are
  unsynchronised and not used.
- **Finding for S7: the wrist held check does NOT fit the cone** (dev-tuned on can + extinguisher): it reads "fingers
  not apart" at 0.0205 m and sees the cone body below the gripper (near 0.38-0.65), so it says "not held" even right
  after the grasp. In the full chain a held cone would be reported as dropped (FAILED_DROPPED, no false FETCHED claim).
  Not retuned (needs a class-specific rule; user's decision).
- Host: WSL peak 2833 MB, container 697 MB, CPU busy max 54.5 %.

### 5.21 Toolbox re-view, robot-part mask (INC-2026-12-21-12), class-specific held check (user decisions 1-2, 2026-12-21)
**Re-view (host):** the servo view is already about as high as the arm can look at the zone (camera <= 0.267 m
above the floor), so no fixed higher pose exists; the re-view aims the wrist camera at the object the servo measured
(`config/review_poses.json`, 6342 reachable poses; highest pose aimed within 2 cm). Host model (wrist_sim): 204/204 uncut,
<= 0.26 deg. Tests first (`tests/test_toolbox_review.py`: a partial view never passes, whatever its confidence).

**Gazebo, 7 cm, n=5 (run 195726): 3/5, 2 refusals (C0, C3), 0 knocked.** Both refused tries re-viewed (arm reached
the pose within 2 mm) and were still "partial", with larger errors (13.5 / 31.2 deg). Diagnostic rerun with saved
frames (run 200432): the same 3/5, same tries.
**Root cause (INC-2026-12-21-12, from the saved frames):** the toolbox was fully inside every image. The gripper
finger (bottom corners of every wrist frame) and, in the re-views, a hexapod leg were 8.0-9.5 cm from the toolbox at
0.086-0.125 m height, inside gurdy3's object radius (9.5 cm) and handle layer (>= 0.08 m): they touched the border
(false partial) and pulled the axis. Only when the servo left the object ~3.5 cm to the side (ALIGNED_ARM) did a
finger enter the radius. The host renderer draws no robot parts, which is why it predicted 204/204. This was also the
cause of B3's 14.75 deg error in run 190519.
**Fix:** blank raised points that cannot be on the toolbox (> 6 cm from the measured object at handle height,
> 7.5 cm for any raised point) before gurdy3's estimate (copy unchanged). Saved frames: 0.01-0.09 deg, all uncut
(were 2.85-30.96 deg in the 4 refused views); verified on the frames it was diagnosed on, so a fresh run followed.
**Fresh Gazebo check after the fix (run 201659), 7 cm, n=5: 5/5, 0 knocked**, yaw error 0.00-0.08 deg, all read at
the first view (the re-view path was NOT exercised in Gazebo), servo 1.0-2.3 mm, lifted 0.050 m. WSL peak 2773 MB,
container 594 MB. Not re-run: the 2 cm set (5/5 before the fix).

**Held check per class** (flag `held_check_per_class`, default OFF; `tests/test_held_check_per_class.py`): fingers
within 3 mm of the object's half-width at the grasp height (can 0.033, mini_extinguisher 0.025, small_box 0.025,
mini_cone 0.0205, mini_toolbox 0.010; held frames matched within 0.1 mm; drops are >= 9.7 mm off) AND a per-class
wrist-view rule: can / extinguisher / small_box keep the old rule; mini_cone uses only the centre blank fraction
(>= 0.30: held 0.33-0.62, dropped 0.07-0.20, empty 0.00; **margin on the held side only 0.03**); mini_toolbox has no
view rule yet (fingers only). On every saved dev frame (can + extinguisher n=1 probe, cone n=5 tries x 4 frames):
held frames held, dropped / empty frames not held (28/28). small_box: no held frames of its own (old rule assumed).

### 5.22 Full-chain dev runs for S7 readiness (`tests/dev/s5c_dev_v2.yaml`, user positions; GAZEBO, n=1)
Run with the §12.20 procedure (detector_stop_on_return, ugv_wrist_yaw, held_check_per_class forced on).

**d5 lime mini_cone (6.8, 5.0), run 1 (202354): hexapod phase INVALID.** Drone phase: FOUND, estimate 0.021 m, pad
0.024 m, touchdown 0.252 m/s, uav_ugv min 1.546 m, 0 contacts, max setpoint gap 0.32 s (PX4 log; node wall 0.149 s),
77 detections (6 true, 71 false: traffic_cone 59 on walls; asked class + colour false 0); IMU gaps search
53.8 / 9.0 per min (> 12 / > 20 ms), **return/landing 17.0 / 0.0 per min** with the detector stopped (max 20 ms), slip
254 ms/min; WSL peak 2850 MB. The hexapod phase ran to the end, then the script crashed while saving
(`door_on` undefined after my flags change), so its record is lost. Fixed, with a test that checks the Gazebo-side
scripts for undefined names.

**d5 run 2 (203645): FAILED_DROPPED (no false claim).** Drone: FOUND 0.026 m, pad 0.025 m, touchdown 0.249 m/s,
uav_ugv min 1.588 m, 0 contacts, setpoint gap 0.316 s (node wall 0.159 s), 72 detections (5 true, 67 false; asked
class + colour false 0), IMU gaps search 1.9 / 0.0 per min, return/landing 0.0 / 0.0; WSL peak 2830 MB. Hexapod:
out-walk 6.8 m (teleport), D-A door gap 0.157 m; servo ALIGNED_ARM, grasp OK (fingers 0.0205); carry walk aborted
after 2.6 m of 7.1 m ("fingers closed"), held check "not held" (correct), cone left at (4.63, 4.75); hexapod RTF 0.53,
WSL peak 2738 MB.
**Root cause (from the saved files; not fixed, needs the user's decision):** the drone confirmed the cone early
(65.8 s) and returned, so its map is 20.5 % unknown, including the whole C-D wall south of the door (every cell
x 3.85-4.15, y 4.2-7.0 is unknown). `blocked_for_hexapod` treats unknown cells as passable, so both routes ran in a
straight line from room D to room C **through the C-D wall** (out 2.82 m and carry 2.78 m through unknown cells):
- the out leg teleported through the wall (teleport footprint clearance -0.34 m);
- the carry walk pushed into the wall at x ~ 4.25 for ~23 s (footprint clearance -0.15 m);
- the cone's tilt grew from ~0.03 to 0.94 rad and it fell out.
d1-d3 never showed this because their targets were in mapped rooms.
**d6 red mini_toolbox (2.8, 5.2): NOT RUN** (the same route bug can hit any target found before the rooms between
are mapped).

### 5.23 After INC-2026-12-22-01: d5 reruns (2026-12-22; GAZEBO, n=1 each) — STOPPED by a safety violation
Code: commit e3dce0d (option b `explore_until_hexapod_path`, `ugv_unknown_blocked`, `ugv_lidar_stop_guard`; all forced
on by s5c_chain.sh), then cab4bf2. MOCK first: d5 reproduced in the mock (its route crosses the C-D wall too; the mock
teleports through walls, so it had passed); with the flags every MOCK dev scenario (d1-d6) passes, 0 guard stops;
the guard alone stops d5 0.394 m before the wall (footprint 0.34). Route check: 0.3-0.8 s of planning on the host ->
runs in a worker thread in mission_node.

**Run 045259:** drone FOUND, estimate 0.017 m, pad 0.032 m, touchdown 0.248 m/s, uav_ugv min 1.554 m, 0 contacts,
setpoint gap 0.316 s (node wall 0.161 s); route check: known at the confirmation (1 check); 92 detections (6 true,
86 false; **1 false of the asked class + colour**, the first so far; the estimate was still right); IMU gaps search
26.0 / 8.7 per min (> 12 / > 20 ms), return/landing 2.3 / 0.0; WSL peak 2520 MB. **Hexapod phase crashed at the
first step**: `GazeboPort.scan` (latest scan attribute) shadowed the new `scan()` method. Fixed (`own_scan`) + a test
that finds attributes shadowing methods (it flags the old file).

**Run 050236: SAFETY VIOLATION, mission stopped.** uav_ugv distance **1.486 m** (ground truth; PX4 estimate 1.494) <
1.5 m while airborne in EXPLORE_GO at 106.75 s; never-monitor -> emergency land 0.68 m from the pad; no hexapod phase;
0 contacts; ABORTED reported (no false claim); WSL peak 2456 MB.
**Cause (PX4 log, confirmed mechanism):** the explorer's goals in room A near the pad were (1.40, 1.44) and
(1.51, 1.47), **1.611 m** from the hexapod stand-in at home: the planner keep-out is 1.5 + keepout_margin 0.15 =
1.65 m but is applied on 0.1 m grid cells, so a goal can sit ~0.04-0.07 m inside it. The drone was moving towards
the stand-in at 0.24 m/s when the setpoint changed and **overshot 0.117 m** towards it. Earlier runs' minima
(1.544-1.588 m) show this margin was nearly used up before. Not related to today's flags (the route check never ran:
no confirmation yet). **Not fixed: the user's decision** (the 1.5 m rule stays; options: a larger planner margin for
people / hexapod discs covering grid rounding + measured overshoot, an exact-distance setpoint check, and/or a speed
limit near keep-out discs). d6 NOT RUN.

### 5.24 After INC-2026-12-22-02 (keep-out 0.30 m + exact carrot/segment check): d5 + d6 (GAZEBO, n=1 each)
All §12.20-12.22 flags forced on by s5c_chain.sh. MOCK first: mission dev 3/3 and safety dev 13/14 (s12 = R12, as
before) with the flags; with ALL flags off, d02 now reports SEARCH_INCOMPLETE (room D strip next to D-A inside the
1.8 m disc around the hexapod at home; honest, no false claim; the test states it). Chain MOCK d1-d6 pass, 0
never-events.

| | d5 lime mini_cone (6.8, 5.0), run 052912 | d6 red mini_toolbox (2.8, 5.2), run 054439 |
|---|---|---|
| reported / pass | **FAILED_DROPPED** / no (no false claim) | **FETCHED / PASS** |
| drone | FOUND 0.015 m, pad 0.066 m, touchdown 0.250 | FOUND 0.033 m, pad 0.076 m, touchdown 0.248 |
| uav_ugv min (airborne) | **1.833 m** (was 1.486-1.588) | **1.855 m** |
| route check (option b) | known at the confirmation (1 check) | known at the confirmation (1 check) |
| contacts / setpoint gap (node wall) | 0 / 0.26 s (0.178) | 0 / 0.312 s (0.159) |
| detections (true / false / asked false) | 100 (7 / 93 / 0) | 195 (19 / 176 / 0) |
| IMU gaps per min search (> 12 / > 20 ms) | 8.0 / 3.6 | 33.0 / 8.4 |
| IMU gaps per min return/landing | **22.7 / 10.3** (max 48 ms) | 14.0 / 2.0 (max 28 ms) |
| hexapod route | out 7.55 m, carry 7.71 m via B-C + A-B; footprint gaps 0.147-0.159 m; wall clearance 0.158 m | out 3.07 m, carry 3.29 m via D-A; gaps 0.147-0.158 m |
| lidar guard | 0 stops (no false stop) | 0 stops |
| grasp / carry | servo ALIGNED, grasp ok; carry walk aborted after 3.7 of 7.7 m ("fingers closed"), cone left at (4.92, 2.26) | wrist yaw first view (error 4.54 deg, 1517 robot-part pixels masked), grasp ok, walk 3.2 m at 0.067 m/s, held check ok (fingers 0.0108 vs 0.010) |
| result | dropped; held check "not held" (correct) | put down 0.013 m from home, confirmed by the wrist look (own estimate 1.005, 3.012) |
| RAM (WSL peak drone / hexapod) | 2592 / 2595 MB | 2597 / 2625 MB |

**d5 drop (finding, cause NOT confirmed, no incident):** the cone swung in the grip about the base y axis
(tilt_by up to +-0.37 / -0.42 rad at 39.7 s and 50.7 s of the walk) and fell after 54 s; the 1 m rig walks stayed
<= 0.12 rad. The object pose sampling (~0.7 s) is too coarse to tell what excites the swing.
**R15:** with the detector stopped on return, d5's return/landing still had 22.7 gaps/min > 12 ms (10.3 > 20 ms);
touchdowns stayed at 0.248-0.250 m/s, but the protective fix does not keep the landing phase at the camera-off level.
