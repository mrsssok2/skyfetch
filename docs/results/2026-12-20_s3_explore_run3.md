# S3 steps 3–4: exploration dev run 3 (2026-12-20)

**Kind of evidence:** GAZEBO + PX4 SITL v1.17.0, headless, 4 ms physics, drone only, one container, under the GPU lock.
**n = 1 run** (`results/s3/explore_20261220T182538`, code `97da29e`). `door_align_crossing` **ON for this run only**.
- A first attempt (`results/s3/explore_20261220T182438`) stopped before takeoff: slam_toolbox "Node not found" right after the node was seen (cause not confirmed: CLI discovery race?). `s3_run.sh` now steps through the lifecycle states with retries. Nothing flew.

**Outcome: mission COMPLETE (explore → NOT_FOUND → return → landed and disarmed on the pad, 0.033 m), but STOPPED by the rule.**
- **One crossing too tight: B-C C→B, max off-centre 0.0928 m** (> 0.07 m), prop–wall gap 0.113 m, 0 contacts.
- Cause: a 135° yaw step at the start of the slow crossing (INC-2026-12-20-11; fixed and tested, NOT re-flown).
- The other 10 crossings: 0.0195–0.0522 m.
- No never-event, no safety stop, 0 wall contacts (positive control after: 0 → 980).

## Door crossings (ground truth; zone ±0.6 m across the wall, span ±0.2 m, z > 0.3 m)

| t (s) | Door | Direction | Max off-centre | Min prop–wall gap | Contacts | Too tight |
|---|---|---|---|---|---|---|
| 82.4 | D-A | A→D | 0.0352 | 0.1156 | 0 | no |
| 105.5 | C-D | D→C | 0.0395 | 0.1143 | 0 | no |
| **140.7** | **B-C** | **C→B** | **0.0928** | **0.1129** | 0 | **YES** |
| 164.3 | B-C | B→C | 0.0357 | 0.1090 | 0 | no |
| 178.7 | C-D | C→D | 0.0211 | 0.1086 | 0 | no |
| 194.1 | D-A | D→A | 0.0265 | 0.1092 | 0 | no |
| 214.8 | D-A | A→D | 0.0382 | 0.0992 | 0 | no |
| 229.1 | C-D | D→C | 0.0451 | 0.1165 | 0 | no |
| 261.8 | C-D | C→D | 0.0522 | 0.0977 | 0 | no |
| 277.3 | D-A | D→A | 0.0195 | 0.1023 | 0 | no |

- Door A-B was never crossed (the route went through D, C and B).
- Door-zone visits without a crossing (exploring next to a door): D-A from D 0.278 / gap 0.206; B-C from C 0.269 / 0.202, 0.248 / 0.214, 0.221 / 0.212.
- **Every crossing was measured on the live scan and aligned first** (10 measurements, 10 aligned at 0.027–0.040 m, 0 retries, 0 failures).

## Door centre: live scan vs map vs truth (lateral = along the opening, the error that matters)

| t (s) | Door | Live scan: lateral / along | SLAM map (same door, at planning) |
|---|---|---|---|
| 77.45 | D-A | 0.001 / 0.025 | 0.07 lateral |
| 101.45 | C-D | 0.007 / 0.000 | 0.02 |
| 135.05 | B-C | 0.003 / 0.050 | 0.08 |
| 159.45 | B-C | 0.002 / 0.048 | 0.07 |
| 174.65 | C-D | 0.010 / 0.077 | 0.02 |
| 188.65 | D-A | 0.014 / 0.025 | 0.08 |
| 210.65 | D-A | 0.014 / 0.050 | 0.08 |
| 225.25 | C-D | 0.003 / 0.050 | 0.05 |
| 257.45 | C-D | 0.027 / 0.050 | 0.05 |
| 271.85 | D-A | 0.015 / 0.025 | 0.07 |

- Live scan lateral error: **0.001–0.027 m** (n = 10). The SLAM map alone gave 0.02–0.08 m.
- The along-axis error (0–0.077 m) only moves the centre point along the crossing line.

## Other measurements (n = 1)

| Measure | Value |
|---|---|
| Map: free known / walls known / false occupied | 95.5 % / 44.3 % / 275 cells |
| Rooms explored | A 94.9, B 95.5, C 96.0, D 95.7 % |
| Floor seen by the (geometric) camera | 94.3 % |
| Landing | 0.033 m from the pad; PX4 detected the landing (landed 296.5 s, DONE 298.5 s) — INC-09 fix works |
| Touchdown | **0.250 m/s**, see the profile below |
| PX4 vs ground truth, max | 0.035 m |
| Smallest prop–wall gap anywhere | 0.055 m at (5.33, 7.57), 240.3 s, exploring along room C's north wall (not a door; 4 of 472 trace samples < 0.10 m) |
| RTF | mean 1.000 (min 0.996, max 1.007, n = 51 windows of 5 s) |
| RAM | WSL used peak 2243 MB, available min 5699 MB; container peak 699 MiB; gz 562 MB RSS, mission_node 97 MB |
| GPU memory, whole GPU, peak | 758 MiB |

### Touchdown speed profile (ulog, PX4 estimate = EV from ground truth)
- AUTO_LAND from 288.33 s at h = 0.99 m.
- The descent reaches 0.25 m/s by 289.1 s, after a 0.265 m/s overshoot at h = 0.93 m.
- It then holds **0.249–0.250 m/s** to contact at 292.67 s, with no slow-down near the floor.
- Reason: `MPC_LAND_SPEED` 0.25 < `MPC_LAND_CRWL` 0.30, so PX4 lands at 0.25 m/s all the way.
- Touchdown 0.250 = the commanded land speed. The margin to the 0.3 m/s limit is 0.05 m/s by design.
- **Not above 0.25 m/s → the ulog cause trace was not triggered** (user rule).
- Runs 1 and 2 (0.277 / 0.291) were measured by the node from ground-truth finite differences on floor landings. This run's 0.250 used the same method. Their profiles were not saved; the node now saves the landing trace.

## Fixed after the run (host only, NOT re-flown)
- **INC-11:** at the approach point the drone turns to the door normal first (within `door_yaw_tol_deg` 10°), and only then settles and measures. The yaw setpoint then stays on the normal until the exit.
- The node saves the full landing trace (`land_trace`).

## Not run / open
- The yaw fix is NOT flown.
- Door A-B was not crossed by this exploration (it was crossed by the scripted doorway run 2).
- **Prop–wall gap 0.055 m away from doors:** the planner keeps 0.45 m from occupied cell *centres*, so to the wall surface it can be ~0.025 m less, and tracking error takes the rest. No rule covers wall gaps outside doors (no contact). Your decision whether this needs action.
