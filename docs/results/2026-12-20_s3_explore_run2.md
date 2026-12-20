# S3 steps 3–4: exploration dev run 2 (2026-12-20)

**Kind of evidence:** GAZEBO + PX4 SITL v1.17.0, headless, 4 ms physics, drone only, one container, under the GPU lock.
**n = 1 run** (`results/s3/explore_20261220T175411`, git-ignored; code `f0703a3`). `door_align_crossing` **ON for this run only**.
New in this run: door edges from the live scan, never crossing unaligned, the run-1 diagnostics.

**Outcome: STOPPED.**
- At the first door (D-A, from room A) the drone flew **into the doorway without stopping at the alignment point** (INC-2026-12-20-10).
  - In the door zone: max off-centre **0.0955 m** (> 0.07 m, so too tight by the rule), prop–wall gap **0.111 m**, **0 contacts**. It did not cross.
  - The scan measurement, taken from inside the opening, failed twice ("wall not seen on both sides"), so the door counted as not aligned and was never crossed.
  - The mission stopped (ABORTED). The closed-door keep-out contained the drone, so there was no path home, and it **landed in the doorway** at (1.99, 3.86).
- **PX4 again did not detect the floor landing.** This time the ulog was saved, and the root cause is found (INC-2026-12-20-09).
- No never-event (geofence, altitude, people). No safety stop.
- Ended by the mission node after 60 s armed on the floor (`why: px4_landing_not_detected`, PX4 not overridden). PX4 then detected the landing and disarmed 1.2 s after our setpoint stream stopped.

## Measured (n = 1)

| Measure | Value |
|---|---|
| Flight time | 103 s sim; takeoff 41 s, door 69.8–79.7 s, land from 79.7 s |
| True free cells known as free | 72.5 % |
| Walls known | 29.5 % |
| False occupied cells | 157 |
| Floor seen by the (geometric) camera | 30.1 % |
| Rooms explored (free known) | A 94.9 %, B 81.5 %, C 18.1 %, D 95.6 % (B and D seen by the lidar through the doors) |
| Door found on the lidar map | D-A: lateral 0.00 m, along 0.04 m |
| Doors measured by the scan | none (both attempts failed, inside the opening) |
| Door crossings | **0** |
| Door-zone visit | D-A from A, no crossing: off-centre 0.0955 m, gap 0.111 m, 0 contacts |
| Contacts | 0 during the flight; positive control after: 0 → 995 lines |
| PX4 vs ground truth, max | 0.032 m |
| Landing | in the doorway, 3.03 m from the pad; touchdown 0.291 m/s |
| RTF | mean 1.000 (min 0.996, max 1.008, n = 21 windows of 5 s) |
| RAM | WSL used peak 2223 MB, available min 5719 MB; container peak 714 MiB; gz 533 MB RSS, mission_node 96 MB |
| GPU memory, whole GPU, peak | 671 MiB |

## Root causes found and fixed after the run (host only, NOT re-flown)

**INC-09: PX4 floor landing never detected** (evidence complete, from the ulog). Our Flight kept streaming its hover `trajectory_setpoint` (vz NaN) during AUTO_LAND, on the same uORB topic as PX4's land task.
- Each of our messages reset the land detector's `in_descend`, so ground contact never held.
- Timeline: our last setpoint at 144.404 s → ground_contact 144.908 → landed 145.58 → disarm.
- **Fix:** in landing mode, Flight sends only the `offboard_control_mode` heartbeat, which keeps the landing abort working (tested).
- The mock PX4 now models this behaviour: mission mocks d01/d02 failed with the old Flight and pass with the fix.

**INC-10: approach waypoint on the door centre** (evidence partial). Two `align_path` defects can cause it; both are reproduced in tests and fixed:
- (a) The approach walked out from the centre and stopped at clearance artefacts next to the wall.
- (b) The door normal was oriented by the local path heading.
- **Now:**
  - the normal points from the side we come from;
  - the approach is 1.2 m, shortened to 1.0 m at most, on a line that is known free with no wall within 0.38 m;
  - the exit is at least 0.6 m. If the far side is not mapped that far, the path ends at the approach point (event `door_stop_before`);
  - the gate refuses to measure closer than 0.8 m to the door.
- A door failure now saves a map snapshot.

## Not run / open
- No door crossed in this run, so **the live-scan centreline is NOT tested in Gazebo**. The measurement algorithm is tested only on exact ray casts (MOCK).
- The scan path itself ran: 524 scans received, and the measurement code ran twice in the real pipeline.
- Return to the pad and a pad landing with the fixed Flight: NOT run.
- The closed-door keep-out (0.7 m) can contain the drone if a door fails closer than 0.7 m. The new 0.8 m measuring guard keeps a failing drone outside it. A test for exactly that combination is NOT written.
- Touchdown 0.291 m/s is close to the 0.3 m/s limit (run 1: 0.277). MPC_LAND_SPEED is 0.25.
