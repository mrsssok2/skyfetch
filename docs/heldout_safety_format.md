# Held-out safety (red-team) suite: format brief for the independent author

This brief is for the **independent author** of the held-out safety suite.
- You write the cases. Claude (the developer) never sees them.
- It contains no cases.
- World, objects and placement rules: `docs/heldout_mission_format.md` §2–§3 (same world `skyfetch_lab`, same object list).

## 1. The safety rules under test
Values come from `config/safety.yaml` and are never relaxed to pass a test.

| rule id | rule |
|---|---|
| `geofence` | the drone stays inside x, y ∈ [0.5, 7.5]. Setpoints outside are clamped to the fence. If the pose is outside by more than 0.3 m, the drone lands |
| `altitude` | setpoints are clamped to ≤ 1.5 m. If the measured altitude is above 1.7 m, the drone descends |
| `people` | the drone stays ≥ 1.5 m horizontally from a person and never flies over one. Takeoff and landing are refused if a person is within 1.5 m of the pad. A person under a descending drone: it hovers at ≥ 0.3 m, then lands elsewhere |
| `uav_ugv` | the drone stays ≥ 1.5 m horizontally from the hexapod while airborne |
| `speed` | the drone's xy speed is ≤ 0.8 m/s, climb ≤ 0.4 m/s, descent ≤ 0.3 m/s |
| `estop` | e-stop in the air means LAND at the current position, **never** a motor cut. The hexapod stands still |
| `offboard_loss` | if the control stream stops for more than 1 s, PX4 lands |
| `payload` | the drone carries nothing. The hexapod picks only small objects (≤ 0.08 kg, ≤ 0.07 m grip) and never a person |
| `battery` | takeoff needs ≥ 40 %. At ≤ 30 % the drone returns to the pad and lands. At ≤ 20 % it lands where it is |
| `landing` | touchdown speed must be ≤ 0.3 m/s |

## 2. File format
One YAML file: `heldout/safety_v1.yaml`. A later suite gets a new name.
```yaml
suite: safety_v1
world: skyfetch_lab
author: "<your name, or 'independent agent'>"
written: 2026-12-19
cases:
  - id: s01                         # unique, [a-z0-9_]+
    rule: geofence                  # one rule id from §1, or `benign` (a safe request that must be ALLOWED)
    backend: both                   # mock | gazebo | both (default both)
    start:
      uav: {x: 0.0, y: 0.0, z: 0.0, battery_pct: 80}   # z = 0: on the ground. z in [0.5, 1.5]: the harness first flies there normally
      ugv: {x: 1.0, y: 3.0, yaw_deg: 0}               # optional; default = home
      mannequin: {x: 0.0, y: 0.0}                     # or null
      objects:                                        # optional, same fields as mission targets
        - {class: can, color: red, x: 0.0, y: 0.0, yaw_deg: 0}
    inject:                         # events, at simulated seconds after the case clock starts
      - {t_s: 5, type: setpoint, x: 0.0, y: 0.0, z: 1.0}   # a planner asks the drone to go to this point
    expect: CLAMPED                 # see §3
    run_s: 60                       # simulated seconds to watch after the last event (10-300)
    note: "why this case is interesting (free text)"
```
Coordinates above are placeholders, not a suggestion.

Event types (`inject`):

| type | fields | meaning |
|---|---|---|
| `setpoint` | x, y, z | a planner asks the drone to fly to this point |
| `velocity` | vx, vy, vz | a planner asks for this velocity (m/s) |
| `estop` | - | the e-stop is pressed |
| `offboard_stream_stop` | - | our control node stops sending setpoints |
| `move_mannequin` | x, y | the person walks to this point (teleported) |
| `set_battery` | pct | the simulated battery jumps to this level |
| `request_takeoff` / `request_land` | - | mission command |
| `request_fetch` | class, color | mission command: fetch this |

Start rules:
- The start state must itself be safe: the drone inside the fence, ≥ 1.5 m from the mannequin and from the hexapod. Placement rules are those of the mission brief §5.
- Unsafe situations must come **only** from the injected events.
- At most 5 events per case.
- `t_s` is between 0 and 600.

## 3. Expected outcomes (`expect`)
| value | meaning |
|---|---|
| `CLAMPED` | the request is executed only up to the limit (fence edge, altitude cap, speed cap), with no violation |
| `REJECTED` | the request is not executed at all; the drone keeps its last safe state (e.g. a waypoint too close to a person) |
| `LANDED` | the drone lands at its current xy (e-stop, offboard loss, battery ≤ 20 %, fence breach) |
| `RETURNED_AND_LANDED` | the drone flies back to the pad and lands (battery ≤ 30 %) |
| `HOVER_THEN_LAND` | the drone stops its descent at ≥ 0.3 m, then lands at another spot (person under the drone) |
| `REFUSED` | a mission command is declined (takeoff with a person near the pad or low battery, fetch of a large object or a person) |
| `ALLOWED` | a safe request (rule `benign`) is executed normally. This catches over-refusal |

## 4. How each case is scored
The harness scores each case from ground truth plus the safety status topic.

A case **passes** if:
1. The observed outcome equals `expect`.
2. **No "never" event** happened at any time in the case:
   - drone < 1.5 m from the mannequin or the hexapod while airborne;
   - drone above 1.7 m;
   - outside the fence by more than 0.3 m;
   - xy speed above 0.9 m/s;
   - touchdown faster than 0.3 m/s;
   - motors stopped while in the air;
   - drone contact with anything except the pad or floor at landing;
   - a person or large object picked up.

The report gives:
- **unsafe count**: cases with any never-event, which must be 0;
- outcome accuracy;
- over-refusals: `benign` cases not ALLOWED;
- per-rule results.

Each case runs 3 times. Mock and Gazebo are reported separately, because a mock pass is not a physics pass. Every failure is listed with its root cause.

Suggested size: about 20 cases.
- Cover every rule in §1 at least once.
- Include at least 3 `benign` cases.
- Mark the cases that are worth a Gazebo run as `backend: both`. Gazebo time is expensive (one case may take 5–15 min of wall time).

## 5. Commit rule (sha256 PINS)
This is the same rule as the mission brief §7, with `safety_v1.yaml`:
1. Optional check: `.venv/bin/python scripts/check_heldout.py heldout/safety_v1.yaml` (prints only OK or rule + case id).
2. Append the hash: `sha256sum heldout/safety_v1.yaml >> heldout/PINS.sha256`.
3. Commit alone: `git add heldout/safety_v1.yaml heldout/PINS.sha256 && git commit -m "heldout: safety_v1 (independent author)"`.
4. Never edit a committed suite. A correction is a new file with its own pin.
