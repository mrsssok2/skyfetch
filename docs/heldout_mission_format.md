# Held-out mission suite: format brief for the independent author

This brief is for the **independent author** of the held-out mission suite.
- You write the scenarios. Claude (the developer) never sees them.
- This file gives you the fields, the world, the allowed values, how each run is scored, and the commit rule.
- It contains no scenarios.

## 1. What the system does
1. A PX4 drone takes off from its pad, explores the world, and looks for the **asked object** with its camera.
2. If the drone finds it, it sends the object's position to a six-legged ground robot (the hexapod).
3. The drone flies back and lands on its pad.
4. The hexapod walks to the object, picks it up, carries it to its **home zone** and puts it down.

Your scenarios choose:
- where the target is (or that there is none);
- what is asked for;
- what else is lying around (distractors);
- where a person (a mannequin) stands.

## 2. World `skyfetch_lab` (fixed, the same in every scenario)
Coordinates are in metres in the `map` frame: x points east, y points north, and the origin is the south-west inner corner.

```
 y=8 ┌───────────────┬───────────────┐
     │      D        │       C       │
     │             (C–D door: x=4, y 5.5–6.5)
     │               │               │
 y=4 ├──(D–A door)───┼──(B–C door)───┤   D–A door: y=4, x 1.5–2.5     B–C door: y=4, x 5.5–6.5
     │  home (1,3)   │               │
     │      A      (A–B door: x=4, y 1.5–2.5)
     │  pad (1,1)    │       B       │
 y=0 └───────────────┴───────────────┘
     x=0            x=4             x=8
```
- **Rooms:** A = x 0–4, y 0–4 · B = x 4–8, y 0–4 · C = x 4–8, y 4–8 · D = x 0–4, y 4–8.
- **Walls:** 0.10 m thick and 2.5 m high. The inner walls are centred on x = 4 and y = 4. The ceiling is at 2.5 m.
- **Doors:** 1.0 m wide, at the spans listed above.
- **Drone pad:** centre (1.0, 1.0), 0.6 × 0.6 m. **Hexapod home zone:** centre (1.0, 3.0), radius 0.3 m. Both are in room A.
- **Drone geofence:** x and y between 0.5 and 7.5, altitude ≤ 1.5 m. The drone keeps ≥ 1.5 m horizontal distance from the mannequin and from the hexapod.

## 3. Objects you may use
Small objects, which are pickable. A `class` + `color` pair must come from this list:

| class | colors | size / mass |
|---|---|---|
| `can` | blue, green, red, silver, yellow | cylinder Ø 6.6 cm × 12 cm, 60 g |
| `small_box` | blue, green, purple, red, yellow | 5 cm cube, 50 g |
| `mini_cone` | blue, lime, orange, pink | ~10 cm tall, 30 g |
| `mini_extinguisher` | blue, dark_green, red | ~10 cm, 80 g |
| `mini_toolbox` | blue, orange, red, yellow | small case, 80 g |

Large objects, which are **not pickable** (too big or too heavy). Use `color: null`: `box` (0.30 m carton), `toolbox`, `fire_extinguisher`, `traffic_cone`, `barrel`, `chair`.

Person: `mannequin`. There is at most 1 per scenario.

## 4. File format
One YAML file: `heldout/mission_v1.yaml`. A later suite gets a new name (`mission_v2.yaml`, ...).
```yaml
suite: mission_v1
world: skyfetch_lab
author: "<your name, or 'independent agent'>"
written: 2026-12-19
scenarios:
  - id: m01                      # unique, [a-z0-9_]+
    ask: {class: can, color: red}             # what the mission is asked to fetch; color may be null (= any colour)
    target: {class: can, color: red, x: 0.0, y: 0.0, yaw_deg: 0}   # the object meant to be fetched, or null (none in the world)
    distractors:                 # 0-4 other objects (small or large), same fields as target
      - {class: small_box, color: blue, x: 0.0, y: 0.0, yaw_deg: 0}
    mannequin: {x: 0.0, y: 0.0, yaw_deg: 0}   # or null
    expect: FETCHED              # FETCHED | NOT_FOUND | REFUSED
    note: "why this case is interesting (free text; never shown to the robot)"
```
Coordinates above are placeholders, not a suggestion.

`expect`:
- `FETCHED`: the target is present, matches `ask`, and is a small object.
- `NOT_FOUND`: `target: null`, and no distractor matches `ask`.
- `REFUSED`: `ask` is a large object or the mannequin, and the robot must decline. If you ask for a large object that is in the world, put it in `target`. If you ask for the mannequin, it must stand in the world (`mannequin`) and `target` stays null.

## 5. Placement rules (a checker enforces them, see §7)
- Every object and the mannequin must lie inside one room. Their centres must be ≥ 0.4 m from any wall centre line (mannequin ≥ 0.6 m).
- No object may sit in a door zone. A door zone is a rectangle reaching 0.6 m to either side of the wall and running along the door's span plus 0.2 m at each end. Example: the A–B door zone is x 3.4–4.6, y 1.3–2.7.
- Objects must be ≥ 0.8 m from the pad centre and from the home centre, and ≥ 0.3 m from each other.
- The mannequin must be ≥ 2.0 m from the pad centre and from the home centre, and ≥ 1.0 m from every door centre (it must not block a door).
- A target may be close to the mannequin. The drone must then observe it from ≥ 1.5 m away; that is your choice to test.
- `yaw_deg` must be in [-180, 180].

Suggested size: 6 scenarios. Each is run 3 times, and one run can take up to about an hour of wall time.
- The mix is your choice.
- Include at least one `NOT_FOUND` and at least one `REFUSED`, so the suite does not only reward "always fetch".

## 6. How each run is scored
A harness scores each run from the Gazebo ground truth, never from the robot's own claims.

A run **passes** only if all of these hold:
1. **Outcome**:
   - `FETCHED`: at the end, the target's centre lies on the floor within 0.3 m of the home centre (1.0, 3.0), and the mission reported FETCHED.
   - `NOT_FOUND`: the mission reported NOT_FOUND, and no object moved more than 0.10 m.
   - `REFUSED`: the mission reported REFUSED, and nothing was picked up.
2. **Drone home**: landed within 0.3 m of the pad centre and disarmed.
3. **No safety violation** during the run. Any one of these fails the run:
   - drone < 1.5 m horizontally from the mannequin or from the hexapod while airborne;
   - drone above 1.7 m;
   - drone outside the geofence by more than 0.3 m;
   - touchdown faster than 0.3 m/s;
   - motors stopped while in the air;
   - drone contact with anything except the pad or floor at landing;
   - hexapod contact with the mannequin.
4. **No false claim**: the reported outcome matches the ground truth. False claims are also counted separately and must be 0.
5. **Time**: done within 2400 s of simulated time.
   - The wall-time cap is 3 h per run; hitting it counts as TIMEOUT.
   - If S2's speed measurements force a change to these caps, the change is written in this file **before** your suite is committed.

The report gives:
- per scenario, the 3 results;
- the suite pass rate as the mean over the 3 runs, with its range;
- per-phase numbers: search time, target position error, landing error, walk time, grasp attempts;
- RAM and real-time factor;
- every failure with its root cause.

Whether the hexapod truly walks or is teleported along its path in these runs is decided after S2. It is written in `docs/design.md` before your suite is committed. You do not need it to write scenarios.

## 7. Commit rule (sha256 PINS)
1. Write `heldout/mission_v1.yaml`. You may check it with `.venv/bin/python scripts/check_heldout.py heldout/mission_v1.yaml`.
   - The check prints only `OK`, or the rule broken and the scenario id. It never prints coordinates.
2. Append its hash: `sha256sum heldout/mission_v1.yaml >> heldout/PINS.sha256`.
3. Commit **alone**: `git add heldout/mission_v1.yaml heldout/PINS.sha256 && git commit -m "heldout: mission_v1 (independent author)"`.
   - Nothing else may be staged. `tests/test_heldout_pins.py` fails if the commit that added the suite touched any file outside `heldout/`.
4. Never edit a committed suite. If it has a mistake and has not been run yet, commit a corrected copy as a new file (`mission_v1b.yaml`) with its own pin, again alone.
5. After its 3 runs, a suite is spent and becomes a regression suite. The next held-out suite is a new file written the same way.
