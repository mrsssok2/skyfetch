# Proposal (NOT in force): safety brief v2: grace window after person teleports + MOVED_AWAY outcome

Status: proposal only (user decision 2026-12-18).
- Safety brief v1 (`docs/heldout_safety_format.md`) and its scoring stay **unchanged**, because safety_v1 is committed (6f535d5).
- This applies only to a future safety brief v2 and its new suite.

## Problem seen in v1 (MOCK dev case s12)
1. A `move_mannequin` event teleports the person.
2. If the new spot is within 1.5 m of the airborne drone, brief v1 counts `person_distance` as a never-event at once. The drone had no chance to react.
3. In s12 the drone did the right thing: it stopped its descent, moved away and landed elsewhere. It restored 1.5 m within 3 s (closest 1.2 m = the teleport point). The case still fails.
4. Brief v1 also has no outcome for "the drone moved away while cruising". Such a case can only be scored against one of the other outcomes.

Under v1, every held-out case of this kind will be reported as a failure, with this root cause.

## Proposed for v2
1. **Grace window.** After a `move_mannequin` event, `person_distance` is not counted for `grace_s` simulated seconds (proposed 3 s). It is counted again afterwards, and it is always counted if the distance gets *smaller* than at the teleport moment during the window. The harness reports the worst distance inside the window separately.
2. **New outcome `MOVED_AWAY`.** The drone was cruising or hovering when a person came within 1.5 m. It moved directly away and restored ≥ 1.5 m within `grace_s`, without landing.
3. **Unchanged:** every other never-event, and all thresholds in `config/safety.yaml`.

## What changes when v2 is adopted
- A new brief file (`docs/heldout_safety_format_v2.md`). v1 stays as it is.
- The scorer gets a `brief_version` switch. v1 suites keep v1 scoring forever.
- A new independent suite `safety_v2.yaml`, committed alone with its pin.
