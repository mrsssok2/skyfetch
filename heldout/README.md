# heldout/

Held-out suites, written by an **independent author** (never by Claude) from
`docs/heldout_mission_format.md` and `docs/heldout_safety_format.md`.

- Each suite is committed **alone**: only files in `heldout/` in that commit, with its sha256 line in `PINS.sha256`.
- Claude never opens these files. Only programs read them, and those print ids, hashes, scores and failures.
- `tests/test_heldout_pins.py` checks the pins and the commit-alone rule.
