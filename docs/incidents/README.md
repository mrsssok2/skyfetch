# Incident log (`incidents.jsonl`)

One JSON object per line. Append one **whenever a root cause is found**, in the same commit as the fix (CLAUDE.md rule 7).
Only CONFIRMED root causes go here; hypotheses stay in `docs/results/`. `tests/test_incidents.py` checks the format.
Format adapted from gurdy4.

| field | meaning |
|---|---|
| `id` | `INC-YYYY-MM-DD-NN`, unique, NN = 01, 02, ... per day |
| `date` | when the incident happened (UTC, ISO 8601, e.g. `2026-12-19T14:05:00Z`) |
| `robot` | `uav`, `ugv`, `mission`, `infra` (Docker / lock / host), or `mock`, plus the backend in brackets, e.g. `uav (Gazebo)` |
| `symptom` | what was seen |
| `logs` | list of log / trace paths (`results/` is git-ignored; committed excerpts go in `tests/data/`) |
| `root_cause` | the confirmed cause |
| `evidence` | `{"status": "complete" \| "partial", "lines": [exact log lines], "missing": "what is missing, or empty"}` |
| `fix_commit` | the commit(s) with the fix (or `"this commit"` until it has a hash) |
| `test_added` | the test(s) that pin it, or an honest `"none: <why>"` |
