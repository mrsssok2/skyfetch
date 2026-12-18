"""docs/incidents/incidents.jsonl format (docs/incidents/README.md, CLAUDE.md rule 7)."""
import json
import re
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LOG = ROOT / "docs" / "incidents" / "incidents.jsonl"
KEYS = {"id", "date", "robot", "symptom", "logs", "root_cause", "evidence", "fix_commit", "test_added"}
ROBOTS = ("uav", "ugv", "mission", "infra", "mock")


def check_record(rec: dict) -> list[str]:
    errs = []
    if set(rec) != KEYS:
        errs.append(f"keys {sorted(set(rec) ^ KEYS)}")
        return errs
    if not re.fullmatch(r"INC-\d{4}-\d{2}-\d{2}-\d{2}", rec["id"]):
        errs.append("id")
    try:
        datetime.fromisoformat(rec["date"].replace("Z", "+00:00"))
    except (AttributeError, ValueError):
        errs.append("date")
    if not (isinstance(rec["robot"], str) and rec["robot"].split(" ")[0] in ROBOTS):
        errs.append("robot")
    for k in ("symptom", "root_cause", "fix_commit", "test_added"):
        if not (isinstance(rec[k], str) and rec[k].strip()):
            errs.append(k)
    if not (isinstance(rec["logs"], list) and all(isinstance(x, str) for x in rec["logs"])):
        errs.append("logs")
    ev = rec["evidence"]
    if not (isinstance(ev, dict) and set(ev) == {"status", "lines", "missing"} and ev["status"] in ("complete", "partial")
            and isinstance(ev["lines"], list) and isinstance(ev["missing"], str)):
        errs.append("evidence")
    return errs


def test_log_format():
    ids = set()
    for n, line in enumerate(LOG.read_text().splitlines(), 1):
        if not line.strip():
            continue
        rec = json.loads(line)
        assert not check_record(rec), (n, check_record(rec))
        assert rec["id"] not in ids, f"duplicate id line {n}"
        ids.add(rec["id"])


def test_checker_rejects_bad_records():
    good = {"id": "INC-2026-12-18-01", "date": "2026-12-18T10:00:00Z", "robot": "uav (Gazebo)", "symptom": "s",
            "logs": [], "root_cause": "r", "evidence": {"status": "partial", "lines": [], "missing": "x"},
            "fix_commit": "abc", "test_added": "t"}
    assert check_record(good) == []
    assert "id" in check_record({**good, "id": "INC-1"})
    assert "robot" in check_record({**good, "robot": "drone"})
    assert check_record({k: v for k, v in good.items() if k != "root_cause"})
