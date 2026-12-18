#!/usr/bin/env python3
"""Check a held-out suite file without revealing it: prints the sha256 and `OK`, or `rule id` lines only.

usage: .venv/bin/python scripts/check_heldout.py heldout/<suite>.yaml
"""
import hashlib
import sys
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from skyfetch_core.heldout_check import check  # noqa: E402


def main(argv: list[str]) -> int:
    if len(argv) != 2:
        print(__doc__.strip().splitlines()[-1]); return 2
    raw = Path(argv[1]).read_bytes()
    print(f"sha256 {hashlib.sha256(raw).hexdigest()}")
    try:
        data = yaml.safe_load(raw)
    except yaml.YAMLError:
        print("yaml_parse_error -"); return 1         # no parser message: it could quote content
    probs = check(data)
    for rule, item in sorted(set(probs)):
        print(f"{rule} {item}")
    print("OK" if not probs else f"{len(set(probs))} problem(s)")
    return 1 if probs else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
