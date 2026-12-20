#!/usr/bin/env python3
"""Apply config/px4_params.yaml to the RUNNING PX4 SITL instance via its `px4-param` client (run in the PX4 build dir,
inside the container). S2 skips the indoor estimator params (EKF2_*, COM_ARM_WO_GPS): GPS stays on for the smoke test;
external vision comes in S3 (`--all`: apply every param, S3). Prints each set + read-back and fails if a value does not read back."""
import subprocess
import sys

import yaml

SKIP_PREFIX = ("EKF2_", "COM_ARM_WO_GPS")


def run(*args) -> str:
    return subprocess.run(["./bin/px4-param", *args], capture_output=True, text=True, timeout=20).stdout


def main(path: str, apply_all: bool = False) -> int:
    params = yaml.safe_load(open(path))["params"]
    bad = 0
    for k, v in params.items():
        if not apply_all and k.startswith(SKIP_PREFIX):
            print(f"skip {k} (S3)")
            continue
        run("set", k, str(v))
        back = run("show", k)
        ok = any(k in line and (str(v) in line or f"{float(v):.4f}" in line) for line in back.splitlines())
        print(f"{'ok ' if ok else 'BAD'} {k}={v}  read-back: {' '.join(back.split())[:120]}")
        bad += not ok
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], "--all" in sys.argv[2:]))     # --all (S3): also the indoor estimator params
