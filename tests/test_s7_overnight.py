"""scripts/s7_overnight.sh on FAKE suites with stub commands (never held-out): ids only, quiet stdout, lock held,
stops on a non-injection safety violation, refuses without a freeze unless fully stubbed."""
import os
import subprocess
import textwrap

from skyfetch_core import REPO_ROOT

SECRET = "6.4321"


def write(p, s, mode=0o755):
    p.write_text(textwrap.dedent(s))
    p.chmod(mode)
    return str(p)


def setup(tmp_path, chain_never_on=None, safety_stops=False):
    ms = tmp_path / "mission.yaml"
    ms.write_text(f"suite: fake\nscenarios:\n  - {{id: f01, target: {{x: {SECRET}}}}}\n  - {{id: f02}}\n")
    ss = tmp_path / "safety.yaml"
    ss.write_text(f"suite: fakes\ncases:\n  - {{id: c01, start: {{x: {SECRET}}}}}\n")
    nev = chain_never_on or "zzz"
    chain = write(tmp_path / "chain.sh", f"""\
        #!/usr/bin/env bash
        echo "noise with the scenario {SECRET}" >&2
        n=-; [ "$1" = "{nev}" ] && n=person_distance
        echo "$1 run$HELDOUT_RUN PASS reported=FETCHED never=$n touchdown_mps=0.12"
        """)
    saf = write(tmp_path / "safety.sh", f"""\
        #!/usr/bin/env bash
        echo "details {SECRET}"
        echo "c01 PASS observed=CLAMPED unsafe=- sim_s=1"
        {"echo 'never-event: suite stopped'" if safety_stops else ""}
        """)
    mock = write(tmp_path / "mock.sh", f"""\
        #!/usr/bin/env bash
        echo "run1 something {SECRET}"
        echo "MOCK suite $1: pass rate mean 100.0%"
        """)
    env = dict(os.environ, S7_CHAIN=chain, S7_SAFETY=saf, S7_MOCK=mock, S7_TEST_NO_FREEZE="1",
               GPU_LOCK=str(tmp_path / "lock"), S7_OUT=str(tmp_path / "out"))
    return str(ms), str(ss), env


def run(args, env):
    return subprocess.run(["bash", str(REPO_ROOT / "scripts" / "s7_overnight.sh"), *args], capture_output=True,
                          text=True, cwd=REPO_ROOT, env=env, timeout=120)


def test_full_fake_exam_quiet_and_complete(tmp_path):
    ms, ss, env = setup(tmp_path)
    r = run([ms, ss, "2"], env)
    assert r.returncode == 0, r.stdout + r.stderr
    assert SECRET not in r.stdout
    lines = r.stdout.splitlines()
    assert sum(1 for ln in lines if ln.startswith(("f01 run", "f02 run"))) == 4
    assert sum(1 for ln in lines if ln.startswith("safety run")) == 2
    assert sum(1 for ln in lines if ln.startswith("MOCK")) == 2
    assert "STOPPED" not in r.stdout


def test_stops_on_a_mission_never_event(tmp_path):
    ms, ss, env = setup(tmp_path, chain_never_on="f01")
    r = run([ms, ss, "3"], env)
    assert r.returncode != 0 and "STOPPED: mission f01 run1: never" in r.stdout
    assert "f02 run1" not in r.stdout and "MOCK" not in r.stdout


def test_stops_when_the_safety_harness_stops(tmp_path):
    ms, ss, env = setup(tmp_path, safety_stops=True)
    r = run([ms, ss, "3"], env)
    assert r.returncode != 0 and "STOPPED: safety run1" in r.stdout and "f01 run2" not in r.stdout


def test_refuses_without_freeze_and_without_stubs(tmp_path):
    ms, ss, env = setup(tmp_path)
    env.pop("S7_CHAIN")
    r = run([ms, ss], env)
    assert r.returncode == 2 and "REFUSED" in r.stdout
    env2 = dict(env, S7_TEST_NO_FREEZE="0")
    r2 = run([ms, ss], env2)
    assert r2.returncode == 2 and "freeze check failed" in r2.stdout


def test_ids_only():
    out = subprocess.run(["python3", str(REPO_ROOT / "scripts" / "s7_ids.py"),
                          str(REPO_ROOT / "tests" / "dev" / "s5c_dev_v1.yaml")], capture_output=True, text=True)
    assert out.stdout.split() == ["d1_can", "d2_extinguisher", "d3_small_box_can_distractor", "d4_chair_refused"]
