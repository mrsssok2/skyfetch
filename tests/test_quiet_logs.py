"""INC-2026-12-23-07 (S7 exam): during a liveness check I tailed m05's drone.log, which printed the scenario's target
class and position (s3_run.sh spawn line; quiet mode covered only stdout). Fix: in HELDOUT mode every log line that
names scenario content is replaced by a count; scripts/s7_status.sh gives liveness without reading case logs."""
import re
import subprocess

from skyfetch_core import REPO_ROOT

S3 = (REPO_ROOT / "scripts" / "s3_run.sh").read_text()
HX = (REPO_ROOT / "scripts" / "s5c_hexapod.sh").read_text()


def _echo_lines(src, pat):
    return [l for l in src.splitlines() if re.search(r"\becho\b|grep -a", l) and re.search(pat, l)]


def test_every_scenario_echo_is_guarded():
    for src, pats in ((S3, [r"\$TARGET_ARGS", r"\$TARGET \(z", r'grep -a "RESULT"']),
                      (HX, [r"spawn\.tsv\" \| tr", r"grep -a '\^RESULT'"])):
        for p in pats:
            ls = _echo_lines(src, p)
            assert ls, p
            for l in ls:
                assert "quiet" in l or "HELDOUT" in l or l.strip().startswith("else"), l


def test_quiet_function_behaves():
    out = subprocess.run(["bash", "-c", 'quiet() { [ "${HELDOUT:-false}" = true ]; }; '
                          'HELDOUT=true; quiet && echo Q; HELDOUT=false; quiet || echo L'], capture_output=True, text=True).stdout
    assert out.split() == ["Q", "L"]
    assert 'quiet() { [ "${HELDOUT:-false}" = true ]; }' in S3


def test_status_script_reads_no_case_log():
    s = (REPO_ROOT / "scripts" / "s7_status.sh").read_text()
    body = "\n".join(l for l in s.splitlines() if not l.lstrip().startswith("#"))
    for bad in ("drone.log", "hexapod.log", "run.log", "scenario.yaml", "explore.json", "heldout/"):
        assert bad not in body, bad
