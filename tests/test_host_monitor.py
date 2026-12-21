"""Every Gazebo run script logs the host (user 2026-12-21 after the d2 freeze): scripts/host_monitor.sh started next to
the RAM sampler and stopped in the cleanup, plus a host summary line."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RUNS = ["scripts/s3_run.sh", "scripts/s5c_hexapod.sh", "scripts/s5a_grasp.sh", "scripts/s2_smoke.sh"]


def test_every_gazebo_run_script_starts_and_stops_the_host_monitor():
    for f in RUNS:
        s = (ROOT / f).read_text()
        assert 'scripts/host_monitor.sh "$out/host.tsv"' in s and "hostmon=$!" in s, f
        assert '"${hostmon:-}"' in s, f                     # killed by its exact PID in cleanup
        assert "host_summary" in s, f


def test_host_summary_reads_a_monitor_file(tmp_path):
    import subprocess
    t = tmp_path / "host.tsv"
    t.write_text("wall_unix\tuptime_s\tload1\tcpu_busy_pct\tiowait_pct\tmem_avail_mb\tswap_used_mb\tgpu_util_pct\t"
                 "gpu_mem_mb\tgpu_temp_c\tgpu_pstate\tlock_owner\tcontainers\tgap_s\tuptime_gap_s\n"
                 "1\t10\t3.1\t40.0\t0.1\t5000\t0\t20\t400\t60\tP0\tskyfetch:x\ta:img;\tNA\tNA\n"
                 "6\t15\t7.5\t95.5\t2.0\t4000\t12\t99\t900\t70\tP0\tgurdy3:y\ta:img;b:img2;\t65.0\t5.0\n")
    out = subprocess.run(["bash", str(ROOT / "scripts/host_summary.sh"), str(t)], capture_output=True, text=True).stdout
    assert "load1_max=7.50" in out and "cpu_busy_max=95.5" in out and "mem_avail_min_mb=4000" in out
    assert "swap_used_max_mb=12" in out and "gpu_util_max=99" in out and "max_row_gap_s=65.0" in out
    assert "lock_owners=gurdy3:y,skyfetch:x" in out and "containers=a,b" in out
