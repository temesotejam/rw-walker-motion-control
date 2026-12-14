"""Run host-side checks for the active walking firmware and its offline tools."""
import argparse
from importlib.util import find_spec
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

from _project import ROOT
from fixtures.runtime_rwlog import write_fixture
from convert_rwlog_to_csv import parse_header


def checked(*command, **kwargs):
    subprocess.run(command, cwd=ROOT, check=True, **kwargs)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--node", default="node", help="Node.js executable (18 or newer)")
    parser.add_argument("--rwlog", type=Path, action="append", default=[],
                        help="Optional v37 walking recording for actual conversion and foot-angle replay")
    args = parser.parse_args()
    node = shutil.which(args.node)
    if not node or not shutil.which("g++"):
        parser.error("Put g++ and Node.js on PATH, or specify an installed Node.js executable with --node.")
    logs = [path.resolve(strict=True) for path in args.rwlog]
    if not logs:
        downloads = Path.home() / "Downloads"
        recordings = [downloads / "energy_control_autonomous_run_1_46492793.rwlog",
                      downloads / "energy_control_autonomous_run_2_201405726.rwlog"]
        if all(path.is_file() for path in recordings):
            logs = recordings
            print("Using the two v37 recordings found in Downloads.", flush=True)
        else:
            print("Optional v37 archive replay skipped: supply both local recordings with --rwlog.", flush=True)
    with tempfile.TemporaryDirectory(prefix="walker-host-") as space:
        tmp = Path(space)
        py = [sys.executable, "-B"]
        trial_root = tmp / "recordings"
        converted_trials = []
        for rwlog in logs:
            run_start_us = parse_header(rwlog.read_bytes())["run_start_us"]
            converted = trial_root / str(run_start_us)
            checked(*py, ROOT / "tools/convert_rwlog_to_csv.py", rwlog, "--out", converted)
            converted_trials.append(converted)
        event_env = dict(os.environ, WALKER_TEST_TRIALS=str(trial_root)) if logs else None
        checked(*py, "-m", "unittest", "discover", "-s", "test", "-p", "test_event_foot*.py", env=event_env)
        if find_spec("numpy"):
            checked(*py, "-m", "unittest", "discover", "-s", "test/simulator", "-t", "test")
        else:
            print("Simulator checks skipped: install NumPy to run them.", flush=True)
        for test in ("energy_admission_runner_v19", "energy_admission_metadata_v19", "half_cycle_energy_budget",
                     "foot_pipeline", "foot_native_geometry", "foot_cadence", "rwlog_v46_converter",
                     "foot_periodic40_flasher", "observed_transfers", "support_transfer_audit",
                     "support_transfer_replay", "http_client_queue", "gait_turn_run", "walking_trial_request",
                     "settled_walking_restart", "download_rwlog", "roller_step_lease", "step_energy_run"):
            checked(*py, ROOT / "test" / f"test_{test}.py")
        for test in ("periodic_foot", "mekf_host", "fore_aft_motion_guard", "support_transfer_plan", "small_arc_return", "right_arrival_energy", "return_history", "gait_turn_observer", "runtime_page_encoding",
                     "offline_run_export", "export_transport_recovery", "wifi_transport_restart", "return_recheck",
                     "step_energy_archive", "grid_line"):
            binary = tmp / (test + ".exe")
            source = [ROOT / "test" / f"test_{test}.cpp"]
            if test == "mekf_host":
                source.append(ROOT / "src/mekf6.cpp")
            checked("g++", "-std=c++17", "-O2", "-I", ROOT / "src", *source, "-o", binary)
            checked(binary, stdin=subprocess.DEVNULL)
        fixture = tmp / "synthetic-v56.rwlog"
        write_fixture(fixture)
        for test in ("runtime_web", "runtime_download", "runtime_export_retry", "live_status_web", "flasher_completion"):
            extra = [fixture] if test in ("runtime_download", "runtime_export_retry") else []
            checked(node, ROOT / "test" / f"test_{test}.js", *extra)
        for converted in converted_trials:
            checked(*py, ROOT / "analysis/measurement/replay_periodic_foot.py", tmp / "periodic_foot.exe", converted)
        for rwlog in logs:
            checked(node, ROOT / "test/test_runtime_download.js", rwlog, "--recorded")
    print("Active host checks passed.")


if __name__ == "__main__":
    main()
