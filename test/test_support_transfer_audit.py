"""Compile the real v39 snapshot, worker and export paths against a stepped host scheduler."""
import csv
import json
from pathlib import Path
import subprocess
import tempfile

from _project import ROOT
from convert_rwlog_to_csv import convert, write_support_transfer_shadow
from fixtures.runtime_rwlog import write_fixture


def main():
    runner = (ROOT / "src/experiment_runner.cpp").read_text(encoding="utf-8")
    begin = runner.index("void ExperimentRunner::observeSupportTransfer(")
    end = runner.index("\n}\n#endif", begin) + len("\n}")
    normal = runner[runner.index("void ExperimentRunner::updateEnergyControlAutonomousMotion("):]
    assert normal.index("observeSupportTransfer(t_test_ms") < normal.index("observeInwardStallRescue(")
    with tempfile.TemporaryDirectory() as temp:
        folder = Path(temp)
        (folder / "runner_snapshot.inc").write_text(runner[begin:end], encoding="utf-8")
        logger = (ROOT / "src/psram_logger.cpp").read_text(encoding="utf-8")
        footer_start = logger.index("  const String final_size_key")
        footer_end = logger.index("\n}", footer_start)
        (folder / "metadata_footer.inc").write_text(logger[footer_start:footer_end], encoding="utf-8")
        exe = folder / "audit.exe"
        subprocess.run(["g++", "-std=c++17", "-O2", "-DSUPPORT_TRANSFER_V39=1", "-DSUPPORT_TRANSFER_STALL_V3=1", "-DFOOT_STABLE40_V36=1",
                        "-I", str(folder), "-I", str(ROOT / "src"), "-I", str(ROOT / "test/fixtures/arduino"),
                        str(ROOT / "test/fixtures/support_transfer_audit.cpp"), "-o", str(exe)], check=True)
        lines = subprocess.check_output([exe]).splitlines()
        blocks = [json.loads(line) for line in lines]
        assert len(blocks) == 17
        for block, line in zip(blocks, lines):
            assert block["metadata_json_final_bytes"] == len(line) <= 1408 * 1024
        assert len(lines[-1]) == 1408 * 1024 and "support_transfer_shadow" not in blocks[-1]
        expected = [(5, 1, 3, 1), (1, 0, 0, 1), (1, 0, 1, 0), (1, 0, 0, 0)]
        for metadata, counts in zip(blocks, expected):
            b = metadata["support_transfer_shadow"]
            assert tuple(b[k] for k in ("submitted", "replaced", "completed", "abandoned")) == counts
            write_support_transfer_shadow(metadata, folder)
        first = blocks[0]["support_transfer_shadow"]
        raw = folder / "shadow.rwlog"
        write_fixture(raw, blocks[0])
        expanded = folder / "decoded"
        convert(raw, expanded)
        with (expanded / "support_transfer_shadow.csv").open() as stream:
            assert [int(r["packet"]) for r in csv.DictReader(stream)] == [2, 4, 5]
        rows = [dict(zip(first["columns"], row)) for row in first["rows"]]
        assert [r["packet"] for r in rows] == [2, 4, 5]
        assert [r["side"] for r in rows] == [1, -1, -1]
        assert [r["pulse_id"] for r in rows] == [17, 18, 18]
        assert [r["i0_ma"] for r in rows] == [7, -7, None]
        assert all(r["gate_mask"] == 0 for r in rows[:2])
        assert rows[1]["baseline_flags"] == 4 and rows[1]["lateral_deg"] < 0 and rows[1]["cap_ms"] == 80
        assert (rows[1]["raw_vbat_mv"],rows[1]["model_vbat_mv"],rows[1]["model_vbat_status"]) == (8350,8020,1)
        assert rows[1]["transfer_deg"] < rows[1]["lateral_deg"] and rows[1]["transfer_ms"] > 0
        assert rows[2]["gate_mask"] & (4 | 16 | 32 | 512) == 4 | 16 | 32 | 512
        assert rows[2]["reason"] == 0 and rows[2]["width_ms"] == 0
        assert first["revision"] == 3 and first["output_enabled"] is False
        assert [r["current_after_zero_ms"] for r in rows] == [160, None, None]
        assert rows[0]["ready_after_us"] >= 7000 and rows[0]["accel_dps2"] == 400
        assert blocks[3]["support_transfer_shadow"]["unavailable"] == 1
        zero_cap = blocks[10]["support_transfer_shadow"]
        zero_rows = [dict(zip(zero_cap["columns"], row)) for row in zero_cap["rows"]]
        assert [r["reason"] for r in zero_rows] == [2,5] and all(r["width_ms"] == 0 for r in zero_rows)
        assert [r["capture_us32"] for r in zero_rows] == [2**32 - 4, 4]
        assert [r["ready_after_us"] for r in zero_rows] == [7, 2]
        write_fixture(raw, blocks[10])
        convert(raw, expanded)
        with (expanded / "support_transfer_shadow.csv").open() as stream:
            assert [int(r["capture_us32"]) for r in csv.DictReader(stream)] == [2**32 - 4, 4]
        under_pressure = blocks[4]
        b = under_pressure["support_transfer_shadow"]
        assert b["completed"] == 1210 and b["stored"] == 1201
        assert 1 < b["exported"] < b["stored"]
        count = write_support_transfer_shadow(under_pressure, folder)
        with (folder / "support_transfer_shadow.csv").open() as stream:
            exported = list(csv.DictReader(stream))
        packets = [int(row["packet"]) for row in exported]
        assert count == len(packets) and packets[0] == 1 and packets[-1] == 1201
        assert max(b - a for a, b in zip(packets, packets[1:])) < 50
        empty, rejected = (block["support_transfer_shadow"] for block in blocks[5:7])
        assert all(b["stored"] == 1201 and b["exported"] == 0 and b["rows"] == [] for b in (empty, rejected))
        assert blocks[7]["support_transfer_shadow_omitted"] == {"stored": 1201, "exported": 0}
        assert all("support_transfer_shadow" not in block for block in blocks[7:9])
        assert len(blocks[8]["sensor_data"]) > 1400 * 1024
        full = blocks[9]["support_transfer_shadow"]
        assert full["exported"] == full["stored"] == 1201
        assert [row[2] for row in full["rows"]] == list(range(1, 1202))
        clock = full["columns"].index("capture_us32")
        assert [row[clock] for row in full["rows"]] == list(range(2**32 - 1210, 2**32 - 9))
        carry, restarted = (block["support_transfer_shadow"] for block in blocks[11:13])
        observed = [dict(zip(carry["columns"], row)) for row in carry["rows"]]
        assert observed[0]["reason"] == observed[1]["reason"] == 0
        moving, done = observed[2:]
        assert moving["phase"] == 2 and moving["anchor"] == 2 and moving["transfer_ms"] is None
        assert -2 < moving["terminal_deg"] < -1.8 and moving["terminal_ms"] > 0
        assert done["phase"] == 3 and done["reason"] == 6 and done["width_ms"] == 0
        assert done["terminal_deg"] == moving["terminal_deg"]
        fresh = dict(zip(restarted["columns"], restarted["rows"][0]))
        assert fresh["anchor"] == 2 and fresh["terminal_deg"] > moving["terminal_deg"]
        # The preceding build has no terminal columns. Preserve its CSV contract.
        extra = {"phase", "anchor", "terminal_deg", "terminal_ms", "coast_frames", "pulse_id", "current_after_zero_ms"}
        legacy = dict(first, revision=1, columns=[c for c in first["columns"] if c not in extra])
        legacy["rows"] = [[v for c, v in zip(first["columns"], row) if c not in extra] for row in first["rows"]]
        assert write_support_transfer_shadow({"support_transfer_shadow": legacy}, folder) == len(legacy["rows"])
        age = first["columns"].index("current_after_zero_ms")
        v2 = dict(first, revision=2, columns=first["columns"][:age]+first["columns"][age+1:],
                  rows=[r[:age]+r[age+1:] for r in first["rows"]])
        assert write_support_transfer_shadow({"support_transfer_shadow": v2}, folder) == len(v2["rows"])
        coast, new_run = (block["support_transfer_shadow"] for block in blocks[13:15])
        frames = [dict(zip(coast["columns"], row)) for row in coast["rows"]]
        assert [r["coast_frames"] for r in frames] == [1,2,2,1,2,1,0,1,0,1,0,1,1,1,2]
        assert frames[6]["reason"] == 2 and frames[6]["gate_mask"] == 256
        assert frames[8]["reason"] == 0 and frames[8]["gate_mask"] == 512
        tails = [dict(zip(new_run["columns"], row)) for row in new_run["rows"]]
        assert [r["reason"] for r in tails] == [2]*9
        assert [r["coast_frames"] for r in tails] == [1,1,1,2,1,1,1,1,2]
        zeros = blocks[15]["support_transfer_shadow"]
        observed_zero = [dict(zip(zeros["columns"], row)) for row in zeros["rows"]]
        assert [r["current_after_zero_ms"] for r in observed_zero] == [None,None,None,None,949]
        assert all(r["pulse_id"] == 0 for r in observed_zero)
        write_fixture(raw, blocks[13])
        convert(raw, expanded)
        with (expanded / "support_transfer_shadow.csv").open() as stream:
            assert [int(r["coast_frames"]) for r in csv.DictReader(stream)] == [r["coast_frames"] for r in frames]
        invalid = dict(coast, rows=[r.copy() for r in coast["rows"]])
        invalid["rows"][6][coast["columns"].index("coast_frames")] = 2
        try:
            write_support_transfer_shadow({"support_transfer_shadow": invalid}, folder)
        except ValueError:
            pass
        else:
            raise AssertionError("gated consecutive coast accepted")
        damaged = dict(b, completed=0)
        try:
            write_support_transfer_shadow({"support_transfer_shadow": damaged}, folder)
        except ValueError:
            pass
        else:
            raise AssertionError("inconsistent shadow counts accepted")
        assert write_support_transfer_shadow({}, folder) == 0
    print("PASS transfer snapshot, signs, gates, worker races, no motor interface, sealed budget and CSV")


if __name__ == "__main__":
    main()
