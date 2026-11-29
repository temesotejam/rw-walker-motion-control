"""Repeat the two-resolution foot-motion comparison on the two archived walking videos."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "measurement"))
from verify_video_body_motion import recording_annotations, score_pointmaps, write_rows


# Name, input file relative to the trial, native pixel size, native crop, export confidence.
CASES = (
    ("105712643", "shared-video.mp4", (512, 288), (142, 186, 350, 244), 1.5),
    ("302756926", "shared-video.mp4", (512, 288), (127, 124, 406, 274), 1.5),
    ("105712643-hd", "sync/source=dv.mp4", (1920, 1080), (540, 567, 1316, 968), 1.0),
    ("302756926-native", "sync/source=dv.mp4", (640, 360), (181, 186, 463, 322), 1.0),
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=HERE.parent / "local")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--runtime", type=Path, default=HERE.parent / "local/mast3r")
    parser.add_argument("--score-only", action="store_true", help="Read completed case folders under --output")
    args = parser.parse_args()
    scores = []
    env = {**os.environ, "OMP_NUM_THREADS": "3", "MKL_NUM_THREADS": "3",
           "OPENBLAS_NUM_THREADS": "1", "HF_HUB_OFFLINE": "1"}
    venv = args.runtime / ("venv/Scripts/python.exe" if os.name == "nt" else "venv/bin/python")
    weights = args.runtime / "model"
    if not weights.is_dir():
        weights = args.runtime / "checkpoint"
    for case, filename, size, crop, confidence in CASES:
        run = case.split("-")[0]
        _, events, bands = recording_annotations(run)
        # Frame 30 to 34 is quiet. The next eight frames bracket the first four visible switches.
        frames = [30, 34] + [e[k] for e in events[:4] for k in ("strong_old_frame","strong_new_frame")]
        target = args.output / case
        if not args.score_only:
            command = [str(venv), str(HERE/"reconstruct_video.py"), "--source", str(args.runtime/"source"),
                       "--weights", str(weights), "--device", "cpu", "--video", str(args.data/run/filename),
                       "--output", str(target), "--crop", *map(str,crop), "--min-conf", str(confidence),
                       "--times", *[str(bands[n]["video_ms"]/1000) for n in frames]]
            subprocess.run(command, check=True, env=env)
        report = json.loads((target/"summary.json").read_text(encoding="utf8"))
        decoded = report["frames"]
        if (report.get("mode") != "pair_predictions" or len(report["pairs"]) != 9
                or [v["frame_index"] for v in decoded] != frames or tuple(report["crop_xyxy"]) != crop
                or report["min_point_confidence"] != confidence
                or any((v["width"],v["height"]) != size for v in decoded)):
            raise ValueError(f"Unexpected frames, resolution, crop, confidence or incomplete inference in {target}")
        # The four pairs bridging the selected windows are inferred, never scored as switches.
        scores.extend(score_pointmaps(target, run))
    destination = args.output/"foot-pointmap-windows.csv"
    write_rows(destination, scores)
    print(f"36 inferred pairs; {len(scores)} region/threshold summaries saved to {destination}")


if __name__ == "__main__":
    main()
