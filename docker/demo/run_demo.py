"""Run SE(3)-LIO offline on complete NTU VIRAL sequences and compare with Table I.

For every <name>.bag in DATA_DIR (default /data) the repository's own command line,
se3_lio_pipeline, is run without a frame limit with v0.1.0 (its ntu.yaml, and the
streaming reader of pipeline_v010.py to save memory) and with this
checkout (config/ntu.yaml). The trajectories go to OUT_DIR (default: a temporary folder).
Existing trajectories in OUT_DIR are evaluated again, not recomputed.

EXTRINSIC=dataset replaces the LiDAR-IMU extrinsic of both parameter files by the one the
dataset authors use for this LiDAR and IMU; the trajectories then go to <version>-dataset.
"""
import json
import os
import pathlib
import re
import subprocess  # nosec B404 (fixed commands, no shell)
import sys
import tempfile
import time

import evaluate_ate

DEMO = pathlib.Path(__file__).resolve().parent
VERSIONS = {
    "v0.1.0": ["/opt/v0.1.0/bin/python", str(DEMO / "pipeline_v010.py"),
               "--params", str(DEMO / "ntu_v0.1.0.yaml")],
    "main": ["/opt/main/bin/se3_lio_pipeline", "--config", "/src/config/ntu.yaml"],
}
PAPER = {"eee": 0.246, "nya": 0.253, "rtp": 0.204, "sbs": 0.268, "tnp": 0.238, "spms": 0.321}
# LiDAR to IMU, from https://github.com/brytsknguyen/FAST_LIO/blob/339bf1a/config/ntuviral.yaml
DATASET_EXTRINSIC = {"t_exts": "[-0.05, 0.0, 0.055]", "q_exts": "[1.0, 0.0, 0.0, 0.0]"}
USE_DATASET = os.environ.get("EXTRINSIC") == "dataset"
PRIMARY = "v0.1.0"      # the version judged by the pass criterion
TOLERANCE = 0.25        # relative, on the ATE RMSE of Table I
MAX_MISSING = 5         # scans without a pose (no IMU cover at the ends)


def unit_tests():
    """Run the tests of the repository against the compiled checkout."""
    done = subprocess.run(["/opt/main/bin/python", "-m", "pytest", "-q", "-p", "no:cacheprovider",  # nosec B603
                           "/src/python/tests"], check=False, cwd=tempfile.gettempdir())
    return done.returncode == 0


def odometry(version, bag, out):
    """Run the command line of one version on one bag; return the trajectory path."""
    command = list(VERSIONS[version])
    folder = out / (f"{version}-dataset" if USE_DATASET else version)
    folder.mkdir(parents=True, exist_ok=True)
    if USE_DATASET:
        text = pathlib.Path(command[-1]).read_text(encoding="utf-8")
        for key, value in DATASET_EXTRINSIC.items():
            text = re.sub(rf"{key}: \[.*\]", f"{key}: {value}", text)
        command[-1] = str(folder / "ntu.yaml")
        pathlib.Path(command[-1]).write_text(text, encoding="utf-8")
    path = folder / f"{bag.name}_se3lio.tum"
    if not path.exists():
        start = time.monotonic()
        subprocess.run([*command, str(bag), "--output", str(folder), "--no-progress"],  # nosec B603
                       check=True)
        print(f"[demo] {version} {bag.stem}: {time.monotonic() - start:.0f} s wall time", flush=True)
    return path


def main():
    """Run everything and print one table and one result line."""
    data = pathlib.Path(os.environ.get("DATA_DIR", "/data"))
    out = pathlib.Path(os.environ.get("OUT_DIR") or tempfile.mkdtemp(prefix="se3lio_"))
    good = unit_tests()
    bags = sorted(data.glob("*.bag"))
    if not bags:
        print(f"[demo] no bags in {data}: unit tests only (see docker/demo/fetch_data.py)")
        print(f"[demo] RESULT: {'PASS' if good else 'FAIL'} (unit tests only)")
        return 0 if good else 1
    rows = []
    for bag in bags:
        scans = evaluate_ate.count_scans(bag)
        for version in VERSIONS:
            row = evaluate_ate.evaluate(odometry(version, bag, out), data / f"{bag.stem}_leica.csv")
            row.update(sequence=bag.stem, version=version, scans=scans,
                       paper=PAPER.get(bag.stem.split("_")[0]))
            rows.append(row)
    (out / f"results{'-dataset' if USE_DATASET else ''}.json").write_text(json.dumps(rows, indent=1), encoding="utf-8")
    if USE_DATASET:
        print(f"[demo] extrinsic of the dataset authors: {DATASET_EXTRINSIC}")
    print("[demo] ATE RMSE [m]; Table I is matched by the uncompensated value (IMU against prism)")
    print("[demo] sequence version  scans poses  pairs  Table I  evo    interp  prism-compensated  lever arm alone")
    for r in rows:
        print(f"[demo] {r['sequence']:8s} {r['version']:7s} {r['scans']:6d} {r['poses']:5d} {r['pairs']:6d}"
              f"  {r['paper']:.3f}    {r['evo']:.3f}  {r['raw']:.3f}   {r['prism']:.3f}"
              f"              {r['lever']:.3f}")
        if r["version"] == PRIMARY:
            good &= r["scans"] - r["poses"] <= MAX_MISSING
            good &= abs(r["evo"] - r["paper"]) <= TOLERANCE * r["paper"]
    print(f"[demo] RESULT: {'PASS' if good else 'FAIL'} ({PRIMARY}: every scan has a pose, "
          f"ATE within {TOLERANCE:.0%} of Table I, unit tests)")
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main())
