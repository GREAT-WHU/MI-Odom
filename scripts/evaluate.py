#!/usr/bin/env python3
"""Evaluate relative attitude over travelled distance."""
import argparse
import datetime
import json
from pathlib import Path
import subprocess

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from distance import arc, segments, sim_dist
from inputs import ROOT, configuration, latest_simulation, options, real_bag, validate
from score import metrics, rot


def replay(args, bag):
    exe = ROOT / "devel/lib/mimu/mimu_replay"
    if not exe.is_file():
        raise SystemExit("Run bash build.sh first.")
    if not bag.is_file():
        raise SystemExit("Bag not found: " + str(bag))
    stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    folder = ROOT / "evaluation" / args.mode / stamp
    folder.mkdir(parents=True)
    cfg = configuration(args, folder)
    info = {"mode": args.mode, "bag": str(bag), "bias_prior": args.bias_prior,
            "imus": args.imus, "court": args.court if args.mode == "real" else None}
    (folder / "input.json").write_text(json.dumps(info, indent=2))
    skip = "5" if args.mode == "simu" else "1"
    print("Replay directory:", folder, flush=True)
    with (folder / "run.log").open("w") as log:
        cmd = [str(exe), str(cfg), str(bag), str(folder), skip]
        subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, check=True)
    return folder / "mimu_output"


def score_real(output, reference):
    raw = np.loadtxt(reference, ndmin=2)
    if (raw.shape[1] != 8 or len(raw) < 2 or not np.isfinite(raw).all()
            or np.any(np.diff(raw[:, 0]) <= 0)):
        raise SystemExit("Expected ordered TUM poses: time x y z qx qy qz qw")
    t, x = rot(output)
    distance = arc(raw[:, 1:4])
    valid = (raw[:, 0] >= t[0]) & (raw[:, 0] <= t[-1])
    if np.count_nonzero(valid) < 2 or np.ptp(distance[valid]) <= 0:
        raise SystemExit("Insufficient moving overlap. Check the reference clock and frame.")
    u = raw[valid, 0]
    ref = Rotation.from_quat(raw[valid, 4:8])
    est = Slerp(t, x)(u)
    result = metrics(u, est, ref)
    lengths = np.arange(1, 6) * 0.1 * distance[-1]
    result.update(full_m=distance[-1], length_m=np.ptp(distance[valid]),
                  full_segments=segments(u, ref, est, distance[valid], lengths),
                  reference=str(reference))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["simu", "real"])
    options(parser)
    parser.add_argument("--run", type=Path, help="Score an existing mimu_output directory")
    parser.add_argument("--dataset", type=Path, help="Simulation bag and truth directory")
    parser.add_argument("--reference", type=Path, help="Real trajectory in TUM format")
    args = parser.parse_args()
    validate(parser, args)
    if args.run:
        out = args.run.resolve()
        record = out.parent / "input.json"
        if record.is_file():
            info = json.loads(record.read_text())
            if info["mode"] != args.mode:
                parser.error("The saved result belongs to a different mode")
            if args.mode == "simu" and not args.dataset:
                args.dataset = Path(info["bag"]).parent
            if args.mode == "real" and info.get("court") and args.court != info["court"]:
                parser.error("--court must match the recorded sequence")
    if args.mode == "simu":
        ds = (args.dataset or latest_simulation()).resolve()
        if not (ds / "trajectory.json").is_file():
            parser.error("Missing simulation truth. Run bash run.sh generate first.")
        if not args.run:
            out = replay(args, ds / "simu_imus.bag")
        result = sim_dist(ds, [out])[str(out)]
        scores = result["segments"]
    else:
        if not args.reference or not args.reference.is_file():
            parser.error("Provide --reference with the TUM trajectory for this bag")
        if not args.run:
            out = replay(args, real_bag(args))
        result = score_real(out, args.reference.resolve())
        scores = result["full_segments"]
    if not scores:
        parser.error("No complete distance segments in the overlapping interval")
    print("Relative rotation error (degrees)")
    print(" metres   pairs      Q25    median       Q75      RMSE       P95")
    for length, stats in scores.items():
        cols = ("q25", "median", "q75", "rmse", "p95")
        print(f"{length:7.2f}  {stats['n']:6d}" + "".join(f"{stats[k]:10.4f}" for k in cols))
    print(f"First-frame aligned attitude RMSE: {result['ape_rmse_deg']:.4f} deg")
    path = out.parent / "distance_metrics.json"
    path.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(path)


if __name__ == "__main__":
    main()
