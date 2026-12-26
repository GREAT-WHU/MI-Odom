"""Shared path and sensor selection for live and fixed-time replay."""
from pathlib import Path
import os
import yaml

ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT / "src/mimu"


def options(parser):
    parser.add_argument("--court", type=int, choices=range(1, 6), default=1)
    parser.add_argument("--bag", type=Path, help="Override the Court bag path")
    parser.add_argument("--bias-prior", action="store_true",
                        help="Read GYRO.BIAS from your local sensor files")
    parser.add_argument("--bias-dir", type=Path, default=ROOT / "private/bias",
                        help="Directory with court-imuN-bias.yaml files")
    parser.add_argument("--imus", type=int, choices=range(1, 11), default=3)


def validate(parser, args):
    if args.mode != "real" and (args.bag or args.bias_prior or args.court != 1):
        parser.error("--bag, --court and --bias-prior require real mode")
    if args.mode == "real" and args.imus > 3:
        parser.error("Court supports up to 3 IMUs")


def real_bag(args):
    default = Path(os.environ.get("MI_ODOM_DATA", ROOT / "data"))
    return (args.bag or default / ("Court-%02d.bag" % args.court)).expanduser().resolve()


def latest_simulation():
    marker = PKG / "dataset/latest.txt"
    return Path(marker.read_text().strip()) if marker.is_file() else PKG / "dataset"


def configuration(args, folder):
    """Write an isolated config. Never mutate the tracked YAML templates."""
    cfg = PKG / "config" / ("config-%s.yaml" % args.mode)
    obj = yaml.safe_load(cfg.read_text())
    stream = obj["Configor"]["DataStream"]
    topics = stream["IMUTopics"]
    if args.mode == "simu":
        topics = [{"key": "/imu%d/frame" % i, "value": dict(topics[0]["value"])}
                  for i in range(args.imus)]
    stream["IMUTopics"] = topics[:args.imus]
    for i, entry in enumerate(stream["IMUTopics"], start=1):
        path = cfg.parent / entry["value"]["Intrinsics"]
        if args.bias_prior:
            path = args.bias_dir.expanduser() / ("court-imu%d-bias.yaml" % i)
        if not path.is_file():
            raise SystemExit("Missing IMU calibration: " + str(path))
        entry["value"]["Intrinsics"] = str(path.resolve())
    stream["OutputPath"] = str(folder.resolve())
    dest = folder / "config.yaml"
    dest.write_text(yaml.safe_dump(obj, sort_keys=False))
    return dest
