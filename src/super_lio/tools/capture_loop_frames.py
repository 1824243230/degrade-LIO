#!/usr/bin/env python3
"""Replay a decoded Velodyne ROS 1 bag to a new trajectory and scan cache."""
import argparse
import os
from pathlib import Path
import subprocess
import yaml
import rosparam
from rosmaster.master import Master


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("bag", type=Path)
    parser.add_argument("prefix", type=Path)
    args = parser.parse_args()
    args.prefix.parent.mkdir(parents=True, exist_ok=True)
    tum = Path(str(args.prefix) + ".tum")
    cache = Path(str(args.prefix) + ".lioframes")
    if tum.exists() or cache.exists():
        parser.error("Choose a new output prefix")
    config = yaml.safe_load(args.config.read_text())
    node = Path(__file__).resolve().parents[3] / "devel/lib/super_lio/hawkins_replay"
    os.environ["ROS_IP"] = "127.0.0.1"
    for key in ("ROS_HOSTNAME", "ROS_NAMESPACE", "ROS_IPV6", "ROS_MASTER_URI"):
        os.environ.pop(key, None)
    master = Master(port=0)
    try:
        master.start()
        os.environ["ROS_MASTER_URI"] = master.uri
        rosparam.upload_params("/hawkins_replay", config)
        subprocess.run([str(node), str(args.bag), str(tum), str(cache)], check=True)
    finally:
        master.stop()


if __name__ == "__main__":
    main()
