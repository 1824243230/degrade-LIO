#!/usr/bin/env bash
# Direct ROS bag replay. Only the scoring step reads the reference trajectory.
set -eo pipefail
if [[ $# -ne 2 ]]; then
  echo "Usage: bash $0 livo.bag new_output_dir" >&2
  exit 2
fi
tools="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$tools/../../.." && pwd)"
replay="$root/devel/lib/super_lio/hawkins_replay"
config="$root/src/super_lio/config/Hawkins.yaml"
bag="$1"
out="$2"
[[ -f "$bag" && -r "$bag" ]] || { echo "Cannot read $bag" >&2; exit 1; }
[[ -x "$replay" ]] || { echo "Build hawkins_replay with catkin first" >&2; exit 1; }
source /opt/ros/noetic/setup.bash
source "$root/devel/setup.bash"
mkdir -- "$out"
unset ROS_HOSTNAME ROS_NAMESPACE ROS_IPV6 ROS_MASTER_URI
export ROS_IP=127.0.0.1 ROS_HOME="$(realpath "$out")/.ros"
export ROS_LOG_DIR="$ROS_HOME/log"

/usr/bin/python3 - "$replay" "$bag" "$config" "$out" <<'PY'
import os
from pathlib import Path
import signal
import subprocess
import sys

import rosparam
from rosmaster.master import Master
import yaml

replay, bag, config, out = map(Path, sys.argv[1:])
settings = yaml.safe_load(config.read_text())
defaults = settings["lio"]["frontend"]
# Preserve the previous frontend for direct comparisons. Explicit zeros also
# clear values from earlier profiles on the shared, isolated parameter server.
old = dict(normal_weight=0., range_std_m=0., beam_std_deg=0., grazing_noise_m=.015)
uniform = {**old, "grazing_noise_m": 0.}
profiles = {
    "baseline": dict(**uniform, corridor_mode="off", corridor_tau_s=0.,
                     selective_reassoc=False, adaptive_support=False, pcl_aligned_closest=False,
                     interpolate_scan_end=False, stationary_init=False),
    "local": dict(**old, corridor_tau_s=0.),
    "project": dict(**old, corridor_tau_s=0., corridor_mode="project"),
    "unbounded": old,
    "bounded": old,
    "limit_only": old,
    "uniform": uniform,
    "beam": dict(normal_weight=0.),
    "vnc": {},
    "corrected": {},
}

# Port zero lets the OS assign an unused localhost port atomically. Only this
# process owns the master, so no external roscore needs to be found or stopped.
master = Master(port=0)
try:
    signal.alarm(15)
    master.start()
    signal.alarm(0)
    os.environ["ROS_MASTER_URI"] = master.uri
    limit = settings["lio"]["backend"]["max_correction_per_meter"]
    for name, overrides in profiles.items():
        settings["lio"]["frontend"] = {**defaults, **overrides}
        # Compare frontends at the same 3% limit, then isolate retuning it.
        ratio = 0.
        if name in ("bounded", "uniform", "beam", "vnc"):
            ratio = .03
        elif name in ("limit_only", "corrected"):
            ratio = limit
        settings["lio"]["backend"]["max_correction_per_meter"] = ratio
        rosparam.upload_params("/hawkins_replay", settings)
        log = out / (name + ".log")
        with log.open("w") as f:
            result = subprocess.run([replay, bag, out / (name + ".tum")],
                                    stdout=f, stderr=subprocess.STDOUT)
        lines = log.read_text(errors="replace").splitlines()
        if result.returncode:
            print("\n".join(lines[-20:]), file=sys.stderr)
            sys.exit(f"{name} replay failed (exit {result.returncode})")
        summary = next(line for line in lines if line.startswith("imus="))
        counters = dict(field.split("=", 1) for field in summary.split())
        enabled = settings["lio"]["frontend"].get("normal_weight", 0.) > 0.
        if (int(counters["normal_matches"]) > 0) != enabled:
            sys.exit(f"{name} VNC matches disagree with the configured normal weight")
        print(name, *[line for line in lines if line.startswith(("imus=", "process_ms "))],
              file=sys.stderr)
finally:
    master.stop()
PY

/usr/bin/python3 "$tools/score_hawkins.py" \
  "$out"/{baseline,local,project,unbounded,bounded,limit_only,uniform,beam,vnc,corrected}.tum | tee "$out/scores.csv"
