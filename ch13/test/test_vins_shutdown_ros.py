#!/usr/bin/env python3
"""Check both official nodes release threads and ROS objects on SIGINT.

Run with an isolated ROS_DOMAIN_ID after sourcing the installed workspace.
No sensor input, Gazebo, or robot motion is required.
"""
import argparse
from pathlib import Path
import re
import shutil
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    template = Path(get_package_share_directory("myslam")) / "config/vins_fusion"
    prefix = Path(get_package_prefix("myslam")) / "lib/myslam"
    for executable, ready in (("vins_fusion_node", "waiting for image and imu"),
                              ("vins_loop_fusion_node", "no previous pose graph")):
        output = (args.output / executable).resolve(); output.mkdir(exist_ok=True)
        graph = output / "pose_graph"; graph.mkdir(exist_ok=True)
        text = (template / "stereo_imu.yaml").read_text()
        for name, path in (("output_path", output), ("pose_graph_save_path", str(graph) + "/")):
            text = re.sub(rf"(?m)^{name}:.*$", lambda _: f'{name}: "{path}"', text)
        for camera in ("left.yaml", "right.yaml"):
            shutil.copyfile(template / camera, output / camera)
        config = output / "config.yaml"; config.write_text(text)
        logfile = output / "node.log"
        with logfile.open("w") as log:
            process = subprocess.Popen([str(prefix / executable), str(config)], stdout=log, stderr=subprocess.STDOUT)
            try:
                deadline = time.monotonic() + 30
                while ready not in logfile.read_text(errors="replace"):
                    assert process.poll() is None, logfile.read_text(errors="replace")
                    assert time.monotonic() < deadline, f"{executable} initialization timeout"
                    time.sleep(.1)
                process.send_signal(signal.SIGINT)
                result = process.wait(timeout=8)
                assert result == 0, f"{executable} exit={result}\n{logfile.read_text(errors='replace')}"
            finally:
                if process.poll() is None:
                    process.kill(); process.wait()
        if executable == "vins_loop_fusion_node":
            assert (graph / "pose_graph.txt").exists()
        print(f"PASS: {executable} clean SIGINT exit", flush=True)


if __name__ == "__main__":
    main()
