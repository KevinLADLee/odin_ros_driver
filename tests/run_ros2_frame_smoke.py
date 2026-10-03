#!/usr/bin/env python3
"""Compile a hardware-free publisher test using an existing ROS 2 CMake build."""
import argparse
import os
from pathlib import Path
import shlex
import subprocess


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build", type=Path, help="CMake package build directory")
    parser.add_argument("--compile-only", action="store_true")
    args = parser.parse_args()
    build = args.build.resolve()
    output = build / "frame_smoke"
    output.mkdir(exist_ok=True)
    flags = {}
    for line in (build / "CMakeFiles/host_sdk_sample.dir/flags.make").read_text().splitlines():
        if " = " in line:
            key, value = line.split(" = ", 1)
            flags[key] = shlex.split(value)
    obj = output / "ros2_frame_smoke.o"
    binary = output / "ros2_frame_smoke"
    subprocess.run([
        "/usr/bin/c++", *flags["CXX_DEFINES"], *flags["CXX_INCLUDES"],
        "-std=c++17", "-O0", "-g0", "-UNDEBUG", "-c",
        str(Path(__file__).with_name("ros2_frame_smoke.cpp")), "-o", str(obj),
    ], check=True)
    command = shlex.split((build / "CMakeFiles/host_sdk_sample.dir/link.txt").read_text())
    command[command.index("CMakeFiles/host_sdk_sample.dir/src/host_sdk_sample.cpp.o")] = str(obj)
    command[command.index("-o") + 1] = str(binary)
    subprocess.run(command, cwd=build, check=True)
    if not args.compile_only:
        environment = os.environ.copy()
        environment.update(ROS_DOMAIN_ID="231", ROS_LOCALHOST_ONLY="1",
                           ROS_LOG_DIR=str(output / "logs"))
        environment.pop("CYCLONEDDS_URI", None)
        subprocess.run([str(binary)], env=environment, check=True, timeout=15)


if __name__ == "__main__":
    main()
