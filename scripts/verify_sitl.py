#!/usr/bin/env python3
"""Run the headless simulator, collect an independent observation, then shut down."""
import argparse
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time
from xmlrpc.client import Fault, ServerProxy


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--flight", action="store_true")
    parser.add_argument("--timeout", type=int, default=180)
    args = parser.parse_args()
    scripts = Path(__file__).resolve().parent
    port = int(os.getenv("TRAINING_ROS_PORT", "11461"))
    gz_port = int(os.getenv("TRAINING_GAZEBO_PORT", "11462"))
    if port == gz_port:
        parser.error("ROS 与 Gazebo 需要不同端口")
    for candidate in (port, gz_port, 4560):
        with socket.socket() as probe:
            probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            probe.bind(("127.0.0.1", candidate))
    evidence = Path(tempfile.mkdtemp(prefix="thinkfly-audit-"))
    env = dict(os.environ, ROS_MASTER_URI=f"http://127.0.0.1:{port}", ROS_IP="127.0.0.1",
               ROS_HOME=str(evidence))
    env.pop("ROS_HOSTNAME", None)
    print(f"运行记录 {evidence}", flush=True)
    with (evidence/"launch.log").open("w") as log:
        sim = subprocess.Popen(["bash", scripts/"run_demo.sh",
                                f"flight:={str(args.flight).lower()}"],
                               stdout=log, stderr=subprocess.STDOUT,
                               env=env, start_new_session=True)
        try:
            deadline = time.monotonic()+25
            while sim.poll() is None and time.monotonic() < deadline:
                try:
                    with ServerProxy(env["ROS_MASTER_URI"]) as master:
                        if master.getPid("/training_observer")[0] == 1:
                            break
                except (OSError, Fault):
                    time.sleep(.15)
            else:
                print("ROS master 未就绪，详见 launch.log", file=sys.stderr)
                return 1
            # ROS may block registration indefinitely if the master never
            # starts. Give the observer an independent wall-clock deadline.
            check = ["/usr/bin/python3", str(scripts/"check_demo.py"), "--timeout", str(args.timeout)]
            if args.flight:
                check.append("--flight")
            with (evidence/"observations.jsonl").open("w") as out:
                audit = subprocess.Popen(check, env=env, stdout=out)
                try:
                    deadline = time.monotonic() + args.timeout + 25
                    while audit.poll() is None and sim.poll() is None and time.monotonic() < deadline:
                        time.sleep(0.25)
                    rc = audit.poll()
                finally:
                    if audit.poll() is None:
                        audit.kill()
                    audit.wait()
                out.flush()
            observations = (evidence/"observations.jsonl").read_text().splitlines()
            if observations:
                print(observations[-1])
            return 0 if rc == 0 else 1
        finally:
            if sim.poll() is None:
                sim.send_signal(signal.SIGINT)
            try:
                sim.wait(timeout=35)
            except subprocess.TimeoutExpired:
                os.killpg(sim.pid, signal.SIGKILL)
                sim.wait()


if __name__ == "__main__":
    sys.exit(main())
