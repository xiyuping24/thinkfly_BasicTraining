#!/usr/bin/env python3
"""Launch one local Humble SITL exercise, observe its public topics and save evidence."""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--flight', action='store_true', help='Fly the simulated Iris around the box')
    args = parser.parse_args()
    output = Path(tempfile.mkdtemp(prefix='thinkfly-humble-'))
    print(f'运行记录 {output}', flush=True)
    observer = Path(__file__).with_name('verify_native_flight.py')
    mode = 'true' if args.flight else 'false'
    with (output / 'launch.log').open('w') as launch_log:
        sim = subprocess.Popen(['ros2', 'launch', 'training_sim', 'lab.launch.py', f'flight:={mode}'],
                               stdout=launch_log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            command = [sys.executable, str(observer)]
            if args.flight:
                command.extend(['--flight', '--trace-file', str(output / 'pid.csv')])
            with (output / 'observations.jsonl').open('w') as evidence:
                status = subprocess.run(command, stdout=evidence).returncode
            lines = (output / 'observations.jsonl').read_text().splitlines()
            if lines:
                print(lines[-1])
            if status != 0:
                return status
            subprocess.run(['ros2', 'run', 'training_mapping', 'save_map', '--ros-args',
                            '-p', f'prefix:={output}/live-map'], timeout=15, check=True)
        finally:
            if sim.poll() is None:
                os.killpg(sim.pid, signal.SIGINT)
                try:
                    sim.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(sim.pid, signal.SIGKILL)
                    sim.wait()
    return 0


if __name__ == '__main__':
    sys.exit(main())
