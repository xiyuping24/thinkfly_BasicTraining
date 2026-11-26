#!/usr/bin/env python3
"""Start the isolated Noetic simulation backend and supervise only our children."""
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time


def main():
    evidence = Path(sys.argv[1])
    repo = Path(__file__).resolve().parents[2]
    ports = (11463,11464,4560)
    for port in ports:
        with socket.socket() as probe:
            probe.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
            probe.bind(('127.0.0.1',port))
    env = dict(os.environ, ROS_HOME=str(evidence), ROS_IP='127.0.0.1',
               ROS_MASTER_URI='http://127.0.0.1:11463', TRAINING_ROS_PORT='11463',
               TRAINING_GAZEBO_PORT='11464', TRAINING_LINK=str(evidence/'link'))
    env.pop('ROS_HOSTNAME',None)
    children=[]
    def stop(*_):
        raise SystemExit(0)
    signal.signal(signal.SIGTERM,stop)
    signal.signal(signal.SIGINT,stop)
    try:
        with (evidence/'noetic-launch.log').open('w') as sim, (evidence/'noetic-link.log').open('w') as link:
            for cmd,log in [(['bash',str(repo/'scripts/run_demo.sh'),'--sensors-only'],sim),
                            (['bash','-c','source /opt/ros/noetic/setup.bash && exec /usr/bin/python3 "$1"',
                              'noetic',str(repo/'ros2/scripts/noetic_gateway.py')],link)]:
                children.append(subprocess.Popen(cmd,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
            while all(p.poll() is None for p in children):
                time.sleep(.25)
            raise SystemExit('Noetic simulation backend exited. Inspect noetic-launch.log and noetic-link.log')
    finally:
        for p in children:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
        for p in children:
            try:
                p.wait(25)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid,signal.SIGKILL)
                p.wait()


if __name__=='__main__':
    main()
