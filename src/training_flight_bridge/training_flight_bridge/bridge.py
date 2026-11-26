"""SITL link checks, fixed-frame alignment and offboard state transitions."""

import argparse
import math
import os
from pathlib import Path
import re


def local_sitl_url(url):
    match = re.fullmatch(
        r"udp://(?:localhost|127\.0\.0\.1)?:(\d+)@(?:localhost|127\.0\.0\.1):(\d+)", url or "")
    return bool(match and all(0 < int(port) <= 65535 for port in match.groups()))


def sitl_fcu_url(px4_root):
    """Read instance zero's two offboard ports from the actual PX4 v1.13 build."""
    rc = Path(px4_root).expanduser() / "build/px4_sitl_default/etc/init.d-posix/px4-rc.mavlink"
    try:
        text = rc.read_text()
    except OSError as exc:
        raise ValueError(f"Cannot read {rc}. Set px4_root or specify a local fcu_url.") from exc

    ports = []
    for direction in ("remote", "local"):
        assignment = rf"^udp_offboard_port_{direction}=\$\(\(\s*(\d+)\s*\+\s*px4_instance\s*\)\)"
        match = re.search(assignment, text, re.MULTILINE)
        if match is None or not 0 < int(match[1]) <= 65535:
            raise ValueError(f"Cannot read the {direction} offboard port from {rc}. Specify fcu_url.")
        ports.append(int(match[1]))
    return f"udp://127.0.0.1:{ports[0]}@127.0.0.1:{ports[1]}"


def print_sitl_fcu_url():
    parser = argparse.ArgumentParser(description="Show MAVROS UDP ports for a built PX4 SITL instance.")
    parser.add_argument("px4_root", nargs="?", default=os.getenv("PX4_ROOT", str(Path.home() / "PX4_Firmware")))
    args = parser.parse_args()
    try:
        print(sitl_fcu_url(args.px4_root))
    except ValueError as exc:
        parser.error(str(exc))


class Alignment:
    """Rigid yaw and translation from the startup map pose to MAVROS local ENU."""

    def __init__(self, map_pose, local_pose):
        self.yaw = local_pose[3] - map_pose[3]
        self.cos = math.cos(self.yaw)
        self.sin = math.sin(self.yaw)
        rotated = self.velocity(map_pose[:3])
        self.offset = tuple(local_pose[i] - rotated[i] for i in range(3))

    def velocity(self, vector):
        x, y, z = vector
        return self.cos*x - self.sin*y, self.sin*x + self.cos*y, z

    def errors(self, map_pose, local_pose):
        rotated = self.velocity(map_pose[:3])
        distance = math.sqrt(sum((rotated[i] + self.offset[i] - local_pose[i]) ** 2
                                 for i in range(3)))
        angle = local_pose[3] - map_pose[3] - self.yaw
        return distance, abs(math.atan2(math.sin(angle), math.cos(angle)))

    def agrees(self, map_pose, local_pose):
        distance, angle = self.errors(map_pose, local_pose)
        return distance < 1.0 and angle < .65


class Flight:
    def __init__(self):
        self.phase = "WAITING"
        self.ready_since = None
        self.land_ack = False

    def tick(self, now, ready, mode, armed, grounded, tracker):
        if self.phase in ("SUCCEEDED", "FAILED"):
            return None
        if self.phase in ("LANDING", "ABORT_LANDING"):
            if mode == "AUTO.LAND":
                self.land_ack = True
            if self.land_ack and grounded and not armed and mode:
                self.phase = "SUCCEEDED" if self.phase == "LANDING" else "FAILED"
            elif mode and mode not in ("OFFBOARD", "AUTO.LAND"):
                self.phase = "FAILED"
            elif mode == "OFFBOARD":
                return "AUTO.LAND"
            return None
        if self.phase == "ACTIVE":
            if mode and (mode != "OFFBOARD" or not armed):
                self.phase = "FAILED"
            elif not ready or tracker != "TRACKING":
                self.phase = "LANDING" if ready and tracker == "COMPLETE" else "ABORT_LANDING"
                return "AUTO.LAND" if mode == "OFFBOARD" else None
            return None
        if self.phase == "ARMING":
            if mode and mode != "OFFBOARD":
                self.phase = "FAILED"
                return None
            if not ready or tracker != "TRACKING":
                self.phase = "ABORT_LANDING"
                return "AUTO.LAND" if mode == "OFFBOARD" else None
            if armed:
                self.phase = "ACTIVE"
                return None
        if armed:
            self.phase = "FAILED"
            return None
        if not (ready and mode and grounded and tracker == "TRACKING"):
            self.phase, self.ready_since = "WAITING", None
            return None
        if self.ready_since is None:
            self.ready_since = now
        self.phase = "PRESTREAM"
        if now - self.ready_since < 2.0:
            return None
        if now - self.ready_since > 90.0:
            self.phase = "FAILED"
            return None
        if mode == "OFFBOARD":
            self.phase = "ARMING"
            return "ARM"
        return "OFFBOARD"
