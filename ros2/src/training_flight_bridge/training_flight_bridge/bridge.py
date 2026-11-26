"""SITL link checks, fixed-frame alignment and offboard state transitions."""

import json
import math
import re


def local_sitl_url(url):
    return bool(re.fullmatch(r"udp://(?:localhost|127\.0\.0\.1)?:\d+@(?:localhost|127\.0\.0\.1):\d+",
                             url or ""))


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


def decode_state(data):
    """Decode a gateway heartbeat carrying FCU mode, arm and landed feedback."""
    try:
        state = json.loads(data)
    except (TypeError, ValueError):
        state = None
    if (not isinstance(state, dict) or state.get("connected") is not True
            or not isinstance(state.get("mode"), str) or not state["mode"]
            or not isinstance(state.get("armed"), bool)
            or not isinstance(state.get("grounded"), bool)):
        return None, False, False
    return state["mode"], state["armed"], state["grounded"]
