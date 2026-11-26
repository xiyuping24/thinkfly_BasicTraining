"""Lifecycle of one exercise in the classroom kinematic simulator."""


class ClassroomFlight:
    def __init__(self):
        self.phase = "WAITING"
        self.airborne_seen = False

    def update(self, simulator, tracker, command_ok):
        if self.phase == "WAITING":
            if simulator == "READY" and tracker == "TRACKING" and command_ok:
                self.phase = "ACTIVE"
        elif self.phase == "ACTIVE":
            self.airborne_seen |= simulator == "AIRBORNE"
            if simulator == "LANDED":
                self.phase = "FAILED"
            elif simulator not in ("READY", "AIRBORNE") or not command_ok:
                self.phase = "ABORT_LANDING"
            elif tracker == "COMPLETE" and self.airborne_seen:
                self.phase = "LANDING"
            elif tracker != "TRACKING":
                self.phase = "ABORT_LANDING"
        elif self.phase in ("LANDING", "ABORT_LANDING") and simulator == "LANDED":
            self.phase = "SUCCEEDED" if self.phase == "LANDING" else "FAILED"
        return self.phase
