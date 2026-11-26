from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from training_flight_bridge.classroom import ClassroomFlight


class ClassroomTests(unittest.TestCase):
    def setUp(self):
        self.flight = ClassroomFlight()

    def test_initial_land_report_does_not_complete_an_exercise(self):
        self.assertEqual(self.flight.update("LANDED", "COMPLETE", True), "WAITING")

    def test_only_confirmed_landing_after_complete_succeeds(self):
        for sim_state, tracker, expected in [
            ("READY", "WAITING_PATH", "WAITING"),
            ("READY", "TRACKING", "ACTIVE"),
            ("AIRBORNE", "TRACKING", "ACTIVE"),
            ("AIRBORNE", "COMPLETE", "LANDING"),
            ("LANDING", "COMPLETE", "LANDING"),
            ("LANDED", "COMPLETE", "SUCCEEDED"),
        ]:
            self.assertEqual(self.flight.update(sim_state, tracker, True), expected)

    def test_feedback_loss_requests_landing_and_precludes_success(self):
        self.flight.update("READY", "TRACKING", True)
        self.flight.update("AIRBORNE", "TRACKING", True)
        self.assertEqual(self.flight.update("AIRBORNE", "TRACKING", False), "ABORT_LANDING")
        self.assertEqual(self.flight.update("AIRBORNE", "TRACKING", True), "ABORT_LANDING")
        self.assertEqual(self.flight.update("LANDED", "COMPLETE", True), "FAILED")

    def test_unexpected_touchdown_fails(self):
        self.flight.update("READY", "TRACKING", True)
        self.flight.update("AIRBORNE", "TRACKING", True)
        self.assertEqual(self.flight.update("LANDED", "TRACKING", True), "FAILED")
