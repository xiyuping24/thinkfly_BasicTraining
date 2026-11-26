import math
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from training_flight_bridge.bridge import Alignment, Flight, local_sitl_url, sitl_fcu_url


class BridgeTests(unittest.TestCase):
    def test_command_expires_while_arm_acknowledgement_is_pending(self):
        flight = Flight()
        flight.tick(1, True, "MANUAL", False, True, "TRACKING")
        flight.tick(4, True, "MANUAL", False, True, "TRACKING")
        self.assertEqual(flight.tick(5, True, "OFFBOARD", False, True, "TRACKING"), "ARM")
        self.assertEqual(flight.tick(5.8, False, "OFFBOARD", False, True, ""), "AUTO.LAND")
        self.assertEqual(flight.phase, "ABORT_LANDING")
        flight.tick(6, True, "OFFBOARD", True, True, "TRACKING")
        self.assertEqual(flight.phase, "ABORT_LANDING")

    def test_reads_instance_zero_ports_from_the_built_firmware(self):
        with tempfile.TemporaryDirectory() as root:
            rc = Path(root) / 'build/px4_sitl_default/etc/init.d-posix/px4-rc.mavlink'
            rc.parent.mkdir(parents=True)
            rc.write_text('udp_offboard_port_local=$((34580+px4_instance))\n'
                          'udp_offboard_port_remote=$((24540+px4_instance))\n')
            self.assertEqual(sitl_fcu_url(root), 'udp://127.0.0.1:24540@127.0.0.1:34580')
            rc.write_text('udp_offboard_port_remote=$((24540+px4_instance))\n')
            with self.assertRaisesRegex(ValueError, 'local offboard port'):
                sitl_fcu_url(root)

    def test_simulator_link_and_pose_transform(self):
        self.assertTrue(local_sitl_url("udp://:24540@localhost:34580"))
        self.assertFalse(local_sitl_url("/dev/ttyUSB0:921600"))
        self.assertFalse(local_sitl_url("udp://:14540@10.0.0.2:14557"))
        self.assertFalse(local_sitl_url("udp://127.0.0.1:0@127.0.0.1:14580"))
        self.assertFalse(local_sitl_url("udp://127.0.0.1:14540@127.0.0.1:65536"))
        map_pose = (1, 2, 3, 0.0)
        local_pose = (10, 20, 30, math.pi / 2)
        transform = Alignment(map_pose, local_pose)
        self.assertTrue(transform.agrees((2, 2, 3, 0), (10, 21, 30, math.pi / 2)))
        self.assertFalse(transform.agrees((2, 2, 3, 0), (11, 20, 30, math.pi / 2)))
        self.assertFalse(transform.agrees(map_pose, (10, 20, 30, 0)))
        rotated = transform.velocity((1, 0, 0.5))
        for actual, expected in zip(rotated, (0, 1, .5)):
            self.assertAlmostEqual(actual, expected)

    def make_active(self):
        flight = Flight()
        self.assertEqual(flight.tick(1, True, "MANUAL", False, True, "TRACKING"), None)
        self.assertEqual(flight.tick(4, True, "MANUAL", False, True, "TRACKING"), "OFFBOARD")
        self.assertEqual(flight.tick(5, True, "OFFBOARD", False, True, "TRACKING"), "ARM")
        flight.tick(6, True, "OFFBOARD", True, True, "TRACKING")
        self.assertEqual(flight.phase, "ACTIVE")
        return flight

    def test_stale_feedback_aborts_and_does_not_resume(self):
        flight = self.make_active()
        self.assertEqual(flight.tick(7, False, "OFFBOARD", True, False, "TRACKING"), "AUTO.LAND")
        self.assertEqual(flight.phase, "ABORT_LANDING")
        flight.tick(8, True, "AUTO.LAND", True, False, "TRACKING")
        flight.tick(12, True, "AUTO.LAND", False, True, "TRACKING")
        self.assertEqual(flight.phase, "FAILED")

    def test_unexpected_mode_change_stops_control(self):
        flight = self.make_active()
        self.assertIsNone(flight.tick(7, True, "POSCTL", True, False, "TRACKING"))
        self.assertEqual(flight.phase, "FAILED")

    def test_success_needs_landing_on_ground_and_disarm(self):
        flight = self.make_active()
        self.assertEqual(flight.tick(7, True, "OFFBOARD", True, False, "COMPLETE"), "AUTO.LAND")
        flight.tick(8, True, "AUTO.LAND", True, False, "COMPLETE")
        self.assertEqual(flight.phase, "LANDING")
        flight.tick(9, True, "AUTO.LAND", False, False, "COMPLETE")
        self.assertEqual(flight.phase, "LANDING")
        flight.tick(10, True, "AUTO.LAND", False, True, "COMPLETE")
        self.assertEqual(flight.phase, "SUCCEEDED")


if __name__ == "__main__":
    unittest.main()
