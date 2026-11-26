from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from training_flight_bridge.bridge import decode_state


class GatewayTests(unittest.TestCase):
    def test_landed_flag_and_armed_are_independent(self):
        mode, armed, grounded = decode_state(
            '{"connected": true, "mode": "AUTO.LAND", "armed": true, "grounded": true}')
        self.assertEqual((mode, armed, grounded), ("AUTO.LAND", True, True))

    def test_missing_or_invalid_state_cannot_authorize_an_action(self):
        for data in ("null", "0", "{}", "not JSON",
                     '{"connected":true,"mode":"OFFBOARD","armed":"false","grounded":false}',
                     '{"connected":false,"mode":"OFFBOARD","armed":true,"grounded":true}'):
            self.assertEqual(decode_state(data), (None, False, False))
