import contextlib
import io
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'autonomy'))
from drone_control import DroneController
import manual_control


def message(kind, **fields):
    return SimpleNamespace(get_type=lambda: kind, get_srcSystem=lambda: 1,
                           get_srcComponent=lambda: 1, **fields)


class DisarmTests(unittest.TestCase):
    def controller(self, state=1, result=0):
        c = DroneController()
        c.drone = Mock(target_system=1, target_component=1)
        c.drone.recv_match.side_effect = [
            message('COMMAND_ACK', command=511, result=0),
            message('EXTENDED_SYS_STATE', landed_state=state),
            message('COMMAND_ACK', command=400, result=result),
            message('HEARTBEAT', base_mode=0),
        ]
        return c

    def test_normal_disarm_and_confirmation(self):
        c = self.controller()
        c.disarm()
        self.assertEqual(c.drone.recv_match.call_count, 4)
        c.drone.mav.command_long_send.assert_called_with(1, 1, 400, 0, 0, 0, 0, 0, 0, 0, 0)

    def test_refuse_unknown_or_airborne(self):
        for state in (0, 2, 3, 4):
            with self.subTest(state=state):
                c = self.controller(state=state)
                with self.assertRaisesRegex(RuntimeError, 'confirmed on-ground'):
                    c.disarm()
                self.assertEqual(c.drone.mav.command_long_send.call_count, 1)

    def test_rejection(self):
        c = self.controller(result=2)
        with self.assertRaisesRegex(RuntimeError, 'Disarm rejected: MAV_RESULT_DENIED'):
            c.disarm()
        self.assertEqual(c.drone.recv_match.call_count, 3)

    def test_missing_landed_state(self):
        c = self.controller()
        c.send_command = Mock()
        with patch('drone_control.time.monotonic', side_effect=[0, 6]):
            with self.assertRaisesRegex(TimeoutError, 'landed-state'):
                c.disarm()
        self.assertEqual(c.drone.mav.command_long_send.call_count, 0)

    def test_cli(self):
        for commands, expected in [(['disarm', 'exit'], 1), (['disarm force', 'exit'], 0)]:
            c = Mock()
            c.get_status.return_value = {'armed': False}
            with patch.object(manual_control, 'DroneController', return_value=c), patch('builtins.input', side_effect=commands), contextlib.redirect_stdout(io.StringIO()):
                manual_control.main()
            self.assertEqual(c.disarm.call_count, expected)
