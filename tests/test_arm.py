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


def heartbeat(armed, system=1):
    return SimpleNamespace(get_type=lambda: 'HEARTBEAT', base_mode=128 if armed else 0,
                           get_srcSystem=lambda: system, get_srcComponent=lambda: 1)


class ArmTests(unittest.TestCase):
    def setUp(self):
        self.c = DroneController()
        self.c.drone = Mock(target_system=1, target_component=1)
        self.c.drone.mode_mapping.return_value = {'GUIDED': 4}

    def test_already_armed_preserves_mode(self):
        for mode in ('RTL', 'LAND', 'GUIDED'):
            with self.subTest(mode=mode):
                msg = heartbeat(True)
                msg.custom_mode = mode
                self.c.drone.recv_match.side_effect = [msg]
                self.c.arm()
                self.c.drone.mav.command_long_send.assert_not_called()
                self.c.drone.set_mode.assert_not_called()

    def test_foreign_heartbeat_ignored(self):
        self.c.drone.recv_match.side_effect = [heartbeat(False, system=2), heartbeat(True)]
        self.c.arm()
        self.c.drone.mav.command_long_send.assert_not_called()

    def test_missing_state_does_not_change_mode(self):
        with patch('drone_control.time.monotonic', side_effect=[0, 6]):
            with self.assertRaisesRegex(TimeoutError, 'arm-state heartbeat'):
                self.c.arm()
        self.c.drone.mav.command_long_send.assert_not_called()

    def test_mode_rejected_prevents_arming(self):
        ack = SimpleNamespace(get_type=lambda: 'COMMAND_ACK', command=176, result=2,
                              get_srcSystem=lambda: 1, get_srcComponent=lambda: 1)
        self.c.drone.recv_match.side_effect = [heartbeat(False), ack]
        with self.assertRaisesRegex(RuntimeError, 'rejected'):
            self.c.arm()
        self.c.drone.mav.command_long_send.assert_called_once_with(1, 1, 176, 0, 1, 4, 0, 0, 0, 0, 0)

    def test_cli_delegates_mode_decision(self):
        drone = Mock()
        drone.get_status.return_value = {'armed': False}
        with patch.object(manual_control, 'DroneController', return_value=drone), patch('builtins.input', side_effect=['arm', 'exit']), contextlib.redirect_stdout(io.StringIO()):
            manual_control.main()
        drone.arm.assert_called_once()
        drone.set_mode.assert_not_called()
