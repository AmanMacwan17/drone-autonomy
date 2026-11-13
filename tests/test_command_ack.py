import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'autonomy'))
from drone_control import DroneController, mavutil


class CommandAckTests(unittest.TestCase):
    def setUp(self):
        self.controller = DroneController()
        self.controller.drone = Mock(target_system=1, target_component=1)
        self.controller.drone.mode_mapping.return_value = {'GUIDED': 4, 'LAND': 9, 'RTL': 6}
        self.controller.get_status = Mock(return_value={'mode': 'GUIDED', 'armed': True})

    def ack(self, command, result=0, system=1, component=1):
        return SimpleNamespace(
            command=command, result=result, get_type=lambda: 'COMMAND_ACK',
            get_srcSystem=lambda: system, get_srcComponent=lambda: component
        )

    def disarmed_heartbeat(self):
        return SimpleNamespace(get_type=lambda: 'HEARTBEAT', base_mode=0,
                               get_srcSystem=lambda: 1, get_srcComponent=lambda: 1)

    def test_rejections_stop_all_command_paths(self):
        for operation, command in [
            (self.controller.arm, 400),
            (lambda: self.controller.takeoff(6), 22),
            (lambda: self.controller.set_mode('GUIDED'), 176),
            (self.controller.land, 176),
            (self.controller.return_home, 176),
        ]:
            with self.subTest(command=command, operation=operation):
                self.controller.drone.recv_match.reset_mock()
                is_arm = command == 400
                self.controller.set_mode = Mock() if is_arm else DroneController.set_mode.__get__(self.controller)
                messages = [self.ack(command, 4)]
                if is_arm:
                    messages.insert(0, self.disarmed_heartbeat())
                self.controller.drone.recv_match.side_effect = messages
                with self.assertRaisesRegex(RuntimeError, 'rejected: MAV_RESULT_FAILED'):
                    operation()
                self.assertEqual(self.controller.drone.recv_match.call_count, 2 if is_arm else 1)

    def test_filters_unrelated_acknowledgments(self):
        self.controller.drone.recv_match.side_effect = [
            self.ack(400), self.ack(22, system=2), self.ack(22, component=2), self.ack(22)
        ]
        self.controller.send_command(22, 'Takeoff', 0, 0, 0, 0, 0, 0, 6)
        self.assertEqual(self.controller.drone.recv_match.call_count, 4)

    def test_missing_acknowledgment(self):
        with patch('drone_control.time.monotonic', side_effect=[0, 6]):
            with self.assertRaisesRegex(TimeoutError, 'Arm acknowledgment'):
                self.controller.send_command(400, "Arm", 1, 0, 0, 0, 0, 0, 0)

    def test_accepted_takeoff_tracks_altitude(self):
        self.controller.drone.recv_match.side_effect = [self.ack(22), SimpleNamespace(relative_alt=6000, get_type=lambda: 'GLOBAL_POSITION_INT', get_srcSystem=lambda: 1, get_srcComponent=lambda: 1)]
        self.controller.takeoff(6)
        self.assertEqual(self.controller.drone.recv_match.call_args.kwargs['type'], 'GLOBAL_POSITION_INT')

    def test_accepted_arm_confirms_heartbeat(self):
        self.controller.set_mode = Mock()
        self.controller.drone.recv_match.side_effect = [
            self.disarmed_heartbeat(), self.ack(400), SimpleNamespace(get_type=lambda: 'HEARTBEAT', base_mode=128, get_srcSystem=lambda: 1, get_srcComponent=lambda: 1)
        ]
        self.controller.arm()
        self.controller.set_mode.assert_called_once_with('GUIDED')
        self.assertEqual(self.controller.drone.recv_match.call_count, 3)

    def test_accepted_mode_confirms_heartbeat(self):
        heartbeat = SimpleNamespace(get_type=lambda: 'HEARTBEAT', get_srcSystem=lambda: 1, get_srcComponent=lambda: 1)
        self.controller.drone.recv_match.side_effect = [self.ack(176), heartbeat]
        with patch.object(mavutil, 'mode_string_v10', return_value='GUIDED'):
            self.controller.set_mode('GUIDED')
        self.controller.drone.mav.command_long_send.assert_called_once_with(
            1, 1, 176, 0, 1, 4, 0, 0, 0, 0, 0
        )


if __name__ == '__main__':
    unittest.main()
