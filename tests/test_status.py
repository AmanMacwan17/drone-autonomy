import contextlib
import io
import sys
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, create_autospec, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'autonomy'))
from drone_control import DroneController
from manual_control import show_status


def message(kind, **fields):
    return SimpleNamespace(get_type=lambda: kind, get_srcSystem=lambda: 1,
                           get_srcComponent=lambda: 1, **fields)


class StatusTests(unittest.TestCase):
    def status(self, optional=(), verbose=False):
        controller = DroneController()
        controller.drone = Mock(target_system=1, target_component=1)
        queue = iter([
            message('HEARTBEAT', base_mode=128),
            message('GLOBAL_POSITION_INT', lat=123456789, lon=-1234567890,
                    relative_alt=6000, hdg=65535, vx=300, vy=400, vz=-150),
            *optional,
        ])
        def recv(**kwargs):
            msg = next(queue, None)
            if msg is None:
                time.sleep(kwargs.get('timeout', 0))
            return msg
        controller.drone.recv_match.side_effect = recv
        with patch('drone_control.mavutil.mode_string_v10', return_value='GUIDED'):
            return controller.get_status(verbose=verbose)

    def test_verbose_keyword(self):
        status = self.status(verbose=True)
        self.assertEqual(status['altitude'], 6)

    def test_conversions(self):
        status = self.status([
            message('GPS_RAW_INT', fix_type=3, satellites_visible=12),
            message('SYS_STATUS', voltage_battery=12400, battery_remaining=76),
            message('EKF_STATUS_REPORT', flags=55),
            message('EXTENDED_SYS_STATE', landed_state=2),
        ])
        self.assertEqual(status['speed'], 5)
        self.assertEqual(status['climb_rate'], 1.5)
        self.assertEqual(status['latitude'], 12.3456789)
        self.assertEqual(status['longitude'], -123.456789)
        self.assertEqual(status['battery_voltage'], 12.4)
        self.assertEqual(status['battery_remaining'], 76)
        self.assertEqual(status['satellites'], 12)
        self.assertEqual(status['landed_state'], 2)
        self.assertIsNone(status['heading'])
        self.assertLess(status['telemetry_age']['GLOBAL_POSITION_INT'], 1)

    def test_unknown_values_and_views(self):
        status = self.status([
            message('GPS_RAW_INT', fix_type=1, satellites_visible=255),
            message('SYS_STATUS', voltage_battery=65535, battery_remaining=-1),
        ])
        for key in ('satellites', 'battery_voltage', 'battery_remaining', 'ekf_flags', 'landed_state'):
            self.assertIsNone(status[key])
        drone = create_autospec(DroneController, instance=True)
        drone.get_status.return_value = status
        for verbose in (False, True):
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                show_status(drone, verbose=verbose)
            self.assertIn('unknown', output.getvalue())
            self.assertEqual('Latitude / longitude' in output.getvalue(), verbose)
            drone.get_status.assert_called_with(verbose=verbose)

    def test_stale_optional_telemetry(self):
        real_monotonic = time.monotonic
        with patch('drone_control.time.monotonic', side_effect=lambda: real_monotonic()):
            controller = DroneController()
            controller.drone = Mock(target_system=1, target_component=1)
            controller.drone.recv_match.return_value = None
            controller.telemetry['GPS_RAW_INT'] = (message('GPS_RAW_INT', fix_type=3, satellites_visible=12), real_monotonic() - 10)
            def wait(condition, description, timeout):
                kind = 'HEARTBEAT' if description == 'heartbeat' else 'GLOBAL_POSITION_INT'
                msg = message(kind, base_mode=0, relative_alt=0, lat=0, lon=0, vx=0, vy=0, vz=0, hdg=0)
                controller.telemetry[kind] = (msg, real_monotonic())
                return msg
            controller.wait_for = wait
            with patch('drone_control.mavutil.mode_string_v10', return_value='GUIDED'):
                status = controller.get_status()
            self.assertIsNone(status['gps_fix'])
            self.assertGreater(status['telemetry_age']['GPS_RAW_INT'], 5)
