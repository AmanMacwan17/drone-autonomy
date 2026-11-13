
import math
import time

from pymavlink import mavutil


# Local ArduPilot SITL connection only
CONNECTION = "udpin:127.0.0.1:14551"


class DroneController:
    """MAVLink-based controller for ArduPilot SITL."""

    def __init__(self, connection=CONNECTION):
        self.connection = connection
        self.drone = None
        self.telemetry = {}

    def require_connection(self):
        if self.drone is None:
            raise RuntimeError("Drone is not connected")

    def connect(self):
        """Connect to the simulated drone."""

        if self.drone is not None:
            raise RuntimeError("Already connected")

        print("Connecting to SITL...")

        self.drone = mavutil.mavlink_connection(
            self.connection,
            source_system=250
        )

        try:
            if self.drone.wait_heartbeat(timeout=15) is None:
                raise TimeoutError("No heartbeat received from SITL")

            self.drone.mav.request_data_stream_send(
                self.drone.target_system, self.drone.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_ALL, 2, 1
            )
            print("Connected to virtual drone!")

        except Exception:
            self.disconnect()
            raise

    def receive(self, **kwargs):
        """Read once and retain telemetry from the connected autopilot."""
        msg = self.drone.recv_match(**kwargs)
        if msg is not None and msg.get_srcSystem() == self.drone.target_system:
            if self.drone.target_component in (0, msg.get_srcComponent()):
                self.telemetry[msg.get_type()] = (msg, time.monotonic())
        return msg

    def wait_for(self, condition, description, timeout=20):
        """Wait for a MAVLink message matching a condition."""

        self.require_connection()
        deadline = time.monotonic() + timeout

        while time.monotonic() < deadline:
            remaining = deadline - time.monotonic()

            msg = self.receive(
                blocking=True,
                timeout=min(1, max(0, remaining))
            )

            if msg is not None and condition(msg):
                return msg

        raise TimeoutError(f"Timed out waiting for {description}")

    def send_command(self, command, description, *params):
        """Send a command and check its acknowledgment before tracking state."""

        self.require_connection()
        self.drone.mav.command_long_send(
            self.drone.target_system,
            self.drone.target_component,
            command,
            0,
            *params
        )

        ack = self.wait_for(
            lambda msg: (
                msg.get_type() == "COMMAND_ACK"
                and msg.command == command
                and msg.get_srcSystem() == self.drone.target_system
                and (
                    self.drone.target_component == 0
                    or msg.get_srcComponent() == self.drone.target_component
                )
            ),
            f"{description} acknowledgment",
            timeout=5
        )

        if ack.result not in (
            mavutil.mavlink.MAV_RESULT_ACCEPTED,
            mavutil.mavlink.MAV_RESULT_IN_PROGRESS
        ):
            result = mavutil.mavlink.enums["MAV_RESULT"].get(ack.result)
            reason = result.name if result is not None else str(ack.result)
            raise RuntimeError(f"{description} rejected: {reason}")

    def get_status(self, verbose=False):
        """Read flight status with optional telemetry and per-message ages."""

        heartbeat = self.wait_for(
            lambda msg: msg.get_type() == "HEARTBEAT",
            "heartbeat",
            timeout=5
        )

        position = self.wait_for(
            lambda msg: msg.get_type() == "GLOBAL_POSITION_INT",
            "position telemetry",
            timeout=5
        )

        # Collect optional telemetry briefly without making missing fields fatal.
        deadline = time.monotonic() + (1 if verbose else 0.25)
        while time.monotonic() < deadline:
            self.receive(blocking=True, timeout=max(0, deadline - time.monotonic()))

        heartbeat = self.telemetry["HEARTBEAT"][0]
        position = self.telemetry["GLOBAL_POSITION_INT"][0]

        armed = bool(
            heartbeat.base_mode
            & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
        )

        status = {
            "mode": mavutil.mode_string_v10(heartbeat),
            "armed": armed,
            "altitude": position.relative_alt / 1000,
            "heading": (
                position.hdg / 100
                if position.hdg != 65535
                else None
            )
        }

        now = time.monotonic()
        ages = {name: now - stamp for name, (_, stamp) in self.telemetry.items()}

        def recent(name):
            entry = self.telemetry.get(name)
            return entry[0] if entry and ages[name] <= 5 else None

        gps = recent("GPS_RAW_INT")
        battery = recent("SYS_STATUS")
        ekf = recent("EKF_STATUS_REPORT")
        extended = recent("EXTENDED_SYS_STATE")
        status.update({
            "latitude": position.lat / 1e7,
            "longitude": position.lon / 1e7,
            "speed": math.hypot(position.vx, position.vy) / 100,
            "climb_rate": -position.vz / 100,
            "gps_fix": gps.fix_type if gps else None,
            "satellites": gps.satellites_visible if gps and gps.satellites_visible != 255 else None,
            "battery_voltage": battery.voltage_battery / 1000 if battery and battery.voltage_battery != 65535 else None,
            "battery_remaining": battery.battery_remaining if battery and battery.battery_remaining != -1 else None,
            "ekf_flags": ekf.flags if ekf else None,
            "landed_state": extended.landed_state if extended else None,
            "telemetry_age": ages,
        })
        return status

    def set_mode(self, mode):
        """Change the flight mode and confirm the change."""

        self.require_connection()

        mode = mode.upper()
        modes = self.drone.mode_mapping()

        if not modes or mode not in modes:
            raise ValueError(f"Unsupported flight mode: {mode}")

        print(f"Setting flight mode to {mode}...")

        self.send_command(
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            f"Set {mode} mode",
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            modes[mode], 0, 0, 0, 0, 0
        )

        self.wait_for(
            lambda msg: (
                msg.get_type() == "HEARTBEAT"
                and mavutil.mode_string_v10(msg) == mode
            ),
            f"{mode} mode",
            timeout=20
        )

        print(f"Mode confirmed: {mode}")

    def arm(self):
        """Switch a disarmed vehicle to GUIDED and arm it."""

        self.require_connection()
        heartbeat = self.wait_for(
            lambda msg: (
                msg.get_type() == "HEARTBEAT"
                and msg.get_srcSystem() == self.drone.target_system
                and self.drone.target_component in (0, msg.get_srcComponent())
            ),
            "arm-state heartbeat",
            timeout=5
        )
        if heartbeat.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
            print("Already armed; keeping the current flight mode.")
            return

        self.set_mode("GUIDED")
        print("Arming...")

        self.send_command(
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            "Arm",
            1, 0, 0, 0, 0, 0, 0
        )

        self.wait_for(
            lambda msg: (
                msg.get_type() == "HEARTBEAT"
                and bool(
                    msg.base_mode
                    & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                )
            ),
            "motors to arm",
            timeout=30
        )

        print("Armed!")

    def disarm(self):
        """Request normal disarming only after confirming the vehicle is landed."""

        self.require_connection()
        self.send_command(
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
            "Request landed-state telemetry",
            mavutil.mavlink.MAVLINK_MSG_ID_EXTENDED_SYS_STATE,
            500000, 0, 0, 0, 0, 0
        )
        state = self.wait_for(
            lambda msg: (
                msg.get_type() == "EXTENDED_SYS_STATE"
                and msg.get_srcSystem() == self.drone.target_system
                and self.drone.target_component in (0, msg.get_srcComponent())
            ),
            "fresh landed-state telemetry",
            timeout=5
        )
        if state.landed_state != mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND:
            raise RuntimeError("Disarm requires a confirmed on-ground state; use land")

        print("Disarming...")
        self.send_command(
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            "Disarm",
            0, 0, 0, 0, 0, 0, 0
        )
        self.wait_for(
            lambda msg: (
                msg.get_type() == "HEARTBEAT"
                and msg.get_srcSystem() == self.drone.target_system
                and self.drone.target_component in (0, msg.get_srcComponent())
                and not msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            ),
            "motors to disarm",
            timeout=10
        )
        print("Disarmed!")

    def takeoff(self, altitude):
        """Take off to the specified relative altitude."""

        self.require_connection()

        if not 0 < altitude <= 10:
            raise ValueError(
                "Takeoff altitude must be between 0 and 10 meters"
            )

        status = self.get_status()

        if status["mode"] != "GUIDED":
            raise RuntimeError("Takeoff requires GUIDED mode")

        if not status["armed"]:
            raise RuntimeError("Arm the drone before takeoff")

        print(f"Taking off to {altitude} meters...")

        self.send_command(
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            "Takeoff",
            0, 0, 0, 0, 0, 0, altitude
        )

        deadline = time.monotonic() + 45

        while time.monotonic() < deadline:
            msg = self.receive(
                type="GLOBAL_POSITION_INT",
                blocking=True,
                timeout=2
            )

            if msg is None:
                continue

            current_altitude = msg.relative_alt / 1000

            print(f"Altitude: {current_altitude:.2f} m")

            if current_altitude >= altitude - 0.5:
                print("Takeoff altitude reached!")
                return

        raise TimeoutError("Drone did not reach takeoff altitude")

    def send_velocity(self, vx, vy, vz):
        """
        Send body-relative velocity in meters per second.

        X: positive forward
        Y: positive right
        Z: positive down
        """

        self.require_connection()

        self.drone.mav.set_position_target_local_ned_send(
            0,
            self.drone.target_system,
            self.drone.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_NED,
            0x0DC7,
            0, 0, 0,
            vx, vy, vz,
            0, 0, 0,
            0, 0
        )

    def move(self, direction, distance):
        """
        Command movement using timed velocity setpoints.

        Distance is approximate, not position-verified.
        """

        self.require_connection()

        directions = {
            "forward": (1, 0, 0),
            "backward": (-1, 0, 0),
            "left": (0, -1, 0),
            "right": (0, 1, 0),
            "up": (0, 0, -1),
            "down": (0, 0, 1)
        }

        direction = direction.lower()

        if direction not in directions:
            raise ValueError(f"Invalid direction: {direction}")

        if not 0 < distance <= 5:
            raise ValueError(
                "Movement distance must be between 0 and 5 meters"
            )

        status = self.get_status()

        if status["mode"] != "GUIDED":
            raise RuntimeError("Movement requires GUIDED mode")

        if not status["armed"]:
            raise RuntimeError("Drone is not armed")

        if status["altitude"] < 0.5:
            raise RuntimeError("Drone must be airborne")

        if direction == "down" and distance > status["altitude"] - 1:
            raise ValueError(
                "Downward command would exceed the 1 m altitude margin"
            )

        speed = 1.0
        duration = distance / speed

        vx, vy, vz = directions[direction]

        print(f"Moving {direction} approximately {distance} m...")

        deadline = time.monotonic() + duration

        try:
            while time.monotonic() < deadline:
                self.send_velocity(
                    vx * speed,
                    vy * speed,
                    vz * speed
                )

                time.sleep(
                    min(0.2, max(0, deadline - time.monotonic()))
                )

        finally:
            # Stop commanding movement, including after interruption.
            if self.drone is not None:
                for _ in range(3):
                    self.send_velocity(0, 0, 0)
                    time.sleep(0.1)

        print("Movement command completed.")

    def land(self):
        """Switch to LAND and wait for automatic disarming."""

        self.require_connection()

        self.set_mode("LAND")
        print("Landing...")

        self.wait_for(
            lambda msg: (
                msg.get_type() == "HEARTBEAT"
                and not bool(
                    msg.base_mode
                    & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                )
            ),
            "landing and disarming",
            timeout=90
        )

        print("Landed and disarmed!")

    def return_home(self):
        """Switch to Return-to-Launch mode."""

        self.require_connection()
        self.set_mode("RTL")
        print("Return-to-Launch mode activated.")

    def disconnect(self):
        """Close the MAVLink connection."""

        if self.drone is not None:
            self.drone.close()
            self.drone = None
            self.telemetry.clear()
            print("Disconnected from drone.")
