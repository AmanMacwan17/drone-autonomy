
import time
from pymavlink import mavutil

# Local SITL connection only
CONNECTION = "udpin:127.0.0.1:14551"
TAKEOFF_ALTITUDE = 5  # meters

print("Connecting to SITL...")

drone = mavutil.mavlink_connection(
    CONNECTION,
    source_system=250
)

if drone.wait_heartbeat(timeout=15) is None:
    raise RuntimeError("No heartbeat received from SITL")

print("Connected to virtual drone!")


def wait_for(condition, description, timeout=20):
    """Wait for a MAVLink message to satisfy a condition."""
    start = time.monotonic()

    while time.monotonic() - start < timeout:
        msg = drone.recv_match(blocking=True, timeout=1)

        if msg is not None and condition(msg):
            return msg

    raise TimeoutError(f"Timed out waiting for {description}")


def set_mode(mode):
    print(f"Setting flight mode to {mode}...")

    modes = drone.mode_mapping()

    if mode not in modes:
        raise ValueError(f"Unsupported mode: {mode}")

    drone.set_mode(modes[mode])

    wait_for(
        lambda msg: (
            msg.get_type() == "HEARTBEAT"
            and mavutil.mode_string_v10(msg) == mode
        ),
        f"{mode} mode"
    )

    print(f"Mode confirmed: {mode}")


def arm():
    print("Arming...")

    drone.mav.command_long_send(
        drone.target_system,
        drone.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        1, 0, 0, 0, 0, 0, 0
    )

    wait_for(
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


def takeoff(altitude):
    print(f"Taking off to {altitude} meters...")

    drone.mav.command_long_send(
        drone.target_system,
        drone.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0,
        0, 0, 0, 0, 0, 0, altitude
    )

    start = time.monotonic()

    while time.monotonic() - start < 45:
        msg = drone.recv_match(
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


def land():
    set_mode("LAND")
    print("Landing...")

    wait_for(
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


try:
    set_mode("GUIDED")
    arm()
    takeoff(TAKEOFF_ALTITUDE)

    print("Hovering for 5 seconds...")
    time.sleep(5)

    land()

except Exception as error:
    print(f"Error: {error}")
    print("Attempting to switch SITL to LAND mode...")

    try:
        set_mode("LAND")
    except Exception as landing_error:
        print(f"Automatic landing failed: {landing_error}")
        print("Use QGroundControl to land the virtual drone.")
