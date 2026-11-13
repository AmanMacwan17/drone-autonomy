
from pymavlink import mavutil

# Connect to MAVProxy's UDP output
drone = mavutil.mavlink_connection(
    "udpin:127.0.0.1:14551",
    source_system=250
)

print("Waiting for ArduPilot...")

heartbeat = drone.wait_heartbeat(timeout=15)

if heartbeat is None:
    raise RuntimeError("No heartbeat received from SITL.")

print("Connected to the virtual drone!")
print(f"System ID: {drone.target_system}")

# Request position telemetry at 2 Hz
drone.mav.command_long_send(
    drone.target_system,
    drone.target_component,
    mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
    0,
    mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
    500000,  # Microseconds between messages
    0, 0, 0, 0, 0
)

# Listen for telemetry messages
while True:
    msg = drone.recv_match(
        type=["GLOBAL_POSITION_INT", "HEARTBEAT"],
        blocking=True,
        timeout=5
    )

    if msg is None:
        print("Waiting for telemetry...")
        continue

    if msg.get_type() == "HEARTBEAT":
        mode = mavutil.mode_string_v10(msg)
        print(f"Flight mode: {mode}")

    elif msg.get_type() == "GLOBAL_POSITION_INT":
        latitude = msg.lat / 1e7
        longitude = msg.lon / 1e7
        altitude = msg.relative_alt / 1000

        print(
            f"GPS: {latitude:.6f}, {longitude:.6f} | "
            f"Altitude: {altitude:.2f} m"
        )
