
from drone_control import DroneController


def show_help():
    print("""
Available commands:

  arm             Switch to GUIDED and arm
  disarm          Disarm only when confirmed on the ground
  takeoff 5       Take off to 5 meters
  land            Land the drone
  rtl             Return to the recorded home location

  forward 2       Move forward ~2 meters
  backward 2      Move backward ~2 meters
  left 2          Move left ~2 meters
  right 2         Move right ~2 meters
  up 1            Move up ~1 meter
  down 1          Move down ~1 meter

  status          Display drone telemetry
  status verbose  Display GPS, navigation, and telemetry details
  help            Show commands
  exit            Exit when disarmed
""")


def show_status(drone, verbose=False):
    status = drone.get_status(verbose=verbose)

    def value(key, unit="", precision=1):
        item = status.get(key)
        return "unknown" if item is None else f"{item:.{precision}f}{unit}"

    print("\nDrone Status")
    print("-------------------------")
    print(f"Mode: {status['mode']} | Armed: {status['armed']}")
    print(f"Altitude (relative to home): {value('altitude', ' m', 2)}")
    print(f"Heading: {value('heading', '°')}")
    print(f"Speed: {value('speed', ' m/s')} | Climb: {value('climb_rate', ' m/s')}")
    print(f"Battery: {value('battery_voltage', ' V')} | {value('battery_remaining', '%', 0)}")
    states = {0: "unknown", 1: "on ground", 2: "in air", 3: "taking off", 4: "landing"}
    print(f"Flight state: {states.get(status['landed_state'], 'unknown')}")
    ages = status['telemetry_age']
    age = ages.get('GLOBAL_POSITION_INT')
    print(f"Position telemetry age: {age:.1f} s" if age is not None else "Position telemetry age: unknown")

    if verbose:
        print(f"Latitude / longitude: {value('latitude', precision=6)}, {value('longitude', precision=6)}")
        fixes = {0: 'no GPS', 1: 'no fix', 2: '2D', 3: '3D', 4: 'DGPS', 5: 'RTK float', 6: 'RTK fixed', 7: 'static', 8: 'PPP'}
        print(f"GPS fix: {fixes.get(status['gps_fix'], 'unknown')} | Satellites: {value('satellites', precision=0)}")
        flags = status['ekf_flags']
        if flags is None:
            print("Position estimate: unknown")
        else:
            # EKF attitude, horizontal velocity, absolute horizontal position,
            # and absolute vertical position must be valid; reject error flags.
            required = 1 | 2 | 16 | 32
            usable = flags & required == required and not flags & (128 | 1024 | 32768)
            print(f"Position estimate: {'valid' if usable else 'not ready'} (EKF flags: {flags})")
        for name in ('HEARTBEAT', 'GLOBAL_POSITION_INT', 'GPS_RAW_INT', 'SYS_STATUS', 'EKF_STATUS_REPORT', 'EXTENDED_SYS_STATE'):
            age = ages.get(name)
            print(f"  {name}: {age:.1f} s old" + (" (stale)" if age > 5 else "") if age is not None else f"  {name}: unknown")

    print("-------------------------\n")


def main():
    drone = DroneController()

    try:
        drone.connect()

        print("\nManual Drone Controller (SITL)")
        show_help()

        while True:
            command = input("drone> ").strip().lower()
            parts = command.split()

            if not parts:
                continue

            action = parts[0]

            try:
                if action == "help":
                    show_help()

                elif action == "arm":
                    if len(parts) != 1:
                        print("Usage: arm")
                        continue
                    drone.arm()

                elif action == "disarm":
                    if len(parts) != 1:
                        print("Usage: disarm")
                        continue
                    drone.disarm()

                elif action == "takeoff":
                    if len(parts) != 2:
                        print("Usage: takeoff <altitude>")
                        continue

                    altitude = float(parts[1])

                    if not 0 < altitude <= 10:
                        print("Use an altitude between 0 and 10 m")
                        continue

                    drone.takeoff(altitude)

                elif action == "land":
                    drone.land()

                elif action == "rtl":
                    if len(parts) != 1:
                        print("Usage: rtl")
                        continue
                    drone.return_home()

                elif action == "status":
                    if len(parts) > 2 or (len(parts) == 2 and parts[1] != "verbose"):
                        print("Usage: status [verbose]")
                        continue
                    show_status(drone, verbose=len(parts) == 2)

                elif action in (
                    "forward", "backward",
                    "left", "right", "up", "down"
                ):
                    if len(parts) != 2:
                        print(f"Usage: {action} <distance>")
                        continue

                    distance = float(parts[1])
                    drone.move(action, distance)

                elif action == "exit":
                    status = drone.get_status()

                    if status["armed"]:
                        print("Land and disarm before exiting.")
                        continue

                    print("Exiting...")
                    break

                else:
                    print("Unknown command. Type 'help'.")

            except (ValueError, TimeoutError, RuntimeError) as error:
                print(f"Command failed: {error}")

    except (KeyboardInterrupt, EOFError):
        print("\nController interrupted.")

        if drone.drone is not None:
            try:
                print("Attempting LAND mode...")
                drone.set_mode("LAND")
            except Exception as error:
                print(f"Could not confirm LAND mode: {error}")

    finally:
        drone.disconnect()


if __name__ == "__main__":
    main()
