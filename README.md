readme created with ai

# AI-assisted drone landing

A UC Irvine EECS 195 team project that used battery telemetry to evaluate whether a quadcopter should hold its current mode or land. The Orange Pi read telemetry from the flight controller over MAVLink and sent battery data to an LLM through Portkey.

## Flight demo

During the recorded flight, the battery measured 7.29 V (about 3.64 V per cell). The model returned `LAND` in 3.81 seconds, and the flight controller changed from `LOITER` to `LAND`. The AI decision log and onboard flight log recorded the same event.

## Run the mock demo

From the repository root, run this with Python 3. It uses sample voltages and a fixed threshold and requires no drone, API key, or third-party libraries.

```sh
python3 autonomy/ai_control.py
```

The demo prints `HOLD` for 8.20 V and 7.80 V and `LAND` for 7.50 V and 7.20 V.

## Code

| File | Purpose |
| --- | --- |
| [ai_control.py](autonomy/ai_control.py) | Mock battery decisions and response validation |
| [dronefly.py](autonomy/dronefly.py) | Flight demo integrating MAVLink telemetry and Portkey |
| [drone_control.py](autonomy/drone_control.py) and [manual_control.py](autonomy/manual_control.py) | Python flight controller and interactive command interface |
| [telemetry.py](autonomy/telemetry.py) | MAVLink telemetry utility |
| [dronejoke.py](autonomy/dronejoke.py) and [land_now.py](autonomy/land_now.py) | Portkey connectivity check and standalone landing utility |
