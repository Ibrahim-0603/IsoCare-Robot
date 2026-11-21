# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

IsoCare: a wheeled medicine cabinet robot for isolation wards (university course project; feature freeze Sun Nov 22, demo Mon Dec 7, 2026). It drives to a bed on ArUco markers, identifies the patient, measures vitals, applies doctor-set rules, and unlocks a drawer only after nurse approval. Safety rule: never dispense on a sensor error; abnormal vitals mean hold all drugs and alert the nurse.

Platform: ROS 2 **Jazzy**, Ubuntu 24.04, Python `ament_python` packages built with `colcon`. The ESP32 firmware is **not** a ROS node (no micro-ROS). The team deliberately avoids Nav2, SLAM, micro-ROS and other large frameworks — don't suggest them.

The ROS packages only build/run on Ubuntu + ROS 2 (not native Windows). The `*_core.py` logic and the `tools/` harnesses run without ROS.

## Layout

- `src/` — the colcon workspace packages: `isocare_interfaces` (CMake; actions/msgs/srvs), `isocare_serial`, `isocare_navigation`, `isocare_mission`, `isocare_decision`, `isocare_app` (nurse web page + visit log; `app_core.py` and `web.py` run without ROS), `isocare_bringup` (launch + `markers.yaml`).
- `Firmware/IsoCare/` — PlatformIO ESP32 project (`upesy_wroom`, Arduino framework). `src/main.cpp` is still a hello-world stub.
- `tools/` — `fake_esp32.py` (plays the ESP32 side of the protocol, incl. safety rules) and `test_*_with_fake.py` harnesses.
- `Docs/` — design docs. `AI`/`App` are empty placeholders (`git.keep`).

## Commands

```bash
colcon build                                   # from the workspace root; read the TOP of the output
colcon build --packages-select isocare_decision
source install/setup.bash
ros2 pkg executables <pkg>                     # verify the package was really built
colcon test --packages-select <pkg>            # includes flake8 / pep257 / copyright tests
python3 -m pytest src/isocare_decision/test/test_decision_core.py        # one file, no ROS needed
python3 -m pytest src/isocare_mission/test/test_mission_core.py -k <name> # one test
cd src/isocare_app && python3 -m pytest test/test_app_core.py test/test_web.py  # nurse app, needs fastapi, uvicorn, websockets, httpx
python3 tools/app_dev_server.py                # nurse page with a fake robot, no ROS (see Docs/APP_SETUP.md)
```

**Gotcha:** a package whose `package.xml` fails to parse is silently skipped by `colcon build` even when it prints "Finished". Look for `Failed to parse ROS package manifest`. Launch/config files must also be listed via a `glob` in `setup.py` `data_files`.

Run the whole robot side against a fake ESP32 (see `Docs/MISSION_SETUP.md`, `Docs/NAVIGATOR_SETUP.md`):

```bash
socat -d -d pty,raw,echo=0,link=/tmp/esp_fake pty,raw,echo=0,link=/tmp/esp_pi
python3 tools/fake_esp32.py /tmp/esp_fake                  # the bridge opens /tmp/esp_pi
ros2 launch isocare_bringup robot.launch.py use_stubs:=true
ros2 service call /mission/start isocare_interfaces/srv/StartVisit "{bed_id: 'A'}"
```

To develop one node with the others stubbed: launch with `use_stubs:=false`, then `ros2 run isocare_mission demo_stubs --ros-args -p stub_nav:=true -p skip:="['evaluate']"` (skip names: `evaluate`, `approval`, `alert`, `identify`) and run your own node.

`tools/test_*_with_fake.py` import `fake_esp32` and the real codec/cores in simulated time (no ROS); run them with `python3 tools/<file>.py` or pytest from the repo root.

Firmware: `cd Firmware/IsoCare && pio run` (build), `pio run -t upload`.

## Architecture

**One visit** is run by `mission_manager`: `GO_TO_BED -> IDENTIFY -> MEASURE -> DECIDE -> WAIT_APPROVAL -> DISPENSE -> RETURN -> IDLE`. Any failure goes `ALERT -> GOING_HOME -> IDLE` (or `FAILED`). It calls other nodes as **action servers** with fixed names/types: `/patient/identify` (Identify), `/decision/evaluate` (Evaluate), `/nurse/approval` (Approval), `/nurse/alert` (Alert), plus navigation (GoTo). `demo_stubs` stands in for nodes that don't exist yet (patient_id, app_bridge, optionally navigator/decision).

**Pi <-> ESP32 link:** `serial_bridge` talks a custom framed protocol over USB serial (`SYNC 0xAA | TYPE | LEN | payload | XOR checksum`, big-endian, 115200). `Docs/protocol.md` is the single contract: a byte-layout change must update that file, the firmware parser, and `isocare_serial` (`codec.py`) in the same commit. Safety lives on the ESP32 (0.5 s DRIVE_CMD watchdog, 40/15 cm obstacle slow/stop, E-stop relay, unlock refused on faults); the bridge also zeroes speeds if `/cmd_vel` is silent for 0.3 s.

**Navigation (no Nav2):** ArUco markers form a graph (`isocare_bringup/config/markers.yaml`, positions tape-measured); `route_planner` runs Dijkstra; `navigator` drives leg by leg using marker bearing or dead reckoning; `odometry` turns raw ticks + gyro (`/sensor_data`, using ESP `t_ms` for dt) into `/odom`.

**Decisions:** `decision_engine` listens to `/vitals` (needs 5 consecutive close valid readings after a 5 s settle; valid flags gate every field, zero never means "measured zero"; temps in 0.01 °C), checks `config/bands.yaml`, then applies `config/rules.yaml` + `config/patients.yaml` (allergies, dose intervals; dose history persists and is cleared with `ros2 run isocare_decision clear_dose_history`). Bad config stops the node at start naming the file. The rule content is owned by Youssef Hesham and is placeholder.

**Interfaces** in `src/isocare_interfaces/` are the source of truth (`Docs/ros_interfaces.md` is a summary; the `.action`/`.msg`/`.srv` file wins on disagreement). Don't change one on your own: `mission_manager`, the stubs and tests change together (owner: Ibrahim).

## Code conventions (these caused real crashes)

- **Core/node split:** put logic in a ROS-free `*_core.py` that takes time as an argument (`now`) and never reads a clock; keep the node file thin. This is what makes the tests run without ROS.
- **Wire types:** float fields need a Python `float`, int fields an `int`, str a `str`; a wrong type aborts the whole process. Cast explicitly, and write ROS float params with a decimal point (`2.0`).
- Never name `Node` attributes `_clients`, `_services`, `_subscriptions`, `_publishers`, `_timers`, `_guards`, `_waitables`, `_parameters` (rclpy uses them).
- Action servers always return a result (`success=false` + `reason`, never an uncaught exception), honour cancel, and finish before the manager's timeout (identify 60 s, decide 90 s, approval 300 s, alert waits indefinitely). Waiting goal callbacks need a `MultiThreadedExecutor` + `ReentrantCallbackGroup`.
- All thresholds/timeouts are ROS parameters.
- Latched topics (`/mission/state`, `/drawer/status`, `/esp_status`) use QoS RELIABLE + TRANSIENT_LOCAL, depth 1.
- Style (enforced by the ament flake8/pep257 tests): 99 columns, single quotes, Google import order, docstring on everything.
- Be explicit about what was actually run; code not run against real rclpy is untested.

## Notes

- `build/`, `install/`, `log/`, `dev/` are git-ignored. `Docs/AI_CONTEXT.md` is the briefing teammates paste into their own AI assistants — it duplicates much of the above.
- Several values in `robot.launch.py` (`ticks_per_mm`, `wheelbase_mm`, standoffs) are placeholders until the chassis exists.
