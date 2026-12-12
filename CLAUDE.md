# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project

IsoCare is a university-course robot for isolation wards: it drives to a bed on ArUco markers, identifies the patient, measures heart rate / SpO2 / temperature, applies doctor-set rules, and after a nurse approves, unlocks the right drawer. ROS 2 **Jazzy** (Ubuntu 24.04, `ament_python`, `colcon`) on the robot computer, plus an ESP32 that is **not** a ROS node.

No Nav2, SLAM, micro-ROS or other large frameworks: the team avoids them on purpose.

## Commands

On Linux with ROS 2 Jazzy, from the repo root (or a workspace containing `src/`):

```bash
colcon build && source install/setup.bash
colcon build --packages-select isocare_decision
colcon test --packages-select isocare_serial && colcon test-result --verbose
ros2 pkg executables <pkg>
```

A package whose `package.xml` does not parse is skipped silently even though `colcon build` says "Finished". Look for `Failed to parse ROS package manifest` at the top of the output. Rebuild after editing launch or config files; they are installed through `data_files` globs in `setup.py`.

Tests without ROS (works on Windows). Run them per package; `pytest src` fails at collection because test file names repeat across packages. The `ament_*` lint tests need ROS, so ignore them here:

```bash
cd src/isocare_serial
python -m pytest test --ignore=test/test_flake8.py --ignore=test/test_pep257.py --ignore=test/test_copyright.py
python -m pytest test/test_codec.py -k <name>     # one file or one test
```

The nurse app's core and web API run without ROS (needs `fastapi`, `uvicorn`, `websockets`, `httpx`), and its page can be tried against a fake robot (`Docs/APP_SETUP.md`):

```bash
cd src/isocare_app && python -m pytest test/test_app_core.py test/test_web.py
python tools/app_dev_server.py                                 # from the repo root
```

Cross-package tests against the fake ESP32, from the repo root. `test_fake_esp32.py` needs `termios`, so it runs only on Linux:

```bash
python -m pytest tools                                        # Linux
python -m pytest tools --ignore=tools/test_fake_esp32.py      # Windows
```

Lint without ROS: `python -m flake8 --max-line-length=99 src tools` (ament also checks import order and quote style).

Run the stack with no hardware (the first three commands each stay running in their own terminal):

```bash
socat -d -d pty,raw,echo=0,link=/tmp/esp_fake pty,raw,echo=0,link=/tmp/esp_pi
python3 tools/fake_esp32.py /tmp/esp_fake --servo-drawers     # type 'help' to inject faults
ros2 launch isocare_bringup robot.launch.py
ros2 service call /mission/start isocare_interfaces/srv/StartVisit "{bed_id: 'A'}"
```

Launch arguments decide who answers the nurse and the other actions:

- `use_app:=true` starts the real nurse app (`app_bridge`, page on port 8080).
- `use_stubs:=true` replaces `patient_id` and `decision_engine` with `demo_stubs`, which also stubs approval and alert unless `use_app` is on.

Two servers on one action name is the usual mistake, and here it is also a safety one: the approval stub approves by default, so it must never run beside `app_bridge`. A new node in the launch file that `demo_stubs` can stand in for needs `condition=UnlessCondition(use_stubs)`. When running stubs by hand, `skip` lists the actions they must **not** serve. The recipes in `Docs/ros_interfaces.md` section 6 and `Docs/DECISION_SETUP.md` predate the current launch file (they add `stub_nav:=true`, which duplicates the real navigator).

Firmware (PlatformIO, `Firmware/IsoCare`): `pio run`, `pio run -t upload`, `pio device monitor`.

## Architecture

**Core / node split.** Every node is a thin `<name>.py` that only moves data, plus a ROS-free `*_core.py` that makes all decisions and takes the time as an argument (it never reads a clock). This is why the whole chain can be tested in simulated time, in `tools/`, without ROS. Keep new logic in the core.

**One orchestrator.** `mission_manager` runs one visit at a time and calls everything else; the other nodes only answer.

```
GO_TO_BED -> IDENTIFY -> MEASURE -> DECIDE -> WAIT_APPROVAL -> DISPENSE -> RETURN -> IDLE
any failure -> ALERT (lock drawers, sensors off, cancel nav, tell nurse) -> GOING_HOME
```

| Step | Interface | Served by |
| --- | --- | --- |
| drive | action `/nav/go_to` | `navigator`, which uses `route_planner` (Dijkstra over the marker graph) and `odometry` |
| identify (only `identify_mode: qr`) | action `/patient/identify` | `patient_id` |
| measure, dispense | services `/vitals/measure`, `/drawer/unlock` | `serial_bridge` |
| decide | action `/decision/evaluate` | `decision_engine`, which reads `/vitals` itself |
| approve, alert | actions `/nurse/approval`, `/nurse/alert` | `app_bridge` in `isocare_app` (nurse web page and SQLite visit log; `app_core.py` and `web.py` are ROS-free) |

**Serial link.** `serial_bridge` is the only node that touches the ESP32, over a custom framed protocol (`Docs/protocol.md`). A byte-layout change updates that file, `isocare_serial/codec.py`, `tools/fake_esp32.py` and the firmware parser in the same commit.

**Safety layers.** The ESP32 stops the motors if `DRIVE_CMD` is silent for 0.5 s and blocks forward motion near obstacles; the bridge sends zeros if `/cmd_vel` is stale for 0.3 s. Never dispense on a sensor error; abnormal vitals mean hold all drugs and alert. The system never chooses a new drug, it only applies `isocare_decision/config/rules.yaml`.

**Config that must agree.** Marker positions live only in `isocare_bringup/config/markers.yaml` (placeholder numbers). Patient ids must match between `bed_patients` in the launch file and `isocare_decision/config/patients.yaml`. `wheelbase_mm` is a parameter of both `serial_bridge` and `odometry`.

**Not in this branch yet:** `marker_detector` (contract in `Docs/marker_detector.md`; the navigator does not reset the pose from markers yet), YOLO, and the firmware, which is only a serial hello-world. Check the other branches on `origin` before writing any of these: `marker-detector` and `yolo-detector` hold work in progress. `tools/fake_esp32.py` is the working reference for ESP32 behaviour.

## Docs that disagree

- `isocare_interfaces` is the source of truth over `Docs/ros_interfaces.md` (which, for example, omits `OUTCOME_NONE`). Ask Ibrahim before changing an interface file: the manager, stubs and tests change together.
- `README.md` says Raspberry Pi 5; the newer `Docs/hardware_bom.md` puts a laptop on the robot, with the Pi as fallback.
- Drawers: `README.md` and `Docs/protocol.md` describe locks with limit switches and auto-relock after closing. The newer design (BOM, `mission_core.py`, `--servo-drawers`) is servos that open the drawer and close it `relock_s` seconds after opening, with no switches.

## Code rules (each came from a real crash or agreement, see `Docs/AI_CONTEXT.md`)

- Cast ROS message fields explicitly (`float()`, `int()`, `str()`): a wrong type aborts the process.
- Never name `Node` attributes `_clients`, `_services`, `_subscriptions`, `_publishers`, `_timers`, `_guards`, `_waitables` or `_parameters`.
- Action servers always return a result (`success=false` plus `reason`, not an exception), honour cancel, and finish before the manager's timeout. Waiting callbacks need `MultiThreadedExecutor` and `ReentrantCallbackGroup`.
- All thresholds and timeouts are ROS parameters; write floats with a decimal point in launch and YAML files.
- Latched topics (`/mission/state`, `/drawer/status`, `/esp_status`) use RELIABLE + TRANSIENT_LOCAL, depth 1, on both sides.
- 99 columns, single quotes, Google import order, a docstring on everything.
- Say what was not run against real ROS. A clean `pytest` run does not cover executors, QoS or cancel timing.

`Docs/README.md` is the project overview, and `Docs/AI_CONTEXT.md` lists which team member owns which node.
