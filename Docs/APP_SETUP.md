# Nurse app: setup and first run

The `isocare_app` package serves the nurse's web page from the robot computer: send the robot
to a bed, approve or deny dispensing, get alerts, register patients, keep the visit log.
Design: `idea_ISOCARE.MD`. Build plan: `Docs/superpowers/plans/2026-11-20-isocare-nurse-app.md`.

Status: written from the code. The ROS node, the launch file and the end-to-end run on the robot
(ROS 2 and a phone) have not been run yet. The database core, the web API and the page were run
without ROS: the tests pass, and the page was tried in a browser against the dev server (see
below), including the approval, alert, log and patient screens. Sound and vibration on a real
phone have not been tried.

## Install

```
sudo apt install python3-fastapi python3-uvicorn python3-websockets python3-httpx python3-pytest
source /opt/ros/jazzy/setup.bash
cd ~/isocare_ws
colcon build --symlink-install --packages-select isocare_app
source install/setup.bash
ros2 pkg executables isocare_app        # must list app_bridge
```

`--packages-select isocare_app` skips `isocare_interfaces`, so this assumes the robot workspace
was already built once with a plain `colcon build` and that ROS 2 Jazzy is sourced (first
`source` line above). Read the top of the build output for "Failed to parse ROS package manifest".

`python3-websockets` is not optional. uvicorn serves the live page (`/ws`) only if `websockets`
(or `wsproto`) is installed, and a plain `pip install uvicorn` has neither. Without it the REST
API still works, but the page never gets approvals, alerts or state changes. `app_bridge` logs an
error at startup that names the fix (`sudo apt install python3-websockets`, or
`pip install websockets`, then restart the node).

## Run it with the robot side

```
ros2 launch isocare_bringup robot.launch.py use_app:=true
```

The page is at `http://<laptop address>:8080/`. The launch file starts `app_bridge` itself with
`parameters=[{'port': 8080, 'beds': ['A', 'B']}]`. To change the port or the bed list under the
launch file, edit that line of the `app_bridge` Node in
`src/isocare_bringup/launch/robot.launch.py`. The bed ids must match the marker names in
`src/isocare_bringup/config/markers.yaml`.

Do not start a second `app_bridge` next to the launch file: it would clash on the port and
serve the same approval and alert actions twice. The `-p` flags below are for a STANDALONE node,
used instead of `use_app:=true` and never alongside it:

```
ros2 run isocare_app app_bridge --ros-args -p port:=8081 -p "beds:=['A','B']"
```

The parameters are `host` (default `0.0.0.0`), `port` (an integer, default 8080), `db_path`,
`beds`, `static_dir`, `start_timeout_s` (how long to wait for `/mission/start`, default 5.0) and
`poll_s` (WebSocket change check, default 0.3).

With `use_app:=true` the launch file never starts the approval and alert stubs: if you also pass
`use_stubs:=true`, `demo_stubs` starts with `skip:=['approval','alert']`, so the nurse page is the
only server of `/nurse/approval` and `/nurse/alert` (a stub would approve by itself and dispense
without a nurse). To test the app next to stubs for everything else, either:

```
ros2 launch isocare_bringup robot.launch.py use_stubs:=true use_app:=true
```

or start the stubs by hand (the navigator stub is only available this way):

```
ros2 launch isocare_bringup robot.launch.py use_stubs:=false use_app:=true
ros2 run isocare_mission demo_stubs --ros-args -p stub_nav:=true -p skip:="['approval','alert']"
```

Before anything else, check that exactly one node serves the approval action:
`ros2 action info /nurse/approval` must list one action server.

## Open it on the nurse's phone

1. The phone and the laptop must be on the same network. If the laptop is an Ubuntu VM, set the
   VM network to **bridged**, otherwise the phone cannot reach it.
2. Find the address: `hostname -I` (use the one that looks like 192.168.x.x).
3. If the firewall is on: `sudo ufw allow 8080/tcp`.
4. On the phone open `http://<address>:8080/` and tap **Turn on sound** once (browsers only allow
   sound and vibration after a tap). Keep the page open and the screen on.

Known browser limits: vibration works in Chrome on Android only (iPhone Safari has no vibrate
function). The "keep the screen awake" request needs https or localhost, so on plain http the
nurse has to keep the screen on herself (set the phone's screen timeout to the longest value).

## If the page says "not connected to the robot computer"

- If sending the robot still works but the page stays on "not connected", the WebSocket library is
  missing. Look at the `app_bridge` log for the startup error about `websockets` or `wsproto`,
  install `python3-websockets` and restart the node. Check this first.
- Otherwise the phone has lost the Wi-Fi link or the node is not running. The page repairs this
  by itself: the server resends the state every 5 s, and the page reconnects after 12 s without
  a message, so a half-open link cannot leave an old "idle" screen up for long. Pending
  approvals and alerts are shown again once it reconnects.

## Data

The database is the file `~/isocare_app.db` (change it with `-p db_path:=/path/file.db` on a standalone node, or add `'db_path': '/path/file.db'` to the launch file's `app_bridge` parameters). To back
it up copy the file. To start clean for a rehearsal, stop the node and delete the file. The decision
engine's dose history is separate (`ros2 run isocare_decision clear_dose_history`).

## Wristbands

The QR code on a wristband must contain exactly the patient id as registered on the Patients
screen (for example `P001`) and nothing else. Any QR generator will do.

## Try the page without ROS

```
python3 tools/app_dev_server.py --step 1                 # then open http://127.0.0.1:8080/
python3 tools/app_dev_server.py --scan-fail              # every wristband scan fails
python3 tools/app_dev_server.py --host 0.0.0.0           # open it from a phone
python3 tools/app_dev_server.py --port 8090 --db /tmp/dev.db   # other port, keep the data in a file
```

A fake robot walks through a visit when you press Send robot. By default the data is lost when it
stops (`--db` keeps it in a file). The dev server needs `websockets` too.

## Tests

```
cd src/isocare_app && python3 -m pytest test/test_app_core.py test/test_web.py -q
node --test test/words.test.js      # the page's plain wording (needs Node.js)
```

From the workspace root (adds the flake8 and pep257 checks):

```
cd ~/isocare_ws
colcon test --packages-select isocare_app
```

## What the log can and cannot hold

- The readings are stored as the text the decision engine sends ("HR 72, SpO2 98, 38.6 C"), not
  as numbers, and only for visits that reached an approval request. A hold or an unreliable
  reading shows up in the "Robot’s message" line of the visit under History.
- There is no login. Anyone on the network who knows the address can open the page.
- If the wristband scan fails the visit ends: the robot alerts the nurse, waits for her to
  acknowledge, and goes home. She identifies the patient and attaches the visit under History.
