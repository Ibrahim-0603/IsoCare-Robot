# IsoCare: the idea and the plan for the nurse app

**Status:** brainstorm output, draft v1 (Nov 20, 2026). Not final until the team has read it. The build plan is in `Docs/superpowers/plans/2026-11-20-isocare-nurse-app.md`.
**Author of this part:** Youssef Eslam (software: nurse interface, data, alerts).
**Deadlines:** feature freeze **Sun Nov 22**, demo **Mon Dec 7** (date still to be confirmed).

Where this file and the code disagree, the code (especially `src/isocare_interfaces/`) wins and this file has a bug.

---

## 1. The idea in plain words

IsoCare is a small wheeled medicine cabinet that does rounds in isolation wards, so nurses spend less time inside quarantined rooms. At a bed it identifies the patient, measures heart rate, SpO2 and temperature, checks them against doctor-set rules, and then either asks the nurse to approve opening the right drawer or alerts the nurse.

It never prescribes and never replaces the nurse. **Abnormal vitals mean hold all drugs and alert the nurse. A sensor error never leads to dispensing.** The demo uses harmless placeholder pills.

## 2. The setup right now

- The robot design (chassis, layout) is **not decided yet**.
- There is no Raspberry Pi 5. A **laptop** (Ubuntu 24.04, ROS 2 Jazzy, possibly in a VM) takes its place and runs everything in `src/`: serial bridge, odometry, route planner, navigator, mission manager, decision engine, and the new app node.
- The laptop is connected by USB serial to the **ESP32**, which drives the motors, reads the encoders, IMU and range sensors, reads the vitals sensors, and locks and unlocks the drawers. The ESP32 is not a ROS node.
- The nurse uses a **web page** served by the laptop. She opens it from the laptop or from her phone on the same Wi-Fi.

```
 Nurse's phone / laptop browser
          │  HTTP + WebSocket (same Wi-Fi)
          ▼
 Laptop (ROS 2 Jazzy)
 ├─ app_bridge  ← NEW, this document (web server + database + 2 action servers)
 ├─ mission_manager, decision_engine, route_planner, navigator, odometry
 └─ serial_bridge ── USB serial (custom framed protocol) ── ESP32 ── motors, sensors, drawers
```

## 3. My part: the nurse app

### 3.1 Features asked for

1. **The nurse sends the robot to a bed.** She picks a bed on the page and the robot goes.
2. **Results and approval.** After the robot reads the vitals, the nurse gets the results. If a medicine is indicated, the robot asks for approval and waits. The nurse **accepts or denies**.
3. **QR code of the wristband.** The robot arrives at the bed, asks the patient to show the wristband, and reads the QR itself. The QR holds **only the patient id** (for example `P001`); the app looks the id up in the database. If the scan fails, the robot **alerts the nurse's phone**, and the nurse comes to the bed and deals with the patient (see 4.3).
4. **A log after every visit.** The database keeps, per patient: when he got in (admission time), which medicine he took, what he complained about, the doctor's diagnosis, and his id, name, age and phone number. The data comes from **two sources: the robot and the nurse**.
5. *(More features will come. See section 9.)*

### 3.2 Decisions we made while brainstorming

| Question | Decision |
| --- | --- |
| What does the nurse use? | A web page served by the laptop. A Flutter app is a later idea. |
| Who logs in? | Nurse only (one shared screen). The nurse also types the complaint and the doctor's diagnosis. |
| How do patients get into the system? | The nurse registers them on the page (id, name, age, phone, allergies, bed). |
| What does "when did he get in" mean? | One admission time per patient, plus a separate record for every robot visit. |
| How does the complaint get logged? | The nurse types it on the page. |
| What is in the QR? | Only the patient id. |
| Who decides about scanning? | The robot always asks for the QR. A failed scan alerts the nurse. |
| How does the alert reach her phone? | The page is open on her phone, with a full-screen alert, sound and vibration. A real push notification is a later idea. |
| Dose history | The decision engine keeps its own history. The app only records. They are merged after the demo, if ever. |
| How do we build it? | One ROS node with a built-in web server (FastAPI), the logic in a ROS-free core file. |

## 4. How it works

### 4.1 What the app plugs into (the existing interfaces)

| Direction | Interface | What the app does |
| --- | --- | --- |
| app calls | service `/mission/start` (`StartVisit`: `bed_id` -> `accepted`, `message`) | The "send to bed" button. Shows the refusal message if the robot is busy. |
| app serves | action `/nurse/approval` (`Approval`) | Shows bed, patient, drawer, `identity_source` and `summary`. Blocks until the nurse accepts or denies. Time budget 300 s. |
| app serves | action `/nurse/alert` (`Alert`) | Shows the alert, waits until a nurse acknowledges. No time limit: the robot does not go home until it is acknowledged. |
| app reads | `/mission/state`, `/drawer/status`, `/esp_status` | Live status on the dashboard. Latched topics: QoS RELIABLE + TRANSIENT_LOCAL, depth 1. |

We do not change any interface file. If we need one changed, Ibrahim decides, because `mission_manager`, the stubs and the tests change together.

### 4.2 A normal visit

1. The nurse picks a bed and presses send. The page calls `/mission/start`, and a visit row is created.
2. The robot drives to the bed, asks for the wristband, scans the QR and gets the patient id. The app looks up the patient.
3. The robot measures the vitals, and `decision_engine` decides: dispense, hold or unreliable.
4. If a drug is allowed, the approval request reaches the page. The nurse sees the bed, the patient, the drawer and the readings, and taps **Accept** or **Deny**.
5. On accept the drawer unlocks, and the app records whether the drawer really opened (from `/drawer/status`). Then the robot drives home.
6. The visit row is closed. Afterwards the nurse can add the complaint and the diagnosis.

### 4.3 When the scan fails

In `qr` mode a failed scan ends the visit (`mission_core.py`, state IDENTIFY): the robot raises an alert with the reason ("patient not identified: ..."), waits for the nurse to acknowledge, then goes home. So:

1. The page shows a full-screen alert on her phone: "Bed A: patient not identified", with sound and vibration.
2. The nurse comes to the bed, identifies the patient, and presses **Acknowledge**.
3. The robot goes home. The visit is logged with `end_state = alerted` and the reason.
4. The nurse finds the patient on the Patients screen (or registers him), adds notes, and can send the robot again.

*Possible improvement, needs Ibrahim:* instead of ending the visit, let a failed scan continue as nurse-identified (`identity_source = "nurse"`, which the approval screen already supports) so the robot does not need a second trip. This changes `mission_manager`, so it is a team decision and is **not** part of the core plan.

### 4.4 Other alerts

Any failure goes through `/nurse/alert` with a reason, for example `blocked`, `e-stop`, `link lost`, `vitals fault`, `nurse declined`, `unreliable readings`, `abnormal vitals`. Each one is shown as a full-screen alert, and each one is stored in the `alerts` table.

## 5. Architecture of the app

New package **`isocare_app`** (`ament_python`), one executable `app_bridge`.

| File | Purpose |
| --- | --- |
| `app_core.py` | ROS-free logic: SQLite database, visit lifecycle, pending approval and alert objects. Takes the time as an argument and never reads a clock. |
| `web.py` | FastAPI server: JSON API, WebSocket that pushes live updates, and the static pages. Runs in a background thread. |
| `app_bridge.py` | Thin ROS node: serves the two actions, calls `/mission/start`, subscribes to the status topics, and passes data to and from the core. |
| `static/` | Plain HTML and JavaScript, no build step, designed for a phone first. |

Rules from `Docs/AI_CONTEXT.md` that apply: float/int/str wire types must be cast explicitly; do not name `Node` attributes `_clients`, `_services`, `_subscriptions`, `_publishers`, `_timers`, `_guards`, `_waitables` or `_parameters`; use a `MultiThreadedExecutor` and `ReentrantCallbackGroup` because the goal callbacks wait; every action returns a result (never an uncaught exception) and honours cancel; all numbers are ROS parameters; style is 99 columns, single quotes, a docstring on everything.

Why this approach and not the others: **one node with a built-in server** is the fastest to build and test before the freeze, and the logic is separate from the web code so it can be split into two processes after the demo. A rosbridge-in-the-browser design was rejected because the database and approval logic would end up in browser JavaScript.

## 6. The database (SQLite, one file on the laptop)

- **`patients`**: `id` (what the QR holds, for example `P001`), `name`, `age`, `phone`, `allergies`, `bed_id`, `admitted_at` (entered by the nurse, default now), `updated_at`. Owned by the nurse.
- **`visits`**, one row per robot visit:
  - *Filled by the robot:* `started_at`, `ended_at`, `bed_id`, `patient_id`, `identity_source` (`qr`, `nurse` or `previous`), `vitals_summary` (text, for example "HR 72, SpO2 98, 38.6 C"), `outcome` (`dispense` when an approval was requested, otherwise empty: a hold or an unreliable reading shows up only in `reason`), `drawer_id`, `medicine`, `approval` (approved, denied, cancelled or none), `dispensed` (true only if the drawer limit switch really opened), `end_state`, `reason`.
  - *Filled by the nurse, editable any time:* `complaint`, `diagnosis` (the doctor's diagnosis, typed by the nurse).
- **`alerts`**: `time`, `visit_id`, `bed_id`, `reason`, `acknowledged_at`.
- **`drawer_labels`**: `drawer_id` 0 to 2 -> medicine name. The action result only carries a drawer number, so the nurse sets which medicine she loaded in each drawer.

Rules: the robot only writes its own columns and never overwrites the nurse's fields; rows are never hard-deleted; edits are timestamped; the data stays on the laptop and nothing goes to the cloud.

**Limitation:** `/vitals` is meant for `decision_engine` only, so the log stores the readings as the text `summary`, not as numeric columns. If we want numbers for the report plots, someone has to agree to expose them.

## 7. Screens

1. **Dashboard:** robot state, battery and E-stop from `/esp_status`, and the "send to bed" form.
2. **Alert and approval overlay:** full screen, sound and vibration, shows bed, patient, drawer and readings, with Accept, Deny and Acknowledge. If two phones are open, the first answer wins and the other shows "already answered". Vibration works in Chrome on Android only, and the screen-awake request needs https or localhost, so on plain http the nurse keeps her screen on herself.
3. **Patients:** register, edit and look up patients, set the bed and allergies.
4. **Visit log:** history per patient with the robot's columns shown read-only and the nurse's columns (complaint, diagnosis) editable. Includes the drawer labels settings.

## 8. Failure handling and testing

**Failure handling**
- Nurse never answers an approval: after 300 s `mission_manager` cancels the goal, the page closes the dialog and the visit logs `approval = cancelled` (the manager also cancels when a visit is aborted).
- Page closed or phone asleep: the alert stays pending and is shown again when a page connects. The alert action keeps waiting, so the robot does not go home.
- Dead connection: the server resends the state every 5 s, and the page reconnects by itself after 12 s without a message, so a half-open Wi-Fi link cannot leave an old "idle" screen up for long. If uvicorn has no WebSocket library the page cannot receive live updates at all; `app_bridge` logs an error at startup in that case (see `Docs/APP_SETUP.md`).
- Database write fails: an approval request is answered `approved = false` with the error as the reason (nothing is dispensed), and an alert is answered `acknowledged = false`, which `mission_manager` already treats as "alert not delivered". The error is written to the node log.
- Robot busy: the message from `/mission/start` is shown to the nurse as it is.
- The QR id is not in the database: the page asks the nurse to register or pick the patient.

**Testing**
- `app_core.py`: pytest with no ROS. A full visit in simulated time, approve, deny and timeout, and a check that the robot never overwrites the nurse's fields.
- Web API: FastAPI's test client.
- Manual run with no robot: `ros2 launch isocare_bringup robot.launch.py use_stubs:=false`, then `ros2 run isocare_mission demo_stubs --ros-args -p stub_nav:=true -p skip:="['approval','alert']"`, then run `app_bridge`. This is the method in `Docs/ros_interfaces.md` section 6.
- Code that was not run against real rclpy is described as untested until it has run on the laptop.

## 9. Scope

**Core, before the Nov 22 freeze:** send to bed, approval and alert overlay with sound and vibration, patient registration, the visit log with complaint and diagnosis, drawer labels, and the logging of every visit and alert.

**After the freeze, if there is time:** a shared PIN on the page (the page holds personal data and has no login), search and CSV export of the log, a "send home" or E-stop button, numeric vitals in the log, a Flutter app and push notifications (for example ntfy).

## 10. Open ideas and open questions

- More features are coming from Youssef Eslam. Add them here.
- Does the team want the "failed scan continues as nurse-identified" change (4.3)? This is Ibrahim's call.
- Should the PIN come before the demo, given that the page shows names and phone numbers?
- Who prepares the demo patients (ids and QR wristbands), and who owns the drawer labels on demo day?
- Bed ids in the current launch file are `A` and `B`; the page should read the real list from the mission configuration once it is final.
