# IsoCare Nurse App Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build `isocare_app`, the nurse's web page for IsoCare: send the robot to a bed, approve or deny dispensing, get alerts on a phone, register patients, and keep a visit log filled by the robot and the nurse.

**Architecture:** One new ROS 2 package with one node, `app_bridge`. It serves the existing `/nurse/approval` and `/nurse/alert` actions, calls `/mission/start`, listens to the latched status topics, and runs a FastAPI web server in a background thread. All logic is in two ROS-free files: `app_core.py` (SQLite, visit log, waiting requests) and `web.py` (JSON API, WebSocket, static pages). The page is plain HTML and JavaScript with no build step.

**Tech Stack:** Python 3.12, ROS 2 Jazzy (`rclpy`, `ament_python`), SQLite (`sqlite3`), FastAPI + uvicorn, plain JavaScript, pytest.

**Spec:** `idea_ISOCARE.MD` (repo root). Interfaces: `src/isocare_interfaces/` and `Docs/ros_interfaces.md`. If the spec and the code disagree about an interface, the `.action`/`.srv` file wins.

## Global Constraints

- Platform: ROS 2 **Jazzy**, Ubuntu 24.04, Python `ament_python` package built with `colcon`. The ROS-free parts must also run on the Windows dev machine (plain `python`, no ROS).
- Do **not** add Nav2, SLAM, micro-ROS, a frontend build step (npm, bundlers) or any cloud service. Patient data stays on the laptop.
- Do **not** modify anything under `src/isocare_interfaces/`, `mission_manager`, `mission_core.py`, `decision_engine` or any other package's code. The only existing file this plan edits outside its own package is `src/isocare_bringup/launch/robot.launch.py` (one new launch argument and one new node, Task 4). Tell Ibrahim about that edit.
- Logic lives in ROS-free files that take the time as an argument (`now`, epoch seconds) and never read a clock. Node files stay thin.
- Wire types: float fields need a Python `float`, int fields an `int`, string fields a `str`. Cast explicitly. ROS float parameters are written with a decimal point (`5.0`); the web port is an **integer** parameter.
- Never name `Node` attributes `_clients`, `_services`, `_subscriptions`, `_publishers`, `_timers`, `_guards`, `_waitables` or `_parameters`.
- Action servers always return a normal result (never an uncaught exception), honour cancel (`is_cancel_requested`), and use a `MultiThreadedExecutor` with a `ReentrantCallbackGroup` because the goals wait for the nurse.
- Latched topics (`/mission/state`, `/drawer/status`, `/esp_status`) use QoS RELIABLE + TRANSIENT_LOCAL, depth 1.
- Style (checked by the ament flake8/pep257 tests): 99 columns, single quotes, Google import order, a docstring on everything.
- Database rules: the robot only writes its own columns and never overwrites the nurse's (`complaint`, `diagnosis`); rows are never hard-deleted; edits are timestamped.
- Python packages: `fastapi` and `uvicorn` at runtime, plus **`websockets`** (uvicorn cannot serve `/ws` without `websockets` or `wsproto`; a plain `pip install uvicorn` has neither, and the page then stays on "not connected"), and `httpx` for the API tests. Code must work with both pydantic v1 and v2 (Ubuntu 24.04's apt packages ship pydantic 1.10): use `Optional[...] = None` fields and read attributes directly, never `.dict()` or `.model_dump()`.
- Git: one commit per task on the current branch. Do not push or merge. End each commit message with the attribution lines given in the session's system reminder, if there is one.
- Deadline: feature freeze **Sun Nov 22, 2026**. Tasks 1 to 6 are the core; Task 7 is documentation and the end-to-end run.

## What was already run (be honest about it)

The author wrote every file below in a scratch folder before writing this plan.

| Part | Checked how | Result |
| --- | --- | --- |
| `app_core.py` + `test_app_core.py` (Task 1) | `pytest`, `flake8 --max-line-length=99`, `pydocstyle` on Windows, Python 3.12 | 37 passed, lint clean |
| `web.py`, `app_bridge.py`, `app_dev_server.py` (Tasks 2 to 5) | `flake8`, `pydocstyle`, `py_compile` only | **Not run**: FastAPI, uvicorn and ROS were not installed |
| `static/app.js`, `static/views.js`, `style.css` (Tasks 5, 6) | `node --check`, then exercised in a browser against a mock `fetch`/`WebSocket` (dashboard, both overlays, send, deny, acknowledge, register, edit, log notes and attach, drawer labels) | Worked; two bugs found and fixed in the process |

So expect Tasks 2, 3 and 4 to need small fixes the first time they run. The expected output of every run step is written down so a mismatch is obvious.

## Prerequisites (do once)

Windows dev machine (Git Bash), for Tasks 1 to 3, 5 and 6:

```bash
python -m pip install fastapi uvicorn websockets httpx pytest flake8 pydocstyle
python -c "import fastapi, uvicorn, websockets, httpx, pytest; print('fastapi', fastapi.__version__)"
```

Ubuntu 24.04 ROS machine, for Tasks 4 and 7 (apt versions are fine, the code supports them):

```bash
sudo apt install python3-fastapi python3-uvicorn python3-websockets python3-httpx python3-pytest
python3 -c "import fastapi, uvicorn, websockets, httpx; print('fastapi', fastapi.__version__)"
```

Expected: a version line and no traceback. Do not add these packages to `package.xml`: a rosdep key that does not exist would break `rosdep install` for everyone.

All paths below are relative to the repository root. Test commands run from `src/isocare_app`.

## File Structure

| File | Responsibility |
| --- | --- |
| `src/isocare_app/isocare_app/app_core.py` | SQLite database, visit lifecycle, `Pending` requests, the snapshot the page shows. No ROS, no web. |
| `src/isocare_app/isocare_app/web.py` | FastAPI app: JSON API, `/ws` live updates, static pages. Needs a core and a `start_visit` function, nothing else. |
| `src/isocare_app/isocare_app/app_bridge.py` | The ROS node: two action servers, one service client, three subscriptions, starts uvicorn. |
| `src/isocare_app/static/index.html`, `style.css`, `app.js` | Page shell, styles, helpers, live updates, alert and approval overlay, dashboard. |
| `src/isocare_app/static/views.js` | Patients, Log and Drawers screens. |
| `src/isocare_app/test/test_app_core.py`, `test_web.py` | pytest, no ROS. |
| `tools/app_dev_server.py` | Runs the page with a fake robot, no ROS, for trying the UI. |
| `src/isocare_bringup/launch/robot.launch.py` | Gets a `use_app` launch argument (Task 4). |
| `Docs/APP_SETUP.md` | How to install, run, reach it from a phone, and test. |

---

### Task 1: Package scaffold and `AppCore`

**Files:**
- Create: `src/isocare_app/package.xml`, `src/isocare_app/setup.py`, `src/isocare_app/setup.cfg`, `src/isocare_app/resource/isocare_app` (empty file), `src/isocare_app/isocare_app/__init__.py` (empty file)
- Create: `src/isocare_app/isocare_app/app_core.py`
- Create: `src/isocare_app/test/test_app_core.py`
- Create (copied): `src/isocare_app/test/test_copyright.py`, `test_flake8.py`, `test_pep257.py`

**Interfaces:**
- Produces (used by every later task):
  - constants `IDLE`, `ALERT`, `FAILED`, `DISPENSE`, `RETURN`, `DRAWER_COUNT = 3`
  - `class DuplicateError(ValueError)`, `class NotFoundError(KeyError)`
  - `class Pending`: `.kind`, `.id`, `.payload`, `.result`, `.answered`, `.resolve(result) -> bool`, `.wait(timeout) -> bool`
  - `class AppCore(db_path, now)` with:
    - patients: `add_patient(patient_id, name, now, age=None, phone='', allergies='', bed_id='', admitted_at=None) -> dict`, `update_patient(patient_id, now, **fields) -> dict`, `get_patient(patient_id) -> dict | None`, `list_patients() -> list[dict]`
    - drawers: `drawer_labels() -> list[dict]`, `set_drawer_label(drawer_id, medicine)`, `medicine_for(drawer_id) -> str`
    - visits: `open_visit(bed_id, now) -> int`, `current_visit() -> dict | None`, `set_mission_state(state, now)`, `set_esp_status(status_dict)`, `set_drawer_status(unlocked, open_, now)`, `update_visit(visit_id, now, complaint=None, diagnosis=None, patient_id=None) -> dict`, `list_visits(patient_id=None, limit=100) -> list[dict]`
    - requests: `request_approval(patient_id, bed_id, drawer_id, identity_source, summary, now) -> Pending`, `answer_approval(approval_id, approved, reason, now) -> bool`, `cancel_approval(pending, now)`, `request_alert(bed_id, reason, now) -> Pending`, `acknowledge_alert(alert_id, now) -> bool`, `cancel_alert(pending, now)`
    - `snapshot() -> dict` with keys `mission_state`, `esp`, `drawers`, `visit`, `approvals`, `alerts`
  - Attributes `mission_state`, `esp`, `drawers`.

- [ ] **Step 1: Create the scaffold files**

`src/isocare_app/package.xml`:

```xml
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>isocare_app</name>
  <version>0.0.0</version>
  <description>IsoCare nurse app: web page, approvals, alerts and the visit log.</description>
  <maintainer email="isocare@example.com">isocare</maintainer>
  <license>TODO: License declaration</license>

  <depend>rclpy</depend>
  <depend>std_msgs</depend>
  <depend>ament_index_python</depend>
  <depend>isocare_interfaces</depend>

  <test_depend>ament_copyright</test_depend>
  <test_depend>ament_flake8</test_depend>
  <test_depend>ament_pep257</test_depend>
  <test_depend>python3-pytest</test_depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
```

`src/isocare_app/setup.py`:

```python
from glob import glob

from setuptools import find_packages, setup

package_name = 'isocare_app'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/static', glob('static/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='isocare',
    maintainer_email='isocare@example.com',
    description='IsoCare nurse app: web page, approvals, alerts and the visit log.',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'app_bridge = isocare_app.app_bridge:main',
        ],
    },
)
```

`src/isocare_app/setup.cfg`:

```ini
[develop]
script_dir=$base/lib/isocare_app
[install]
install_scripts=$base/lib/isocare_app
```

Create the two empty files and copy the three ament test files from the mission package:

```bash
mkdir -p src/isocare_app/resource src/isocare_app/isocare_app src/isocare_app/test src/isocare_app/static
: > src/isocare_app/resource/isocare_app
: > src/isocare_app/isocare_app/__init__.py
cp src/isocare_mission/test/test_copyright.py src/isocare_mission/test/test_flake8.py src/isocare_mission/test/test_pep257.py src/isocare_app/test/
```

- [ ] **Step 2: Write the failing tests**

`src/isocare_app/test/test_app_core.py`:

```python
"""Tests for isocare_app.app_core. Plain pytest, no ROS, simulated time."""

import json
from pathlib import Path
import sys
import threading

try:
    from isocare_app import app_core as ac
except ImportError:  # running from the repo without sourcing the workspace
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from isocare_app import app_core as ac
import pytest


@pytest.fixture
def core():
    """An empty in-memory core."""
    return ac.AppCore(':memory:', now=0.0)


def with_patient(core, patient_id='P001', **kwargs):
    """Register a demo patient."""
    return core.add_patient(patient_id, kwargs.pop('name', 'Sara Ali'), 1.0, **kwargs)


# ----------------------------------------------------------------------
# Patients
# ----------------------------------------------------------------------

def test_add_and_get_patient(core):
    """A registered patient comes back with every field and timestamps."""
    patient = core.add_patient(' P001 ', ' Sara Ali ', 100.0, age='34', phone='0100',
                               allergies='penicillin', bed_id='A')
    assert patient['id'] == 'P001'
    assert patient['name'] == 'Sara Ali'
    assert patient['age'] == 34
    assert patient['allergies'] == 'penicillin'
    assert patient['admitted_at'] == 100.0      # defaults to now
    assert patient['created_at'] == patient['updated_at'] == 100.0
    assert core.get_patient('P001') == patient


def test_admitted_at_can_be_given(core):
    """The nurse may enter an earlier admission time."""
    assert with_patient(core, admitted_at=50)['admitted_at'] == 50.0


def test_add_patient_rejects_bad_input(core):
    """Blank id, blank name, negative age and duplicates are refused."""
    with pytest.raises(ValueError):
        core.add_patient('  ', 'Sara', 1.0)
    with pytest.raises(ValueError):
        core.add_patient('P001', '  ', 1.0)
    with pytest.raises(ValueError):
        core.add_patient('P001', 'Sara', 1.0, age=-1)
    with_patient(core)
    with pytest.raises(ac.DuplicateError):
        with_patient(core)


def test_update_patient_changes_only_given_fields(core):
    """An update touches the named fields and updated_at, nothing else."""
    with_patient(core, age=30, phone='111')
    updated = core.update_patient('P001', 200.0, phone='222')
    assert updated['phone'] == '222'
    assert updated['age'] == 30
    assert updated['name'] == 'Sara Ali'
    assert updated['updated_at'] == 200.0
    assert updated['created_at'] == 1.0


def test_update_patient_errors(core):
    """Unknown patient, unknown field and blank name are refused."""
    with pytest.raises(ac.NotFoundError):
        core.update_patient('nope', 1.0, phone='1')
    with_patient(core)
    with pytest.raises(ValueError):
        core.update_patient('P001', 1.0, colour='red')
    with pytest.raises(ValueError):
        core.update_patient('P001', 1.0, name=' ')


def test_list_patients_is_sorted_by_id(core):
    """Patients are listed by id."""
    with_patient(core, 'P002')
    with_patient(core, 'P001')
    assert [p['id'] for p in core.list_patients()] == ['P001', 'P002']


# ----------------------------------------------------------------------
# Drawer labels
# ----------------------------------------------------------------------

def test_drawer_labels_start_empty_and_can_be_set(core):
    """Three drawers exist from the start; an unnamed one reads 'drawer N'."""
    assert [d['drawer_id'] for d in core.drawer_labels()] == [0, 1, 2]
    assert core.medicine_for(1) == 'drawer 1'
    core.set_drawer_label(1, ' paracetamol ')
    assert core.medicine_for(1) == 'paracetamol'


def test_drawer_label_rejects_unknown_drawer(core):
    """Only drawers 0 to 2 can be labelled."""
    with pytest.raises(ac.NotFoundError):
        core.set_drawer_label(3, 'x')


# ----------------------------------------------------------------------
# Visits
# ----------------------------------------------------------------------

def test_visit_opens_when_the_robot_leaves_idle_and_closes_completed(core):
    """GO_TO_BED opens a visit; IDLE without an alert closes it as completed."""
    core.set_mission_state('IDLE', 1.0)
    assert core.current_visit() is None
    core.set_mission_state('GO_TO_BED', 2.0)
    visit = core.current_visit()
    assert visit['started_at'] == 2.0 and visit['ended_at'] is None
    core.set_mission_state('RETURN', 3.0)
    assert core.current_visit()['id'] == visit['id']
    core.set_mission_state('IDLE', 9.0)
    assert core.current_visit() is None
    closed = core.list_visits()[0]
    assert closed['end_state'] == 'completed' and closed['ended_at'] == 9.0


def test_visit_that_went_through_alert_ends_alerted(core):
    """ALERT, GOING_HOME, IDLE is an alerted visit."""
    core.set_mission_state('GO_TO_BED', 1.0)
    core.set_mission_state('ALERT', 2.0)
    core.set_mission_state('GOING_HOME', 3.0)
    core.set_mission_state('IDLE', 4.0)
    assert core.list_visits()[0]['end_state'] == 'alerted'


def test_failed_state_closes_the_visit_as_failed(core):
    """FAILED closes the visit; the next visit starts clean."""
    core.set_mission_state('GO_TO_BED', 1.0)
    core.set_mission_state('ALERT', 2.0)
    core.set_mission_state('FAILED', 3.0)
    assert core.list_visits()[0]['end_state'] == 'failed'
    core.set_mission_state('GO_TO_BED', 4.0)
    core.set_mission_state('IDLE', 5.0)
    assert core.list_visits()[0]['end_state'] == 'completed'


def test_open_visit_after_state_arrives_fills_the_bed_without_a_second_row(core):
    """The state topic may beat the service answer: still one visit, with the bed."""
    core.set_mission_state('GO_TO_BED', 1.0)
    assert core.current_visit()['bed_id'] == ''
    core.open_visit('A', 1.5)
    assert core.current_visit()['bed_id'] == 'A'
    assert len(core.list_visits()) == 1


def test_open_visit_twice_returns_the_same_visit(core):
    """Calling open_visit again never creates a second row or changes the bed."""
    first = core.open_visit('A', 1.0)
    assert core.open_visit('B', 2.0) == first
    assert core.current_visit()['bed_id'] == 'A'


def test_stale_open_visit_is_closed_as_interrupted_on_restart(tmp_path):
    """A visit left open by a crash does not stay open forever."""
    path = str(tmp_path / 'app.db')
    first = ac.AppCore(path, now=0.0)
    first.open_visit('A', 1.0)
    second = ac.AppCore(path, now=50.0)
    visit = second.list_visits()[0]
    assert visit['end_state'] == 'interrupted' and visit['ended_at'] == 50.0
    assert second.current_visit() is None


# ----------------------------------------------------------------------
# Approvals
# ----------------------------------------------------------------------

def request(core, patient_id='P001', identity_source='qr'):
    """Open an approval request for drawer 1 on bed A."""
    core.set_mission_state('WAIT_APPROVAL', 10.0)
    return core.request_approval(patient_id, 'A', 1, identity_source, 'HR 72, SpO2 98, 38.6 C',
                                 11.0)


def test_approval_request_fills_the_visit_and_shows_the_patient(core):
    """The log row gets the robot's data and the snapshot carries the patient record."""
    with_patient(core)
    core.set_drawer_label(1, 'paracetamol')
    pending = request(core)
    visit = core.current_visit()
    assert visit['patient_id'] == 'P001' and visit['bed_id'] == 'A'
    assert visit['identity_source'] == 'qr'
    assert visit['vitals_summary'] == 'HR 72, SpO2 98, 38.6 C'
    assert visit['outcome'] == 'dispense' and visit['drawer_id'] == 1
    assert visit['medicine'] == 'paracetamol'
    approval = core.snapshot()['approvals'][0]
    assert approval['id'] == pending.id
    assert approval['patient']['name'] == 'Sara Ali'
    assert approval['medicine'] == 'paracetamol'


def test_approval_for_an_unknown_patient_has_no_record(core):
    """If the id is not in the database the page gets patient = None."""
    request(core, patient_id='P404')
    assert core.snapshot()['approvals'][0]['patient'] is None


def test_accept_resolves_the_request_and_logs_it(core):
    """Accept: the result says approved, the visit says approved, nothing stays pending."""
    pending = request(core)
    assert core.answer_approval(pending.id, True, '', 12.0) is True
    assert pending.answered and pending.result == {'approved': True, 'reason': ''}
    assert core.current_visit()['approval'] == 'approved'
    assert core.snapshot()['approvals'] == []


def test_deny_gets_a_default_reason(core):
    """Deny without a reason still returns one for the manager's alert."""
    pending = request(core)
    assert core.answer_approval(pending.id, False, '  ', 12.0) is True
    assert pending.result == {'approved': False, 'reason': 'declined by the nurse'}
    visit = core.current_visit()
    assert visit['approval'] == 'denied'
    assert visit['approval_reason'] == 'declined by the nurse'


def test_first_answer_wins(core):
    """A second phone answering the same request is told it is too late."""
    pending = request(core)
    assert core.answer_approval(pending.id, True, '', 12.0) is True
    assert core.answer_approval(pending.id, False, 'no', 13.0) is False
    assert pending.result['approved'] is True
    assert core.answer_approval(999, True, '', 13.0) is False


def test_cancelled_approval_is_closed_and_logged(core):
    """A manager cancel closes the request and marks the visit cancelled."""
    pending = request(core)
    core.cancel_approval(pending, 400.0)
    assert pending.answered and pending.result == {'cancelled': True}
    assert core.snapshot()['approvals'] == []
    assert core.current_visit()['approval'] == 'cancelled'


def test_cancel_after_an_answer_keeps_the_answer(core):
    """A late cancel never overwrites what the nurse decided."""
    pending = request(core)
    core.answer_approval(pending.id, True, '', 12.0)
    core.cancel_approval(pending, 13.0)
    assert core.current_visit()['approval'] == 'approved'


def test_waiting_thread_wakes_when_the_nurse_answers(core):
    """The action server can block on wait() while the web thread answers."""
    pending = request(core)
    threading.Timer(0.05, core.answer_approval, args=(pending.id, True, '', 12.0)).start()
    assert pending.wait(2.0) is True
    assert pending.result['approved'] is True


def test_wait_times_out_when_nobody_answers(core):
    """wait() returns False if nobody answers in time."""
    assert request(core).wait(0.01) is False


# ----------------------------------------------------------------------
# Alerts
# ----------------------------------------------------------------------

def test_alert_is_pending_until_acknowledged(core):
    """An alert shows in the snapshot, then leaves it when a nurse acknowledges."""
    core.set_mission_state('ALERT', 5.0)
    pending = core.request_alert('A', 'patient not identified: no QR in view', 6.0)
    alert = core.snapshot()['alerts'][0]
    assert alert['id'] == pending.id and alert['bed_id'] == 'A'
    assert alert['reason'] == 'patient not identified: no QR in view'
    assert core.acknowledge_alert(pending.id, 7.0) is True
    assert pending.result == {'acknowledged': True}
    assert core.snapshot()['alerts'] == []
    assert core.acknowledge_alert(pending.id, 8.0) is False


def test_alert_reason_goes_to_the_visit_and_the_first_reason_stays(core):
    """The visit keeps the root cause, not the last alert."""
    core.set_mission_state('GO_TO_BED', 1.0)
    core.request_alert('A', 'blocked', 2.0)
    core.request_alert('A', 'e-stop', 3.0)
    assert core.current_visit()['reason'] == 'blocked'


def test_alert_without_a_visit_or_bed_has_no_visit(core):
    """An alert with an empty bed and no visit in progress opens nothing."""
    pending = core.request_alert('', 'link lost', 1.0)
    assert pending.payload['visit_id'] is None
    assert core.current_visit() is None


def test_cancelled_alert_stays_unacknowledged_in_the_history(core):
    """A cancel closes the wait without pretending a nurse acknowledged."""
    pending = core.request_alert('A', 'blocked', 1.0)
    core.cancel_alert(pending, 2.0)
    assert pending.result == {'cancelled': True}
    assert core.snapshot()['alerts'] == []
    assert core._one('SELECT acknowledged_at FROM alerts WHERE id = ?',
                     (pending.id,))['acknowledged_at'] is None


# ----------------------------------------------------------------------
# Robot status
# ----------------------------------------------------------------------

def test_drawer_that_opens_after_approval_counts_as_dispensed(core):
    """Approved, state DISPENSE, drawer 1 limit switch opens: dispensed."""
    pending = request(core)
    core.answer_approval(pending.id, True, '', 12.0)
    core.set_mission_state('DISPENSE', 13.0)
    core.set_drawer_status([False] * 4, [False] * 4, 13.5)
    assert core.current_visit()['dispensed'] == 0
    core.set_drawer_status([True, True, False, False], [False, True, False, False], 14.0)
    assert core.current_visit()['dispensed'] == 1


def test_other_drawer_or_denied_or_wrong_state_is_not_dispensed(core):
    """Only the approved drawer, in DISPENSE or RETURN, after an approval counts."""
    pending = request(core)
    core.set_mission_state('DISPENSE', 13.0)
    core.set_drawer_status([], [False, True, False, False], 14.0)    # not approved yet
    assert core.current_visit()['dispensed'] == 0
    core.answer_approval(pending.id, True, '', 15.0)
    core.set_drawer_status([], [True, False, False, False], 16.0)    # drawer 0, not 1
    assert core.current_visit()['dispensed'] == 0
    core.set_mission_state('ALERT', 17.0)
    core.set_drawer_status([], [False, True, False, False], 18.0)    # wrong state
    assert core.current_visit()['dispensed'] == 0


def test_denied_visit_is_never_dispensed(core):
    """Denied means the drawer opening is not a dispense."""
    pending = request(core)
    core.answer_approval(pending.id, False, 'no', 12.0)
    core.set_mission_state('DISPENSE', 13.0)
    core.set_drawer_status([], [False, True, False, False], 14.0)
    assert core.current_visit()['dispensed'] == 0


# ----------------------------------------------------------------------
# The nurse's notes and the log
# ----------------------------------------------------------------------

def test_nurse_notes_never_touch_the_robot_columns(core):
    """Complaint and diagnosis change; the robot's data stays exactly as it was."""
    with_patient(core)
    pending = request(core)
    core.answer_approval(pending.id, True, '', 12.0)
    before = core.current_visit()
    after = core.update_visit(before['id'], 99.0, complaint=' headache ', diagnosis='flu')
    assert after['complaint'] == 'headache' and after['diagnosis'] == 'flu'
    assert after['notes_updated_at'] == 99.0
    robot = [k for k in before if k not in ('complaint', 'diagnosis', 'notes_updated_at')]
    assert {k: before[k] for k in robot} == {k: after[k] for k in robot}


def test_partial_note_update_keeps_the_other_note(core):
    """Sending only the diagnosis leaves the complaint alone."""
    visit_id = core.open_visit('A', 1.0)
    core.update_visit(visit_id, 2.0, complaint='cough')
    after = core.update_visit(visit_id, 3.0, diagnosis='cold')
    assert after['complaint'] == 'cough' and after['diagnosis'] == 'cold'


def test_visit_can_be_attached_to_a_patient_after_a_failed_scan(core):
    """The nurse links an unidentified visit to the patient she found at the bed."""
    with_patient(core)
    core.set_mission_state('ALERT', 1.0)
    core.request_alert('A', 'patient not identified: no QR in view', 2.0)
    visit_id = core.current_visit()['id']
    core.update_visit(visit_id, 3.0, patient_id='P001')
    assert core.list_visits(patient_id='P001')[0]['id'] == visit_id


def test_update_visit_errors(core):
    """Unknown visit and unknown patient are refused."""
    with pytest.raises(ac.NotFoundError):
        core.update_visit(42, 1.0, complaint='x')
    visit_id = core.open_visit('A', 1.0)
    with pytest.raises(ac.NotFoundError):
        core.update_visit(visit_id, 1.0, patient_id='P404')


def test_list_visits_newest_first_with_patient_name_and_filter(core):
    """The log is newest first, names the patient, and can be filtered by patient."""
    with_patient(core, 'P001', name='Sara Ali')
    with_patient(core, 'P002', name='Omar Nabil')
    for patient_id, start in (('P001', 10.0), ('P002', 20.0), ('P001', 30.0)):
        core.set_mission_state('GO_TO_BED', start)
        core.request_approval(patient_id, 'A', 0, 'qr', 's', start)
        core.set_mission_state('IDLE', start + 1)
    rows = core.list_visits()
    assert [r['started_at'] for r in rows] == [30.0, 20.0, 10.0]
    assert rows[0]['patient_name'] == 'Sara Ali'
    assert [r['patient_name'] for r in core.list_visits(patient_id='P001')] == ['Sara Ali'] * 2
    assert len(core.list_visits(limit=1)) == 1


# ----------------------------------------------------------------------
# The snapshot
# ----------------------------------------------------------------------

def test_snapshot_is_plain_json_and_starts_empty(core):
    """The page gets JSON: no robot yet means None for esp and drawers."""
    snap = core.snapshot()
    assert snap == {'mission_state': 'IDLE', 'esp': None, 'drawers': None, 'visit': None,
                    'approvals': [], 'alerts': []}
    json.dumps(snap)


def test_snapshot_carries_robot_status(core):
    """ESP and drawer status are passed through for the dashboard."""
    core.set_esp_status({'estop': True, 'battery_mv': 7400})
    core.set_drawer_status([True, False, False, False], [False] * 4, 1.0)
    with_patient(core)
    request(core)
    snap = core.snapshot()
    assert snap['esp'] == {'estop': True, 'battery_mv': 7400}
    assert snap['drawers']['unlocked'][0] is True
    json.dumps(snap)
```

- [ ] **Step 3: Run the tests to verify they fail**

```bash
cd src/isocare_app && python -m pytest test/test_app_core.py -q
```

Expected: collection error, `ImportError: cannot import name 'app_core' from 'isocare_app'`.

- [ ] **Step 4: Write the implementation**

`src/isocare_app/isocare_app/app_core.py`:

```python
"""ROS-free core of the app_bridge node: the database, the visit log and the waiting requests.

Everything the nurse page needs lives here: patients, the drawer labels, one row per robot visit
(filled by the robot and edited by the nurse), alerts, and the approvals and alerts that are
waiting for the nurse. The core never touches ROS and never reads a clock: the caller passes
`now` (epoch seconds) in, so tests can run a whole visit in simulated time.

Threads: the ROS executor and the web server both call in, so every public method takes one
re-entrant lock. A waiting request is a `Pending` object: the action server waits on it, the web
server resolves it, and the first answer wins.
"""

import sqlite3
import threading

# Mission states that matter here (same strings as mission_core.py in isocare_mission).
IDLE = 'IDLE'
ALERT = 'ALERT'
FAILED = 'FAILED'
DISPENSE = 'DISPENSE'
RETURN = 'RETURN'

# How a visit ended (the end_state column)
COMPLETED = 'completed'
ALERTED = 'alerted'
FAILED_END = 'failed'
INTERRUPTED = 'interrupted'

DRAWER_COUNT = 3

PATIENT_FIELDS = ('name', 'age', 'phone', 'allergies', 'bed_id', 'admitted_at')

SCHEMA = """
CREATE TABLE IF NOT EXISTS patients (
    id TEXT PRIMARY KEY,
    name TEXT NOT NULL,
    age INTEGER,
    phone TEXT NOT NULL DEFAULT '',
    allergies TEXT NOT NULL DEFAULT '',
    bed_id TEXT NOT NULL DEFAULT '',
    admitted_at REAL,
    created_at REAL NOT NULL,
    updated_at REAL NOT NULL
);
CREATE TABLE IF NOT EXISTS visits (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    patient_id TEXT,
    bed_id TEXT NOT NULL DEFAULT '',
    started_at REAL NOT NULL,
    ended_at REAL,
    identity_source TEXT NOT NULL DEFAULT '',
    vitals_summary TEXT NOT NULL DEFAULT '',
    outcome TEXT NOT NULL DEFAULT '',
    drawer_id INTEGER,
    medicine TEXT NOT NULL DEFAULT '',
    approval TEXT NOT NULL DEFAULT '',
    approval_reason TEXT NOT NULL DEFAULT '',
    dispensed INTEGER NOT NULL DEFAULT 0,
    end_state TEXT NOT NULL DEFAULT '',
    reason TEXT NOT NULL DEFAULT '',
    complaint TEXT NOT NULL DEFAULT '',
    diagnosis TEXT NOT NULL DEFAULT '',
    notes_updated_at REAL
);
CREATE TABLE IF NOT EXISTS alerts (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    visit_id INTEGER,
    bed_id TEXT NOT NULL DEFAULT '',
    reason TEXT NOT NULL DEFAULT '',
    created_at REAL NOT NULL,
    acknowledged_at REAL
);
CREATE TABLE IF NOT EXISTS drawer_labels (
    drawer_id INTEGER PRIMARY KEY,
    medicine TEXT NOT NULL DEFAULT ''
);
"""


class DuplicateError(ValueError):
    """A patient with this id already exists."""


class NotFoundError(KeyError):
    """The patient, visit or drawer asked for does not exist."""

    def __str__(self):
        """Return the plain message (KeyError would add quotes)."""
        return str(self.args[0]) if self.args else ''


class Pending:
    """One request waiting for the nurse: an approval or an alert."""

    def __init__(self, kind, pending_id, payload):
        """Create an unanswered request. `kind` is 'approval' or 'alert'."""
        self.kind = kind
        self.id = pending_id
        self.payload = payload
        self.result = None
        self._lock = threading.Lock()
        self._done = threading.Event()

    @property
    def answered(self):
        """Return True once a result has been set."""
        return self._done.is_set()

    def resolve(self, result):
        """Set the result. Return False if somebody else already did (the first answer wins)."""
        with self._lock:
            if self._done.is_set():
                return False
            self.result = result
            self._done.set()
            return True

    def wait(self, timeout):
        """Block up to `timeout` seconds; return True if the request has been answered."""
        return self._done.wait(timeout)


class AppCore:
    """The database and the waiting requests of the nurse app."""

    def __init__(self, db_path, now):
        """Open (or create) the database. A visit left open by a crash is closed as interrupted."""
        self._lock = threading.RLock()
        self._db = sqlite3.connect(db_path, check_same_thread=False)
        self._db.row_factory = sqlite3.Row
        self._db.executescript(SCHEMA)
        self.mission_state = IDLE
        self.esp = None
        self.drawers = None
        self._visit_id = None               # the visit in progress, if any
        self._saw_alert = False             # did the current visit go through ALERT?
        self._approvals = {}                # id -> Pending
        self._alerts = {}                   # alert row id -> Pending
        self._approval_seq = 0
        for drawer_id in range(DRAWER_COUNT):
            self._run('INSERT OR IGNORE INTO drawer_labels (drawer_id, medicine) VALUES (?, ?)',
                      (drawer_id, ''))
        self._run("UPDATE visits SET ended_at = ?, end_state = ? WHERE ended_at IS NULL",
                  (now, INTERRUPTED))

    # ------------------------------------------------------------------
    # Small database helpers
    # ------------------------------------------------------------------

    def _run(self, sql, params=()):
        """Execute a write and commit it."""
        with self._lock:
            cursor = self._db.execute(sql, params)
            self._db.commit()
            return cursor

    def _one(self, sql, params=()):
        """Return the first row as a dict, or None."""
        with self._lock:
            row = self._db.execute(sql, params).fetchone()
        return dict(row) if row is not None else None

    def _all(self, sql, params=()):
        """Return all rows as a list of dicts."""
        with self._lock:
            rows = self._db.execute(sql, params).fetchall()
        return [dict(row) for row in rows]

    # ------------------------------------------------------------------
    # Patients
    # ------------------------------------------------------------------

    def add_patient(self, patient_id, name, now, age=None, phone='', allergies='', bed_id='',
                    admitted_at=None):
        """Register a patient. The id is what the wristband QR holds. Return the new record."""
        patient_id = str(patient_id).strip()
        name = str(name).strip()
        if not patient_id:
            raise ValueError('patient id is required')
        if not name:
            raise ValueError('name is required')
        age = self._check_age(age)
        with self._lock:
            if self.get_patient(patient_id) is not None:
                raise DuplicateError(f'patient {patient_id} already exists')
            self._run('INSERT INTO patients (id, name, age, phone, allergies, bed_id, '
                      'admitted_at, created_at, updated_at) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)',
                      (patient_id, name, age, str(phone).strip(), str(allergies).strip(),
                       str(bed_id).strip(), now if admitted_at is None else float(admitted_at),
                       now, now))
        return self.get_patient(patient_id)

    def update_patient(self, patient_id, now, **fields):
        """Change some fields of a patient (name, age, phone, allergies, bed_id, admitted_at)."""
        unknown = set(fields) - set(PATIENT_FIELDS)
        if unknown:
            raise ValueError(f'unknown patient fields: {sorted(unknown)}')
        with self._lock:
            if self.get_patient(patient_id) is None:
                raise NotFoundError(f'no patient {patient_id}')
            clean = {}
            for key, value in fields.items():
                if key == 'name':
                    value = str(value).strip()
                    if not value:
                        raise ValueError('name is required')
                elif key == 'age':
                    value = self._check_age(value)
                elif key == 'admitted_at':
                    value = float(value)
                else:
                    value = str(value).strip()
                clean[key] = value
            if clean:
                assignments = ', '.join(f'{key} = ?' for key in clean)
                self._run(f'UPDATE patients SET {assignments}, updated_at = ? WHERE id = ?',
                          (*clean.values(), now, patient_id))
        return self.get_patient(patient_id)

    def get_patient(self, patient_id):
        """Return one patient as a dict, or None."""
        return self._one('SELECT * FROM patients WHERE id = ?', (str(patient_id).strip(),))

    def list_patients(self):
        """Return all patients ordered by id."""
        return self._all('SELECT * FROM patients ORDER BY id')

    @staticmethod
    def _check_age(age):
        """Return the age as an int (or None); reject a negative one."""
        if age is None or age == '':
            return None
        age = int(age)
        if age < 0:
            raise ValueError('age must be 0 or more')
        return age

    # ------------------------------------------------------------------
    # Drawer labels
    # ------------------------------------------------------------------

    def drawer_labels(self):
        """Return [{'drawer_id': 0, 'medicine': '...'}, ...] for the three drawers."""
        return self._all('SELECT drawer_id, medicine FROM drawer_labels ORDER BY drawer_id')

    def set_drawer_label(self, drawer_id, medicine):
        """Say which medicine the nurse loaded into a drawer."""
        drawer_id = int(drawer_id)
        if not 0 <= drawer_id < DRAWER_COUNT:
            raise NotFoundError(f'no drawer {drawer_id}')
        self._run('UPDATE drawer_labels SET medicine = ? WHERE drawer_id = ?',
                  (str(medicine).strip(), drawer_id))

    def medicine_for(self, drawer_id):
        """Return the medicine in a drawer, or 'drawer N' if the nurse has not named it."""
        row = self._one('SELECT medicine FROM drawer_labels WHERE drawer_id = ?',
                        (int(drawer_id),))
        return row['medicine'] if row and row['medicine'] else f'drawer {int(drawer_id)}'

    # ------------------------------------------------------------------
    # Visits: opened and closed by the mission state
    # ------------------------------------------------------------------

    def open_visit(self, bed_id, now):
        """Start the log row of a visit. Safe to call twice: it fills in the bed and returns."""
        with self._lock:
            return self._ensure_visit(bed_id, now)

    def _ensure_visit(self, bed_id, now):
        """Return the id of the visit in progress, opening one if there is none."""
        if self._visit_id is None:
            cursor = self._run('INSERT INTO visits (bed_id, started_at) VALUES (?, ?)',
                               (str(bed_id), now))
            self._visit_id = cursor.lastrowid
            self._saw_alert = False
        elif bed_id:
            self._run("UPDATE visits SET bed_id = ? WHERE id = ? AND bed_id = ''",
                      (str(bed_id), self._visit_id))
        return self._visit_id

    def _close_visit(self, now, end_state):
        """Finish the visit in progress (if any)."""
        if self._visit_id is None:
            return
        self._run('UPDATE visits SET ended_at = ?, end_state = ? WHERE id = ?',
                  (now, end_state, self._visit_id))
        self._visit_id = None

    def current_visit(self):
        """Return the visit in progress as a dict, or None."""
        with self._lock:
            if self._visit_id is None:
                return None
            return self._one('SELECT * FROM visits WHERE id = ?', (self._visit_id,))

    def set_mission_state(self, state, now):
        """Follow /mission/state: a visit opens when the robot leaves IDLE and closes at IDLE."""
        with self._lock:
            self.mission_state = state
            if state == IDLE:
                self._close_visit(now, ALERTED if self._saw_alert else COMPLETED)
            elif state == FAILED:
                self._close_visit(now, FAILED_END)
            else:
                self._ensure_visit('', now)
                if state == ALERT:
                    self._saw_alert = True

    def set_esp_status(self, status):
        """Remember the latest /esp_status (a dict of flags and battery_mv)."""
        with self._lock:
            self.esp = dict(status)

    def set_drawer_status(self, unlocked, open_, now):
        """Remember /drawer/status; an approved drawer that opens means the dose was dispensed."""
        with self._lock:
            self.drawers = {'unlocked': [bool(x) for x in unlocked],
                            'open': [bool(x) for x in open_]}
            if self._visit_id is None or self.mission_state not in (DISPENSE, RETURN):
                return
            row = self._one('SELECT approval, drawer_id FROM visits WHERE id = ?',
                            (self._visit_id,))
            drawer_id = row['drawer_id'] if row else None
            if (row and row['approval'] == 'approved' and drawer_id is not None
                    and drawer_id < len(self.drawers['open']) and self.drawers['open'][drawer_id]):
                self._run('UPDATE visits SET dispensed = 1 WHERE id = ?', (self._visit_id,))

    # ------------------------------------------------------------------
    # Approvals
    # ------------------------------------------------------------------

    def request_approval(self, patient_id, bed_id, drawer_id, identity_source, summary, now):
        """Record an approval request and return its Pending (the action server waits on it)."""
        with self._lock:
            visit_id = self._ensure_visit(bed_id, now)
            medicine = self.medicine_for(drawer_id)
            self._run("UPDATE visits SET patient_id = ?, identity_source = ?, "
                      "vitals_summary = ?, outcome = 'dispense', drawer_id = ?, medicine = ? "
                      "WHERE id = ?",
                      (str(patient_id), str(identity_source), str(summary), int(drawer_id),
                       medicine, visit_id))
            self._approval_seq += 1
            pending = Pending('approval', self._approval_seq, {
                'visit_id': visit_id, 'patient_id': str(patient_id), 'bed_id': str(bed_id),
                'drawer_id': int(drawer_id), 'medicine': medicine,
                'identity_source': str(identity_source), 'summary': str(summary),
                'requested_at': now})
            self._approvals[pending.id] = pending
            return pending

    def answer_approval(self, approval_id, approved, reason, now):
        """Record the nurse's answer. Return False if the request is not pending any more."""
        with self._lock:
            pending = self._approvals.get(int(approval_id))
            if pending is None:
                return False
            approved = bool(approved)
            reason = '' if approved else (str(reason).strip() or 'declined by the nurse')
            if not pending.resolve({'approved': approved, 'reason': reason}):
                return False
            del self._approvals[pending.id]
            self._run('UPDATE visits SET approval = ?, approval_reason = ? WHERE id = ?',
                      ('approved' if approved else 'denied', reason,
                       pending.payload['visit_id']))
            return True

    def cancel_approval(self, pending, now):
        """Close a request the manager cancelled (timeout or aborted visit) and log it."""
        with self._lock:
            if self._approvals.pop(pending.id, None) is None:
                return
            pending.resolve({'cancelled': True})
            self._run("UPDATE visits SET approval = 'cancelled' WHERE id = ? AND approval = ''",
                      (pending.payload['visit_id'],))

    # ------------------------------------------------------------------
    # Alerts
    # ------------------------------------------------------------------

    def request_alert(self, bed_id, reason, now):
        """Record an alert and return its Pending (the action server waits for the nurse)."""
        with self._lock:
            visit_id = None
            if bed_id or self._visit_id is not None:
                visit_id = self._ensure_visit(bed_id, now)
                self._run("UPDATE visits SET reason = ? WHERE id = ? AND reason = ''",
                          (str(reason), visit_id))
            cursor = self._run('INSERT INTO alerts (visit_id, bed_id, reason, created_at) '
                               'VALUES (?, ?, ?, ?)', (visit_id, str(bed_id), str(reason), now))
            pending = Pending('alert', cursor.lastrowid, {
                'visit_id': visit_id, 'bed_id': str(bed_id), 'reason': str(reason),
                'created_at': now})
            self._alerts[pending.id] = pending
            return pending

    def acknowledge_alert(self, alert_id, now):
        """Record an acknowledgement. Return False if the alert is not pending any more."""
        with self._lock:
            pending = self._alerts.get(int(alert_id))
            if pending is None or not pending.resolve({'acknowledged': True}):
                return False
            del self._alerts[pending.id]
            self._run('UPDATE alerts SET acknowledged_at = ? WHERE id = ?', (now, pending.id))
            return True

    def cancel_alert(self, pending, now):
        """Close an alert the manager cancelled. It stays unacknowledged in the history."""
        with self._lock:
            if self._alerts.pop(pending.id, None) is not None:
                pending.resolve({'cancelled': True})

    # ------------------------------------------------------------------
    # The nurse's notes and the visit log
    # ------------------------------------------------------------------

    def update_visit(self, visit_id, now, complaint=None, diagnosis=None, patient_id=None):
        """Let the nurse fill complaint, diagnosis, or attach the visit to a patient.

        The robot's columns are never touched here.
        """
        with self._lock:
            if self._one('SELECT id FROM visits WHERE id = ?', (int(visit_id),)) is None:
                raise NotFoundError(f'no visit {visit_id}')
            changes = {}
            if complaint is not None:
                changes['complaint'] = str(complaint).strip()
            if diagnosis is not None:
                changes['diagnosis'] = str(diagnosis).strip()
            if patient_id:
                if self.get_patient(patient_id) is None:
                    raise NotFoundError(f'no patient {patient_id}')
                changes['patient_id'] = str(patient_id).strip()
            if changes:
                assignments = ', '.join(f'{key} = ?' for key in changes)
                self._run(f'UPDATE visits SET {assignments}, notes_updated_at = ? WHERE id = ?',
                          (*changes.values(), now, int(visit_id)))
            return self._one('SELECT * FROM visits WHERE id = ?', (int(visit_id),))

    def list_visits(self, patient_id=None, limit=100):
        """Return visits, newest first, each with the patient's name (or None)."""
        sql = ('SELECT v.*, p.name AS patient_name FROM visits v '
               'LEFT JOIN patients p ON p.id = v.patient_id')
        params = []
        if patient_id:
            sql += ' WHERE v.patient_id = ?'
            params.append(str(patient_id))
        sql += ' ORDER BY v.started_at DESC, v.id DESC LIMIT ?'
        params.append(int(limit))
        return self._all(sql, params)

    # ------------------------------------------------------------------
    # What the page shows
    # ------------------------------------------------------------------

    def snapshot(self):
        """Return everything the dashboard needs as plain JSON-able data."""
        with self._lock:
            approvals = []
            for pending in sorted(self._approvals.values(), key=lambda p: p.id):
                patient = self.get_patient(pending.payload['patient_id'])
                approvals.append(dict(pending.payload, id=pending.id, patient=patient))
            alerts = [dict(pending.payload, id=pending.id)
                      for pending in sorted(self._alerts.values(), key=lambda p: p.id)]
            return {
                'mission_state': self.mission_state,
                'esp': dict(self.esp) if self.esp is not None else None,
                'drawers': dict(self.drawers) if self.drawers is not None else None,
                'visit': self.current_visit(),
                'approvals': approvals,
                'alerts': alerts,
            }
```

- [ ] **Step 5: Run the tests to verify they pass**

```bash
cd src/isocare_app && python -m pytest test/test_app_core.py -q
```

Expected: `37 passed`.

- [ ] **Step 6: Lint**

```bash
cd src/isocare_app && python -m flake8 --max-line-length=99 isocare_app test/test_app_core.py
```

Expected: no output. (The full ament lint, including single-quote and import-order checks, runs later with `colcon test` on Ubuntu, Task 4.)

- [ ] **Step 7: Commit**

```bash
git add src/isocare_app
git commit -m "Add isocare_app package with the AppCore database and visit log"
```

---

### Task 2: JSON API (`web.py`, REST part)

**Files:**
- Create: `src/isocare_app/isocare_app/web.py`
- Create: `src/isocare_app/test/test_web.py`

**Interfaces:**
- Consumes: everything `AppCore` produces (Task 1), `DuplicateError`, `NotFoundError`.
- Produces: `create_app(core, start_visit, beds, static_dir=None, clock=time.time, poll_s=0.3) -> FastAPI`, where `start_visit(bed_id) -> (accepted: bool, message: str)`. Routes (all JSON):
  - `GET /api/state`, `GET /api/beds`
  - `POST /api/visits` `{bed_id}` (400 unknown bed, 409 with the robot's message if refused)
  - `POST /api/approvals/{id}/answer` `{approved, reason?}` and `POST /api/alerts/{id}/ack` (409 if already answered)
  - `GET/POST /api/patients` (201 on create, 409 duplicate, 400 invalid, 422 wrong type), `GET/PUT /api/patients/{id}` (404 unknown)
  - `GET /api/visits?patient_id=&limit=`, `PUT /api/visits/{id}` `{complaint?, diagnosis?, patient_id?}`
  - `GET /api/drawer-labels`, `PUT /api/drawer-labels/{drawer_id}` `{medicine}`
  - (Task 3 adds `WS /ws` and the static mount.)

- [ ] **Step 1: Write the failing tests**

`src/isocare_app/test/test_web.py`:

```python
"""Tests for isocare_app.web (the REST API). Needs fastapi and httpx; no ROS."""

from pathlib import Path
import sys

try:
    from isocare_app import app_core as ac
    from isocare_app import web
except ImportError:  # running from the repo without sourcing the workspace
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from isocare_app import app_core as ac
    from isocare_app import web
from fastapi.testclient import TestClient
import pytest


class Env:
    """A core, a scripted start_visit and a test client on one app."""

    def __init__(self, static_dir=None):
        """Build the app with beds A and B, a fixed clock and a fast WebSocket poll."""
        self.core = ac.AppCore(':memory:', now=0.0)
        self.started = []                       # bed ids start_visit was called with
        self.answer = (True, 'state is GO_TO_BED')
        self.app = web.create_app(self.core, self._start_visit, ['A', 'B'],
                                  static_dir=static_dir, clock=lambda: 100.0, poll_s=0.02)
        self.client = TestClient(self.app)

    def _start_visit(self, bed_id):
        """Pretend to call /mission/start."""
        self.started.append(bed_id)
        return self.answer


@pytest.fixture
def env():
    """A fresh Env."""
    return Env()


def sara(client, patient_id='P001', **extra):
    """POST a demo patient and return the response."""
    body = {'id': patient_id, 'name': 'Sara Ali', 'age': 34, 'phone': '0100',
            'allergies': 'penicillin', 'bed_id': 'A'}
    body.update(extra)
    return client.post('/api/patients', json=body)


# ----------------------------------------------------------------------
# State, beds, sending the robot
# ----------------------------------------------------------------------

def test_state_and_beds(env):
    """The state is the core's snapshot; the beds are the configured ones."""
    assert env.client.get('/api/state').json() == env.core.snapshot()
    assert env.client.get('/api/beds').json() == {'beds': ['A', 'B']}


def test_send_robot_to_a_bed_opens_a_visit(env):
    """An accepted start calls the robot once and opens the visit row for that bed."""
    response = env.client.post('/api/visits', json={'bed_id': ' A '})
    assert response.status_code == 200
    assert env.started == ['A']
    visit = env.core.current_visit()
    assert visit['bed_id'] == 'A' and visit['started_at'] == 100.0


def test_refused_start_shows_the_robots_message_and_opens_nothing(env):
    """If the robot is busy the nurse sees its message and no visit appears."""
    env.answer = (False, 'busy: state is DECIDE')
    response = env.client.post('/api/visits', json={'bed_id': 'A'})
    assert response.status_code == 409
    assert response.json()['detail'] == 'busy: state is DECIDE'
    assert env.core.current_visit() is None


def test_unknown_bed_never_reaches_the_robot(env):
    """A bed that is not configured is refused before calling the robot."""
    response = env.client.post('/api/visits', json={'bed_id': 'Z'})
    assert response.status_code == 400
    assert env.started == []


# ----------------------------------------------------------------------
# Approvals and alerts
# ----------------------------------------------------------------------

def test_accepting_an_approval_resolves_it_and_the_second_phone_is_too_late(env):
    """First answer wins; the same request answered again is a 409."""
    pending = env.core.request_approval('P001', 'A', 1, 'qr', 'HR 72', 1.0)
    url = f'/api/approvals/{pending.id}/answer'
    assert env.client.post(url, json={'approved': True}).status_code == 200
    assert pending.result == {'approved': True, 'reason': ''}
    assert env.client.post(url, json={'approved': False}).status_code == 409


def test_denying_with_a_reason(env):
    """The reason travels to the manager."""
    pending = env.core.request_approval('P001', 'A', 1, 'qr', 'HR 72', 1.0)
    env.client.post(f'/api/approvals/{pending.id}/answer',
                    json={'approved': False, 'reason': 'allergic'})
    assert pending.result == {'approved': False, 'reason': 'allergic'}


def test_acknowledging_an_alert(env):
    """Acknowledge resolves the alert once; a second try is a 409."""
    pending = env.core.request_alert('A', 'blocked', 1.0)
    assert env.client.post(f'/api/alerts/{pending.id}/ack').status_code == 200
    assert pending.result == {'acknowledged': True}
    assert env.client.post(f'/api/alerts/{pending.id}/ack').status_code == 409


# ----------------------------------------------------------------------
# Patients
# ----------------------------------------------------------------------

def test_register_get_and_list_patients(env):
    """A new patient is created (201), can be read back and listed."""
    response = sara(env.client)
    assert response.status_code == 201
    assert response.json()['name'] == 'Sara Ali'
    assert env.client.get('/api/patients/P001').json()['allergies'] == 'penicillin'
    assert [p['id'] for p in env.client.get('/api/patients').json()] == ['P001']


def test_patient_errors(env):
    """Duplicate 409, blank name 400, bad type 422, unknown patient 404."""
    sara(env.client)
    assert sara(env.client).status_code == 409
    assert sara(env.client, 'P002', name=' ').status_code == 400
    assert sara(env.client, 'P003', age='old').status_code == 422
    assert env.client.get('/api/patients/P404').status_code == 404
    assert env.client.put('/api/patients/P404', json={'phone': '1'}).status_code == 404


def test_update_patient_changes_only_what_is_sent(env):
    """A PUT with one field leaves the others alone."""
    sara(env.client)
    response = env.client.put('/api/patients/P001', json={'phone': '0222'})
    assert response.status_code == 200
    body = response.json()
    assert body['phone'] == '0222' and body['name'] == 'Sara Ali' and body['age'] == 34


# ----------------------------------------------------------------------
# Visit log and drawer labels
# ----------------------------------------------------------------------

def test_visit_log_notes_and_filter(env):
    """The nurse adds complaint and diagnosis; the log can be filtered by patient."""
    sara(env.client)
    env.core.set_mission_state('GO_TO_BED', 1.0)
    env.core.request_approval('P001', 'A', 0, 'qr', 's', 2.0)
    env.core.set_mission_state('IDLE', 3.0)
    visit = env.client.get('/api/visits').json()[0]
    assert visit['patient_name'] == 'Sara Ali'
    saved = env.client.put(f"/api/visits/{visit['id']}",
                           json={'complaint': 'headache', 'diagnosis': 'migraine'}).json()
    assert saved['complaint'] == 'headache' and saved['diagnosis'] == 'migraine'
    assert len(env.client.get('/api/visits', params={'patient_id': 'P001'}).json()) == 1
    assert env.client.get('/api/visits', params={'patient_id': 'P404'}).json() == []


def test_visit_update_errors_and_attaching_a_patient(env):
    """Unknown visit 404; a visit without a patient can be attached to one."""
    assert env.client.put('/api/visits/9', json={'complaint': 'x'}).status_code == 404
    sara(env.client)
    env.core.set_mission_state('ALERT', 1.0)
    env.core.request_alert('A', 'patient not identified: no QR in view', 2.0)
    visit_id = env.core.current_visit()['id']
    assert env.client.put(f'/api/visits/{visit_id}',
                          json={'patient_id': 'P404'}).status_code == 404
    assert env.client.put(f'/api/visits/{visit_id}',
                          json={'patient_id': 'P001'}).json()['patient_id'] == 'P001'


def test_drawer_labels(env):
    """The nurse names the medicine in drawer 1; drawer 7 does not exist."""
    labels = env.client.put('/api/drawer-labels/1', json={'medicine': 'paracetamol'}).json()
    assert labels[1] == {'drawer_id': 1, 'medicine': 'paracetamol'}
    assert env.client.get('/api/drawer-labels').json() == labels
    assert env.client.put('/api/drawer-labels/7', json={'medicine': 'x'}).status_code == 404
```

- [ ] **Step 2: Run the tests to verify they fail**

```bash
cd src/isocare_app && python -m pytest test/test_web.py -q
```

Expected: collection error, `ImportError: cannot import name 'web' from 'isocare_app'`. If it says `No module named 'fastapi'` or `'httpx'`, do the Prerequisites first.

- [ ] **Step 3: Write the implementation**

`src/isocare_app/isocare_app/web.py`:

```python
"""Web server of the nurse app: a JSON API, a WebSocket for live updates and the static pages.

`create_app` only needs an `AppCore` and a function that starts a visit, so it runs and is tested
with no ROS at all. The ROS node (app_bridge.py) passes in a function that calls /mission/start.
"""

import time
from typing import Optional

from fastapi import FastAPI, HTTPException
from isocare_app import app_core as ac
from pydantic import BaseModel


class VisitRequest(BaseModel):
    """Body of POST /api/visits."""

    bed_id: str


class AnswerRequest(BaseModel):
    """Body of the approval answer: accept or deny, with an optional reason."""

    approved: bool
    reason: str = ''


class PatientRequest(BaseModel):
    """Body of POST /api/patients."""

    id: str
    name: str
    age: Optional[int] = None
    phone: str = ''
    allergies: str = ''
    bed_id: str = ''
    admitted_at: Optional[float] = None


class PatientUpdate(BaseModel):
    """Body of PUT /api/patients/{id}: only the fields that are sent change."""

    name: Optional[str] = None
    age: Optional[int] = None
    phone: Optional[str] = None
    allergies: Optional[str] = None
    bed_id: Optional[str] = None
    admitted_at: Optional[float] = None


class VisitUpdate(BaseModel):
    """Body of PUT /api/visits/{id}: the nurse's notes, or the patient to attach."""

    complaint: Optional[str] = None
    diagnosis: Optional[str] = None
    patient_id: Optional[str] = None


class LabelRequest(BaseModel):
    """Body of PUT /api/drawer-labels/{drawer_id}."""

    medicine: str


def _guard(call, *args, **kwargs):
    """Run a core call and turn its errors into HTTP errors."""
    try:
        return call(*args, **kwargs)
    except ac.DuplicateError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except ac.NotFoundError as error:
        raise HTTPException(status_code=404, detail=str(error)) from error
    except ValueError as error:
        raise HTTPException(status_code=400, detail=str(error)) from error


def _given(body, names):
    """Return {name: value} for the fields of a request body that were actually sent."""
    return {name: getattr(body, name) for name in names if getattr(body, name) is not None}


def create_app(core, start_visit, beds, static_dir=None, clock=time.time, poll_s=0.3):
    """Build the FastAPI app.

    core         the AppCore holding the database and the waiting requests
    start_visit  function(bed_id) -> (accepted: bool, message: str); calls /mission/start
    beds         the bed ids the nurse may pick, for example ['A', 'B']
    static_dir   folder with index.html, app.js and style.css (skipped if None or missing)
    clock        function returning epoch seconds (tests pass a fixed one)
    poll_s       how often the WebSocket looks for a change
    """
    app = FastAPI(title='IsoCare nurse app')
    bed_list = [str(bed) for bed in beds]

    @app.get('/api/state')
    def get_state():
        """Return everything the dashboard shows."""
        return core.snapshot()

    @app.get('/api/beds')
    def get_beds():
        """Return the beds the nurse can send the robot to."""
        return {'beds': bed_list}

    @app.post('/api/visits')
    def post_visit(body: VisitRequest):
        """Send the robot to a bed (calls /mission/start)."""
        bed_id = body.bed_id.strip()
        if bed_id not in bed_list:
            raise HTTPException(status_code=400, detail=f'unknown bed {bed_id!r}')
        accepted, message = start_visit(bed_id)
        if not accepted:
            raise HTTPException(status_code=409, detail=message)
        core.open_visit(bed_id, clock())
        return {'accepted': True, 'message': message}

    @app.post('/api/approvals/{approval_id}/answer')
    def post_answer(approval_id: int, body: AnswerRequest):
        """Record the nurse's accept or deny of a dispensing request."""
        if not core.answer_approval(approval_id, body.approved, body.reason, clock()):
            raise HTTPException(status_code=409, detail='already answered or no longer waiting')
        return {'ok': True}

    @app.post('/api/alerts/{alert_id}/ack')
    def post_ack(alert_id: int):
        """Record a nurse's acknowledgement of an alert."""
        if not core.acknowledge_alert(alert_id, clock()):
            raise HTTPException(status_code=409, detail='already acknowledged or gone')
        return {'ok': True}

    @app.get('/api/patients')
    def list_patients():
        """Return all patients."""
        return core.list_patients()

    @app.post('/api/patients', status_code=201)
    def post_patient(body: PatientRequest):
        """Register a patient. The id is what the wristband QR holds."""
        return _guard(core.add_patient, body.id, body.name, clock(), age=body.age,
                      phone=body.phone, allergies=body.allergies, bed_id=body.bed_id,
                      admitted_at=body.admitted_at)

    @app.get('/api/patients/{patient_id}')
    def get_patient(patient_id: str):
        """Return one patient."""
        patient = core.get_patient(patient_id)
        if patient is None:
            raise HTTPException(status_code=404, detail=f'no patient {patient_id}')
        return patient

    @app.put('/api/patients/{patient_id}')
    def put_patient(patient_id: str, body: PatientUpdate):
        """Change some fields of a patient."""
        fields = _given(body, ('name', 'age', 'phone', 'allergies', 'bed_id', 'admitted_at'))
        return _guard(core.update_patient, patient_id, clock(), **fields)

    @app.get('/api/visits')
    def list_visits(patient_id: Optional[str] = None, limit: int = 100):
        """Return the visit log, newest first."""
        return core.list_visits(patient_id=patient_id, limit=limit)

    @app.put('/api/visits/{visit_id}')
    def put_visit(visit_id: int, body: VisitUpdate):
        """Save the nurse's notes on a visit, or attach the visit to a patient."""
        fields = _given(body, ('complaint', 'diagnosis', 'patient_id'))
        return _guard(core.update_visit, visit_id, clock(), **fields)

    @app.get('/api/drawer-labels')
    def get_labels():
        """Return which medicine is in which drawer."""
        return core.drawer_labels()

    @app.put('/api/drawer-labels/{drawer_id}')
    def put_label(drawer_id: int, body: LabelRequest):
        """Say which medicine the nurse loaded into a drawer."""
        _guard(core.set_drawer_label, drawer_id, body.medicine)
        return core.drawer_labels()

    return app
```

- [ ] **Step 4: Run the tests to verify they pass**

```bash
cd src/isocare_app && python -m pytest test/test_web.py test/test_app_core.py -q
```

Expected: `50 passed` (13 here plus the 37 from Task 1). If a test fails, read the assertion before touching the code: the most likely causes are a pydantic or FastAPI version difference (a 422 where a 400 is expected, or the other way round) or a trailing-slash redirect.

- [ ] **Step 5: Lint**

```bash
cd src/isocare_app && python -m flake8 --max-line-length=99 isocare_app test/test_web.py
```

Expected: no output.

- [ ] **Step 6: Commit**

```bash
git add src/isocare_app
git commit -m "Add the nurse app JSON API"
```

---

### Task 3: Live updates (WebSocket) and static pages

**Files:**
- Modify: `src/isocare_app/isocare_app/web.py` (imports, and one block before `return app`)
- Modify: `src/isocare_app/test/test_web.py` (append three tests)

**Interfaces:**
- Consumes: `create_app` from Task 2 (its `static_dir` and `poll_s` parameters were already in the signature).
- Produces: `WS /ws` sends the snapshot (`AppCore.snapshot()` as JSON text) when the socket opens and again each time it changes; a non-empty `static_dir` that exists is served at `/` (`index.html` is the home page) after all `/api` and `/ws` routes.

- [ ] **Step 1: Append the failing tests**

Append to the end of `src/isocare_app/test/test_web.py` (leave two blank lines after the last test first):

```python
# ----------------------------------------------------------------------
# Live updates and static pages
# ----------------------------------------------------------------------

def test_websocket_sends_the_snapshot_and_then_every_change(env):
    """The page gets the state at once, and again whenever something changes."""
    with env.client.websocket_connect('/ws') as socket:
        assert socket.receive_json()['mission_state'] == 'IDLE'
        env.core.set_mission_state('GO_TO_BED', 1.0)
        assert socket.receive_json()['mission_state'] == 'GO_TO_BED'
        env.core.request_alert('A', 'blocked', 2.0)
        assert socket.receive_json()['alerts'][0]['reason'] == 'blocked'


def test_static_pages_are_served_and_the_api_still_wins(tmp_path):
    """index.html is the home page, other files are served, /api is not shadowed."""
    (tmp_path / 'index.html').write_text('<h1>IsoCare</h1>')
    (tmp_path / 'app.js').write_text('// js')
    env = Env(static_dir=tmp_path)
    assert 'IsoCare' in env.client.get('/').text
    assert env.client.get('/app.js').status_code == 200
    assert env.client.get('/api/beds').json() == {'beds': ['A', 'B']}
    assert env.client.get('/nope.png').status_code == 404


def test_missing_static_folder_is_skipped(tmp_path):
    """No static folder means no pages, but the API still works."""
    env = Env(static_dir=tmp_path / 'missing')
    assert env.client.get('/').status_code == 404
    assert env.client.get('/api/beds').status_code == 200
```

- [ ] **Step 2: Run the tests to verify they fail**

```bash
cd src/isocare_app && python -m pytest test/test_web.py -q
```

Expected: `test_websocket_sends_the_snapshot_and_then_every_change` and `test_static_pages_are_served_and_the_api_still_wins` fail; `test_missing_static_folder_is_skipped` already passes; the other 13 pass.

- [ ] **Step 3: Replace the import block of `web.py`**

Replace this block at the top of `src/isocare_app/isocare_app/web.py`:

```python
import time
from typing import Optional

from fastapi import FastAPI, HTTPException
from isocare_app import app_core as ac
from pydantic import BaseModel
```

with:

```python
import asyncio
import json
from pathlib import Path
import time
from typing import Optional

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.staticfiles import StaticFiles
from isocare_app import app_core as ac
from pydantic import BaseModel
```

- [ ] **Step 4: Add the WebSocket route and the static mount**

In `web.py`, insert this block immediately **before** the final line `    return app` (keep one blank line between the previous route and this block, and one blank line before `return app`):

```python
    @app.websocket('/ws')
    async def live(websocket: WebSocket):
        """Push the snapshot to the page whenever it changes."""
        await websocket.accept()
        last = None
        try:
            while True:
                payload = json.dumps(core.snapshot(), sort_keys=True)
                if payload != last:
                    await websocket.send_text(payload)
                    last = payload
                try:
                    # Waiting on receive (instead of sleeping) notices a closed connection.
                    await asyncio.wait_for(websocket.receive_text(), timeout=poll_s)
                except asyncio.TimeoutError:
                    continue
        except (WebSocketDisconnect, RuntimeError):
            return

    if static_dir is not None and Path(static_dir).is_dir():
        # Mounted last, so the /api and /ws routes above win.
        app.mount('/', StaticFiles(directory=str(static_dir), html=True), name='static')
```

- [ ] **Step 5: Run the tests to verify they pass**

```bash
cd src/isocare_app && python -m pytest test/test_web.py test/test_app_core.py -q
```

Expected: `53 passed`. If the WebSocket test hangs for more than about 10 seconds, interrupt it: the loop is not seeing the client disconnect. Check that the `wait_for(websocket.receive_text(), ...)` line is exactly as above (a plain `asyncio.sleep` instead would hang here).

- [ ] **Step 6: Lint and commit**

```bash
cd src/isocare_app && python -m flake8 --max-line-length=99 isocare_app test/test_web.py
cd ../.. && git add src/isocare_app && git commit -m "Add live updates and static page hosting to the nurse app"
```

Expected: flake8 prints nothing.

---

### Task 4: The ROS node `app_bridge` and the launch argument

**Files:**
- Create: `src/isocare_app/isocare_app/app_bridge.py`
- Modify: `src/isocare_bringup/launch/robot.launch.py` (three small edits)
- (`setup.py` already has the `app_bridge` entry point and the `static/*` data files from Task 1.)

**Interfaces:**
- Consumes: `AppCore`, `Pending` (Task 1), `create_app` (Tasks 2 and 3); from ROS: `isocare_interfaces.action.Approval`/`Alert`, `msg.DrawerStatus`/`EspStatus`, `srv.StartVisit`, `std_msgs/String`.
- Produces: executable `app_bridge`; node name `app_bridge`; parameters `host` (str, `'0.0.0.0'`), `port` (int, `8080`), `db_path` (str, default `~/isocare_app.db`), `beds` (str list, `['A', 'B']`), `static_dir` (str, default the installed `share/isocare_app/static`), `start_timeout_s` (float, `5.0`), `poll_s` (float, `0.3`); launch argument `use_app` (default `false`).

This task needs the Ubuntu 24.04 + ROS 2 Jazzy machine. It cannot be unit-tested without ROS (the node file only moves data), so verification is a real run.

- [ ] **Step 1: Write the node**

`src/isocare_app/isocare_app/app_bridge.py`:

```python
"""app_bridge: the nurse's web page and the visit log, as one ROS 2 node.

    serves       /nurse/approval   isocare_interfaces/Approval  (blocks until the nurse answers)
                 /nurse/alert      isocare_interfaces/Alert     (blocks until a nurse acknowledges)
    calls        /mission/start    isocare_interfaces/StartVisit
    subscribes   /mission/state (latched), /drawer/status (latched), /esp_status (latched)
    web server   http://<host>:<port>/ in a background thread (see web.py)

All the logic is in app_core.py (database, visit log, waiting requests) and web.py (the pages and
the JSON API). This file only moves data between ROS and those two.

Parameters (change them with --ros-args -p name:=value):
    host             address the web server listens on (default 0.0.0.0, every interface)
    port             web server port, an integer (default 8080)
    db_path          SQLite file (default ~/isocare_app.db)
    beds             bed ids the nurse may pick (default ['A', 'B'])
    static_dir       folder with the pages (default: the installed share/isocare_app/static)
    start_timeout_s  seconds to wait for /mission/start to answer (default 5.0)
    poll_s           seconds between WebSocket change checks (default 0.3)
"""

import os
import threading
import time

from ament_index_python.packages import get_package_share_directory
from isocare_app.app_core import AppCore
from isocare_app.web import create_app
from isocare_interfaces.action import Alert, Approval
from isocare_interfaces.msg import DrawerStatus, EspStatus
from isocare_interfaces.srv import StartVisit
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
import uvicorn

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)

ESP_FLAGS = ('estop', 'watchdog', 'obstacle_slow', 'obstacle_stop', 'imu_fault',
             'vitals_fault', 'range_fault', 'gyro_cal')


class AppBridge(Node):
    """The nurse app: two action servers, one service client, three subscriptions, a web page."""

    def __init__(self):
        """Declare parameters, open the database, create the ROS interfaces, start the web."""
        super().__init__('app_bridge')
        self.declare_parameter('host', '0.0.0.0')
        self.declare_parameter('port', 8080)
        self.declare_parameter('db_path', '')
        self.declare_parameter('beds', ['A', 'B'])
        self.declare_parameter('static_dir', '')
        self.declare_parameter('start_timeout_s', 5.0)
        self.declare_parameter('poll_s', 0.3)

        db_path = str(self.get_parameter('db_path').value) or '~/isocare_app.db'
        self._core = AppCore(os.path.expanduser(db_path), time.time())

        group = ReentrantCallbackGroup()    # goals wait for the nurse, so they must not block
        self._action_servers = [
            ActionServer(self, Approval, '/nurse/approval',
                         execute_callback=self._execute_approval,
                         cancel_callback=lambda goal: CancelResponse.ACCEPT,
                         callback_group=group),
            ActionServer(self, Alert, '/nurse/alert',
                         execute_callback=self._execute_alert,
                         cancel_callback=lambda goal: CancelResponse.ACCEPT,
                         callback_group=group),
        ]
        self._start_client = self.create_client(StartVisit, '/mission/start',
                                                callback_group=group)
        self.create_subscription(String, '/mission/state', self._on_state, LATCHED,
                                 callback_group=group)
        self.create_subscription(DrawerStatus, '/drawer/status', self._on_drawers, LATCHED,
                                 callback_group=group)
        self.create_subscription(EspStatus, '/esp_status', self._on_esp, LATCHED,
                                 callback_group=group)
        self._start_web()

    # ------------------------------------------------------------------
    # Web server
    # ------------------------------------------------------------------

    def _start_web(self):
        """Run uvicorn in a background thread."""
        static_dir = str(self.get_parameter('static_dir').value)
        if not static_dir:
            static_dir = os.path.join(get_package_share_directory('isocare_app'), 'static')
        beds = [str(bed) for bed in self.get_parameter('beds').value]
        app = create_app(self._core, self.start_visit, beds, static_dir=static_dir,
                         poll_s=float(self.get_parameter('poll_s').value))
        host = str(self.get_parameter('host').value)
        port = int(self.get_parameter('port').value)
        self._web_server = uvicorn.Server(uvicorn.Config(app, host=host, port=port,
                                                         log_level='warning'))
        self._web_thread = threading.Thread(target=self._web_server.run, name='web', daemon=True)
        self._web_thread.start()
        self.get_logger().info(f'nurse page on http://{host}:{port}/ (beds {beds})')

    def stop_web(self):
        """Ask the web server to stop and wait a moment for it."""
        self._web_server.should_exit = True
        self._web_thread.join(timeout=2.0)

    def start_visit(self, bed_id):
        """Call /mission/start from the web thread. Return (accepted, message)."""
        if not self._start_client.wait_for_service(timeout_sec=0.5):
            return False, 'the robot is not reachable (no /mission/start service)'
        request = StartVisit.Request()
        request.bed_id = str(bed_id)
        done = threading.Event()
        future = self._start_client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(float(self.get_parameter('start_timeout_s').value)):
            return False, 'the robot did not answer in time'
        response = future.result()
        return bool(response.accepted), str(response.message)

    # ------------------------------------------------------------------
    # Robot status
    # ------------------------------------------------------------------

    def _on_state(self, msg):
        """Pass /mission/state to the core (it opens and closes the visit rows)."""
        self._core.set_mission_state(str(msg.data), time.time())

    def _on_drawers(self, msg):
        """Pass /drawer/status to the core (it detects a dispensed drawer)."""
        self._core.set_drawer_status(list(msg.unlocked), list(msg.open), time.time())

    def _on_esp(self, msg):
        """Pass /esp_status to the core for the dashboard."""
        status = {flag: bool(getattr(msg, flag)) for flag in ESP_FLAGS}
        status['battery_mv'] = int(msg.battery_mv)
        self._core.set_esp_status(status)

    # ------------------------------------------------------------------
    # The two action servers
    # ------------------------------------------------------------------

    def _execute_approval(self, goal_handle):
        """Show the request to the nurse; block until she answers or the manager cancels."""
        request = goal_handle.request
        try:
            pending = self._core.request_approval(
                str(request.patient_id), str(request.bed_id), int(request.drawer_id),
                str(request.identity_source), str(request.summary), time.time())
        except Exception as error:  # a broken database must still end in a normal result
            self.get_logger().error(f'approval: could not record the request: {error}')
            goal_handle.succeed()
            result = Approval.Result()
            result.approved = False
            result.reason = f'app error, nothing was dispensed: {error}'
            return result
        self.get_logger().info(f'approval: waiting for the nurse (bed {request.bed_id})')
        feedback = Approval.Feedback()
        feedback.status = 'waiting for the nurse'
        goal_handle.publish_feedback(feedback)
        if not self._wait_for_nurse(goal_handle, pending, self._core.cancel_approval):
            return Approval.Result()
        result = Approval.Result()
        result.approved = bool(pending.result.get('approved', False))
        result.reason = str(pending.result.get('reason', ''))
        goal_handle.succeed()
        self.get_logger().info(f'approval: approved={result.approved} {result.reason}')
        return result

    def _execute_alert(self, goal_handle):
        """Show the alert; block until a nurse acknowledges or the manager cancels."""
        request = goal_handle.request
        try:
            pending = self._core.request_alert(str(request.bed_id), str(request.reason),
                                               time.time())
        except Exception as error:  # a broken database must still end in a normal result
            self.get_logger().error(f'alert: could not record the alert: {error}')
            goal_handle.succeed()
            result = Alert.Result()
            result.acknowledged = False
            return result
        self.get_logger().info(f'alert: bed {request.bed_id}: {request.reason}')
        feedback = Alert.Feedback()
        feedback.status = 'waiting for a nurse'
        goal_handle.publish_feedback(feedback)
        if not self._wait_for_nurse(goal_handle, pending, self._core.cancel_alert):
            return Alert.Result()
        result = Alert.Result()
        result.acknowledged = bool(pending.result.get('acknowledged', False))
        goal_handle.succeed()
        return result

    def _wait_for_nurse(self, goal_handle, pending, cancel):
        """Wait on a Pending. Return True when answered, False after a cancel or a shutdown."""
        while True:
            if pending.wait(0.1):
                return True
            if goal_handle.is_cancel_requested:
                cancel(pending, time.time())
                goal_handle.canceled()
                self.get_logger().info(f'{pending.kind}: cancelled')
                return False
            if not rclpy.ok():
                cancel(pending, time.time())
                goal_handle.abort()
                return False


def main(args=None):
    """Run the nurse app until Ctrl-C."""
    rclpy.init(args=args)
    node = AppBridge()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_web()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
```

- [ ] **Step 2: Add `use_app` to the launch file**

Three edits to `src/isocare_bringup/launch/robot.launch.py`. Use exact-text replacement.

Edit A. Replace

```python
    marker_file = LaunchConfiguration('marker_file')
    return LaunchDescription([
```

with

```python
    marker_file = LaunchConfiguration('marker_file')
    use_app = LaunchConfiguration('use_app')
    return LaunchDescription([
```

Edit B. Replace

```python
        DeclareLaunchArgument(
            'marker_file',
```

with

```python
        DeclareLaunchArgument(
            'use_app', default_value='false',
            description='Also start app_bridge: the nurse web page, approvals, alerts and the '
                        'visit log. Do not run the demo_stubs approval and alert servers at '
                        'the same time'),
        DeclareLaunchArgument(
            'marker_file',
```

Edit C. Replace (this text is unique: it is the end of the file)

```python
            output='screen'),
    ])
```

with

```python
            output='screen'),
        Node(
            package='isocare_app',
            executable='app_bridge',
            name='app_bridge',
            output='screen',
            condition=IfCondition(use_app),
            # Bed ids must match the marker names in config/markers.yaml.
            parameters=[{'port': 8080, 'beds': ['A', 'B']}],
        ),
    ])
```

- [ ] **Step 3: Build and check the package**

```bash
colcon build --symlink-install --packages-select isocare_app 2>&1 | head -20
source install/setup.bash
ros2 pkg executables isocare_app
```

Expected: no `Failed to parse ROS package manifest` at the top of the build output; the last command prints `isocare_app app_bridge`. (`--symlink-install` makes later edits to `static/` show up without rebuilding.)

- [ ] **Step 4: Run the full ament lint and the tests**

```bash
colcon test --packages-select isocare_app --event-handlers console_direct+ 2>&1 | tail -30
colcon test-result --verbose
```

Expected: `test_flake8` and `test_pep257` pass (`test_copyright` is skipped by the template). `test_app_core.py` and `test_web.py` pass too. If flake8 reports a quote or import-order problem, fix it in the file it names; these two rules are the ones the earlier Windows check could not see.

- [ ] **Step 5: Run it against the stubs and the fake ESP32 (no robot)**

Five terminals, all with the workspace sourced. This is the method in `Docs/ros_interfaces.md` section 6 and `Docs/MISSION_SETUP.md`.

```bash
# 1
socat -d -d pty,raw,echo=0,link=/tmp/esp_fake pty,raw,echo=0,link=/tmp/esp_pi
# 2
python3 tools/fake_esp32.py /tmp/esp_fake --servo-drawers
# 3
ros2 launch isocare_bringup robot.launch.py use_stubs:=false use_app:=true
# 4 (stubs serve everything except the nurse approval and alert, which the app serves)
ros2 run isocare_mission demo_stubs --ros-args -p stub_nav:=true -p skip:="['approval','alert']"
# 5 (checks)
curl -s localhost:8080/api/beds
```

Expected in terminal 3: a line `nurse page on http://0.0.0.0:8080/ (beds ['A', 'B'])`. Terminal 5 prints `{"beds":["A","B"]}`.

Then, in terminal 5, register the patient the launch file assigns to bed A, send the robot, and answer the approval:

```bash
curl -s -X POST localhost:8080/api/patients -H 'content-type: application/json'   -d '{"id":"P001","name":"Sara Ali","age":34,"allergies":"penicillin","bed_id":"A"}'
curl -s -X POST localhost:8080/api/visits -H 'content-type: application/json' -d '{"bed_id":"A"}'
# wait until the state is WAIT_APPROVAL (a few seconds up to about 15 s), then:
curl -s localhost:8080/api/state | python3 -m json.tool | head -40
ID=$(curl -s localhost:8080/api/state | python3 -c "import sys, json; print(json.load(sys.stdin)['approvals'][0]['id'])")
curl -s -X POST localhost:8080/api/approvals/$ID/answer -H 'content-type: application/json'   -d '{"approved":true}'
# wait for the visit to finish (about 35 s in all, the drawer stays open for 20 s), then:
curl -s localhost:8080/api/visits | python3 -m json.tool | head -40
```

Expected: the send call returns `{"accepted":true,"message":"state is ..."}`. The state call shows `"mission_state": "WAIT_APPROVAL"` and one entry in `approvals` with `"identity_source": "nurse"`, `"patient"` filled in, `"medicine": "drawer 1"`. The last call shows one visit with `"patient_id": "P001"`, `"approval": "approved"`, `"dispensed": 1`, `"end_state": "completed"` and an `ended_at` that is not null.

- [ ] **Step 6: Check the busy refusal and cancel**

With the robot back at IDLE, send twice in a row. The second send must be refused with the manager's own message:

```bash
curl -s -X POST localhost:8080/api/visits -H 'content-type: application/json' -d '{"bed_id":"A"}'
curl -s -X POST localhost:8080/api/visits -H 'content-type: application/json' -d '{"bed_id":"A"}'
```

Expected: the second call prints `{"detail":"busy: state is ..."}` (HTTP 409). Let that visit finish (answer its approval with the commands above, wait for IDLE).

Then test cancel with a goal made by hand while the robot is IDLE:

```bash
ros2 action send_goal /nurse/approval isocare_interfaces/action/Approval   "{patient_id: 'P001', bed_id: 'A', drawer_id: 1, identity_source: 'nurse', summary: 'test'}" --feedback
```

While it waits, `curl -s localhost:8080/api/state` lists it under `approvals`. Press Ctrl-C in that terminal (the `ros2` CLI cancels the goal). Expected: it disappears from `approvals`, and the newest visit has `"approval": "cancelled"`. **Then restart `app_bridge`** (stop and relaunch terminal 3): a goal made by hand outside a visit leaves a visit open, and the restart closes it as `interrupted`, so the next real visit starts clean. (Real approvals always arrive inside a visit, so this only matters for hand-made tests.)

If any step differs, note the exact output and fix `app_bridge.py` (not the tests); the likely trouble spots are the action callback groups and the service-client future in `start_visit`.

- [ ] **Step 7: Commit**

```bash
git add src/isocare_app src/isocare_bringup/launch/robot.launch.py
git commit -m "Add the app_bridge ROS node and a use_app launch argument"
```

---

### Task 5: Page shell, dashboard, alert overlay, and the dev server

**Files:**
- Create: `src/isocare_app/static/index.html`, `src/isocare_app/static/style.css`, `src/isocare_app/static/app.js`
- Create: `tools/app_dev_server.py`

**Interfaces:**
- Consumes: the API and `/ws` snapshot shape from Tasks 2 and 3 (`snapshot()` keys `mission_state`, `esp`, `drawers`, `visit`, `approvals[]`, `alerts[]`; approval items carry `id`, `patient_id`, `bed_id`, `drawer_id`, `medicine`, `identity_source`, `summary`, `patient`).
- Produces (used by Task 6, as shared top-level names in `app.js`): functions `h(tag, attrs, ...children)`, `setChildren(el, ...children)`, `api(method, path, body)`, `toast(message, isError)`, `fmtTime(sec)`; variables `snap`, `beds`, `VIEWS`. A view is a function returning `{root, refresh?}` registered as `VIEWS.<name>`; `refresh` is called on every snapshot.

- [ ] **Step 1: Write the page files**

`src/isocare_app/static/index.html`:

```html
<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>IsoCare</title>
  <link rel="stylesheet" href="style.css">
</head>
<body>
  <header class="bar">
    <div class="brand">IsoCare</div>
    <div id="robot-pill" class="pill" role="status">connecting…</div>
    <button id="enable-alerts" class="btn small" type="button">Enable alerts</button>
  </header>
  <nav class="tabs" aria-label="Screens">
    <a href="#dashboard" data-view="dashboard">Dashboard</a>
  </nav>
  <main id="view"></main>
  <div id="overlay" class="overlay" hidden></div>
  <div id="toast" class="toast" role="status" aria-live="polite" hidden></div>
  <script src="app.js"></script>
</body>
</html>
```

`src/isocare_app/static/style.css`:

```css
:root {
  --bg: #f4f6f8;
  --card: #ffffff;
  --text: #17212b;
  --muted: #5b6b7a;
  --line: #d6dde4;
  --accent: #0b6bcb;
  --ok: #1a7f46;
  --warn: #a15c00;
  --bad: #b3261e;
  --ok-bg: #e3f4ea;
  --warn-bg: #fff1d6;
  --bad-bg: #fde7e5;
}

@media (prefers-color-scheme: dark) {
  :root {
    --bg: #10161c;
    --card: #19222b;
    --text: #e8eef3;
    --muted: #9fb0bf;
    --line: #2d3a46;
    --accent: #5aa9f5;
    --ok: #5fd08a;
    --warn: #f0b04a;
    --bad: #ff8a80;
    --ok-bg: #153325;
    --warn-bg: #3a2c10;
    --bad-bg: #3d1a17;
  }
}

* { box-sizing: border-box; }
[hidden] { display: none !important; }

body {
  margin: 0;
  background: var(--bg);
  color: var(--text);
  font: 16px/1.45 system-ui, -apple-system, 'Segoe UI', Roboto, sans-serif;
}

.bar {
  display: flex;
  align-items: center;
  gap: 12px;
  padding: 10px 16px;
  background: var(--card);
  border-bottom: 1px solid var(--line);
  position: sticky;
  top: 0;
  z-index: 5;
}
.brand { font-weight: 700; font-size: 1.15rem; }
.pill {
  flex: 1;
  text-align: center;
  padding: 4px 10px;
  border-radius: 999px;
  font-size: 0.9rem;
  background: var(--line);
}
.pill.ok { background: var(--ok-bg); color: var(--ok); }
.pill.warn { background: var(--warn-bg); color: var(--warn); }
.pill.bad { background: var(--bad-bg); color: var(--bad); }

.tabs { display: flex; gap: 4px; padding: 8px 16px 0; overflow-x: auto; }
.tabs a {
  padding: 10px 14px;
  border-radius: 8px 8px 0 0;
  color: var(--muted);
  text-decoration: none;
  white-space: nowrap;
}
.tabs a[aria-current='page'] {
  color: var(--text);
  background: var(--card);
  border: 1px solid var(--line);
  border-bottom-color: var(--card);
}

main { padding: 12px 16px 48px; max-width: 760px; margin: 0 auto; }
.card {
  background: var(--card);
  border: 1px solid var(--line);
  border-radius: 12px;
  padding: 14px 16px;
  margin-bottom: 12px;
}
.card h2 { margin: 0 0 10px; font-size: 1.1rem; }
.muted { color: var(--muted); }
.row { display: flex; gap: 10px; align-items: center; flex-wrap: wrap; }
.row > * { flex: 1 1 auto; }

.btn {
  min-height: 44px;
  padding: 0 18px;
  border: 1px solid var(--line);
  border-radius: 10px;
  background: var(--card);
  color: var(--text);
  font: inherit;
  cursor: pointer;
}
.btn.small { min-height: 36px; padding: 0 12px; flex: none; font-size: 0.9rem; }
.btn.accept { background: var(--ok); border-color: var(--ok); color: #fff; font-weight: 600; }
.btn.deny { background: var(--bad); border-color: var(--bad); color: #fff; font-weight: 600; }
.btn:disabled { opacity: 0.5; cursor: not-allowed; }
.btn:focus-visible, input:focus-visible, select:focus-visible, textarea:focus-visible,
.tabs a:focus-visible { outline: 3px solid var(--accent); outline-offset: 2px; }

label { display: block; font-size: 0.9rem; color: var(--muted); margin: 8px 0 2px; }
input, select, textarea {
  width: 100%;
  min-height: 44px;
  padding: 8px 10px;
  border: 1px solid var(--line);
  border-radius: 8px;
  background: var(--bg);
  color: var(--text);
  font: inherit;
}
textarea { min-height: 80px; resize: vertical; }

dl.facts { display: grid; grid-template-columns: max-content 1fr; gap: 4px 12px; margin: 8px 0; }
dl.facts dt { color: var(--muted); }
dl.facts dd { margin: 0; overflow-wrap: anywhere; }

.box { padding: 10px 12px; border-radius: 8px; margin: 8px 0; }
.box.ok { background: var(--ok-bg); color: var(--ok); }
.box.warn { background: var(--warn-bg); color: var(--warn); }
.box.bad { background: var(--bad-bg); color: var(--bad); font-weight: 600; }

.overlay {
  position: fixed;
  inset: 0;
  z-index: 20;
  background: rgba(0, 0, 0, 0.72);
  display: flex;
  align-items: flex-start;
  justify-content: center;
  overflow-y: auto;
  padding: 16px;
}
.overlay-card { width: 100%; max-width: 520px; margin: 0; border: 3px solid var(--bad); }
.overlay-card.approval { border-color: var(--accent); }

.toast {
  position: fixed;
  left: 50%;
  bottom: 20px;
  transform: translateX(-50%);
  max-width: calc(100% - 32px);
  padding: 10px 16px;
  border-radius: 10px;
  background: var(--text);
  color: var(--bg);
  z-index: 30;
}
.toast.error { background: var(--bad); color: #fff; }

.visit-head { display: flex; justify-content: space-between; gap: 8px; flex-wrap: wrap; }
.tag { padding: 2px 8px; border-radius: 999px; font-size: 0.8rem; background: var(--line); }
.tag.ok { background: var(--ok-bg); color: var(--ok); }
.tag.warn { background: var(--warn-bg); color: var(--warn); }
.tag.bad { background: var(--bad-bg); color: var(--bad); }
```

`src/isocare_app/static/app.js`:

```javascript
'use strict';

// IsoCare nurse page, part 1: helpers, live updates, the alert overlay, the router and the
// dashboard. The other screens live in views.js and register themselves in VIEWS.

const STATE_TEXT = {
  IDLE: 'Idle at the dock',
  GO_TO_BED: 'Driving to the bed',
  IDENTIFY: 'Scanning the wristband',
  MEASURE: 'Starting the sensors',
  DECIDE: 'Measuring the vitals',
  WAIT_APPROVAL: 'Waiting for your approval',
  DISPENSE: 'Dispensing',
  RETURN: 'Driving back to the dock',
  ALERT: 'Alert: waiting for a nurse',
  GOING_HOME: 'Going home',
  FAILED: 'Failed: needs a look',
};

const ESP_WARNINGS = {
  estop: 'E-stop pressed',
  watchdog: 'motor watchdog tripped',
  obstacle_stop: 'obstacle: robot stopped',
  obstacle_slow: 'obstacle: robot slowed',
  imu_fault: 'gyro fault',
  vitals_fault: 'vitals sensor fault',
  range_fault: 'range sensor fault',
  gyro_cal: 'calibrating the gyro',
};

const DRAWER_NAMES = ['drawer 0', 'drawer 1', 'drawer 2', 'lid'];

const VIEWS = {};            // name -> function returning {root, refresh?}
let snap = null;             // the latest state from the server
let beds = [];
let currentView = null;
let overlayKey = '';
let audioCtx = null;
let wakeLock = null;
let attentionTimer = null;
let toastTimer = null;

// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------

/** Build an element. Text children are inserted as text, never as HTML. */
function h(tag, attrs = {}, ...children) {
  const el = document.createElement(tag);
  let pendingValue;
  for (const [key, value] of Object.entries(attrs)) {
    if (value === null || value === undefined || value === false) continue;
    if (key === 'class') el.className = value;
    else if (key === 'value') pendingValue = value;
    else if (key.startsWith('on')) el.addEventListener(key.slice(2), value);
    else el.setAttribute(key, value === true ? '' : value);
  }
  for (const child of children.flat(Infinity)) {
    if (child === null || child === undefined || child === false) continue;
    el.append(child instanceof Node ? child : document.createTextNode(String(child)));
  }
  if (pendingValue !== undefined) el.value = pendingValue;   // after the <option>s exist
  return el;
}

/** Replace an element's children. Flattens arrays and skips null, undefined and false. */
function setChildren(el, ...children) {
  el.replaceChildren(...children.flat(Infinity)
    .filter((child) => child !== null && child !== undefined && child !== false));
}

/** Call the JSON API. Throws an Error whose message is the server's explanation. */
async function api(method, path, body) {
  const options = { method, headers: {} };
  if (body !== undefined) {
    options.headers['Content-Type'] = 'application/json';
    options.body = JSON.stringify(body);
  }
  const res = await fetch(path, options);
  let data = null;
  try { data = await res.json(); } catch (err) { /* no body */ }
  if (!res.ok) {
    const detail = data && data.detail;
    if (typeof detail === 'string') throw new Error(detail);
    if (Array.isArray(detail)) throw new Error(detail.map((d) => d.msg).join('; '));
    throw new Error(`error ${res.status}`);
  }
  return data;
}

function toast(message, isError = false) {
  const box = document.getElementById('toast');
  box.textContent = message;
  box.className = isError ? 'toast error' : 'toast';
  box.hidden = false;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => { box.hidden = true; }, 4500);
}

const fmtTime = (sec) => (sec ? new Date(sec * 1000).toLocaleString() : '—');

// ---------------------------------------------------------------------------
// Sound, vibration and keeping the screen awake
// ---------------------------------------------------------------------------

function beep() {
  if (!audioCtx) return;
  const osc = audioCtx.createOscillator();
  const gain = audioCtx.createGain();
  osc.frequency.value = 880;
  gain.gain.value = 0.2;
  osc.connect(gain);
  gain.connect(audioCtx.destination);
  osc.start();
  osc.stop(audioCtx.currentTime + 0.4);
}

function buzz() {
  // Browsers refuse to vibrate until the page has been tapped once (the Enable alerts button).
  const tapped = !navigator.userActivation || navigator.userActivation.hasBeenActive;
  if (navigator.vibrate && tapped) navigator.vibrate([400, 200, 400]);
}

function startAttention() {
  stopAttention();
  beep();
  buzz();
  attentionTimer = setInterval(() => { beep(); buzz(); }, 2000);
}

function stopAttention() {
  clearInterval(attentionTimer);
  attentionTimer = null;
}

/** Browsers only allow sound after a tap, so the nurse taps this once per session. */
async function enableAlerts() {
  const button = document.getElementById('enable-alerts');
  try {
    audioCtx = audioCtx || new (window.AudioContext || window.webkitAudioContext)();
    await audioCtx.resume();
    beep();
    buzz();
    if ('wakeLock' in navigator) wakeLock = await navigator.wakeLock.request('screen');
  } catch (err) { /* sound still works; the wake lock needs https or localhost */ }
  button.textContent = 'Alerts on';
  button.disabled = true;
}

// ---------------------------------------------------------------------------
// Live updates
// ---------------------------------------------------------------------------

function connect() {
  const scheme = location.protocol === 'https:' ? 'wss' : 'ws';
  const socket = new WebSocket(`${scheme}://${location.host}/ws`);
  socket.onmessage = (event) => { snap = JSON.parse(event.data); onSnapshot(); };
  socket.onclose = () => {
    snap = null;
    updateHeader();
    setTimeout(connect, 1500);
  };
}

function onSnapshot() {
  updateHeader();
  updateOverlay();
  if (currentView && currentView.refresh) currentView.refresh();
}

function updateHeader() {
  const pill = document.getElementById('robot-pill');
  if (!snap) {
    pill.textContent = 'not connected to the robot computer';
    pill.className = 'pill bad';
    return;
  }
  const esp = snap.esp || {};
  const stopped = esp.estop || snap.mission_state === 'FAILED';
  pill.textContent = esp.estop ? 'E-STOP PRESSED' : (STATE_TEXT[snap.mission_state] || snap.mission_state);
  pill.className = `pill ${stopped ? 'bad' : (snap.mission_state === 'IDLE' ? 'ok' : 'warn')}`;
}

// ---------------------------------------------------------------------------
// The alert and approval overlay
// ---------------------------------------------------------------------------

function updateOverlay() {
  const alert = snap.alerts[0];
  const approval = snap.approvals[0];
  const item = alert ? { type: 'alert', data: alert }
    : (approval ? { type: 'approval', data: approval } : null);
  const waiting = snap.alerts.length + snap.approvals.length;
  document.title = waiting ? `(${waiting}) IsoCare` : 'IsoCare';
  const key = item ? `${item.type}:${item.data.id}` : '';
  if (key === overlayKey) return;
  overlayKey = key;
  const overlay = document.getElementById('overlay');
  overlay.replaceChildren();
  if (!item) {
    overlay.hidden = true;
    stopAttention();
    return;
  }
  overlay.append(item.type === 'alert' ? alertCard(item.data) : approvalCard(item.data));
  overlay.hidden = false;
  startAttention();
}

function soundHint() {
  return audioCtx ? null
    : h('p', { class: 'box warn' }, 'Sound is off. Tap “Enable alerts” at the top of the page.');
}

function alertCard(alert) {
  const notIdentified = alert.reason.startsWith('patient not identified');
  return h('div', { class: 'card overlay-card', role: 'alertdialog', 'aria-label': 'Alert' },
    h('h2', {}, `Alert: bed ${alert.bed_id || '(none)'}`),
    h('p', { class: 'box bad' }, alert.reason),
    notIdentified && h('p', {},
      'Go to the bed and identify the patient. Afterwards open the Log and attach this ' +
      'visit to the patient.'),
    soundHint(),
    h('button', { class: 'btn accept', type: 'button', onclick: () => acknowledge(alert.id) },
      'Acknowledge'));
}

function identityBanner(approval) {
  if (approval.identity_source === 'qr') {
    return h('p', { class: 'box ok' }, 'Wristband scanned by the robot.');
  }
  if (approval.identity_source === 'previous') {
    return h('p', { class: 'box warn' },
      'Same patient as the last visit to this bed. Please confirm.');
  }
  return h('p', { class: 'box bad' },
    'The robot did NOT identify this patient. Confirm who is in the bed before you accept.');
}

function approvalCard(approval) {
  const patient = approval.patient;
  const reason = h('input', { type: 'text', placeholder: 'Reason (optional)',
    'aria-label': 'Reason for denying' });
  return h('div', { class: 'card overlay-card approval', role: 'alertdialog',
    'aria-label': 'Approve dispensing' },
  h('h2', {}, `Bed ${approval.bed_id}: approve dispensing?`),
  identityBanner(approval),
  patient
    ? h('dl', { class: 'facts' },
      h('dt', {}, 'Patient'), h('dd', {}, `${patient.name} (${patient.id})`),
      h('dt', {}, 'Age'), h('dd', {}, patient.age === null ? '—' : patient.age),
      h('dt', {}, 'Allergies'), h('dd', {}, patient.allergies || 'none recorded'))
    : h('p', { class: 'box warn' },
      `Patient id “${approval.patient_id}” is not in the database. Register the patient ` +
      'on the Patients screen.'),
  h('dl', { class: 'facts' },
    h('dt', {}, 'Medicine'), h('dd', {}, `${approval.medicine} (drawer ${approval.drawer_id})`),
    h('dt', {}, 'Readings'), h('dd', {}, approval.summary || '—')),
  soundHint(),
  reason,
  h('div', { class: 'row' },
    h('button', { class: 'btn deny', type: 'button',
      onclick: () => answer(approval.id, false, reason.value) }, 'Deny'),
    h('button', { class: 'btn accept', type: 'button',
      onclick: () => answer(approval.id, true, '') }, 'Accept')));
}

async function answer(id, approved, reason) {
  try {
    await api('POST', `/api/approvals/${id}/answer`, { approved, reason });
  } catch (err) {
    toast(err.message, true);
  }
}

async function acknowledge(id) {
  try {
    await api('POST', `/api/alerts/${id}/ack`);
  } catch (err) {
    toast(err.message, true);
  }
}

// ---------------------------------------------------------------------------
// Dashboard
// ---------------------------------------------------------------------------

function renderStatus(box) {
  if (!snap) {
    setChildren(box, h('p', { class: 'muted' }, 'Waiting for the robot computer…'));
    return;
  }
  const esp = snap.esp || {};
  const warnings = Object.keys(ESP_WARNINGS).filter((flag) => esp[flag]);
  const visit = snap.visit;
  setChildren(
    box,
    h('h2', {}, 'Robot'),
    h('dl', { class: 'facts' },
      h('dt', {}, 'State'), h('dd', {}, STATE_TEXT[snap.mission_state] || snap.mission_state),
      h('dt', {}, 'Battery'),
      h('dd', {}, esp.battery_mv ? `${(esp.battery_mv / 1000).toFixed(1)} V` : 'not measured'),
      h('dt', {}, 'Visit'),
      h('dd', {}, visit
        ? `bed ${visit.bed_id || '?'}${visit.patient_id ? `, patient ${visit.patient_id}` : ''}` +
          `, started ${fmtTime(visit.started_at)}`
        : 'none in progress')),
    warnings.map((flag) => h('p', { class: 'box bad' }, ESP_WARNINGS[flag])),
    snap.drawers && h('dl', { class: 'facts' },
      DRAWER_NAMES.map((name, i) => [
        h('dt', {}, name),
        h('dd', {}, `${snap.drawers.unlocked[i] ? 'unlocked' : 'locked'}, ` +
          `${snap.drawers.open[i] ? 'open' : 'closed'}`),
      ])));
}

function dashboardView() {
  const bedSelect = h('select', { 'aria-label': 'Bed' },
    beds.map((bed) => h('option', { value: bed }, `Bed ${bed}`)));
  const send = h('button', { class: 'btn accept', type: 'button' }, 'Send robot');
  send.addEventListener('click', async () => {
    send.disabled = true;
    try {
      const result = await api('POST', '/api/visits', { bed_id: bedSelect.value });
      toast(`Robot sent to bed ${bedSelect.value}: ${result.message}`);
    } catch (err) {
      toast(err.message, true);
    } finally {
      send.disabled = false;
    }
  });
  const status = h('div', { class: 'card' });
  const root = h('div', {},
    h('div', { class: 'card' },
      h('h2', {}, 'Send the robot to a bed'),
      h('div', { class: 'row' }, bedSelect, send)),
    status);
  const refresh = () => renderStatus(status);
  refresh();
  return { root, refresh };
}

VIEWS.dashboard = dashboardView;

// ---------------------------------------------------------------------------
// Router and start-up
// ---------------------------------------------------------------------------

function show(name) {
  const viewName = VIEWS[name] ? name : 'dashboard';
  for (const link of document.querySelectorAll('nav a')) {
    link.setAttribute('aria-current', link.dataset.view === viewName ? 'page' : 'false');
  }
  currentView = VIEWS[viewName]();
  document.getElementById('view').replaceChildren(currentView.root);
}

async function init() {
  document.getElementById('enable-alerts').addEventListener('click', enableAlerts);
  window.addEventListener('hashchange', () => show(location.hash.slice(1)));
  try {
    beds = (await api('GET', '/api/beds')).beds;
  } catch (err) {
    toast(`Could not load the bed list: ${err.message}`, true);
  }
  show(location.hash.slice(1));
  connect();
}

init();
```

- [ ] **Step 2: Write the dev server**

`tools/app_dev_server.py`:

```python
#!/usr/bin/env python3
"""Run the IsoCare nurse page with no ROS: a fake robot plays one visit when the page asks.

The fake robot walks through the same states as mission_manager (GO_TO_BED, IDENTIFY, MEASURE,
DECIDE, WAIT_APPROVAL, DISPENSE, RETURN, IDLE) and talks to the same AppCore the real node uses,
so the page, the approval overlay, the alerts and the visit log can be tried on any machine.

Usage (needs fastapi and uvicorn; the database is a throw-away file):
    python3 tools/app_dev_server.py                     (then open http://localhost:8080/)
    python3 tools/app_dev_server.py --scan-fail         (every scan fails: alert flow)
    python3 tools/app_dev_server.py --step 1 --port 8090 --db /tmp/dev.db
    python3 tools/app_dev_server.py --host 0.0.0.0     (open it from a phone on the same Wi-Fi)
"""

import argparse
from pathlib import Path
import sys
import threading
import time

import uvicorn

try:
    from isocare_app import app_core, web
except ImportError:  # running from the repo without sourcing the workspace
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'isocare_app'))
    from isocare_app import app_core, web

STATIC_DIR = Path(__file__).resolve().parents[1] / 'src' / 'isocare_app' / 'static'
APPROVAL_WAIT_S = 600.0


class FakeRobot:
    """Plays mission_manager's side of one visit against an AppCore."""

    def __init__(self, core, step_s, scan_fails):
        """Remember the core, how long each step takes and whether the QR scan always fails."""
        self.core = core
        self.step_s = step_s
        self.scan_fails = scan_fails
        self._busy = threading.Lock()
        self._bed = ''

    def start_visit(self, bed_id):
        """Start a visit like /mission/start does: return (accepted, message)."""
        if not self._busy.acquire(blocking=False):
            return False, f'busy: state is {self.core.mission_state}'
        self._bed = bed_id
        threading.Thread(target=self._visit, daemon=True).start()
        return True, 'state is GO_TO_BED'

    def _state(self, state):
        """Publish a mission state and let it last one step."""
        self.core.set_mission_state(state, time.time())
        time.sleep(self.step_s)

    def _visit(self):
        """Run one visit: happy path, a failed scan, or a declined approval."""
        try:
            self._state('GO_TO_BED')
            if self.scan_fails:
                return self._alert('patient not identified: no QR in view')
            self._state('IDENTIFY')
            self._state('MEASURE')
            self._state('DECIDE')
            patient = {'A': 'P001', 'B': 'P002'}.get(self._bed, 'P404')
            self.core.set_mission_state('WAIT_APPROVAL', time.time())
            pending = self.core.request_approval(patient, self._bed, 1, 'qr',
                                                 'HR 72, SpO2 98, 38.6 C', time.time())
            if not pending.wait(APPROVAL_WAIT_S) or not pending.result.get('approved'):
                self.core.cancel_approval(pending, time.time())
                return self._alert('not approved: declined')
            self._state('DISPENSE')
            self.core.set_drawer_status([True] * 4, [False, True, False, False], time.time())
            time.sleep(self.step_s)
            self.core.set_drawer_status([False] * 4, [False] * 4, time.time())
            self._state('RETURN')
            self.core.set_mission_state('IDLE', time.time())
        finally:
            self._busy.release()

    def _alert(self, reason):
        """ALERT, wait for a nurse, go home, IDLE (the same road as mission_core)."""
        self.core.set_mission_state('ALERT', time.time())
        pending = self.core.request_alert(self._bed, reason, time.time())
        pending.wait(APPROVAL_WAIT_S)
        self._state('GOING_HOME')
        self.core.set_mission_state('IDLE', time.time())


def seed(core):
    """Add two demo patients and name the drawers."""
    now = time.time()
    core.add_patient('P001', 'Sara Ali', now, age=34, phone='0100 000 0001',
                     allergies='penicillin', bed_id='A')
    core.add_patient('P002', 'Omar Nabil', now, age=61, phone='0100 000 0002',
                     allergies='', bed_id='B')
    core.set_drawer_label(0, 'ibuprofen')
    core.set_drawer_label(1, 'paracetamol')
    core.set_drawer_label(2, 'antihistamine')


def main():
    """Seed the database, start the fake robot and serve the page."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--host', default='127.0.0.1', help='0.0.0.0 to open it from a phone')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--db', default=':memory:', help='SQLite file (default: in memory)')
    parser.add_argument('--step', type=float, default=2.0, help='seconds per mission state')
    parser.add_argument('--scan-fail', action='store_true', help='every QR scan fails')
    args = parser.parse_args()
    core = app_core.AppCore(args.db, time.time())
    if not core.list_patients():
        seed(core)
    robot = FakeRobot(core, args.step, args.scan_fail)
    app = web.create_app(core, robot.start_visit, ['A', 'B'], static_dir=STATIC_DIR)
    print(f'IsoCare dev page on http://{args.host}:{args.port}/  (fake robot, beds A and B)')
    uvicorn.run(app, host=args.host, port=args.port, log_level='warning')


if __name__ == '__main__':
    main()
```

- [ ] **Step 3: Check the syntax**

```bash
node --check src/isocare_app/static/app.js && python -m flake8 --max-line-length=99 tools/app_dev_server.py && echo OK
```

Expected: `OK`.

- [ ] **Step 4: Try the happy path in a browser**

```bash
python tools/app_dev_server.py --step 1
```

Open `http://127.0.0.1:8080/` (the built-in browser pane works). Expected, in order:

1. The header shows a green pill `Idle at the dock`; the Dashboard card has a bed selector and `Send robot`; the Robot card shows `Idle at the dock`, `none in progress`.
2. Tap `Enable alerts` (it becomes `Alerts on`; you hear one beep).
3. Pick Bed A and press `Send robot`: a toast `Robot sent to bed A: state is GO_TO_BED`; the pill cycles `Driving to the bed`, `Scanning the wristband`, `Starting the sensors`, `Measuring the vitals`, `Waiting for your approval` (about one second each).
4. A full-screen overlay `Bed A: approve dispensing?` appears with a green `Wristband scanned by the robot.`, patient `Sara Ali (P001)`, allergies `penicillin`, medicine `paracetamol (drawer 1)`, readings `HR 72, SpO2 98, 38.6 C`, a beep every two seconds, and the tab title starts with `(1)`.
5. Press `Accept`: the overlay closes, the title loses the `(1)`, the pill goes `Dispensing`, drawer 1 shows `unlocked, open` for a moment, then `Driving back to the dock`, then `Idle at the dock`.
6. Send Bed A again and press `Deny` (type a reason first): the overlay closes and a second overlay `Alert: bed A` appears with `not approved: declined`; `Acknowledge` closes it and the pill returns to `Idle at the dock`.
7. Send Bed A twice quickly: the second send shows a red toast `busy: state is ...`.

Stop the server (Ctrl-C), then run the failed-scan flow:

```bash
python tools/app_dev_server.py --step 1 --scan-fail
```

Send Bed A. Expected: after `Driving to the bed` an overlay `Alert: bed A` appears with `patient not identified: no QR in view` and the line `Go to the bed and identify the patient. Afterwards open the Log and attach this visit to the patient.`; `Acknowledge` closes it, the pill shows `Going home`, then `Idle at the dock`.

- [ ] **Step 5: Commit**

```bash
git add src/isocare_app/static tools/app_dev_server.py
git commit -m "Add the nurse page shell, dashboard, alert overlay and a ROS-free dev server"
```

---

### Task 6: Patients, Log and Drawers screens

**Files:**
- Create: `src/isocare_app/static/views.js`
- Modify: `src/isocare_app/static/index.html` (navigation links and one script tag)

**Interfaces:**
- Consumes: from `app.js` (Task 5): `h`, `setChildren`, `api`, `toast`, `fmtTime`, `snap`, `beds`, `VIEWS`. From the API (Task 2): `/api/patients`, `/api/visits`, `/api/drawer-labels`.
- Produces: `VIEWS.patients`, `VIEWS.log`, `VIEWS.drawers`.

- [ ] **Step 1: Write the screens**

`src/isocare_app/static/views.js`:

```javascript
'use strict';

// IsoCare nurse page, part 2: the Patients, Log and Drawers screens.
// Uses h, api, toast, fmtTime, beds, snap and VIEWS from app.js.

const OUTCOME_TAG = { completed: 'ok', alerted: 'warn', failed: 'bad', interrupted: 'bad' };

function toLocalInput(sec) {
  const date = new Date(sec * 1000);
  date.setMinutes(date.getMinutes() - date.getTimezoneOffset());
  return date.toISOString().slice(0, 16);
}

const fromLocalInput = (text) => (text ? new Date(text).getTime() / 1000 : null);

function field(label, input) {
  return h('div', {}, h('label', {}, label), input);
}

/** Run a save, show the result, and reload on success. */
async function saving(button, work, doneMessage, onDone) {
  button.disabled = true;
  try {
    await work();
    toast(doneMessage);
    if (onDone) await onDone();
  } catch (err) {
    toast(err.message, true);
  } finally {
    button.disabled = false;
  }
}

// ---------------------------------------------------------------------------
// Patients
// ---------------------------------------------------------------------------

function patientForm(patient, onSaved) {
  const editing = patient !== null;
  const id = h('input', { type: 'text', value: editing ? patient.id : '', disabled: editing,
    autocomplete: 'off', placeholder: 'for example P001' });
  const name = h('input', { type: 'text', value: editing ? patient.name : '' });
  const age = h('input', { type: 'number', min: '0', value: editing && patient.age !== null ? patient.age : '' });
  const phone = h('input', { type: 'tel', value: editing ? patient.phone : '' });
  const allergies = h('input', { type: 'text', value: editing ? patient.allergies : '',
    placeholder: 'for example penicillin, aspirin' });
  const bed = h('select', { value: editing ? patient.bed_id : '' },
    h('option', { value: '' }, '(no bed)'),
    beds.map((b) => h('option', { value: b }, `Bed ${b}`)));
  const admitted = h('input', { type: 'datetime-local',
    value: editing ? toLocalInput(patient.admitted_at) : '' });
  const save = h('button', { class: 'btn accept', type: 'button' },
    editing ? 'Save changes' : 'Register patient');
  save.addEventListener('click', () => saving(save, async () => {
    const body = {
      name: name.value, age: age.value === '' ? null : Number(age.value),
      phone: phone.value, allergies: allergies.value, bed_id: bed.value,
      admitted_at: fromLocalInput(admitted.value),
    };
    if (editing) {
      if (body.age === null) delete body.age;
      if (body.admitted_at === null) delete body.admitted_at;
      await api('PUT', `/api/patients/${encodeURIComponent(patient.id)}`, body);
    } else {
      await api('POST', '/api/patients', { id: id.value, ...body });
    }
  }, editing ? 'Patient saved' : 'Patient registered', onSaved));
  return h('div', { class: 'card' },
    h('h2', {}, editing ? `Edit ${patient.name}` : 'Register a patient'),
    !editing && h('p', { class: 'muted' },
      'The wristband QR code must contain exactly this id and nothing else.'),
    field('Patient id', id), field('Name', name), field('Age', age), field('Phone', phone),
    field('Allergies', allergies), field('Bed', bed),
    field('Admitted (leave empty for now)', admitted),
    h('div', { class: 'row' }, save));
}

function patientsView() {
  const root = h('div', {});
  let editingId = null;
  async function load() {
    let patients = [];
    try {
      patients = await api('GET', '/api/patients');
    } catch (err) {
      toast(err.message, true);
    }
    const editing = patients.find((p) => p.id === editingId) || null;
    setChildren(
      root,
      patientForm(editing, async () => { editingId = null; await load(); }),
      editing && h('div', { class: 'row' },
        h('button', { class: 'btn', type: 'button',
          onclick: () => { editingId = null; load(); } }, 'Cancel editing')),
      h('h2', {}, `Patients (${patients.length})`),
      patients.map((p) => h('div', { class: 'card' },
        h('div', { class: 'visit-head' },
          h('strong', {}, `${p.name} (${p.id})`),
          h('button', { class: 'btn small', type: 'button',
            onclick: () => { editingId = p.id; load(); window.scrollTo(0, 0); } }, 'Edit')),
        h('dl', { class: 'facts' },
          h('dt', {}, 'Age'), h('dd', {}, p.age === null ? '—' : p.age),
          h('dt', {}, 'Phone'), h('dd', {}, p.phone || '—'),
          h('dt', {}, 'Allergies'), h('dd', {}, p.allergies || 'none recorded'),
          h('dt', {}, 'Bed'), h('dd', {}, p.bed_id || '—'),
          h('dt', {}, 'Admitted'), h('dd', {}, fmtTime(p.admitted_at))))));
  }
  load();
  return { root };
}

// ---------------------------------------------------------------------------
// Visit log
// ---------------------------------------------------------------------------

function visitCard(visit, patients) {
  const complaint = h('textarea', { 'aria-label': 'Complaint', value: visit.complaint });
  const diagnosis = h('textarea', { 'aria-label': 'Doctor diagnosis', value: visit.diagnosis });
  const attach = visit.patient_id ? null : h('select', { 'aria-label': 'Attach to patient' },
    h('option', { value: '' }, '(attach to a patient…)'),
    patients.map((p) => h('option', { value: p.id }, `${p.name} (${p.id})`)));
  const save = h('button', { class: 'btn', type: 'button' }, 'Save notes');
  save.addEventListener('click', () => saving(save, async () => {
    const body = { complaint: complaint.value, diagnosis: diagnosis.value };
    if (attach && attach.value) body.patient_id = attach.value;
    await api('PUT', `/api/visits/${visit.id}`, body);
  }, 'Notes saved'));
  const who = visit.patient_id
    ? `${visit.patient_name || 'unknown patient'} (${visit.patient_id})` : 'patient not identified';
  return h('div', { class: 'card' },
    h('div', { class: 'visit-head' },
      h('strong', {}, `Bed ${visit.bed_id || '?'} · ${who}`),
      h('span', { class: `tag ${visit.ended_at ? (OUTCOME_TAG[visit.end_state] || '') : 'warn'}` },
        visit.ended_at ? visit.end_state : 'in progress')),
    h('p', { class: 'muted' }, fmtTime(visit.started_at)),
    h('h3', {}, 'Robot data (read only)'),
    h('dl', { class: 'facts' },
      h('dt', {}, 'Identified by'), h('dd', {}, visit.identity_source || '—'),
      h('dt', {}, 'Readings'), h('dd', {}, visit.vitals_summary || '—'),
      h('dt', {}, 'Medicine'), h('dd', {}, visit.medicine || '—'),
      h('dt', {}, 'Approval'), h('dd', {}, visit.approval
        ? `${visit.approval}${visit.approval_reason ? `: ${visit.approval_reason}` : ''}` : '—'),
      h('dt', {}, 'Dispensed'), h('dd', {}, visit.dispensed ? 'yes' : 'no'),
      h('dt', {}, 'Problem'), h('dd', {}, visit.reason || '—')),
    h('h3', {}, 'Nurse notes'),
    attach && field('Patient', attach),
    field('Complaint', complaint),
    field('Doctor diagnosis', diagnosis),
    h('div', { class: 'row' }, save));
}

function logView() {
  const root = h('div', {});
  let filter = '';
  let lastKey = '';
  async function load() {
    let patients = [];
    let visits = [];
    try {
      patients = await api('GET', '/api/patients');
      const query = filter ? `?patient_id=${encodeURIComponent(filter)}&limit=50` : '?limit=50';
      visits = await api('GET', `/api/visits${query}`);
    } catch (err) {
      toast(err.message, true);
    }
    const picker = h('select', { 'aria-label': 'Show visits of', value: filter,
      onchange: (event) => { filter = event.target.value; load(); } },
    h('option', { value: '' }, 'All patients'),
    patients.map((p) => h('option', { value: p.id }, `${p.name} (${p.id})`)));
    setChildren(
      root,
      h('div', { class: 'card' }, field('Show visits of', picker)),
      visits.length ? visits.map((v) => visitCard(v, patients))
        : h('p', { class: 'muted' }, 'No visits yet.'));
  }
  const refresh = () => {
    // Reload when the robot starts or ends a visit, but never while the nurse is typing.
    const key = snap ? `${snap.mission_state}:${snap.visit ? snap.visit.id : ''}` : '';
    if (key === lastKey || root.contains(document.activeElement)) return;
    lastKey = key;
    load();
  };
  load();
  return { root, refresh };
}

// ---------------------------------------------------------------------------
// Drawer labels
// ---------------------------------------------------------------------------

function drawersView() {
  const root = h('div', {});
  async function load() {
    let labels = [];
    try {
      labels = await api('GET', '/api/drawer-labels');
    } catch (err) {
      toast(err.message, true);
    }
    setChildren(
      root,
      h('div', { class: 'card' },
        h('h2', {}, 'What is in each drawer?'),
        h('p', { class: 'muted' },
          'Type the medicine you loaded. The visit log uses these names.'),
        labels.map((drawer) => {
          const medicine = h('input', { type: 'text', value: drawer.medicine,
            'aria-label': `Medicine in drawer ${drawer.drawer_id}` });
          const save = h('button', { class: 'btn', type: 'button' }, 'Save');
          save.addEventListener('click', () => saving(save, () => api(
            'PUT', `/api/drawer-labels/${drawer.drawer_id}`, { medicine: medicine.value }),
          `Drawer ${drawer.drawer_id} saved`));
          return h('div', {}, h('label', {}, `Drawer ${drawer.drawer_id}`),
            h('div', { class: 'row' }, medicine, save));
        })));
  }
  load();
  return { root };
}

VIEWS.patients = patientsView;
VIEWS.log = logView;
VIEWS.drawers = drawersView;
```

- [ ] **Step 2: Add the navigation links and the script**

In `src/isocare_app/static/index.html`, replace

```html
    <a href="#dashboard" data-view="dashboard">Dashboard</a>
  </nav>
```

with

```html
    <a href="#dashboard" data-view="dashboard">Dashboard</a>
    <a href="#patients" data-view="patients">Patients</a>
    <a href="#log" data-view="log">Log</a>
    <a href="#drawers" data-view="drawers">Drawers</a>
  </nav>
```

and replace

```html
  <script src="app.js"></script>
```

with

```html
  <script src="app.js"></script>
  <script src="views.js"></script>
```

- [ ] **Step 3: Check the syntax**

```bash
node --check src/isocare_app/static/views.js && echo OK
```

Expected: `OK`.

- [ ] **Step 4: Try it in a browser**

```bash
python tools/app_dev_server.py --step 1
```

Open `http://127.0.0.1:8080/`. Expected:

1. **Patients:** the list shows `Sara Ali (P001)` and `Omar Nabil (P002)`. Register id `P003`, name `Test Patient`, age `50`, bed `Bed B`: toast `Patient registered`, the list now has three. Registering `P003` again gives a red toast `patient P003 already exists`. Leaving the name empty gives `name is required`. `Edit` on a patient fills the form (the id field is greyed out), change the phone, `Save changes` gives `Patient saved`.
2. **Dashboard then Log:** send Bed A, `Accept`, wait for `Idle at the dock`. Open **Log**: the newest card reads `Bed A · Sara Ali (P001)`, tag `completed`, robot data `Identified by qr`, `Readings HR 72, SpO2 98, 38.6 C`, `Medicine paracetamol`, `Approval approved`, `Dispensed yes`. Type a complaint and a diagnosis, `Save notes` gives `Notes saved`. Reload the page (F5) and open Log again: both notes are still there. Choosing a patient in the filter shows only that patient's visits.
3. **Drawers:** type `aspirin` for drawer 1, `Save` gives `Drawer 1 saved`. Send Bed A again: the approval overlay says `aspirin (drawer 1)`.
4. **Failed scan:** restart with `--scan-fail`, send Bed A, `Acknowledge`. In **Log** the newest visit reads `Bed A · patient not identified`, tag `alerted`, `Problem patient not identified: no QR in view`. Choose `Sara Ali (P001)` in the `Patient` selector, type a complaint, `Save notes`: the visit now shows under Sara Ali (reload the Log to see the new heading).
5. Resize the window to a phone width (375 px): nothing scrolls sideways, the tabs scroll horizontally, buttons stay easy to hit.

- [ ] **Step 5: Commit**

```bash
git add src/isocare_app/static
git commit -m "Add the Patients, Log and Drawers screens"
```

---

### Task 7: Documentation, spec corrections, and the end-to-end run

**Files:**
- Create: `Docs/APP_SETUP.md`
- Modify: `idea_ISOCARE.MD` (six exact-text edits)
- Modify: `CLAUDE.md` (two exact-text edits)

**Interfaces:**
- Consumes: everything above.
- Produces: written setup and run instructions; a spec that matches what was built.

- [ ] **Step 1: Write `Docs/APP_SETUP.md`**

The file content is everything between the two four-backtick fences below (it contains ordinary triple-backtick blocks itself).

````markdown
# Nurse app: setup and first run

The `isocare_app` package serves the nurse's web page from the robot computer: send the robot
to a bed, approve or deny dispensing, get alerts, register patients, keep the visit log.
Design: `idea_ISOCARE.MD`. Build plan: `Docs/superpowers/plans/2026-11-20-isocare-nurse-app.md`.

## Install

```
sudo apt install python3-fastapi python3-uvicorn python3-websockets python3-httpx python3-pytest
cd ~/isocare_ws
colcon build --symlink-install --packages-select isocare_app 2>&1 | head -20   # read the top for "Failed to parse"
source install/setup.bash
ros2 pkg executables isocare_app        # must list app_bridge
```

## Run it with the robot side

```
ros2 launch isocare_bringup robot.launch.py use_app:=true
```

The page is at `http://<laptop address>:8080/`. Set another port or bed list with
`ros2 run isocare_app app_bridge --ros-args -p port:=8081 -p "beds:=['A','B']"`. The bed ids
must match the marker names in `src/isocare_bringup/config/markers.yaml`.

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
4. On the phone open `http://<address>:8080/` and tap **Enable alerts** once (browsers only allow
   sound and vibration after a tap). Keep the page open and the screen on.

Known browser limits: vibration works in Chrome on Android only (iPhone Safari has no vibrate
function). The "keep the screen awake" request needs https or localhost, so on plain http the
nurse has to keep the screen on herself (set the phone's screen timeout to the longest value).

## Data

The database is the file `~/isocare_app.db` (change it with `-p db_path:=/path/file.db`). To back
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
```

A fake robot walks through a visit when you press Send robot. The data is lost when it stops.

## Tests

```
cd src/isocare_app && python3 -m pytest test/test_app_core.py test/test_web.py -q
colcon test --packages-select isocare_app     # adds the flake8 and pep257 checks
```

## What the log can and cannot hold

- The readings are stored as the text the decision engine sends ("HR 72, SpO2 98, 38.6 C"), not
  as numbers, and only for visits that reached an approval request. A hold or an unreliable
  reading shows up in the visit's `Problem` line.
- There is no login. Anyone on the network who knows the address can open the page.
- If the wristband scan fails the visit ends: the robot alerts the nurse, waits for her to
  acknowledge, and goes home. She identifies the patient and attaches the visit in the Log.
````

- [ ] **Step 2: Correct the spec**

Six exact-text replacements in `idea_ISOCARE.MD`. Each pair is the text to find, then the text to put in its place.

1. Find:

````text
Not final until the team has read it.
````

   Replace with:

````text
Not final until the team has read it. The build plan is in `Docs/superpowers/plans/2026-11-20-isocare-nurse-app.md`.
````

2. Find:

````text
`outcome` (dispense, hold or unreliable)
````

   Replace with:

````text
`outcome` (`dispense` when an approval was requested, otherwise empty: a hold or an unreliable reading shows up only in `reason`)
````

3. Find:

````text
`approval` (approved, denied, timeout or none)
````

   Replace with:

````text
`approval` (approved, denied, cancelled or none)
````

4. Find:

````text
the visit logs `approval = timeout`.
````

   Replace with:

````text
the visit logs `approval = cancelled` (the manager also cancels when a visit is aborted).
````

5. Find the whole bullet:

````text
- Database write fails: the action result still goes back first (the safety flow comes first). The dashboard shows the error and the visit is marked "not logged".
````

   Replace with:

````text
- Database write fails: an approval request is answered `approved = false` with the error as the reason (nothing is dispensed), and an alert is answered `acknowledged = false`, which `mission_manager` already treats as "alert not delivered". The error is written to the node log.
````

6. Find:

````text
the other shows "already answered".
````

   Replace with:

````text
the other shows "already answered". Vibration works in Chrome on Android only, and the screen-awake request needs https or localhost, so on plain http the nurse keeps her screen on herself.
````

- [ ] **Step 3: Update `CLAUDE.md`**

Two exact-text replacements. Find:

````text
`isocare_decision`, `isocare_bringup` (launch + `markers.yaml`).
````

Replace with:

````text
`isocare_decision`, `isocare_app` (nurse web page + visit log; `app_core.py` and `web.py` run without ROS), `isocare_bringup` (launch + `markers.yaml`).
````

Find:

````text
python3 -m pytest src/isocare_mission/test/test_mission_core.py -k <name> # one test
````

Replace with:

````text
python3 -m pytest src/isocare_mission/test/test_mission_core.py -k <name> # one test
cd src/isocare_app && python3 -m pytest test/test_app_core.py test/test_web.py  # nurse app, needs fastapi + httpx
python3 tools/app_dev_server.py                # nurse page with a fake robot, no ROS (see Docs/APP_SETUP.md)
````

- [ ] **Step 4: Full run with a phone**

On the Ubuntu machine, repeat Task 4 Step 5 with `use_app:=true`, but this time operate everything from the nurse's phone (open the page as described in `Docs/APP_SETUP.md`):

1. Register `P001` on the Patients screen; set drawer 1 to the medicine you will use.
2. Tap `Enable alerts`, pick Bed A, send. The alert/approval overlay must appear on the phone with sound (and vibration on Android), identity banner `The robot did NOT identify this patient...` (launch uses `identify_mode: nurse`), then `Accept`.
3. Wait for IDLE. In **Log** the visit shows `Identified by nurse`, the medicine name, `Approval approved`, `Dispensed yes`, `completed`. Add a complaint and a diagnosis.
4. Repeat with the phone's screen locked for ten seconds mid-visit and note whether the overlay is there when it wakes (it should be: pending requests are replayed from the server).
5. Failed scan: temporarily start the robot with the QR path (`identify_mode: qr` in the launch file and the `demo_stubs` option `-p fail:="['identify']"`) and confirm the alert overlay and the Log flow from Task 6. Put the launch file value back afterwards.

Expected: every item matches. Write down anything that does not, with the exact output, instead of working around it.

- [ ] **Step 5: Commit**

```bash
git add Docs/APP_SETUP.md idea_ISOCARE.MD CLAUDE.md
git commit -m "Document the nurse app and bring the spec in line with the build"
```

---

## Self-review

**Spec coverage** (spec = `idea_ISOCARE.MD`):

| Spec requirement | Task |
| --- | --- |
| 3.1 (1) Nurse sends the robot to a bed | Task 2 (`POST /api/visits`), Task 4 (service call), Task 5 (dashboard form) |
| 3.1 (2) Results, approval, accept or deny | Task 1 (`request_approval`/`answer_approval`), Task 4 (action server), Task 5 (overlay) |
| 3.1 (3) QR by the robot; a failed scan alerts the nurse's phone | Task 1 (alert + visit), Task 5 (alert overlay with the not-identified hint), Task 6 (attach the visit to a patient), Task 7 (documented; the QR content rule) |
| 3.1 (4) Log: admission, medicine, complaint, diagnosis, id/name/age/phone, two sources | Task 1 (tables, `update_visit`), Task 6 (Patients, Log) |
| 3.2 Web page, nurse only, registration, per-visit records, alert on the page with sound and vibration, app only records, one node + FastAPI | Tasks 1 to 6 |
| 4.1 Interfaces (`/mission/start`, `/nurse/approval`, `/nurse/alert`, latched topics) | Task 4 |
| 4.3 Failed scan flow | Tasks 5, 6 |
| 5 Architecture (`app_core.py`, `web.py`, `app_bridge.py`, `static/`) | Tasks 1 to 6 |
| 6 Database (patients, visits, alerts, drawer_labels, robot never overwrites nurse columns) | Task 1 |
| 7 Screens (dashboard, overlay, patients, log with drawer labels) | Tasks 5, 6 |
| 8 Failure handling (timeout/cancel, replay on reconnect, first answer wins, busy robot, unknown QR id) | Task 1 (first answer, cancel), Task 2 (409 busy), Task 4 (error results), Task 5 (unknown id shown in overlay), Task 7 (replay check) |
| 8 Testing (pytest core, API test client, stub run) | Tasks 1 to 4 |
| 9 Scope: PIN, CSV export, send-home or E-stop button, numeric vitals, push | Deliberately **not** in this plan (after the freeze) |

**Placeholder scan:** none. Every code step shows the whole file or the exact text to replace. The only values a human must supply later are the `license` (marked `TODO`, as in the other packages of this repo) and the maintainer email, which is the placeholder `isocare@example.com` in `package.xml` and `setup.py`.

**Type consistency:** `AppCore` method names and signatures in Task 1's Interfaces block are the ones `web.py` (Task 2), `app_bridge.py` (Task 4) and `app_dev_server.py` (Task 5) call. `Pending.result` keys are `approved`/`reason` (approval), `acknowledged` (alert) and `cancelled` (both), and `app_bridge.py` reads exactly those. Snapshot keys used by `app.js` (`mission_state`, `esp`, `drawers.unlocked/open`, `visit`, `approvals[].patient`, `alerts[]`) match `AppCore.snapshot()`. Shared JavaScript names produced in Task 5 are the ones `views.js` uses.

**Known risks:** (1) `web.py`, `app_bridge.py` and the dev server have not been run (see the table at the top). (2) `visits.dispensed` is set when the approved drawer's limit switch is seen open in DISPENSE or RETURN; if the drawer then never closes, `mission_manager` raises an alert and the visit is `alerted` with `dispensed = 1`, which is the truthful combination. (3) The vitals of a held visit are not logged because the manager does not pass them to the app. (4) A hand-made approval or alert goal sent while the robot is IDLE leaves a visit open until `app_bridge` restarts (real goals always come inside a visit). (5) The change to `robot.launch.py` is the one edit outside the new package and needs a word with Ibrahim.
