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
