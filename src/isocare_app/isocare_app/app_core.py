"""ROS-free core of the app_bridge node: the database, the visit log and the waiting requests.

Everything the nurse page needs lives here: patients, the drawer labels, one row per robot visit
(filled by the robot and edited by the nurse), alerts, and the approvals and alerts that are
waiting for the nurse. The core never touches ROS and never reads a clock: the caller passes
`now` (epoch seconds) in, so tests can run a whole visit in simulated time.

Threads: the ROS executor and the web server both call in, so every public method takes one
re-entrant lock. A waiting request is a `Pending` object: the action server waits on it, the web
server resolves it, and the first answer wins.
"""

import math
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

MAX_AGE = 150
MAX_ADMITTED_AT = 4102444800.0          # 1 January 2100: anything later is a typing mistake
MAX_VISITS = 1000                       # most visits one request may ask for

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


class ConflictError(ValueError):
    """The change clashes with what is already stored (a visit that already has a patient)."""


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
        # Approval ids must never repeat across node restarts: a phone that slept through a
        # relaunch would otherwise show an old request under the id of a new one.
        self._approval_seq = int(now * 1000)
        for drawer_id in range(DRAWER_COUNT):
            self._run('INSERT OR IGNORE INTO drawer_labels (drawer_id, medicine) VALUES (?, ?)',
                      (drawer_id, ''))
        self._run('UPDATE visits SET ended_at = ?, end_state = ? WHERE ended_at IS NULL',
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
        if admitted_at is not None:
            admitted_at = self._check_admitted_at(admitted_at)
        with self._lock:
            if self.get_patient(patient_id) is not None:
                raise DuplicateError(f'patient {patient_id} already exists')
            self._run('INSERT INTO patients (id, name, age, phone, allergies, bed_id, '
                      'admitted_at, created_at, updated_at) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)',
                      (patient_id, name, age, str(phone).strip(), str(allergies).strip(),
                       str(bed_id).strip(), now if admitted_at is None else admitted_at,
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
                    value = self._check_admitted_at(value)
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
        """Return the age as an int from 0 to 150 (or None for no age); refuse anything else."""
        if age is None or (isinstance(age, str) and not age.strip()):
            return None
        message = f'age must be a whole number from 0 to {MAX_AGE}'
        if isinstance(age, bool):
            raise ValueError(message)
        if isinstance(age, float):
            if not age.is_integer():
                raise ValueError(message)
            age = int(age)
        try:
            age = int(age.strip()) if isinstance(age, str) else int(age)
        except (TypeError, ValueError, OverflowError) as error:
            raise ValueError(message) from error
        if not 0 <= age <= MAX_AGE:
            raise ValueError(message)
        return age

    @staticmethod
    def _check_admitted_at(value):
        """Return the admission time as a float (epoch seconds); refuse inf, NaN and nonsense."""
        message = 'admitted_at must be a time in epoch seconds, after 1970 and before 2100'
        if isinstance(value, bool):
            raise ValueError(message)
        try:
            value = float(value)
        except (TypeError, ValueError, OverflowError) as error:
            raise ValueError(message) from error
        if not math.isfinite(value) or not 0 < value < MAX_ADMITTED_AT:
            raise ValueError(message)
        return value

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
            self._run('UPDATE visits SET patient_id = ?, identity_source = ?, '
                      "vitals_summary = ?, outcome = 'dispense', drawer_id = ?, medicine = ? "
                      'WHERE id = ?',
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
        """Let the nurse save complaint and diagnosis, and name the patient of an unnamed visit.

        A patient can be attached only to a visit that has none (the robot could not identify
        anyone). If the visit already has a patient, the robot identified them and attaching a
        different one raises ConflictError; sending the same id again changes nothing. The
        robot's other columns are never touched here.
        """
        with self._lock:
            visit = self._one('SELECT id, patient_id FROM visits WHERE id = ?', (int(visit_id),))
            if visit is None:
                raise NotFoundError(f'no visit {visit_id}')
            changes = {}
            if complaint is not None:
                changes['complaint'] = str(complaint).strip()
            if diagnosis is not None:
                changes['diagnosis'] = str(diagnosis).strip()
            if patient_id:
                patient_id = str(patient_id).strip()
                current = visit['patient_id']
                if current and current != patient_id:
                    raise ConflictError('this visit already has a patient')
                if not current:
                    if self.get_patient(patient_id) is None:
                        raise NotFoundError(f'no patient {patient_id}')
                    changes['patient_id'] = patient_id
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
        params.append(max(1, min(int(limit), MAX_VISITS)))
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
