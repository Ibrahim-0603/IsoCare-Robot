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


BAD_ADMITTED = [float('inf'), float('-inf'), float('nan'), 1e999, 0, -5, 4102444800.0, 10 ** 400,
                'abc', True]
BAD_AGES = [10 ** 30, -1, 151, 3.7, 'abc', '3.7', True, float('inf')]


def short_id(value):
    """Return a short test id for a bad value (10 ** 400 would print 400 digits)."""
    return repr(value)[:20]


@pytest.mark.parametrize('admitted_at', BAD_ADMITTED, ids=short_id)
def test_add_patient_rejects_a_bad_admission_time_and_stores_nothing(core, admitted_at):
    """An infinite, NaN, huge or non-numeric admission time never reaches the database."""
    with pytest.raises(ValueError):
        core.add_patient('P001', 'Sara', 1.0, admitted_at=admitted_at)
    assert core.list_patients() == []


@pytest.mark.parametrize('age', BAD_AGES, ids=short_id)
def test_add_patient_rejects_a_bad_age_and_stores_nothing(core, age):
    """Only a whole number from 0 to 150 is an age."""
    with pytest.raises(ValueError):
        core.add_patient('P001', 'Sara', 1.0, age=age)
    assert core.list_patients() == []


@pytest.mark.parametrize('admitted_at', BAD_ADMITTED, ids=short_id)
def test_update_patient_rejects_a_bad_admission_time_and_changes_nothing(core, admitted_at):
    """The same checks run before the UPDATE; the row stays as it was."""
    before = with_patient(core, admitted_at=50)
    with pytest.raises(ValueError):
        core.update_patient('P001', 2.0, name='Changed', admitted_at=admitted_at)
    assert core.get_patient('P001') == before


@pytest.mark.parametrize('age', BAD_AGES, ids=short_id)
def test_update_patient_rejects_a_bad_age_and_changes_nothing(core, age):
    """A bad age in an update refuses the whole update."""
    before = with_patient(core, age=30)
    with pytest.raises(ValueError):
        core.update_patient('P001', 2.0, name='Changed', age=age)
    assert core.get_patient('P001') == before


def test_age_and_admission_limits_are_inclusive_of_sane_values(core):
    """0 and 150 are ages; a whole-number string or float is accepted; the page can still list."""
    assert with_patient(core, 'P001', age=0)['age'] == 0
    assert with_patient(core, 'P002', age=150)['age'] == 150
    assert with_patient(core, 'P003', age='34')['age'] == 34
    assert with_patient(core, 'P004', age=34.0)['age'] == 34
    assert with_patient(core, 'P005', admitted_at=4102444799)['admitted_at'] == 4102444799.0
    json.dumps(core.list_patients())


def test_list_visits_clamps_the_limit(core):
    """A huge, zero or negative limit is clamped to 1..1000 instead of failing."""
    for start in (1.0, 2.0, 3.0):
        core.set_mission_state('GO_TO_BED', start)
        core.set_mission_state('IDLE', start + 0.5)
    assert len(core.list_visits(limit=10 ** 30)) == 3
    assert len(core.list_visits(limit=0)) == 1
    assert len(core.list_visits(limit=-7)) == 1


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


def test_approval_ids_differ_between_restarts():
    """Ids restart on every node start, so they are seeded from the clock: never reused."""
    first = ac.AppCore(':memory:', now=1000.0)
    second = ac.AppCore(':memory:', now=1060.5)
    ids = []
    for core in (first, second):
        core.set_mission_state('WAIT_APPROVAL', 1.0)
        ids.append(core.request_approval('P001', 'A', 0, 'qr', 's', 2.0).id)
    assert isinstance(ids[0], int) and isinstance(ids[1], int)
    assert ids[0] != ids[1]
    nxt = first.request_approval('P001', 'A', 0, 'qr', 's', 3.0)
    assert nxt.id == ids[0] + 1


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


def test_attach_to_an_identified_visit_is_a_conflict_and_changes_nothing(core):
    """The robot identified P001; the nurse cannot overwrite that with another patient."""
    with_patient(core, 'P001')
    with_patient(core, 'P002', name='Omar Nabil')
    request(core, 'P001')
    before = core.current_visit()
    with pytest.raises(ac.ConflictError):
        core.update_visit(before['id'], 99.0, complaint='cough', patient_id='P002')
    assert core.current_visit() == before
    assert issubclass(ac.ConflictError, ValueError)


def test_attaching_the_same_patient_again_is_harmless(core):
    """Sending the id that is already set is a no-op, notes still save."""
    with_patient(core, 'P001')
    request(core, 'P001')
    visit_id = core.current_visit()['id']
    after = core.update_visit(visit_id, 99.0, complaint='cough', patient_id=' P001 ')
    assert after['patient_id'] == 'P001' and after['complaint'] == 'cough'


def test_a_blank_patient_id_counts_as_none_and_can_be_attached(core):
    """An empty-string patient id on the visit is not an identification."""
    with_patient(core, 'P001')
    visit_id = core.open_visit('A', 1.0)
    core._run("UPDATE visits SET patient_id = '' WHERE id = ?", (visit_id,))
    assert core.update_visit(visit_id, 2.0, patient_id='P001')['patient_id'] == 'P001'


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
