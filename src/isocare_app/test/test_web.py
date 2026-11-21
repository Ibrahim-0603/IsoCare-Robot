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

    def __init__(self, static_dir=None, keepalive_s=5.0):
        """Build the app with beds A and B, a fixed clock and a fast WebSocket poll."""
        self.core = ac.AppCore(':memory:', now=0.0)
        self.started = []                       # bed ids start_visit was called with
        self.answer = (True, 'state is GO_TO_BED')
        self.app = web.create_app(self.core, self._start_visit, ['A', 'B'],
                                  static_dir=static_dir, clock=lambda: 100.0, poll_s=0.02,
                                  keepalive_s=keepalive_s)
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


BAD_FIELDS = [
    '"admitted_at": 1e999',
    '"admitted_at": Infinity',
    '"admitted_at": -Infinity',
    '"admitted_at": NaN',
    '"admitted_at": 99999999999999',
    '"admitted_at": -5',
    '"admitted_at": 0',
    '"age": 1000000000000000000000000000000',
    '"age": -1',
    '"age": 151',
    '"age": 3.7',
    '"age": "abc"',
]


def raw(client, method, url, body):
    """Send a hand-written JSON body (Python's json module would refuse inf and NaN)."""
    return client.request(method, url, content=body, headers={'content-type': 'application/json'})


def assert_database_is_clean(env):
    """The patient list and the state still answer and hold only finite, sane values."""
    assert env.client.get('/api/patients').status_code == 200
    assert env.client.get('/api/state').status_code == 200
    for patient in env.client.get('/api/patients').json():
        assert 0 < patient['admitted_at'] < 4102444800


@pytest.mark.parametrize('field', BAD_FIELDS)
def test_bad_numbers_are_refused_on_register_and_store_nothing(env, field):
    """inf, NaN, huge and out-of-range numbers get a 4xx and never reach the database."""
    response = raw(env.client, 'POST', '/api/patients',
                   '{"id": "P9", "name": "X", ' + field + '}')
    assert 400 <= response.status_code < 500
    assert env.core.list_patients() == []
    assert_database_is_clean(env)


@pytest.mark.parametrize('field', BAD_FIELDS)
def test_bad_numbers_are_refused_on_update_and_change_nothing(env, field):
    """The same bodies sent as a PUT leave the stored patient exactly as it was."""
    sara(env.client, admitted_at=50)
    before = env.client.get('/api/patients/P001').json()
    response = raw(env.client, 'PUT', '/api/patients/P001',
                   '{"name": "Changed", ' + field + '}')
    assert 400 <= response.status_code < 500
    assert env.client.get('/api/patients/P001').json() == before
    assert_database_is_clean(env)


def test_a_normal_registration_still_works_after_refusals(env):
    """The refusals leave no residue: a good patient registers and the state is fine."""
    raw(env.client, 'POST', '/api/patients',
        '{"id": "P9", "name": "X", ' + BAD_FIELDS[0] + '}')
    assert sara(env.client, admitted_at=1700000000).status_code == 201
    assert_database_is_clean(env)


def test_visit_limit_is_validated(env):
    """A limit below 1 or above 1000 is a 422; a normal one works."""
    for bad in (-1, 0, 1001, 10 ** 30):
        assert env.client.get('/api/visits', params={'limit': bad}).status_code == 422
    assert env.client.get('/api/visits', params={'limit': 1000}).status_code == 200
    assert env.client.get('/api/visits', params={'limit': 5}).status_code == 200
    assert env.client.get('/api/visits').status_code == 200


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


def test_attaching_a_patient_to_an_identified_visit_is_a_409(env):
    """The robot identified P001: a different patient is refused and nothing changes."""
    sara(env.client)
    sara(env.client, 'P002')
    env.core.set_mission_state('WAIT_APPROVAL', 1.0)
    env.core.request_approval('P001', 'A', 0, 'qr', 's', 2.0)
    visit_id = env.core.current_visit()['id']
    before = env.client.get('/api/visits').json()
    response = env.client.put(f'/api/visits/{visit_id}',
                              json={'patient_id': 'P002', 'complaint': 'x'})
    assert response.status_code == 409
    assert 'already has a patient' in response.json()['detail']
    assert env.client.get('/api/visits').json() == before
    same = env.client.put(f'/api/visits/{visit_id}', json={'patient_id': 'P001'})
    assert same.status_code == 200 and same.json()['patient_id'] == 'P001'


def test_drawer_labels(env):
    """The nurse names the medicine in drawer 1; drawer 7 does not exist."""
    labels = env.client.put('/api/drawer-labels/1', json={'medicine': 'paracetamol'}).json()
    assert labels[1] == {'drawer_id': 1, 'medicine': 'paracetamol'}
    assert env.client.get('/api/drawer-labels').json() == labels
    assert env.client.put('/api/drawer-labels/7', json={'medicine': 'x'}).status_code == 404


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


def test_websocket_repeats_the_snapshot_as_a_keepalive():
    """With nothing changing, the page still hears from the server (it can spot a dead link)."""
    env = Env(keepalive_s=0.05)
    with env.client.websocket_connect('/ws') as socket:
        first = socket.receive_json()
        second = socket.receive_json()
    assert first == second


def test_static_pages_are_served_and_the_api_still_wins(tmp_path):
    """index.html is the home page, other files are served, /api is not shadowed."""
    (tmp_path / 'index.html').write_text('<h1>IsoCare</h1>')
    (tmp_path / 'app.js').write_text('// js')
    env = Env(static_dir=tmp_path)
    assert 'IsoCare' in env.client.get('/').text
    assert env.client.get('/app.js').status_code == 200
    assert env.client.get('/api/beds').json() == {'beds': ['A', 'B']}
    assert env.client.get('/nope.png').status_code == 404


def test_empty_static_dir_serves_nothing(tmp_path, monkeypatch):
    """An empty string must not mean 'the current folder'."""
    (tmp_path / 'secret.txt').write_text('nope')
    monkeypatch.chdir(tmp_path)
    env = Env(static_dir='')
    assert env.client.get('/').status_code == 404
    assert env.client.get('/secret.txt').status_code == 404
    assert env.client.get('/api/beds').status_code == 200


def test_missing_static_folder_is_skipped(tmp_path):
    """No static folder means no pages, but the API still works."""
    env = Env(static_dir=tmp_path / 'missing')
    assert env.client.get('/').status_code == 404
    assert env.client.get('/api/beds').status_code == 200
