"""Web server of the nurse app: a JSON API, a WebSocket for live updates and the static pages.

`create_app` only needs an `AppCore` and a function that starts a visit, so it runs and is tested
with no ROS at all. The ROS node (app_bridge.py) passes in a function that calls /mission/start.
"""

import asyncio
import json
from pathlib import Path
import time
from typing import Optional

from fastapi import FastAPI, HTTPException, Query, WebSocket, WebSocketDisconnect
from fastapi.staticfiles import StaticFiles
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
    except (ac.ConflictError, ac.DuplicateError) as error:
        # Both are ValueError subclasses, so they must be caught before the plain ValueError.
        raise HTTPException(status_code=409, detail=str(error)) from error
    except ac.NotFoundError as error:
        raise HTTPException(status_code=404, detail=str(error)) from error
    except ValueError as error:
        raise HTTPException(status_code=400, detail=str(error)) from error


def _given(body, names):
    """Return {name: value} for the fields of a request body that were actually sent."""
    return {name: getattr(body, name) for name in names if getattr(body, name) is not None}


def create_app(core, start_visit, beds, static_dir=None, clock=time.time, poll_s=0.3,
               keepalive_s=5.0):
    """Build the FastAPI app.

    core         the AppCore holding the database and the waiting requests
    start_visit  function(bed_id) -> (accepted: bool, message: str); calls /mission/start
    beds         the bed ids the nurse may pick, for example ['A', 'B']
    static_dir   folder with index.html, app.js and style.css (skipped if empty, None or missing)
    clock        function returning epoch seconds (tests pass a fixed one)
    poll_s       how often the WebSocket looks for a change
    keepalive_s  resend the unchanged snapshot this often, so the page can tell a dead link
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
    def list_visits(patient_id: Optional[str] = None, limit: int = Query(100, ge=1, le=1000)):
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

    @app.websocket('/ws')
    async def live(websocket: WebSocket):
        """Push the snapshot to the page whenever it changes."""
        await websocket.accept()
        last = None
        last_sent = 0.0
        try:
            while True:
                payload = json.dumps(core.snapshot(), sort_keys=True)
                if payload != last or time.monotonic() - last_sent >= keepalive_s:
                    await websocket.send_text(payload)
                    last = payload
                    last_sent = time.monotonic()
                try:
                    # Waiting on receive (instead of sleeping) notices a closed connection.
                    await asyncio.wait_for(websocket.receive_text(), timeout=poll_s)
                except asyncio.TimeoutError:
                    continue
        except (WebSocketDisconnect, RuntimeError):
            return

    if static_dir and Path(static_dir).is_dir():
        # Mounted last, so the /api and /ws routes above win.
        app.mount('/', StaticFiles(directory=str(static_dir), html=True), name='static')

    return app
