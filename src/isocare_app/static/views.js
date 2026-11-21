'use strict';

// IsoCare nurse page, part 2: the Patients, Log and Drawers screens.
// Uses h, api, toast, fmtTime, beds, snap and VIEWS from app.js.

const OUTCOME_TAG = { completed: 'ok', alerted: 'warn', failed: 'bad', interrupted: 'bad' };

/** Seconds since 1970 -> the text a datetime-local input wants; '' when there is no time. */
function toLocalInput(sec) {
  if (!Number.isFinite(sec) || sec === 0) return '';
  const date = new Date(sec * 1000);
  if (Number.isNaN(date.getTime())) return '';
  date.setMinutes(date.getMinutes() - date.getTimezoneOffset());
  return date.toISOString().slice(0, 16);
}

const fromLocalInput = (text) => (text ? new Date(text).getTime() / 1000 : null);

// Unsaved nurse notes, by visit id, so a reload never loses typed text.
const logDrafts = {};

/** Shown when nothing has ever loaded, instead of an empty list that would look true. */
function loadFailed(root) {
  setChildren(root, h('p', { class: 'muted' }, 'Could not load the data. Check the connection.'));
}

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
  const initialAdmitted = admitted.value;   // send the time back only if the nurse changed it
  const save = h('button', { class: 'btn accept', type: 'button' },
    editing ? 'Save changes' : 'Register patient');
  save.addEventListener('click', () => saving(save, async () => {
    const body = {
      name: name.value, age: age.value === '' ? null : Number(age.value),
      phone: phone.value, allergies: allergies.value, bed_id: bed.value,
      admitted_at: admitted.value !== initialAdmitted ? fromLocalInput(admitted.value) : null,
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
  let seq = 0;
  let rendered = false;
  async function load() {
    const mine = ++seq;
    let patients;
    try {
      patients = await api('GET', '/api/patients');
    } catch (err) {
      if (mine !== seq) return;
      toast(err.message, true);
      if (!rendered) loadFailed(root);
      return;
    }
    if (mine !== seq) return;
    rendered = true;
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
  const draft = logDrafts[visit.id];
  const complaint = h('textarea', { 'aria-label': 'Complaint',
    value: draft ? draft.complaint : visit.complaint });
  const diagnosis = h('textarea', { 'aria-label': 'Doctor diagnosis',
    value: draft ? draft.diagnosis : visit.diagnosis });
  const remember = () => {
    logDrafts[visit.id] = { complaint: complaint.value, diagnosis: diagnosis.value };
  };
  complaint.addEventListener('input', remember);
  diagnosis.addEventListener('input', remember);
  const attach = visit.patient_id ? null : h('select', { 'aria-label': 'Attach to patient' },
    h('option', { value: '' }, '(attach to a patient…)'),
    patients.map((p) => h('option', { value: p.id }, `${p.name} (${p.id})`)));
  const save = h('button', { class: 'btn', type: 'button' }, 'Save notes');
  save.addEventListener('click', () => saving(save, async () => {
    const body = { complaint: complaint.value, diagnosis: diagnosis.value };
    if (attach && attach.value) body.patient_id = attach.value;
    await api('PUT', `/api/visits/${visit.id}`, body);
    // Forget the draft only if the nurse did not type more while the save was running.
    const kept = logDrafts[visit.id];
    if (kept && kept.complaint === body.complaint && kept.diagnosis === body.diagnosis) {
      delete logDrafts[visit.id];
    }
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
  let seq = 0;
  let rendered = false;
  async function load() {
    const mine = ++seq;
    let patients;
    let visits;
    try {
      patients = await api('GET', '/api/patients');
      const query = filter ? `?patient_id=${encodeURIComponent(filter)}&limit=50` : '?limit=50';
      visits = await api('GET', `/api/visits${query}`);
    } catch (err) {
      if (mine !== seq) return true;
      toast(err.message, true);
      if (!rendered) loadFailed(root);
      return false;
    }
    if (mine !== seq) return true;
    rendered = true;
    const picker = h('select', { 'aria-label': 'Show visits of', value: filter,
      onchange: (event) => { filter = event.target.value; load(); } },
    h('option', { value: '' }, 'All patients'),
    patients.map((p) => h('option', { value: p.id }, `${p.name} (${p.id})`)));
    setChildren(
      root,
      h('div', { class: 'card' }, field('Show visits of', picker)),
      visits.length ? visits.map((v) => visitCard(v, patients))
        : h('p', { class: 'muted' }, 'No visits yet.'));
    return true;
  }
  const refresh = () => {
    // Reload when the robot starts or ends a visit, but never while the nurse is typing
    // and never while disconnected (so a reload still happens after reconnecting).
    if (!snap) return;
    const key = `${snap.mission_state}:${snap.visit ? snap.visit.id : ''}`;
    if (key === lastKey || root.contains(document.activeElement)) return;
    lastKey = key;
    // A failed load must be retried on the next message, not wait for the key to change.
    load().then((ok) => { if (!ok && lastKey === key) lastKey = ''; });
  };
  load();
  return { root, refresh };
}

// ---------------------------------------------------------------------------
// Drawer labels
// ---------------------------------------------------------------------------

function drawersView() {
  const root = h('div', {});
  let seq = 0;
  let rendered = false;
  async function load() {
    const mine = ++seq;
    let labels;
    try {
      labels = await api('GET', '/api/drawer-labels');
    } catch (err) {
      if (mine !== seq) return;
      toast(err.message, true);
      if (!rendered) loadFailed(root);
      return;
    }
    if (mine !== seq) return;
    rendered = true;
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
