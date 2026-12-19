'use strict';

// IsoCare nurse page, part 2: the Patients, History and Medicines screens.
// Uses h, api, toast, fmtTime, readingsList, capital, beds, snap and VIEWS from app.js.

/** Seconds since 1970 -> the text a datetime-local input wants; '' when there is no time. */
function toLocalInput(sec) {
  if (!Number.isFinite(sec) || sec === 0) return '';
  const date = new Date(sec * 1000);
  if (Number.isNaN(date.getTime())) return '';
  date.setMinutes(date.getMinutes() - date.getTimezoneOffset());
  return date.toISOString().slice(0, 16);
}

const fromLocalInput = (text) => (text ? new Date(text).getTime() / 1000 : null);

// Unsaved nurse notes and the opened visits, by visit id, so a reload never loses either.
const logDrafts = {};
const openVisits = new Set();

/** Shown when nothing has ever loaded, instead of an empty list that would look true. */
function loadFailed(root) {
  setChildren(root, h('p', { class: 'box bad' }, 'Could not load the data. Check the connection.'));
}

function field(label, input) {
  return h('label', { class: 'field' }, h('span', {}, label), input);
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
// Patients: the list first; the form only when adding or editing
// ---------------------------------------------------------------------------

function patientForm(patient, onDone) {
  const editing = patient !== null;
  const id = h('input', { type: 'text', value: editing ? patient.id : '', disabled: editing,
    autocomplete: 'off', placeholder: 'for example P001' });
  const name = h('input', { type: 'text', value: editing ? patient.name : '' });
  const age = h('input', { type: 'number', min: '0', inputmode: 'numeric',
    value: editing && patient.age !== null ? patient.age : '' });
  const phone = h('input', { type: 'tel', value: editing ? patient.phone : '' });
  const allergies = h('input', { type: 'text', value: editing ? patient.allergies : '',
    placeholder: 'for example penicillin, aspirin' });
  const bed = h('select', { value: editing ? patient.bed_id : '' },
    h('option', { value: '' }, 'No bed'),
    beds.map((b) => h('option', { value: b }, `Bed ${b}`)));
  const admitted = h('input', { type: 'datetime-local',
    value: editing ? toLocalInput(patient.admitted_at) : '' });
  const initialAdmitted = admitted.value;   // send the time back only if the nurse changed it
  const save = h('button', { class: 'btn primary big', type: 'button' },
    editing ? 'Save changes' : 'Add patient');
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
  }, editing ? 'Patient saved' : 'Patient added', onDone));
  return h('div', { class: 'card' },
    h('h2', {}, editing ? `Edit ${patient.name}` : 'Add a patient'),
    field('Name', name),
    field('Allergies', allergies),
    field('Bed', bed),
    field('Patient ID (the same as on the wristband)', id),
    field('Age', age),
    field('Phone', phone),
    field('Admitted (leave empty for now)', admitted),
    h('div', { class: 'row answers' },
      h('button', { class: 'btn big', type: 'button', onclick: onDone }, 'Cancel'),
      save));
}

function patientCard(p, onEdit, onDischarge) {
  return h('article', { class: 'card' },
    h('div', { class: 'item-head' },
      p.bed_id ? h('span', { class: 'bed-tag' }, p.bed_id) : null,
      h('div', { class: 'grow' },
        h('p', { class: 'name' }, p.name),
        h('p', { class: 'muted small' },
          [p.age === null ? null : `${p.age} years`, `ID ${p.id}`, p.phone || null]
            .filter(Boolean).join(' · '))),
      h('button', { class: 'btn small', type: 'button', onclick: onEdit }, 'Edit')),
    p.allergies
      ? h('p', { class: 'box bad' }, `Allergic to: ${p.allergies}`)
      : h('p', { class: 'muted small' }, 'No allergies recorded'),
    h('p', { class: 'muted small' }, `Admitted: ${fmtTime(p.admitted_at)}`),
    p.bed_id && h('div', { class: 'row' },
      h('button', { class: 'btn', type: 'button', onclick: (event) => onDischarge(event.currentTarget) },
        `Discharge from Bed ${p.bed_id}`)));
}

function patientsView() {
  const root = h('div', {});
  let editingId = null;       // null: the list; '': a new patient; otherwise the patient to edit
  let seq = 0;
  let rendered = false;

  const open = (id) => { editingId = id; load(); window.scrollTo(0, 0); };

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
    if (editingId !== null) {
      setChildren(root, patientForm(patients.find((p) => p.id === editingId) || null,
        () => open(null)));
      return;
    }
    setChildren(
      root,
      h('div', { class: 'screen-head' },
        h('h1', {}, 'Patients'),
        h('button', { class: 'btn primary', type: 'button', onclick: () => open('') },
          'Add patient')),
      patients.length ? patients.map((p) => patientCard(p, () => open(p.id),
        (button) => saving(button, () => api('PUT', `/api/patients/${encodeURIComponent(p.id)}`,
          { bed_id: '' }), `${p.name} is off Bed ${p.bed_id}`, load)))
        : h('p', { class: 'muted' }, 'No patients yet. Press Add patient.'));
  }
  load();
  return { root };
}

// ---------------------------------------------------------------------------
// History: one short line per visit; tap it for the details and the notes
// ---------------------------------------------------------------------------

const IDENTIFIED_BY = {
  qr: 'Wristband scanned',
  previous: 'Not scanned: same patient as the last visit',
  nurse: 'By a nurse',
};

function answerText(visit) {
  if (visit.approval === 'approved') return 'You said give it';
  if (visit.approval === 'denied') {
    return `You said no${visit.approval_reason ? `: ${visit.approval_reason}` : ''}`;
  }
  if (visit.approval === 'cancelled') return 'Nobody answered';
  return 'Not asked';
}

function visitCard(visit, patients) {
  const draft = logDrafts[visit.id];
  const complaint = h('textarea', { value: draft ? draft.complaint : visit.complaint });
  const diagnosis = h('textarea', { value: draft ? draft.diagnosis : visit.diagnosis });
  const remember = () => {
    logDrafts[visit.id] = { complaint: complaint.value, diagnosis: diagnosis.value };
  };
  complaint.addEventListener('input', remember);
  diagnosis.addEventListener('input', remember);
  const attach = visit.patient_id ? null : h('select', {},
    h('option', { value: '' }, 'Choose the patient…'),
    patients.map((p) => h('option', { value: p.id }, `${p.name} (${p.id})`)));
  const save = h('button', { class: 'btn primary', type: 'button' }, 'Save notes');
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
    ? (visit.patient_name || `Unknown patient ${visit.patient_id}`) : 'Patient not identified';
  const result = WORDS.visitResult(visit);
  const summary = WORDS.readSummary(visit.vitals_summary);
  const fact = (label, value) => value
    ? [h('dt', {}, label), h('dd', {}, value)] : null;

  return h('details', { class: 'card visit', open: openVisits.has(visit.id) || Boolean(draft),
    ontoggle: (event) => {
      if (event.target.open) openVisits.add(visit.id);
      else openVisits.delete(visit.id);
    } },
  h('summary', {},
    h('span', { class: 'bed-tag' }, visit.bed_id || '?'),
    h('span', { class: 'grow' },
      h('span', { class: 'name' }, who),
      h('span', { class: 'muted small' }, fmtTime(visit.started_at))),
    h('span', { class: `tag ${result.tone}` }, result.text)),
  summary.warnings.map((warning) => h('p', { class: 'box warn' }, capital(warning))),
  summary.readings.length ? readingsList(summary.readings) : null,
  h('dl', { class: 'facts' },
    fact('Medicine', visit.medicine),
    fact('Your answer', answerText(visit)),
    fact('Drawer opened', visit.dispensed ? 'Yes' : 'No'),
    fact('Patient checked by', IDENTIFIED_BY[visit.identity_source]),
    fact('Robot’s message', visit.reason)),
  h('h3', {}, 'Nurse notes'),
  attach && field('Patient', attach),
  field('What the patient complains of', complaint),
  field('Doctor’s diagnosis', diagnosis),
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
      onchange: (event) => { filter = event.target.value; event.target.blur(); load(); } },
    h('option', { value: '' }, 'All patients'),
    patients.map((p) => h('option', { value: p.id }, p.name)));
    setChildren(
      root,
      h('div', { class: 'screen-head' }, h('h1', {}, 'History'), picker),
      visits.length ? visits.map((v) => visitCard(v, patients))
        : h('p', { class: 'muted' }, 'No visits yet.'));
    return true;
  }
  const refresh = () => {
    // Reload when the robot starts, moves on or ends a visit, but never while the nurse is
    // typing and never while disconnected (so a reload still happens after reconnecting).
    if (!snap) return;
    const key = `${snap.mission_state}:${snap.visit ? snap.visit.id : ''}`;
    const active = document.activeElement;
    if (key === lastKey || (root.contains(active) && active.matches('input, textarea, select'))) {
      return;
    }
    lastKey = key;
    // A failed load must be retried on the next message, not wait for the key to change.
    load().then((ok) => { if (!ok && lastKey === key) lastKey = ''; });
  };
  load();
  return { root, refresh };
}

// ---------------------------------------------------------------------------
// Medicines: what is loaded in each drawer
// ---------------------------------------------------------------------------

function drawerState(index) {
  if (!snap || !snap.drawers) return 'State unknown';
  const lock = snap.drawers.unlocked[index] ? 'Unlocked' : 'Locked';
  return `${lock}, ${snap.drawers.open[index] ? 'open' : 'closed'}`;
}

function drawersView() {
  const root = h('div', {});
  let states = [];            // [index, element] to keep up to date without touching the inputs
  let seq = 0;
  let rendered = false;
  const refresh = () => {
    for (const [index, el] of states) el.textContent = drawerState(index);
  };
  const stateLine = (index) => {
    const el = h('p', { class: 'muted small' }, drawerState(index));
    states.push([index, el]);
    return el;
  };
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
    states = [];
    setChildren(
      root,
      h('div', { class: 'screen-head' }, h('h1', {}, 'Medicines')),
      h('p', { class: 'muted' },
        'Write the medicine you put in each drawer. The approval screen shows this name.'),
      labels.map((drawer) => {
        const medicine = h('input', { type: 'text', value: drawer.medicine,
          placeholder: 'Medicine name', 'aria-label': `Medicine in drawer ${drawer.drawer_id}` });
        const save = h('button', { class: 'btn primary', type: 'button' }, 'Save');
        save.addEventListener('click', () => saving(save, () => api(
          'PUT', `/api/drawer-labels/${drawer.drawer_id}`, { medicine: medicine.value }),
        `Drawer ${drawer.drawer_id} saved`));
        return h('div', { class: 'card' },
          h('h2', {}, `Drawer ${drawer.drawer_id}`),
          stateLine(drawer.drawer_id),
          h('div', { class: 'row drawer-row' }, medicine, save));
      }),
      h('div', { class: 'card' }, h('h2', {}, 'Lid'), stateLine(labels.length)));
  }
  load();
  return { root, refresh };
}

VIEWS.patients = patientsView;
VIEWS.log = logView;
VIEWS.drawers = drawersView;
