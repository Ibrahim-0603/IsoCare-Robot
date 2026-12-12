'use strict';

// IsoCare nurse page, part 1: helpers, live updates, the alert overlay, the router and the
// home screen. Plain wording lives in words.js; the other screens live in views.js and register
// themselves in VIEWS.

const VIEWS = {};            // name -> function returning {root, refresh?}
let snap = null;             // the latest state from the server
let beds = [];
let currentView = null;
let overlayKey = '';         // what the overlay shows now; null forces a fresh render
let audioCtx = null;
let wakeLock = null;
let attentionTimer = null;
let toastTimer = null;
let socket = null;           // the one live WebSocket, or null while reconnecting
let reconnectTimer = null;   // the one pending reconnect, or null
let watchdogTimer = null;    // the one staleness check, started once in init()
let lastMessage = 0;         // Date.now() of the last WebSocket message
let warnedBadMessage = false;   // log an unreadable message only once

const STALE_MS = 12000;      // the server sends a snapshot at least every 5 s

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

/** "Today 14:05" or "12 Dec, 14:05". */
function fmtTime(sec) {
  if (!sec) return '—';
  const date = new Date(sec * 1000);
  const time = date.toLocaleTimeString('en-GB', { hour: '2-digit', minute: '2-digit' });
  if (date.toDateString() === new Date().toDateString()) return `Today ${time}`;
  return `${date.toLocaleDateString('en-GB', { day: 'numeric', month: 'short' })}, ${time}`;
}

/** The readings as large, labelled values; anything unusual is marked. */
function readingsList(readings) {
  if (!readings.length) return h('p', { class: 'muted' }, 'No readings');
  return h('dl', { class: 'readings' }, readings.map((r) => h('div',
    { class: r.flag ? 'reading flagged' : 'reading' },
    h('dt', {}, r.label || 'Reading'),
    h('dd', {}, r.value,
      (r.flag === 'high' || r.flag === 'low') && h('span', { class: 'tag warn' }, r.flag)))));
}

const capital = (text) => text.charAt(0).toUpperCase() + text.slice(1);

// ---------------------------------------------------------------------------
// Sound, vibration and keeping the screen awake
// ---------------------------------------------------------------------------

function beep() {
  if (!audioCtx) return;
  // A context the browser suspended (tab in the background) stays silent until resumed.
  if (audioCtx.state === 'suspended') audioCtx.resume().catch(() => {});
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
  button.textContent = 'Sound on';
  button.disabled = true;
  if (audioCtx && audioCtx.state === 'running') {
    for (const hint of document.querySelectorAll('.sound-hint')) hint.remove();
  }
}

// ---------------------------------------------------------------------------
// Live updates
// ---------------------------------------------------------------------------

function connect() {
  clearTimeout(reconnectTimer);
  reconnectTimer = null;
  const scheme = location.protocol === 'https:' ? 'wss' : 'ws';
  const mine = new WebSocket(`${scheme}://${location.host}/ws`);
  socket = mine;
  lastMessage = Date.now();
  mine.onmessage = (event) => {
    let data;
    try {
      data = JSON.parse(event.data);
    } catch (err) {
      // Ignore it and do not count it as a sign of life, so the watchdog can still trip.
      if (!warnedBadMessage) console.warn('Ignoring an unreadable message from the server', err);
      warnedBadMessage = true;
      return;
    }
    lastMessage = Date.now();
    snap = data;
    onSnapshot();
  };
  mine.onclose = () => connectionLost(mine);
}

/** Runs once per socket, whether the browser or the watchdog noticed; then reconnects. */
function connectionLost(closed) {
  if (socket !== closed) return;
  socket = null;
  snap = null;
  // The request on screen may be gone or replaced by the time we reconnect: stop beeping, mark
  // the card stale, and make the first snapshot after reconnecting draw the overlay from scratch
  // (null never equals a real key, not even the empty one for "nothing waiting").
  stopAttention();
  overlayKey = null;
  markOverlayStale();
  updateHeader();
  if (currentView && currentView.refresh) currentView.refresh();
  clearTimeout(reconnectTimer);
  reconnectTimer = setTimeout(connect, 1500);
}

/** A dead Wi-Fi link can leave the socket "open" for minutes: drop it when it goes quiet. */
function startWatchdog() {
  if (watchdogTimer) return;
  watchdogTimer = setInterval(() => {
    if (socket && socket.readyState === WebSocket.OPEN && Date.now() - lastMessage > STALE_MS) {
      const stale = socket;
      stale.close();
      connectionLost(stale);   // do not wait for the close handshake of a dead link
    }
  }, 2000);
}

function onSnapshot() {
  updateHeader();
  updateOverlay();
  if (currentView && currentView.refresh) currentView.refresh();
}

function updateHeader() {
  const pill = document.getElementById('robot-pill');
  if (!snap) {
    pill.textContent = 'Not connected';
    pill.className = 'pill bad';
    return;
  }
  const esp = snap.esp || {};
  const stopped = esp.estop || snap.mission_state === 'FAILED';
  pill.textContent = esp.estop
    ? 'EMERGENCY STOP' : (WORDS.STATE_TEXT[snap.mission_state] || snap.mission_state);
  pill.className = `pill ${stopped ? 'bad' : (snap.mission_state === 'IDLE' ? 'ok' : 'warn')}`;
}

// ---------------------------------------------------------------------------
// The alert and approval overlay
// ---------------------------------------------------------------------------

/** Keep the overlay visible but unusable: its request may no longer be the current one. */
function markOverlayStale() {
  const overlay = document.getElementById('overlay');
  const card = overlay.firstElementChild;
  if (overlay.hidden || !card) return;
  for (const control of card.querySelectorAll('button, input')) control.disabled = true;
  if (!card.querySelector('.stale-note')) {
    card.prepend(h('p', { class: 'box bad stale-note', role: 'status' },
      'Connection lost. This request may be out of date; waiting to reconnect.'));
  }
}

/** Disable or re-enable the buttons of a card while a request is in flight. */
function setCardBusy(card, busy) {
  if (!busy && card.querySelector('.stale-note')) return;   // never revive a stale card
  for (const button of card.querySelectorAll('button')) button.disabled = busy;
}

function updateOverlay() {
  const alert = snap.alerts[0];
  const approval = snap.approvals[0];
  const item = alert ? { type: 'alert', data: alert }
    : (approval ? { type: 'approval', data: approval } : null);
  const waiting = snap.alerts.length + snap.approvals.length;
  document.title = waiting ? `(${waiting}) IsoCare` : 'IsoCare';
  // The id alone can repeat (a restarted robot computer), so the time is part of the key.
  const key = !item ? ''
    : (item.type === 'alert' ? `alert:${item.data.id}:${item.data.created_at}`
      : `approval:${item.data.id}:${item.data.requested_at}`);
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
  if (audioCtx && audioCtx.state === 'running') return null;
  return h('div', { class: 'box warn sound-hint' },
    h('p', {}, 'Sound is off, so you will not hear new alerts.'),
    h('button', { class: 'btn', type: 'button', onclick: enableAlerts }, 'Turn on sound'));
}

function alertCard(alert) {
  const advice = WORDS.alertAdvice(alert.reason);
  return h('div', { class: 'card overlay-card', role: 'alertdialog', 'aria-label': 'Alert' },
    h('p', { class: 'where' }, alert.bed_id ? `Bed ${alert.bed_id}` : 'Robot'),
    h('h2', {}, advice.title),
    h('p', { class: 'box bad' }, advice.todo),
    h('p', { class: 'muted' }, `Robot's message: ${alert.reason}`),
    soundHint(),
    h('button', { class: 'btn primary big', type: 'button',
      onclick: (event) => acknowledge(event.currentTarget, alert.id) },
    'I am handling it'),
    h('p', { class: 'muted small' }, 'The robot then tries to go back to its dock.'));
}

function identityBanner(approval) {
  if (approval.identity_source === 'qr') {
    return h('p', { class: 'box ok' }, 'Wristband scanned by the robot.');
  }
  if (approval.identity_source === 'previous') {
    return h('p', { class: 'box warn' },
      'Wristband NOT scanned. Same patient as the last visit to this bed. Check before you give.');
  }
  return h('p', { class: 'box bad' },
    'The robot did NOT identify this patient. Check who is in the bed before you give medicine.');
}

function approvalCard(approval) {
  const patient = approval.patient;
  const summary = WORDS.readSummary(approval.summary);
  const unnamed = approval.medicine === `drawer ${approval.drawer_id}`;
  const reason = h('input', { type: 'text', placeholder: 'Reason (optional)',
    'aria-label': 'Reason for not giving the medicine' });
  return h('div', { class: 'card overlay-card approval', role: 'alertdialog',
    'aria-label': 'Approve medicine' },
  h('p', { class: 'where' }, `Bed ${approval.bed_id} is waiting for you`),
  h('h2', {}, `Give medicine to ${patient ? patient.name : approval.patient_id}?`),
  patient && h('p', { class: 'muted' },
    `${patient.age === null ? 'Age not recorded' : `Age ${patient.age}`} · ID ${patient.id}`),
  identityBanner(approval),
  !patient && h('p', { class: 'box warn' },
    `Patient “${approval.patient_id}” is not registered. Add them under Patients.`),
  h('div', { class: 'medicine' },
    h('strong', {}, unnamed ? 'Unnamed medicine' : approval.medicine),
    h('span', { class: 'muted' }, `Drawer ${approval.drawer_id}`)),
  unnamed && h('p', { class: 'box bad' },
    'This drawer has no medicine name. Check what is inside first.'),
  patient && (patient.allergies
    ? h('p', { class: 'box bad' }, `Allergic to: ${patient.allergies}`)
    : h('p', { class: 'box plain' }, 'No allergies recorded')),
  summary.warnings.map((warning) => h('p', { class: 'box warn' }, capital(warning))),
  readingsList(summary.readings),
  summary.why && h('p', { class: 'muted small' }, summary.why),
  soundHint(),
  reason,
  h('div', { class: 'row answers' },
    h('button', { class: 'btn deny big', type: 'button',
      onclick: (event) => answer(event.currentTarget, approval.id, false, reason.value) },
    'Don’t give'),
    h('button', { class: 'btn accept big', type: 'button',
      onclick: (event) => answer(event.currentTarget, approval.id, true, '') }, 'Give medicine')));
}

/** Send the nurse's answer. The card's buttons stay off while it is in flight (no double tap). */
async function answer(button, id, approved, reason) {
  const card = button.closest('.overlay-card');
  setCardBusy(card, true);
  try {
    await api('POST', `/api/approvals/${id}/answer`, { approved, reason });
  } catch (err) {
    toast(err.message, true);
    setCardBusy(card, false);
  }
}

async function acknowledge(button, id) {
  const card = button.closest('.overlay-card');
  setCardBusy(card, true);
  try {
    await api('POST', `/api/alerts/${id}/ack`);
  } catch (err) {
    toast(err.message, true);
    setCardBusy(card, false);
  }
}

// ---------------------------------------------------------------------------
// Home: what the robot is doing, then one card per bed
// ---------------------------------------------------------------------------

function renderStatus(box) {
  if (!snap) {
    setChildren(box,
      h('p', { class: 'state' }, 'Not connected to the robot'),
      h('p', { class: 'muted' }, 'Trying to connect. Check the Wi-Fi if this stays.'));
    return;
  }
  const esp = snap.esp || {};
  const visit = snap.visit;
  const step = WORDS.stepIndex(snap.mission_state);
  setChildren(
    box,
    h('p', { class: 'state' }, WORDS.STATE_TEXT[snap.mission_state] || snap.mission_state,
      visit && visit.bed_id ? ` · Bed ${visit.bed_id}` : null),
    step >= 0 && h('ol', { class: 'steps' }, WORDS.STEPS.map((name, i) => h('li', {
      class: i < step ? 'done' : (i === step ? 'now' : null),
      'aria-current': i === step ? 'step' : null,
    }, name))),
    Object.keys(WORDS.ROBOT_WARNINGS).filter((flag) => esp[flag])
      .map((flag) => h('p', { class: 'box bad' }, WORDS.ROBOT_WARNINGS[flag])),
    snap.drawers && snap.drawers.open.some(Boolean) &&
      h('p', { class: 'box warn' }, 'A drawer is open'),
    h('p', { class: 'muted small' },
      esp.battery_mv ? `Battery ${(esp.battery_mv / 1000).toFixed(1)} V` : 'Battery not measured'));
}

/** Who is registered to a bed. `patients` is undefined while loading and null if it failed. */
function bedPatients(patients, bed) {
  if (patients === undefined) return h('p', { class: 'muted' }, 'Loading patient…');
  if (patients === null) return h('p', { class: 'box warn' }, 'Could not load the patient names.');
  const here = patients.filter((p) => p.bed_id === bed);
  if (!here.length) return h('p', { class: 'muted' }, 'No patient in this bed');
  return [
    here.length > 1 && h('p', { class: 'box warn' },
      'More than one patient is set to this bed. Check under Patients.'),
    here.map((p) => h('div', { class: 'occupant' },
      h('p', { class: 'name' }, p.name, p.age === null ? null : h('span', { class: 'muted' },
        ` · ${p.age} years`)),
      p.allergies
        ? h('p', { class: 'box bad' }, `Allergic to: ${p.allergies}`)
        : h('p', { class: 'muted small' }, 'No allergies recorded'))),
  ];
}

function homeView() {
  const status = h('section', { class: 'card status' });
  const list = h('div', { class: 'beds' });
  const buttons = new Map();      // bed -> its send button
  const sending = new Set();      // beds with a send request in flight
  let patients;                   // undefined: loading, null: could not load
  let visits = [];
  let lastKey = '';
  let seq = 0;

  function syncButtons() {
    const busy = Boolean(snap && !WORDS.canSend(snap.mission_state));
    const visiting = snap && snap.visit ? snap.visit.bed_id : '';
    for (const [bed, button] of buttons) {
      button.disabled = busy || sending.has(bed);
      if (!busy) button.textContent = `Send robot to Bed ${bed}`;
      else button.textContent = bed === visiting ? 'Robot is on this visit' : 'Robot is busy';
    }
  }

  async function send(bed) {
    sending.add(bed);
    syncButtons();
    try {
      await api('POST', '/api/visits', { bed_id: bed });
      toast(`The robot is going to Bed ${bed}`);
    } catch (err) {
      toast(err.message.startsWith('busy')
        ? 'The robot is busy. Wait until it is back.' : err.message, true);
    } finally {
      sending.delete(bed);
      syncButtons();
    }
  }

  function bedCard(bed) {
    const button = h('button', { class: 'btn primary big', type: 'button',
      onclick: () => send(bed) });
    buttons.set(bed, button);
    const last = visits.find((v) => v.bed_id === bed && v.ended_at);
    const result = last && WORDS.visitResult(last);
    return h('article', { class: 'card bed' },
      h('h2', { class: 'bed-title' },
        h('span', { class: 'bed-tag' }, bed), h('span', { class: 'sr-only' }, `Bed ${bed}`)),
      h('div', { class: 'bed-info' },
        bedPatients(patients, bed),
        last && h('p', { class: 'small last' },
          `Last visit: ${fmtTime(last.started_at)} `,
          h('span', { class: `tag ${result.tone}` }, result.text))),
      button);
  }

  function renderBeds() {
    buttons.clear();
    setChildren(list, beds.length ? beds.map(bedCard)
      : h('p', { class: 'box bad' }, 'Could not load the beds. Reload the page.'));
    syncButtons();
  }

  async function load() {
    const mine = ++seq;
    try {
      const [people, log] = await Promise.all([
        api('GET', '/api/patients'), api('GET', '/api/visits?limit=50')]);
      if (mine !== seq) return true;
      patients = people;
      visits = log;
    } catch (err) {
      if (mine !== seq) return true;
      if (!patients) patients = null;   // keep names already shown
      renderBeds();
      return false;
    }
    renderBeds();
    return true;
  }

  const refresh = () => {
    renderStatus(status);
    syncButtons();
    if (!snap) return;
    // Reload names and last visits when the robot starts, moves on or ends a visit.
    const key = `${snap.mission_state}:${snap.visit ? snap.visit.id : ''}`;
    if (key === lastKey) return;
    lastKey = key;
    load().then((ok) => { if (!ok && lastKey === key) lastKey = ''; });
  };

  renderBeds();
  refresh();
  if (!snap) load();
  return { root: h('div', {}, status, list), refresh };
}

VIEWS.dashboard = homeView;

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
  startWatchdog();
}

init();
