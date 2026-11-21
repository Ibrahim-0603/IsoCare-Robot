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

const fmtTime = (sec) => (sec ? new Date(sec * 1000).toLocaleString() : '—');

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
  button.textContent = 'Alerts on';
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
    h('button', { class: 'btn', type: 'button', onclick: enableAlerts }, 'Enable sound'));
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
    h('button', { class: 'btn accept', type: 'button', onclick: (event) => acknowledge(event.currentTarget, alert.id) },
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
      onclick: (event) => answer(event.currentTarget, approval.id, false, reason.value) },
    'Deny'),
    h('button', { class: 'btn accept', type: 'button',
      onclick: (event) => answer(event.currentTarget, approval.id, true, '') }, 'Accept')));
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
  startWatchdog();
}

init();
