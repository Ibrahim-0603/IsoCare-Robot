'use strict';

// Plain-words helpers of the nurse page. Run with: node --test src/isocare_app/test/words.test.js

const test = require('node:test');
const assert = require('node:assert');
const words = require('../static/words.js');

test('readings get full names and units', () => {
  const out = words.readSummary('HR 72, SpO2 98, temperature 38.6 C');
  assert.deepStrictEqual(out.readings.map((r) => [r.label, r.value, r.flag]), [
    ['Heart rate', '72 per minute', ''],
    ['Oxygen', '98 %', ''],
    ['Temperature', '38.6 °C', ''],
  ]);
  assert.deepStrictEqual(out.warnings, []);
});

test('a bare temperature (the fake robot) is still recognised', () => {
  const out = words.readSummary('HR 72, SpO2 98, 38.6 C');
  assert.strictEqual(out.readings[2].label, 'Temperature');
});

test('high and low marks, the rule and the allergy warning are all kept', () => {
  const out = words.readSummary(
    'HR 112 (high, note), SpO2 92 (low, note), temperature not measured' +
    ' | rule: paracetamol (temperature at least 38.0)' +
    ' | allergies not on record, please confirm');
  assert.deepStrictEqual(out.readings.map((r) => r.flag), ['high', 'low', 'missing']);
  assert.strictEqual(out.why, "Doctor's rule for paracetamol (temperature at least 38.0)");
  assert.deepStrictEqual(out.warnings, ['allergies not on record, please confirm']);
});

test('text it does not understand is shown, never dropped', () => {
  const out = words.readSummary('something new | another thing');
  assert.deepStrictEqual(out.readings, [{ label: '', value: 'something new', flag: '' }]);
  assert.deepStrictEqual(out.warnings, ['another thing']);
  assert.deepStrictEqual(words.readSummary('').readings, []);
});

test('every alert reason of the robot gets a title and something to do', () => {
  const cases = {
    'serial link to the ESP32 lost': /lost contact/i,
    'timed out driving to the bed': /too long/i,
    'sensors did not start measuring': /sensors did not start/i,
    'sensors would not start: busy': /sensors did not start/i,
    'drawer unlock got no answer': /drawer did not open/i,
    'drawer 1 unlock refused: jammed': /drawer did not open/i,
    'no patient is assigned to bed A': /no patient/i,
    'could not reach bed A: blocked': /could not reach/i,
    'patient not identified: no QR in view': /could not read the wristband/i,
    'wristband P002 does not match bed A (P001)': /does not match/i,
    'not approved: declined': /not given/i,
    'could not drive back to the dock: blocked': /could not get back/i,
    'could not drive home: blocked': /could not get back/i,
    'decision failed: no vitals': /check this patient/i,
    'readings unreliable after re-measuring': /not reliable/i,
    'hold all drugs: HR 150 is above the danger limit 140': /do not give/i,
    'E-stop pressed': /emergency stop/i,
    'a vitals sensor stopped responding': /patient sensor/i,
    'a reason nobody has written yet': /needs help/i,
  };
  for (const [reason, title] of Object.entries(cases)) {
    const advice = words.alertAdvice(reason);
    assert.match(advice.title, title, reason);
    assert.ok(advice.todo.length > 0, reason);
  }
});

test('visit steps follow the mission states', () => {
  assert.strictEqual(words.stepIndex('GO_TO_BED'), 0);
  assert.strictEqual(words.stepIndex('DECIDE'), 2);
  assert.strictEqual(words.stepIndex('WAIT_APPROVAL'), 3);
  assert.strictEqual(words.stepIndex('RETURN'), 5);
  assert.strictEqual(words.stepIndex('IDLE'), -1);
  assert.strictEqual(words.stepIndex('ALERT'), -1);
});

test('the robot takes a new visit only when idle or failed', () => {
  assert.strictEqual(words.canSend('IDLE'), true);
  assert.strictEqual(words.canSend('FAILED'), true);
  assert.strictEqual(words.canSend('RETURN'), false);
});

test('a visit result never claims medicine was given without the drawer opening', () => {
  const base = { ended_at: 1, end_state: 'completed', dispensed: 0, approval: '' };
  assert.strictEqual(words.visitResult({ ...base, dispensed: 1 }).text, 'Medicine given');
  assert.strictEqual(words.visitResult(base).text, 'No medicine');
  assert.strictEqual(words.visitResult({ ...base, approval: 'approved' }).text,
    'Approved, drawer did not open');
  assert.strictEqual(words.visitResult({ ...base, end_state: 'alerted' }).text, 'Needed a nurse');
  assert.strictEqual(words.visitResult({ ...base, end_state: 'failed' }).text, 'Robot problem');
  assert.strictEqual(words.visitResult({ ...base, end_state: 'interrupted' }).text,
    'Stopped early');
  assert.strictEqual(words.visitResult({ ...base, ended_at: null }).text, 'In progress');
});
