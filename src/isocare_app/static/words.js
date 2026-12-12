'use strict';

// IsoCare nurse page: turns what the robot says into words a nurse uses.
// No page access in here, so it is tested with: node --test src/isocare_app/test/words.test.js

const WORDS = (() => {
  const STATE_TEXT = {
    IDLE: 'Robot ready',
    GO_TO_BED: 'Going to the bed',
    IDENTIFY: 'Scanning wristband',
    MEASURE: 'Checking the patient',
    DECIDE: 'Checking the patient',
    WAIT_APPROVAL: 'Waiting for you',
    DISPENSE: 'Giving medicine',
    RETURN: 'Coming back',
    ALERT: 'Needs a nurse',
    GOING_HOME: 'Coming back',
    FAILED: 'Robot stopped: check it',
  };

  const STEPS = ['Going', 'Scanning', 'Checking', 'Your approval', 'Medicine', 'Returning'];
  const STEP_OF = {
    GO_TO_BED: 0, IDENTIFY: 1, MEASURE: 2, DECIDE: 2, WAIT_APPROVAL: 3, DISPENSE: 4, RETURN: 5,
  };
  const stepIndex = (state) => (state in STEP_OF ? STEP_OF[state] : -1);

  // Same rule as mission_core.can_start.
  const canSend = (state) => state === 'IDLE' || state === 'FAILED';

  const ROBOT_WARNINGS = {
    estop: 'Emergency stop is pressed',
    watchdog: 'Motors stopped for safety',
    obstacle_stop: 'Something is in the way: robot stopped',
    obstacle_slow: 'Something is near: robot slowed down',
    imu_fault: 'Direction sensor problem',
    vitals_fault: 'Patient sensor problem',
    range_fault: 'Distance sensor problem',
    gyro_cal: 'Robot is getting ready, please wait',
  };

  const VITALS = {
    HR: ['Heart rate', (v) => `${v} per minute`],
    SpO2: ['Oxygen', (v) => `${v} %`],
    temperature: ['Temperature', (v) => `${v.replace(/\s*C$/, '')} °C`],
  };

  function readVital(part) {
    let match = /^(HR|SpO2|temperature)\s+(.*)$/.exec(part);
    if (!match && /^\d+(\.\d+)?\s*C$/.test(part)) match = [part, 'temperature', part];
    if (!match) return { label: '', value: part, flag: '' };
    const [label, format] = VITALS[match[1]];
    const rest = match[2];
    if (rest === 'not measured' || rest === 'not stable') {
      return { label, value: rest, flag: 'missing' };
    }
    const marked = /^(.*?)\s*\((high|low),[^)]*\)$/.exec(rest);
    return marked
      ? { label, value: format(marked[1]), flag: marked[2] }
      : { label, value: format(rest), flag: '' };
  }

  /**
   * Split the decision summary into readings, the rule used and warnings.
   * Anything it does not recognise is kept and shown: a warning must never disappear.
   */
  function readSummary(summary) {
    const [first, ...others] = String(summary || '').split('|').map((part) => part.trim());
    const readings = first
      ? first.split(/,\s*(?![^()]*\))/).map((part) => readVital(part.trim()))
      : [];
    let why = '';
    const warnings = [];
    for (const part of others) {
      if (part.startsWith('rule: ')) why = `Doctor's rule for ${part.slice(6)}`;
      else if (part) warnings.push(part);
    }
    return { readings, why, warnings };
  }

  const ALERTS = [
    [/^serial link/, 'The robot lost contact with its sensors',
      'Go to the robot and check it. Tell the technician.'],
    [/^timed out/, 'The robot took too long',
      'Go and see where the robot is, then check the patient.'],
    [/^sensors (did|would) not start/, 'The sensors did not start',
      'Measure the patient yourself.'],
    [/drawer( \d+)? unlock/, 'The drawer did not open',
      'Check the drawer on the robot and the patient.'],
    [/^no patient is assigned/, 'No patient is set for this bed',
      'Check who is in the bed, then ask the technician to set up the robot.'],
    [/^could not reach/, 'The robot could not reach the bed',
      'Check that the way is clear, then look for the robot.'],
    [/^patient not identified/, 'The robot could not read the wristband',
      'Go to the bed and check who the patient is. Then open History and attach this visit ' +
      'to the patient.'],
    [/^wristband .* does not match/, 'The wristband does not match this bed',
      'Check who is in the bed before anything is given.'],
    [/^not approved/, 'Medicine was not given',
      'It was refused or nobody answered. Check the patient if needed.'],
    [/^could not drive (back|home)/, 'The robot could not get back',
      'Go and bring the robot back to its dock.'],
    [/^decision failed/, 'The robot could not check this patient',
      'Check the patient yourself.'],
    [/^readings unreliable/, 'The readings were not reliable',
      'Measure the patient yourself.'],
    [/^hold all drugs/, 'Do not give medicine: check this patient',
      'Go to the patient now and check them. Tell the doctor.'],
    [/^E-stop/, 'The emergency stop was pressed',
      'Check the robot and the area around it.'],
    [/^a vitals sensor/, 'A patient sensor stopped working',
      'Measure the patient yourself.'],
  ];

  function alertAdvice(reason) {
    const found = ALERTS.find(([pattern]) => pattern.test(reason));
    return found
      ? { title: found[1], todo: found[2] }
      : { title: 'The robot needs help', todo: 'Go and check the robot and the patient.' };
  }

  /** One short result line for a visit, and the colour it deserves. */
  function visitResult(visit) {
    if (!visit.ended_at) return { text: 'In progress', tone: 'warn' };
    if (visit.end_state === 'alerted') return { text: 'Needed a nurse', tone: 'warn' };
    if (visit.end_state === 'failed') return { text: 'Robot problem', tone: 'bad' };
    if (visit.end_state === 'interrupted') return { text: 'Stopped early', tone: 'bad' };
    if (visit.dispensed) return { text: 'Medicine given', tone: 'ok' };
    if (visit.approval === 'approved') {
      return { text: 'Approved, drawer did not open', tone: 'bad' };
    }
    return { text: 'No medicine', tone: '' };
  }

  return {
    STATE_TEXT, STEPS, ROBOT_WARNINGS, stepIndex, canSend, readSummary, alertAdvice, visitResult,
  };
})();

if (typeof module !== 'undefined') module.exports = WORDS;
