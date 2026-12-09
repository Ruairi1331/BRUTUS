// Written by Kevin

/* Calibration requests, guided trial cues, and CSV export. */
const BRUTUSTrials = (() => {
  const el = id => document.getElementById(id);
  const movement = el('movement');
  const startCal = el('startCal');
  const startTrial = el('startTrial');
  const cancelTrial = el('cancelTrial');
  const cue = el('trialCue');
  const calResult = el('calResult');
  const calAvailability = el('calAvailability');
  const localDownload = el('downloadLocalTrials');
  const JOINT_IDS = ['shoulder_lift', 'shoulder_rotation', 'elbow', 'hand_grip', 'shoulder_sweep'];
  const HEADERS = ['kind', 'trial_id', 'movement', 'browser_ms', 'phase', 'boot', 'seq', 'valid',
    'A0_adc', 'A1_adc', 'A2_adc', 'A3_adc', 'A0_level', 'A1_level', 'A2_level', 'A3_level',
    'simulator_action', 'pause_reason', 'packet_age_ms', 'fault_mask', 'arduino_ready',
    ...JOINT_IDS.map(id => id + '_deg'), ...JOINT_IDS.map(id => id + '_target_deg'),
    'giga_motion_command', 'giga_pause_reason'];
  const NO_SIGNAL = ['', '', '', ''];
  let active = null;
  let calibrating = false;
  const localRows = [];

  function recordLocal(trial, kind, at, packet, action, pose) {
    const signal = kind === 'packet' ? packet : null;
    const motion = pose?.motion;
    localRows.push([kind, trial.trial, trial.movement, at.toFixed(3), trial.phase,
      packet?.boot ?? '', packet?.seq ?? '', packet?.valid ?? '',
      ...(signal?.raw ?? NO_SIGNAL), ...(signal?.level ?? NO_SIGNAL), action ?? '',
      pose?.pauseReason ?? '', pose?.packetAge?.toFixed(1) ?? '',
      packet?.fault ?? '', packet?.ready ?? '',
      ...JOINT_IDS.map((_, i) => motion ? (motion.angles[i] / 100).toFixed(2) : ''),
      ...JOINT_IDS.map((_, i) => motion ? (motion.targets[i] / 100).toFixed(2) : ''),
      packet?.motion?.command ?? '', packet?.motion?.pause ?? '']);
    localDownload.hidden = false;
  }

  function ingest(packet, now, action) {
    if (active) recordLocal(active, 'packet', now, packet, action);
  }

  function capturePose(now, packet, action, pose) {
    if (!active) return;
    const key = [active.phase, action, pose.pauseReason].join('/');
    if (key === active.lastPoseKey && now - active.lastPoseAt < 50) return;
    active.lastPoseAt = now;
    active.lastPoseKey = key;
    recordLocal(active, 'simulator', now, packet, action, pose);
  }

  function download(name, parts, type = 'text/csv;charset=utf-8') {
    const url = URL.createObjectURL(new Blob(parts, {type}));
    const link = document.createElement('a');
    link.href = url;
    link.download = name;
    link.click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  }

  localDownload.onclick = () => download('BRUTUS-browser-trials.csv', [
    HEADERS.join(',') + '\r\n', localRows.map(row => row.join(',')).join('\r\n') + '\r\n',
  ]);

  async function post(path, data) {
    const response = await fetch(path, {
      method: 'POST',
      headers: {'X-Brutus-Control': '1', 'Content-Type': 'application/json'},
      body: JSON.stringify(data),
    });
    const {message} = await response.json();
    if (!response.ok) throw new Error(message);
    return message;
  }

  function cancel(message = 'Trial cancelled.') {
    if (!active) return;
    const trial = active;
    active = null;
    cue.textContent = message;
    markCue(trial, 'cancel');
  }

  function markCue(trial, phase) {
    trial.phase = phase;
    recordLocal(trial, 'cue', performance.now());
  }

  function refresh(packet, stopped) {
    let block = '';
    if (!packet) block = 'Waiting for fresh GIGA data.';
    else if (stopped) block = 'Release STOP to start calibration.';
    else if (packet.stage < 10) block = 'Calibration is running. Follow the cues above.';
    else if (active) block = 'Finish or cancel the trial before calibrating.';
    startCal.disabled = Boolean(block) || calibrating;
    calAvailability.textContent = block;
    startTrial.disabled = !packet?.ready || stopped || calibrating || Boolean(active);
    cancelTrial.disabled = movement.disabled = Boolean(active);
    el('trialAvailability').textContent = active && !packet ? 'Live data interrupted. The trial is still recording.' :
      packet && !packet.ready && !stopped ? (active ? 'GIGA paused. The trial is still recording.' :
        'Finish calibration and relax to arm.') : '';
  }

  startCal.onclick = async () => {
    calibrating = true;
    startCal.disabled = true;
    calResult.textContent = 'Requesting calibration…';
    try {
      calResult.textContent = await post('/calibrate', {});
    } catch (error) {
      calResult.textContent = error.message;
    } finally {
      calibrating = false;
    }
  };

  function waitForCue(trial, prompt, duration) {
    return new Promise(resolve => {
      const until = performance.now() + duration * 1000;
      function frame(now) {
        if (active !== trial || now >= until) {
          resolve();
          return;
        }
        const text = prompt + ' · ' + Math.ceil((until - now) / 1000) + ' s';
        if (cue.textContent !== text) cue.textContent = text;
        requestAnimationFrame(frame);
      }
      requestAnimationFrame(frame);
    });
  }

  function cuePhases(label, movement) {
    if (movement === 'rest') return [['rest', 'Stay relaxed', 60]];
    const startsOn = {raised_right_to_left: 'right', raised_left_to_right: 'left'}[movement];
    if (startsOn) {
      const endsOn = startsOn === 'right' ? 'left' : 'right';
      return [
        ['rest', 'Relax with the arm lowered', 2],
        ['prepare', 'Raise the arm on your ' + startsOn + ' and hold it there', 3],
        ['move', 'Sweep from your ' + startsOn + ' to your ' + endsOn + ' at the same height', 2],
        ['hold', 'Hold on your ' + endsOn, 2],
        ['return', 'Lower your arm slowly', 2],
        ['relax', 'Relax', 3],
      ];
    }
    return [
      ['rest', 'Relax', 2], ['move', label, 2], ['hold', 'Hold position', 2],
      ['return', 'Return slowly', 2], ['relax', 'Relax', 3],
    ];
  }

  startTrial.onclick = async () => {
    if (active || startTrial.disabled) return;
    const trial = {
      trial: crypto.randomUUID(), movement: movement.value, phase: '',
      lastPoseKey: '', lastPoseAt: -Infinity,
    };
    const action = movement.options[movement.selectedIndex].text;
    const phases = cuePhases(action, trial.movement);
    active = trial;
    startTrial.disabled = true;
    try {
      for (const [phase, prompt, seconds] of phases) {
        if (active !== trial) return;
        cue.textContent = prompt;
        markCue(trial, phase);
        await waitForCue(trial, prompt, seconds);
      }
      if (active === trial) {
        markCue(trial, 'end');
        cue.textContent = 'Trial saved. Choose the next cue.';
      }
    } catch (error) {
      if (active === trial) cancel(error.message);
    } finally {
      if (active === trial) active = null;
    }
  };
  cancelTrial.onclick = () => cancel();
  return {refresh, ingest, capturePose, cancel, isActive: () => !!active, isCalibrating: () => calibrating, post, download};
})();
