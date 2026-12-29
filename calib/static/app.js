// Open Duck calibration wizard: page logic. Talks to the Flask API (polls /api/status at
// 2.5 Hz) and drives the 3D viewer (viewer.js): the solid duck mirrors the real robot's
// joint angles, the orange ghost shows what to expect, the arrow the direction.
import { DuckViewer, profile } from './viewer.js';

const STEP = {
  connect: { title: 'Connect', sub: 'Bus, battery and sensors' },
  stand:   { title: 'On the stand', sub: 'Feet in the air, legs locked' },
  legs:    { title: 'Which leg is which', sub: 'Left and right, the duck’s own' },
  signs:   { title: 'Check movements', sub: 'Which servo moves which joint, and which way' },
  verify:  { title: 'Joint directions', sub: 'Each joint the way the crouch moves it' },
  home:    { title: 'Auto homing', sub: 'Zeros from the stops, then by hand if needed' },
  crouch:  { title: 'Home crouch', sub: 'The standing pose, all ten joints together' },
  save:    { title: 'Save & apply', sub: 'Write the calibration' },
};
const JOINT_HELP = {
  left_hip_yaw: 'turns the whole left leg about the vertical axis (toes in / toes out)',
  left_hip_roll: 'swings the left leg sideways (away from / toward the other leg)',
  left_hip_pitch: 'swings the left thigh forward / backward',
  left_knee: 'bends the left knee (shin forward / backward)',
  left_ankle: 'tips the left foot (toes up / toes down)',
  right_hip_yaw: 'turns the whole right leg about the vertical axis (toes in / toes out)',
  right_hip_roll: 'swings the right leg sideways (away from / toward the other leg)',
  right_hip_pitch: 'swings the right thigh forward / backward',
  right_knee: 'bends the right knee (shin forward / backward)',
  right_ankle: 'tips the right foot (toes up / toes down)',
};
const VERIFY_WHAT = { hip_yaw: 'toes out', hip_roll: 'leg out, away from the other leg', hip_pitch: 'thigh forward, toward the crouch',
  knee: 'knee bending, toward the crouch', ankle: 'foot tipping, toward the crouch' };
const STAND_Z = 0.30;
let homeStand = false, homeKp = 'firm';   // auto-homing step: the clearance box, the push (firm = kp 24, as the manual stop checks)

let S = null, view = null, busy = false, lastStep = null, lastKey = '';
const FLASH_MS = 2400;        // as long as the adjflash animation in index.html
let flashAt = -FLASH_MS;      // when "Adjust by hand" last pointed at the final adjustment
let ptr = null;               // where the pointer last was: the card under it is the one being read
for (const ev of ['pointermove', 'pointerdown']) addEventListener(ev, e => { ptr = [e.clientX, e.clientY]; }, { passive: true });
let signJoint = null, verifyJoint = null, picker = false, hover = null, wiggled = {};
let summaryHtml = '';      // the save step's table, kept so a re-render does not flash "loading"
let viewer = null, viewerOk = false, lastSceneKey = '', lastCamKey = '', lastCam = null, userRot = null, renderedStep = null;

const $ = id => document.getElementById(id);
const esc = s => String(s == null ? '' : s).replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
const jn = n => String(n).replace(/_/g, ' ');
const kindOf = n => String(n).replace(/^(left|right)_/, '');
const fmt = (v, d = 3) => (v == null || isNaN(v)) ? '–' : Number(v).toFixed(d);
const deg = v => v == null ? '–' : (v * 57.2958).toFixed(1) + '°';
const sgn = s => s == null ? '?' : (s > 0 ? '+' : '−');
// Only touch the DOM when the markup changed: the page polls at 2.5 Hz, and writing the same
// markup again would drop hover states, text selections and clicks that straddle a refresh.
function setHTML(el, html) { if (el && el._h !== html) { el._h = html; el.innerHTML = html; } }
const CHECK = '<svg viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="2.3" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M3.4 8.5l3 3 6.2-6.8"/></svg>';
// The page's own dialog in place of the browser's yes/no box. Resolves true only from the confirm
// button; Cancel, Escape and a click outside the card all mean no. The step area cannot be used
// while it is open; E-STOP stays on top and usable.
function ask(message, opts) {
  const o = opts || {};
  return new Promise(resolve => {
    const m = $('modal'), ok = $('mok'), no = $('mno'), page = $('layout'), before = document.activeElement;
    $('mtitle').textContent = o.title || 'Please confirm';
    $('mbody').textContent = message;
    ok.textContent = o.ok || 'Confirm';
    ok.className = o.danger ? 'bad' : 'primary';
    no.textContent = o.cancel || 'Cancel';
    const done = v => {
      m.classList.remove('open');
      page.inert = false;
      ok.onclick = no.onclick = m.onmousedown = null;
      document.removeEventListener('keydown', onKey, true);
      if (before && before.isConnected && before.focus) before.focus();
      resolve(v);
    };
    const onKey = e => { if (e.key === 'Escape') { e.preventDefault(); e.stopPropagation(); done(false); } };
    ok.onclick = () => done(true);
    no.onclick = () => done(false);
    m.onmousedown = e => { if (e.target === m) done(false); };
    document.addEventListener('keydown', onKey, true);
    page.inert = true;
    m.classList.add('open');
    (o.danger ? no : ok).focus();
  });
}

function toast(msg, kind) {
  const t = $('toast'); t.textContent = msg; t.className = kind || 'err'; t.style.display = 'block';
  clearTimeout(t._h); t._h = setTimeout(() => t.style.display = 'none', 6000);
}
async function post(path, body) {
  busy = true; render();
  try {
    const r = await fetch(path, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body || {}) });
    const j = await r.json();
    if (!j.ok) { toast(j.error || 'failed'); return null; }
    return j.result === undefined ? true : j.result;
  } catch (e) { toast('request failed: ' + e); return null; }
  finally { busy = false; await poll(); }
}
let silent = 0;      // status requests in a row that got no answer
async function poll() {
  try { const r = await fetch('/api/status'); S = await r.json(); silent = 0; }
  catch (e) { silent++; if (S && silent === 3) renderHeader(); return; }
  if (S.step !== lastStep) {
    // "Use these zeros" and a saved final adjustment complete the Auto homing step, but the page
    // stays on it: the result and the final adjustment by eye are there. Next leads on to the crouch.
    const stay = view === 'home' && lastStep === 'home' && S.step === 'crouch';
    if (!stay) view = S.step;
    lastStep = S.step;
  }
  render();
}
function go(step) { view = step; picker = false; hover = null; render(); }
Object.assign(window, { post, go,
  // Opens the Auto homing step at the final adjustment by eye and outlines it for a moment.
  showAdjust: () => {
    flashAt = Date.now(); lastKey = '';
    go('home');
    // In the next frame: asking for a frame also wakes a pane that draws lazily, where a smooth
    // scroll started right here was seen to wait a second or more before it moved.
    requestAnimationFrame(() => {
      const el = $('adjSec');
      if (el) el.scrollIntoView({ behavior: matchMedia('(prefers-reduced-motion: reduce)').matches ? 'auto' : 'smooth', block: 'start' });
    });
  },
  setHover: (j) => { hover = j; render(); },
  setHomeStand: async (v) => { homeStand = v; render(); await post('/api/stand', { confirmed: v }); },
  setHomeKp: (k) => { homeKp = k; render(); },
  homeStart: async () => { const kp = (S.home_kp_choices || {})[homeKp]; await post('/api/home/start', { kp, stand: homeStand }); },
  homeApply: async () => {
    const res = (S.home && S.home.results) || {};
    const bad = Object.entries(res).filter(([, r]) => r.status === 'fail').map(([n]) => jn(n));
    if (bad.length && !await ask(bad.join(', ') + ' failed and get no zero. The crouch needs all ten, so the homing has to run again for them.\n\nUse the zeros for the other joints now?', { title: 'Some joints have no zero', ok: 'Use the other zeros' })) return;
    await post('/api/home/apply');
  },
  homeDiscard: async () => {
    const H = S.home || {};
    const used = H.applied && !(H.applied.skipped && H.applied.skipped.length);
    if (!await ask(used
      ? 'The zeros already in use stay in use. Only the table of stop readings is cleared.'
      : 'The results of this homing run are thrown away without being used.' + (S.has_zero ? ' The zeros in use before it stay.' : ' No zeros are set then: the homing has to run again.'),
      { title: used ? 'Clear the result table?' : 'Discard this homing run?', ok: used ? 'Clear the table' : 'Discard', danger: !used })) return;
    await post('/api/home/clear');
  },
  adjustAll: async () => {
    if (!await ask('All ten leg joints go limp so you can set them straight by hand.\n\nWhen you save, every joint is read where it is, so all ten have to be straight then, also the ones that looked fine. To fix only one or two joints, use their own Release buttons instead: the others stay held and keep their zero.\n\nIs the duck on its stand, feet in the air?', { title: 'Release all ten joints?', ok: 'Yes, release all ten' })) return;
    await post('/api/adjust/free');
  },
  adjustSave: async () => {
    // Says exactly which zeros change before anything is written: a released joint that merely
    // sagged would otherwise get a new zero without the user noticing.
    const A = S.adjust || {}, free = A.free || [];
    const off = free.map(n => [n, S.model && S.model[n] != null ? S.model[n] * 57.2958 : null]);
    const chg = off.filter(([, d]) => d != null && Math.abs(d) >= A.keep_deg);
    const keep = off.filter(([, d]) => d == null || Math.abs(d) < A.keep_deg).map(([n]) => jn(n));
    let msg;
    if (!chg.length) msg = `No released joint is more than ${A.keep_deg}° from its zero, so no zero changes. Hold the joints again?`;
    else {
      const big = chg.filter(([, d]) => Math.abs(d) > A.warn_deg).map(([n]) => jn(n));
      msg = `New zero for ${chg.length === 1 ? 'this joint' : 'these ' + chg.length + ' joints'} (where the joint is now, measured from its present zero):\n`
        + chg.map(([n, d]) => `   ${jn(n)}   ${fmtS(d)}`).join('\n')
        + (keep.length ? `\n\nKeep their zero: ${keep.join(', ')}.` : '')
        + (big.length ? `\n\nMore than ${A.warn_deg}° on ${big.join(', ')}: that is more than a leftover, look at that joint again.` : '')
        + `\n\nEvery joint in the list has to be straight right now, also one you did not touch (a released joint can sag by itself). Save?`;
    }
    if (!await ask(msg, { title: chg.length ? 'Save this pose as the zeros?' : 'No zero changes', ok: chg.length ? 'Save' : 'Hold the joints again' })) return;
    await post('/api/adjust/save');
  },
  adjustUndo: async () => {
    if (!await ask('The hand adjustment is dropped and every joint goes back to its zero from the stops. Legs that are held move by the difference.', { title: 'Undo the hand adjustment?', ok: 'Undo' })) return;
    await post('/api/adjust/undo');
  },
  adjustUndoOne: async (n) => {
    if (!await ask(`The ${jn(n)} goes back to its zero from the stops. If the joint is held it moves by the difference.`, { title: 'Undo this joint?', ok: 'Undo' })) return;
    await post('/api/adjust/undo', { joints: [n] });
  },
  pick: (j) => { signJoint = j; picker = false; hover = null; render(); },
  pickVerify: (j) => { verifyJoint = j; render(); },
  togglePicker: () => { picker = !picker; hover = null; render(); },
  moved: async (j, m) => { picker = false; hover = null; const r = await post('/api/moved', { joint: j, moved: m }); if (r && r.remapped) { signJoint = m; render(); } },
  wiggle: async (j) => { const r = await post('/api/wiggle', { joint: j }); if (r) wiggled[j] = r.moved; },
  verifyOther: async (j) => {
    if (!await ask('The ' + jn(j) + ' goes back to Check movements. Its servo and direction will be asked again.', { title: 'A different joint moved?', ok: 'Send it back' })) return;
    await post('/api/verify/answer', { joint: j, answer: 'other' }); signJoint = j; view = 'signs'; render();
  },
  crouchBad: async () => { await post('/api/crouch_result', { ok: false }); view = 'verify'; render(); },
  patchHwi: async () => {
    if (!await ask('The servo ID table and the joint signs inside the runtime HWI (rustypot_position_hwi.py) are rewritten. A .bak copy is made first.', { title: 'Patch the runtime HWI?', ok: 'Patch' })) return;
    await post('/api/patch_hwi'); loadSummary();
  },
  applyCfg: async () => { await post('/api/apply'); loadSummary(); },
  setView: (name) => { if (viewer) { viewer.setView(name, false, sceneFor().camJoint); lastCam = name; markCam(name); } },
  toggleRot: () => { userRot = userRot === null ? !(sceneFor().rot) : !userRot; applyRot(); },
});

// ---- header, stepper, live panel ---------------------------------------------------------
// what the server says about the battery, unless it is only the plain reading (shown already)
function gateNote(S) { const g = S.voltage_gate ? S.voltage_gate[1] : ''; return g && !/^battery [\d.]+ V$/.test(g) ? g : ''; }
function chip(text, cls, plain) { return `<span class="chip ${cls || ''}">${plain ? '' : '<i></i>'}${text}</span>`; }
function renderHeader() {
  const vcls = S.voltage == null ? 'warn' : (S.voltage < 6.9 ? 'err' : (S.voltage < 7.4 ? 'warn' : 'ok'));
  const imuOk = S.imu && !S.imu.error;
  let h = silent >= 3 ? chip('the app is not answering: values on this page are old', 'err') : '';
  h += S.connected ? chip('bus ' + esc(S.port), 'ok') : chip('not connected', 'err');
  h += chip(S.voltage == null ? 'battery ?' : S.voltage.toFixed(2) + ' V', vcls);
  h += S.controlled.length ? chip(`torque on · ${S.controlled.length} leg servos · kp ${S.kp}`, 'cur') : chip('no leg servo driven', '');
  if (S.moving) h += chip('moving', 'warn');
  if (S.connected) h += imuOk ? chip('IMU ok', 'ok') : chip('IMU missing', 'warn');
  if (S.feet) h += chip(`feet <span class="fd ${S.feet[0] ? 'on' : ''}" title="left foot switch"></span><span class="fd ${S.feet[1] ? 'on' : ''}" title="right foot switch"></span>`, '', true);
  if (S.bus_errors) h += chip('bus errors ' + S.bus_errors, 'warn');
  if (S.fault) h += chip(esc(S.fault), 'err');
  setHTML($('chips'), h);
  setHTML($('modeTag'), S.fake ? '<span class="modetag" title="No hardware: the app is talking to its built-in simulated duck">Fake robot</span>' : '');
}
function renderSteps() {
  const nd = S.steps.filter(s => S.done.includes(s)).length;
  setHTML($('progress'), `<div class="ph"><span>Progress</span><b>${nd} / ${S.steps.length}</b></div><div class="pbar ${nd === S.steps.length ? 'full' : ''}"><i style="width:${(100 * nd / S.steps.length).toFixed(0)}%"></i></div>`);
  setHTML($('steps'), S.steps.map((s, i) => {
    const done = S.done.includes(s), cur = view === s;
    return `<button class="step ${done ? 'done' : ''} ${cur ? 'cur' : ''}" ${cur ? 'aria-current="step"' : ''} onclick="go('${s}')">
      <span class="n">${done ? CHECK : i + 1}</span><span class="t"><b>${STEP[s].title}</b><small>${STEP[s].sub}</small></span></button>`;
  }).join(''));
}
function renderLive() {
  const v = S.voltage, pct = v == null ? 0 : Math.max(0, Math.min(100, (v - 6.6) / (8.4 - 6.6) * 100));
  const vcls = v == null ? 'warn' : (v < 6.9 ? 'err' : (v < 7.4 ? 'warn' : 'ok'));
  const imu = S.imu, imuOk = imu && !imu.error;
  const gNote = gateNote(S);
  const bcls = v == null ? '' : (vcls === 'ok' ? 'ok' : vcls === 'err' ? 'err' : 'cur');
  let top = `<div class="lcard"><div class="lhead">Battery<span class="pill ${bcls}">${v == null ? 'no reading' : vcls === 'ok' ? 'good' : vcls === 'warn' ? 'low' : 'too low'}</span></div>
    <span class="big">${v == null ? '–' : v.toFixed(2)}<small>V</small></span>
    <div class="gauge"><div class="bar ${vcls}" style="width:${pct.toFixed(0)}%"></div></div>
    <div class="gscale"><span>6.6 V</span><span>8.4 V</span></div>${gNote ? `<div class="lnote">${esc(gNote)}</div>` : ''}</div>`;
  if (imuOk) {
    const bx = Math.max(-30, Math.min(30, imu.roll * 5)), by = Math.max(-30, Math.min(30, imu.pitch * 5));
    const lvl = Math.abs(imu.pitch) < 1 && Math.abs(imu.roll) < 1;
    top += `<div class="lcard"><div class="lhead">Trunk IMU<span class="pill ${lvl ? 'ok' : ''}">${lvl ? 'level' : 'tilted'}</span></div><div class="imu"><div class="bubble"><i class="ring"></i><div class="dot ${lvl ? 'lvl' : ''}" style="transform:translate(${bx}px,${by}px)"></div></div>
      <div><span class="k">Pitch</span><span class="big">${fmt(imu.pitch, 1)}<small class="deg">°</small></span><span class="u">nose down +</span></div>
      <div><span class="k">Roll</span><span class="big">${fmt(imu.roll, 1)}<small class="deg">°</small></span><span class="u">right down +</span></div></div>
      <div class="lnote mono">accel ${imu.accel.join(', ')} m/s²</div></div>`;
  } else if (S.connected) {
    top += `<div class="lcard warn"><div class="lhead">Trunk IMU<span class="pill cur">missing</span></div><div>${esc((imu && imu.error) || S.imu_error || 'not available')}</div></div>`;
  }
  if (S.feet) top += `<div class="lcard"><div class="lhead">Foot switches</div><div class="lrow">${chip('left ' + (S.feet[0] ? 'pressed' : 'free'), S.feet[0] ? 'ok' : '')}${chip('right ' + (S.feet[1] ? 'pressed' : 'free'), S.feet[1] ? 'ok' : '')}</div></div>`;
  setHTML($('liveTop'), top);
  let rows = `<tr><th>joint</th><th title="servo ID on the bus">id</th><th title="direction: the sign between the servo and the model">dir</th><th title="servo reading, rad">raw</th><th title="joint angle from its zero">angle</th></tr>`, legSide = '';
  for (const n of S.leg) {
    const sg = S.signs[n], sd = n.startsWith('left') ? 'Left leg' : 'Right leg';
    if (sd !== legSide) { legSide = sd; rows += `<tr class="grp"><td colspan="5">${sd}</td></tr>`; }
    rows += `<tr><td title="${jn(n)}${S.verified[n] ? ': direction checked' : ''}">${jn(kindOf(n))}${S.verified[n] ? `<span class="ck">${CHECK}</span>` : ''}</td><td class="dim">#${S.ids[n]}</td><td>${sg == null ? '' : `<span class="sg">${sgn(sg)}</span>`}</td>
      <td class="mono">${fmt(S.present[n])}</td><td class="mono">${S.model[n] == null ? '–' : deg(S.model[n])}</td></tr>`;
  }
  setHTML($('liveJoints'), rows);
  const H = S.head;
  if (H) {
    let hr = `<tr><th>joint</th><th title="servo ID on the bus">id</th><th title="servo reading, rad">raw</th><th>from zero</th></tr>`;
    for (const n of H.joints) {
      const a = H.angle ? H.angle[n] : null;
      hr += `<tr><td>${jn(n)}</td><td class="dim">#${H.ids[n]}</td><td class="mono">${fmt(S.present[n])}</td><td class="mono">${a == null ? '–' : deg(a)}</td></tr>`;
    }
    const zero = H.zero_source === 'app' ? `zero set here at ${esc(H.zero_time || '?')}; Save &amp; apply writes it to the robot`
      : (H.zero_source === 'config' ? `zero from the robot's config` : 'no zero yet');
    setHTML($('liveHead'), `<div class="lrow" style="margin-bottom:8px">${H.held ? chip('held · kp ' + H.kp, 'cur') : chip('not held by this session', '')}</div>
      <table>${hr}</table><div class="lnote">${zero}</div>`);
    for (const id of ['headHoldBtn', 'headRelBtn', 'headZeroBtn']) $(id).disabled = !S.connected;
  }
  const lg = $('log'), lh = (S.log || []).map(l => { const m = /^(\d\d:\d\d:\d\d)\s+([\s\S]*)$/.exec(l); return m ? `<span class="t">${m[1]}</span>  ${/^ERROR\b/.test(m[2]) ? `<span class="e">${esc(m[2])}</span>` : esc(m[2])}` : esc(l); }).join('\n');
  if (lg._h !== lh) { lg._h = lh; lg.innerHTML = lh; lg.scrollTop = lg.scrollHeight; }
}

// ---- the step card -------------------------------------------------------------------------
const warnings = () => (S.warnings || []).map(w => `<div class="box warn">${esc(w)}</div>`).join('');
const box = (kind, html) => `<div class="box ${kind}">${html}</div>`;
const steps = (items) => `<ol class="todo">${items.map(i => `<li>${i}</li>`).join('')}</ol>`;
const tagRow = (cur, doneFn, pickFn) => `<div class="tags">${S.leg.map(n => `<span class="tag ${n === cur ? 'cur' : (doneFn(n) ? 'ok' : '')}" onclick="${pickFn}('${n}')">${jn(n)} <small>#${S.ids[n]}</small>${doneFn(n) ? `<span class="ck">${CHECK}</span>` : ''}</span>`).join('')}</div>`;

// Final adjustment by eye, in the Auto homing step under the result table: joints are released, set straight by
// hand, and saved as the zeros. The live angle cells are filled by renderAdjLive() on every poll.
const fmtS = v => (v > 0 ? '+' : '') + Number(v).toFixed(1) + '°';
function adjustBox(dis, sp, running) {
  const A = S.adjust || {};
  if (!A.can) return '';
  const free = A.free || [], held = A.held || [], dd = A.delta_deg || {}, any = free.length > 0, all = free.length === S.leg.length;
  const off = running || !S.connected || !S.stand_confirmed ? 'disabled' : '';
  const rows = S.leg.map(n => {
    const f = free.includes(n);
    return `<tr class="${f ? 'hov' : ''}"><td><b>${jn(n)}</b> <small class="dim">#${S.ids[n]}</small></td>
      <td>${f ? '<span class="adj">released</span>' : (held.includes(n) ? 'held' : '<span class="dim" title="This session of the app is not holding the joint. Its servo can still be on from an earlier run.">not held by the app</span>')}</td>
      <td class="mono" id="adjNow_${n}">–</td>
      <td class="mono">${dd[n] == null ? '' : `<span class="adj">${fmtS(dd[n])}</span>`}</td>
      <td>${f ? '' : `<button ${dis} ${off} onclick="post('/api/adjust/free',{joints:['${n}']})">Release</button>`}${!f && dd[n] != null ? ` <button ${dis} ${running || any ? 'disabled' : ''} onclick="adjustUndoOne('${n}')">Undo</button>` : ''}</td></tr>`;
  }).join('');
  const setByHand = Object.keys(dd).length
    ? box('ok', `Set by hand at ${esc(A.time || '?')}: ${S.leg.filter(n => dd[n] != null).map(n => `${jn(n)} <b>${fmtS(dd[n])}</b>`).join(', ')} against the zeros from the stops. The crouch and Save &amp; apply use these zeros.
        <div class="row"><button ${dis} ${running || any ? 'disabled' : ''} onclick="adjustUndo()">Undo: back to the zeros from the stops</button></div>`) : '';
  const lit = Date.now() - flashAt;
  return `<section id="adjSec" class="adjsec${lit < FLASH_MS ? ' flash' : ''}"${lit < FLASH_MS ? ` style="animation-delay:-${lit}ms"` : ''}>
    <h2>Final adjustment by eye <small>optional · set the zeros by hand</small></h2>
    <p>The homing puts every joint where the design says. A small leftover can remain that only the eye catches. Look at the duck standing straight: thigh and shin in one line, feet flat and level, toes pointing ahead, both legs the same. If something looks off, release the joints, set them straight by hand and save: that pose becomes the zeros. The zeros from the stops are kept, so this can be undone.</p>
    ${S.stand_confirmed ? '' : box('warn', 'Tick the box above first (the duck is on its stand, feet in the air): released legs go limp.')}
    ${any ? box('warn', `<b>Released: ${all ? 'all ten joints' : free.map(jn).join(', ')}.</b> Set them straight by eye${all ? '' : '; the other joints hold and keep the leg rigid'}. The table shows how far each joint is from its present zero; a joint left within ${A.keep_deg}° of it keeps that zero. Keep the legs still and your fingers clear of the joints when you press Save: the servos switch on again where they are.`) : ''}
    <div class="row">${any
      ? `<button class="good" ${dis} onclick="adjustSave()">${sp}Save this pose as the zeros</button>
         <button ${dis} onclick="post('/api/adjust/cancel')">Cancel: hold again, back to straight</button>
         ${all ? '' : `<button ${dis} ${off} onclick="adjustAll()">Release all ten joints</button>`}`
      : `<button ${dis} ${off} onclick="post('/api/goto',{pose:'zero',kp:20})">Stand straight</button>
         <button class="primary" ${dis} ${off} onclick="adjustAll()">${sp}Release all ten joints</button>`}</div>
    <div id="adjHint" class="dim"></div>
    <table class="nudge"><tr><th>joint</th><th>now</th><th>from its zero</th><th>set by hand</th><th></th></tr>${rows}</table>
    <p class="dim">To change one joint only, use its Release button: the other nine stay held. No motor moves a joint for this adjustment; only Stand straight, Cancel and Undo drive the legs.</p>
    ${setByHand}</section>`;
}
function renderAdjLive() {
  const A = S.adjust;
  if (!A || view !== 'home' || !$('adjHint')) return;
  let far = null;
  for (const n of S.leg) {
    const el = $('adjNow_' + n), a = S.model ? S.model[n] : null;
    if (!el) continue;
    if (a == null) { el.textContent = '–'; continue; }
    const d = a * 57.2958, f = (A.free || []).includes(n);
    el.textContent = fmtS(d);
    el.className = 'mono' + (f && Math.abs(d) >= A.keep_deg ? ' adj' : '');
    if (!far || Math.abs(d) > Math.abs(far[1])) far = [n, d];
  }
  const free = (A.free || []).length, held = (A.held || []).length;
  let hint = '';
  if (free) hint = 'Orange = that joint is off its zero and gets a new zero when you save.';
  else {
    // After a restart of the app the servos can still be on: the app cannot see that.
    if (!held) hint = 'The app is not holding the legs now (they can still be stiff from an earlier run). Stand straight takes hold of them and moves them to their zeros slowly; Release lets them go. ';
    if (far && Math.abs(far[1]) > 3) hint += `The legs are not straight now (${jn(far[0])} ${fmtS(far[1])})` + (held ? '. Stand straight moves them there slowly; or release them and straighten them by hand.' : '.');
  }
  $('adjHint').textContent = hint;
}

function guide() {
  const dis = busy ? 'disabled' : '';
  const sp = busy ? '<span class="spin"></span>' : '';
  if (view === 'connect') return `
    <p>Opens the servo bus, reads the battery and checks that all 14 motors, the IMU and the foot switches answer. <b>Nothing moves</b> and no torque changes.</p>
    ${steps(['Battery plugged in, servo board connected to the Pi.', 'Press Connect.'])}
    <div class="row"><button class="primary" ${dis} onclick="post('/api/connect')">${sp}${S.connected ? 'Reconnect' : 'Connect'}</button></div>
    ${S.connected ? box('ok', `Connected on <b>${esc(S.port)}</b>. Battery <b>${S.voltage == null ? '?' : S.voltage.toFixed(2) + ' V'}</b>.`) : ''}
    ${S.connected && gateNote(S) ? box(S.voltage_gate[0] ? 'warn' : 'err', esc(gateNote(S).replace(/^./, c => c.toUpperCase()))) : ''}
    ${S.imu_error ? box('warn', esc(S.imu_error) + ' — this wizard does not need the IMU; the walk does. Reseat its wires and press Reconnect.') : ''}`;
  if (view === 'stand') return `
    <p>Put the duck on its stand so the body is supported and <b>both feet hang free in the air</b>. The legs can be in any pose. The head stays exactly as it is during the whole calibration.</p>
    ${steps(['Duck on the stand, nothing under the feet.', 'Tick the box, then press Lock: the ten leg servos switch on and hold <b>exactly where they are</b>. Nothing moves. From here on the wizard moves the legs itself.'])}
    <label class="chk"><input type="checkbox" ${S.stand_confirmed ? 'checked' : ''} onchange="post('/api/stand',{confirmed:this.checked})"> The robot is on its stand, feet in the air</label>
    <div class="row"><button class="primary" ${dis} ${S.stand_confirmed ? '' : 'disabled'} onclick="post('/api/lock')">${sp}Lock the legs where they are</button>
      <button ${dis} onclick="post('/api/release')">Release (legs go limp)</button></div>
    ${S.done.includes('stand') ? box('ok', `Legs locked${S.controlled.length ? ' (' + S.controlled.length + ' servos holding at kp ' + S.kp + ')' : ''}. Go on to Which leg is which.`) : ''}`;
  if (view === 'home') {
    const H = S.home || {}, hs = S.home_stops || {}, res = H.results || {}, running = H.state === 'running', cur = H.current;
    const fmtD = v => v == null ? '–' : (v > 0 ? '+' : '') + Number(v).toFixed(2) + '°';
    const g = (n, k) => (hs[n] && hs[n][k]) ? Math.abs(hs[n][k].deg).toFixed(0) : '?';
    const stopCell = s => `${esc(s.direction)}: <b>${s.raw == null ? '–' : fmt(s.raw, 4)}</b> <small class="dim">rad${s.travel_deg == null ? '' : ' after ' + s.travel_deg.toFixed(1) + '°'} · design ${fmtD(s.design_deg)} · ${esc(s.trust)}</small>${s.status === 'fail' ? ` <span class="chip err">${esc(s.note)}</span>` : ''}`;
    const planCell = n => (hs[n] ? hs[n].dirs.map(d => { const s = hs[n][d > 0 ? 'plus' : 'minus']; return `${esc(s.direction)} ${fmtD(s.deg)} <small class="dim">${esc(s.trust)}</small>`; }).join('<br>') : '–');
    const rows = S.leg.map(n => {
      const r = res[n], st = r ? r.status : null, isCur = !!(cur && cur.joints && cur.joints.includes(n));
      const found = r ? ['plus', 'minus'].filter(k => r.stops && r.stops[k]).map(k => stopCell(r.stops[k])).join('<br>') : '';
      const trav = isCur ? `<span class="dim">${cur.phase === 'creep' && cur.travel_deg && cur.travel_deg[n] != null ? 'creeping… ' + cur.travel_deg[n].toFixed(1) + '°' : esc(cur.phase)}</span>` : '';
      return `<tr class="${isCur ? 'hov' : ''}"><td><b>${jn(n)}</b> <small class="dim">#${S.ids[n]}</small></td>
        <td style="text-align:left">${[found, trav].filter(x => x).join('<br>') || planCell(n)}</td>
        <td class="mono">${r && r.span_meas_deg != null ? `${r.span_meas_deg.toFixed(1)}° <small class="dim">/ ${r.span_design_deg.toFixed(1)}°</small>` : (r && r.new_zero_raw != null ? '<small class="dim">one stop</small>' : '')}</td>
        <td class="mono">${r && r.new_zero_raw != null ? fmt(r.new_zero_raw, 4) : ''}${r && r.shift_deg ? ` <small class="adj">${fmtD(r.shift_deg)} vs before</small>` : ''}</td>
        <td title="${esc(r ? r.note : '')}">${st ? `<span class="pill ${st === 'ok' ? 'ok' : st === 'warn' ? 'cur' : 'err'}">${st === 'ok' ? 'ok' : st === 'warn' ? 'check' : 'failed'}</span>` : ''}</td></tr>`;
    }).join('');
    const anyFail = Object.values(res).some(r => r.status === 'fail');
    const vleft = (S.verify_remaining || []).length;
    // What to do next, at the top of the step, once the zeros are in use. A finished run whose
    // zeros are not in use yet ("pending") keeps the top clear: its next step is the table below.
    const AJ = S.adjust || {}, nfree = (AJ.free || []).length, nhand = Object.keys(AJ.delta_deg || {}).length;
    const pending = H.state === 'done' && !H.applied;
    const handTop = !AJ.can || running ? '' : nfree
      ? box('warn', `<b>${nfree === S.leg.length ? 'All ten joints are' : nfree === 1 ? 'One joint is' : nfree + ' joints are'} released for the adjustment by hand.</b> Set ${nfree === 1 ? 'it' : 'them'} straight, then save that pose as the zeros.
          <div class="row"><button class="primary" onclick="showAdjust()">Go to the adjustment</button></div>`)
      : pending ? ''
      : box('ok', `${nhand
          ? `<b>The zeros are in use: from the stops, with ${nhand === 1 ? 'one joint' : nhand + ' joints'} set by hand.</b> To change a joint again or undo, open the adjustment. Otherwise go on.`
          : '<b>The zeros from the stops are in use.</b> Look at the duck standing straight. If a joint still looks a little off, set it straight by hand and save that pose as the zeros. If everything looks right, go on.'}
          <div class="row"><button class="on" onclick="showAdjust()">Adjust by hand</button>
            <button class="primary" onclick="go('crouch')">Next: Home crouch →</button></div>`);
    return `
    ${handTop}
    <p><b>The zeros by the design, not by hand.</b> One joint at a time, each leg joint creeps slowly into its own mechanical stop, where two printed parts meet, under a bounded push (the goal is never sent more than 3.5° ahead of the measured position). The servo reading there, minus the angle the design gives for that stop, is the joint's zero, and the joint stands straight by it at once. Ankles and hip yaws use both of their stops: the midpoint cancels slop and deflection, and the distance between the stops is checked against the design. Knees use the fold, hip pitches the forward stop, hip rolls the outward stop.</p>
    ${box('warn', `<b>Clearance.</b> The legs swing far: knees fold ${g('left_knee', 'plus')}° (the feet come up behind), thighs ${g('left_hip_pitch', 'plus')}° forward, legs ${g('left_hip_roll', 'minus')}° outward, feet turn ±${g('left_hip_yaw', 'plus')}°, toes ${g('left_ankle', 'plus')}° up and ${g('left_ankle', 'minus')}° down. Nothing within reach of the feet: no table edge, cable or hand. Keep a finger near E-STOP for the first joint.`)}
    ${vleft ? box('warn', `${vleft} joint(s) not yet checked in Joint directions; homing needs every direction confirmed.`) : ''}
    ${steps(['Duck on its stand, feet in the air, free space all round.', 'Tick the box, press <b>Start</b>. Hip pitches, hip rolls, ankles, knees, then the hip yaws, each joint on its own: creep, read, back off, stand straight (about 5 minutes).', 'Read the table, then <b>Use these zeros</b>: they become the joints\' zeros and the legs stand straight by the design.', 'Look at the duck. A joint that still looks a little off is set by hand: press <b>Adjust by hand</b> (the final adjustment by eye). Then <b>Next</b>: the home crouch.'])}
    <label class="chk"><input type="checkbox" ${homeStand ? 'checked' : ''} ${running ? 'disabled' : ''} onchange="setHomeStand(this.checked)"> The duck is on its stand, feet in the air, nothing within reach of the legs</label>
    <div class="row"><span class="rowlabel">Push</span><div class="segc">${['gentle', 'normal', 'firm'].filter(k => (S.home_kp_choices || {})[k]).map(k => `<button class="${homeKp === k ? 'on' : ''}" ${running ? 'disabled' : ''} onclick="setHomeKp('${k}')">${k} <small>kp ${S.home_kp_choices[k]}</small></button>`).join('')}</div></div>
    <div class="row"><button class="primary" ${dis} ${homeStand && !running && !vleft ? '' : 'disabled'} onclick="homeStart()">${sp}Start auto homing</button>
      <button class="${running ? 'bad' : ''}" ${running ? '' : 'disabled'} onclick="post('/api/home/stop')">Stop</button></div>
    ${running ? box('run', `Running: <b>${esc((cur && cur.label) || '')}</b>${cur && cur.phase ? ' · ' + esc(cur.phase) : ''}${cur && cur.stop_deg && Object.keys(cur.stop_deg).length ? ' · to ' + Object.entries(cur.stop_deg).map(([n, v]) => jn(n) + ' ' + fmtD(v)).join(', ') : ''}`) : ''}
    ${H.state === 'done' && !(H.applied && handTop) ? box(anyFail ? 'warn' : 'ok', esc(H.message)) : ''}
    ${H.state === 'failed' ? box('err', esc(H.message)) : ''}
    ${H.state === 'stopped' ? box('warn', esc(H.message)) : ''}
    <!--wide--><h2>Stops and zeros <small>${running ? 'running: the rows fill in joint by joint' : H.state === 'done' ? 'result of the last run' : 'the plan: every joint and the stops it will use'}</small></h2>
    <table class="nudge"><tr><th>joint</th><th>stops found <small>(raw rad · travel · design · trust)</small></th><th>span / design</th><th>zero (raw rad)</th><th>status</th></tr>${rows}</table>
    <div class="row"><button class="good" ${dis} ${H.state === 'done' && !running ? '' : 'disabled'} onclick="homeApply()">Use these zeros</button>
      <button ${dis} ${running || !H.state || H.state === 'idle' ? 'disabled' : ''} title="Clears this table. Zeros already in use stay in use." onclick="homeDiscard()">Discard</button></div>
    ${H.applied ? box(H.applied.skipped && H.applied.skipped.length ? 'warn' : 'ok', `Zeros from the stops applied at ${esc(H.applied.time)} for ${H.applied.joints.length} joint(s)${H.applied.skipped && H.applied.skipped.length ? '; no zero yet for ' + H.applied.skipped.map(jn).join(', ') + ': run the homing again' : '. The legs stand straight by the design. Look at them: if a joint still looks off, use the final adjustment by eye below. Then the home crouch.'}`) : ''}
    ${adjustBox(dis, sp, running)}
    <p class="dim">Trust A = rigid part on rigid part (one print tolerance is about 0.3–0.7° at that lever), B = an edge or a rounded nose, still rigid. A span more than 4° off the design is flagged (the printed parts differ from the model there: look at that joint); beyond 12° a part is not where the design puts it and that joint gets no zero. The inward hip-roll stops (stand post) and the backward stops (flexible thigh cover) are not used. The reading is taken under the push: on this duck a firm push presses the stops only about 0.3° further than a light touch.</p>`;
  }
  if (view === 'legs') return `
    <p><b>Left and right always mean the duck's own</b>, as if you were the duck. The 3D duck is seen from behind for that reason, LEFT and RIGHT written at its feet. You can orbit it with the mouse.</p>
    ${steps([`Press <b>Move the right leg</b>: the wizard bends the knee it believes is the right knee (servo #${S.ids.right_knee}) and straightens it again. The ghost shows the expected motion.`, 'Say which leg of the real duck moved.'])}
    <div class="row"><button class="primary" ${dis} onclick="post('/api/legs/move')">${sp}Move the right leg (servo #${S.ids.right_knee})</button></div>
    <div class="row"><button class="good" ${dis} onclick="post('/api/legs/answer',{which:'right'})">The RIGHT leg moved</button>
      <button class="bad" ${dis} onclick="post('/api/legs/answer',{which:'left'})">The LEFT leg moved</button>
      <button ${dis} onclick="post('/api/legs/answer',{which:'none'})">Nothing moved</button></div>
    ${S.legs_checked === 'right' ? box('ok', 'The right leg moved: the servo chains are as the runtime assumes (right leg 10–14, left leg 20–24).') : ''}
    ${S.legs_checked === 'swapped' ? box('ok', 'The left leg moved, so the chains are swapped: the left leg is servos 10–14 and the right leg 20–24. Every joint test now uses this map.') : ''}`;
  if (view === 'signs') {
    const remaining = S.remaining || [];
    if (signJoint == null || (!remaining.includes(signJoint) && remaining.length)) signJoint = remaining[0] || S.leg[0];
    const j = signJoint, sid = S.ids[j];
    const confirmedHere = S.confirmed[String(sid)] === j;
    const guessed = S.sign_answers[j] && String(S.sign_answers[j].answer || '').startsWith('other:');
    const shown = hover || j;
    return `
    ${tagRow(j, n => S.signs[n] != null && !remaining.includes(n), 'pick')}
    <h2>${jn(j)} <small>servo #${sid}${confirmedHere ? ' · confirmed' : guessed ? ' · new guess after your last answer' : ''}</small></h2>
    <p>The ghost shows the model's <b>positive</b> direction for ${hover ? `<b>${jn(hover)}</b> (preview)` : 'this joint'}: it ${JOINT_HELP[shown]}. The arrow marks the turn.</p>
    ${steps([`Press Move: servo #${sid} turns about ${(S.wiggle_delta[j] * 57.3).toFixed(0)}° slowly and comes back (the other servos are held).`, `Did the <b>${jn(j)}</b> of the real duck move the same way as the ghost, the opposite way, or did a different joint move?`])}
    <div class="row"><button class="primary" ${dis} onclick="wiggle('${j}')">${sp}Move ${jn(j)} (servo #${sid})</button></div>
    <div class="row"><button class="good" ${dis} onclick="post('/api/answer',{joint:'${j}',answer:'same'})">Same as the ghost</button>
      <button class="bad" ${dis} onclick="post('/api/answer',{joint:'${j}',answer:'opposite'})">Opposite way</button>
      <button ${dis} class="${picker ? 'on' : ''}" onclick="togglePicker()">A different joint moved…</button></div>
    ${picker ? `<div class="sub"><p><b>Which joint moved?</b> Servo #${sid} will be re-labelled as that joint, and you then answer its direction (press Move again to see it). Picking the <b>same joint on the other leg</b> swaps both legs' servo chains at once.</p>
      <p class="dim"><b>Hover</b> a joint: the ghost plays its motion so you can compare before you click.</p>
      <div class="row">${S.leg.filter(n => n !== j).map(n => `<button ${dis} class="${hover === n ? 'hov' : ''}" onmouseenter="setHover('${n}')" onmouseleave="setHover(null)" onfocus="setHover('${n}')" onblur="setHover(null)" onclick="moved('${j}','${n}')">${jn(n)} <small>#${S.ids[n]}</small></button>`).join('')}
      <button class="bad" ${dis} onclick="moved('${j}','none')">Nothing moved</button></div></div>` : ''}
    ${wiggled[j] === false ? box('warn', 'That servo did not move. Check its cable and bus power, then try Move again.') : ''}
    ${S.sign_answers[j] && S.sign_answers[j].answer ? `<div class="dim">last answer for ${jn(j)}: ${esc(S.sign_answers[j].answer)} (servo #${S.sign_answers[j].id}) at ${S.sign_answers[j].time}</div>` : ''}
    ${remaining.length ? `<p class="dim">${remaining.length} joint(s) left: ${remaining.map(n => jn(n) + ' #' + S.ids[n]).join(', ')}</p>`
      : box('ok', 'All ten joints identified: servo map and directions known. Next, every joint is moved once more the way the crouch will move it.')}`;
  }
  if (view === 'verify') {
    const vrem = S.verify_remaining || [];
    if (verifyJoint == null || (!vrem.includes(verifyJoint) && vrem.length)) verifyJoint = vrem[0] || S.leg[0];
    const j = verifyJoint, sid = S.ids[j], vok = S.verified[j] === true;
    const va = S.verify_answers && S.verify_answers[j];
    return `
    ${tagRow(j, n => !!S.verified[n], 'pickVerify')}
    <p>Each joint is now moved <b>the way the crouch will move it</b>, using the servo and the direction learned in Check movements. The ghost shows the motion to expect; you only say whether the real duck did the same.</p>
    <h2>${jn(j)} <small>servo #${sid} · direction ${sgn(S.signs[j])}</small></h2>
    ${steps([`Press Move: the ${jn(j)} moves about ${(S.wiggle_delta[j] * 57.3).toFixed(0)}° (${VERIFY_WHAT[kindOf(j)]}) and comes back.`, 'Did the real duck move like the ghost?'])}
    <div class="row"><button class="primary" ${dis} onclick="post('/api/verify/move',{joint:'${j}'})">${sp}Move ${jn(j)} (servo #${sid})</button></div>
    <div class="row"><button class="good" ${dis} onclick="post('/api/verify/answer',{joint:'${j}',answer:'same'})">Yes, like the ghost</button>
      <button class="bad" ${dis} onclick="post('/api/verify/answer',{joint:'${j}',answer:'opposite'})">No, the opposite way (flip it)</button>
      <button ${dis} onclick="verifyOther('${j}')">A different joint moved…</button></div>
    ${vok ? box('ok', `${jn(j)} checked: it moves like the ghost.`) : ''}
    ${!vok && va && va.answer === 'opposite' ? box('warn', `Direction flipped for ${jn(j)} (now ${sgn(S.signs[j])}). Press Move again: it should now follow the ghost, then answer Yes.`) : ''}
    ${vrem.length ? `<p class="dim">${vrem.length} joint(s) left to check: ${vrem.map(jn).join(', ')}</p>` : box('ok', 'All ten joints move like the ghost. Next, the auto homing.')}`;
  }
  if (view === 'crouch') {
    const vleft = (S.verify_remaining || []).length;
    return `
    <p>Still on the stand, with the zeros from the stops. The ghost shows the policy's home crouch, the standing pose the walk starts from: both knees bent the same amount, both feet flat and level, legs parallel. The solid duck follows the real one.</p>
    ${steps(['Press <b>a quarter of the way</b> first: every joint moves a little in its crouch direction, so a wrong one shows up without pushing against anything.', 'Then <b>Go to crouch</b>: all ten joints move slowly (about 6 s). Compare the real duck with the ghost.'])}
    ${vleft ? box('warn', `${vleft} joint(s) were not confirmed in Joint directions; a wrong direction would only show up here.`) : ''}
    <div class="row"><button class="primary" ${dis} onclick="post('/api/goto',{pose:'crouch',kp:16,fraction:0.25})">${sp}Crouch a quarter of the way</button>
      <button class="primary" ${dis} onclick="post('/api/goto',{pose:'crouch',kp:16})">Go to crouch</button>
      <button ${dis} onclick="post('/api/goto',{pose:'zero',kp:8})">Back to straight</button></div>
    <div class="row"><button class="good" ${dis} onclick="post('/api/crouch_result',{ok:true})">It matches the ghost</button>
      <button class="bad" ${dis} onclick="crouchBad()">A joint is wrong, back to the checks</button></div>
    ${S.crouch_ok === false ? box('warn', 'In Joint directions, move the joint that went wrong and answer "No, the opposite way" to flip it, then come back here.') : ''}
    ${(S.adjust || {}).can
      ? `<div class="row"><span class="rowlabel">A joint moves the right way but sits a little off?</span><button ${dis} onclick="showAdjust()">Adjust by hand</button></div>`
      : '<p class="dim">A joint moves the right way but sits a little off? The final adjustment by eye opens in Auto homing once the zeros from the stops are in use.</p>'}
    ${S.crouch_ok ? box('ok', 'Crouch confirmed. Next: Save & apply.') : ''}`;
  }
  if (view === 'save') return `
    <p>Review the table below, then <b>Apply</b> writes the new joint offsets (the zeros from the stops, with any final adjustment by hand), the joint signs and the servo ID map into <span class="mono">~/duck_config.json</span>. The old file is backed up first. The head's offsets are left as they were, unless a head zero was set in the Head card: then that zero is written too.</p>
    <p class="dim">The walk runtime's HWI hard-codes its own ID table and signs. If the wizard found different ones, <b>Patch runtime HWI</b> rewrites those two tables inside <span class="mono">rustypot_position_hwi.py</span> (backup first, syntax-checked). Nothing else in the runtime changes.</p>
    <div class="row"><button class="primary" ${dis} onclick="applyCfg()">${sp}Apply to duck_config.json</button>
      <button ${dis} onclick="patchHwi()">Patch runtime HWI (IDs + signs)</button>
      <button ${dis} onclick="post('/api/release_now')">Release legs (robot goes limp)</button></div>
    ${S.applied ? box('ok', `Applied at ${esc(S.applied.time)}; backup ${esc(S.applied.backup || 'none')}.${Object.keys(S.applied.mismatch_vs_hwi || {}).length ? ' The runtime HWI still hard-codes different IDs/signs for: ' + esc(Object.keys(S.applied.mismatch_vs_hwi).join(', ')) + '. The walk uses the HWI’s values until you press Patch runtime HWI.' : ' IDs and signs agree with the runtime HWI.'}`) : ''}
    ${S.hwi_patched ? box('ok', `Runtime HWI patched at ${esc(S.hwi_patched.time)} (backup ${esc(S.hwi_patched.backup)}).`) : ''}
    <!--wide--><h2>What will be written <small>~/duck_config.json</small></h2>
    <div id="summary">${summaryHtml || '<span class="dim">loading…</span>'}</div>`;
  return '';
}

function renderView() {
  const i = S.steps.indexOf(view);
  $('eyebrow').innerHTML = `<b>Step ${i + 1} of ${S.steps.length}</b><i></i><span>${esc(STEP[view].sub)}</span>`;
  $('title').textContent = STEP[view].title;
  const isDone = S.done.includes(view), isCur = view === S.step;
  $('stepstate').innerHTML = `<span class="pill ${isDone ? 'ok' : (isCur ? 'cur' : '')}">${isDone ? 'Done' : (isCur ? 'Current step' : 'To do')}</span>`;
  const parts = guide().split('<!--wide-->');     // long tables go under the 3D view at full width
  // A box that comes or goes in the guide changes its height and would push the wide card away
  // from under the pointer, right after a press there. Hold the card where it was.
  const w = $('wide'), r0 = w.getBoundingClientRect();
  const hold = view === renderedStep && w.offsetParent && ptr
    && ptr[0] >= r0.left && ptr[0] <= r0.right && ptr[1] >= r0.top && ptr[1] <= r0.bottom ? r0.top : null;
  $('guide').innerHTML = parts[0];
  w.innerHTML = parts[1] || '';
  if (hold !== null && w.offsetParent) {
    const dy = w.getBoundingClientRect().top - hold, m = $('main');
    if (dy) (getComputedStyle(m).overflowY === 'visible' ? document.scrollingElement : m).scrollTop += dy;
  }
  $('warnings').innerHTML = warnings();
  const prev = S.steps[i - 1], next = S.steps[i + 1];
  $('foot').innerHTML = `${prev ? `<button onclick="go('${prev}')">← ${STEP[prev].title}</button>` : '<span></span>'}
    ${next ? `<button class="primary" ${S.done.includes(view) ? '' : 'disabled'} onclick="go('${next}')">Next: ${STEP[next].title} →</button>` : ''}`;
  if (view !== renderedStep) {
    renderedStep = view;
    const c = $('card'); c.classList.remove('enter'); void c.offsetWidth; c.classList.add('enter');
  }
  if (view === 'save') loadSummary();
}
async function loadSummary() {
  const r = await fetch('/api/summary'); const j = await r.json(); if (!j.ok) return;
  const s = j.result, el = $('summary'); if (!el) return;
  let t = `<table><tr><th>joint</th><th>servo</th><th>runtime servo</th><th>offset (the joint's zero)</th><th>homed</th><th>sign</th><th>runtime sign</th></tr>`;
  for (const n of S.leg) {
    const mism = s.signs[n] != null && s.signs[n] !== s.hwi_signs[n], mid = s.ids[n] !== s.runtime_ids[n], zc = (s.zero_captured || {})[n];
    t += `<tr><td>${jn(n)}</td><td>#${s.ids[n]}</td><td class="${mid ? 'diff' : ''}">#${s.runtime_ids[n]}</td><td class="mono">${fmt(s.offsets_final[n], 4)}</td><td class="dim">${zc ? esc(zc.time) + (zc.status === 'warn' ? ' (check)' : '') + (zc.hand ? ' · by hand ' + fmtS(zc.hand.deg) : '') : 'not yet'}</td><td>${s.signs[n] == null ? '?' : sgn(s.signs[n]) + '1'}</td><td class="${mism ? 'diff' : ''}">${sgn(s.hwi_signs[n])}1</td></tr>`;
  }
  t += `</table><p class="dim">Orange = differs from what the runtime HWI hard-codes today.</p>`;
  summaryHtml = t;
  el.innerHTML = t;
}
function viewKey() {
  return JSON.stringify([view, S.step, S.done, S.connected, S.port, S.voltage, S.stand_confirmed,
    S.crouch_ok, S.has_zero, S.offsets, S.signs, S.sign_answers, S.ids, S.confirmed, S.remaining, picker, hover, signJoint, verifyJoint,
    S.verified, S.verify_answers, S.verify_remaining, S.hwi_patched, S.legs_checked, S.zero_captured, S.controlled.length, S.kp,
    S.applied, S.warnings, S.imu_error, busy, wiggled, S.feet, S.home, homeStand, homeKp, S.adjust]);
}

// ---- 3D scene per step ----------------------------------------------------------------------
function camFor(j) {
  const k = kindOf(j);
  if (k === 'hip_yaw') return 'above';
  if (k === 'hip_roll') return 'behind';
  return j.startsWith('left') ? 'left' : 'right';
}
function homePose() {   // the policy's crouch: the wizard's INIT_POS, else the model keyframe
  if (S && S.init_pos && Object.keys(S.init_pos).length) return S.init_pos;
  return viewerOk ? viewer.home.joints : {};
}
function sceneFor() {
  const home = homePose(), hz = viewerOk ? viewer.home.base_z : 0.15;
  const straight = {};
  switch (view) {
    case 'connect': return { stand: false, z: hz, def: home, cam: 'behind', rot: true, labels: false, clip: 'ground.gif' };
    case 'stand': return { stand: true, z: STAND_Z, def: straight, cam: 'behind', labels: true, clip: 'stand_zero.gif' };
    case 'home': {   // the ghost sits at the design stop the joint is creeping to
      const H = S.home || {}, cur = H.current, ghost = Object.assign({}, straight);
      let j = null;
      if (cur && cur.joints && cur.joints.length && cur.stop_deg && cur.phase === 'creep') {
        for (const n of cur.joints) ghost[n] = (cur.stop_deg[n] || 0) * Math.PI / 180;
        j = cur.joints[0];
      }
      return { stand: true, z: STAND_Z, def: straight, cam: j ? camFor(j) : 'behind', camJoint: j || undefined, labels: true, mark: j, ghostStatic: ghost,
        key: (cur ? [cur.label, cur.dir, cur.phase].join(':') : (H.state || 'idle')) + ':' + ((S.adjust && S.adjust.free.length) || 0), clip: 'stand_zero.gif' };
    }
    case 'legs': return { stand: true, z: STAND_Z, def: straight, cam: 'right', camJoint: 'right_knee', labels: true, joint: 'right_knee', dir: 1, amp: 0.5, clip: 'legs.gif' };
    case 'signs': {   // the camera frames the joint being tested; a hover only swaps the ghost + arrow
      const c = signJoint || S.leg[0], j = hover || c;
      return { stand: true, z: STAND_Z, def: straight, cam: camFor(c), camJoint: c, labels: true, joint: j, dir: 1, amp: S.wiggle_delta[j], clip: 'sign_' + j + '.gif' };
    }
    case 'verify': { const j = verifyJoint || S.leg[0]; return { stand: true, z: STAND_Z, def: straight, cam: camFor(j), camJoint: j, labels: true, joint: j, dir: S.verify_dir[j], amp: S.wiggle_delta[j], clip: 'verify_' + j + '.gif' }; }
    case 'crouch': return { stand: true, z: STAND_Z, def: straight, cam: 'behind', labels: true, crouchGhost: true, clip: 'crouch.gif' };
    default: return { stand: false, z: hz, def: home, cam: 'behind', rot: true, labels: false, clip: 'ground.gif' };
  }
}
// one-line caption inside the 3D view: what the ghost / rings / tilt mean right now
function caption(sc) {
  const j = sc.joint, side = j ? (j.startsWith('left') ? 'LEFT' : 'RIGHT') : '';
  switch (view) {
    case 'connect': return '';
    case 'stand': return '<b>On the stand</b>: body supported, both feet in the air. Lock holds the legs where they are.';
    case 'home': { const cur = S.home && S.home.current;
      if (S.adjust && S.adjust.free.length) return '<b>Solid</b> = the real legs, live. <b>Ghost</b> = straight by the present zeros. Set the released joints by hand until the real duck looks straight, then save.';
      return cur && cur.joints && cur.joints.length && cur.phase === 'creep'
      ? `<b>Ghost</b> = the design stop <span class="k">${cur.joints.map(jn).join(' + ')}</span> is creeping to. At the stop the joint stays put while the goal runs 3.5° ahead: that is the stall.`
      : '<b>Ghost</b> = straight by the design. Start: each joint in turn creeps to its stop, is read, and stands straight by its new zero. The solid duck goes live once the zeros are applied.'; }
    case 'legs': return `<b>Ghost</b>: the <span class="k">${side}</span> knee bends and straightens. Which leg of the real duck does that?`;
    case 'signs': return `<b>Ghost</b>${hover ? ' (preview)' : ''}: <span class="k">${jn(j)}</span> in the model's <b>+</b> direction — it ${JOINT_HELP[j]}. <b>Arrow</b> = that turn.`;
    case 'verify': return `<b>Ghost</b>: <span class="k">${jn(j)}</span> ${VERIFY_WHAT[kindOf(j)]} (model ${sgn(sc.dir)}, servo sign ${sgn(S.signs[j])}). The real duck should do the same.`;
    case 'crouch': return '<b>Ghost</b>: the home crouch, all ten joints. <b>Solid</b> = the real legs, live.';
    default: return '';
  }
}
function markCam(name) {
  for (const b of document.querySelectorAll('#viewbar [data-cam]')) b.classList.toggle('on', b.dataset.cam === name);
}
function applyRot() {
  if (!viewerOk) return;
  const sc = sceneFor();
  const on = userRot === null ? !!sc.rot : userRot;
  viewer.setAutoRotate(on);
  $('rotBtn').classList.toggle('on', on);
}
function liveAngles(def) {   // the solid duck: whatever the server can read live, the default elsewhere
  if (S.connected && S.model && Object.keys(S.model).length) return Object.assign({}, def, S.model);
  return def;
}
function updateScene() {
  const sc = sceneFor();
  if (!viewerOk) {
    const fb = $('viewfallback');
    if (fb.dataset.clip !== sc.clip) { fb.dataset.clip = sc.clip; fb.innerHTML = `<img src="/clips/${sc.clip}" alt="animation">`; }
    return;
  }
  const tilt = sc.tilt && S.imu && !S.imu.error ? { pitch: S.imu.pitch, roll: S.imu.roll } : null;
  viewer.setBase(sc.z, tilt);                      // before the camera: it frames the duck where it is
  const camKey = JSON.stringify([view, sc.cam, sc.camJoint, sc.z]);
  const key = JSON.stringify([view, sc.joint, sc.mark, sc.dir, sc.amp, !!sc.ghostStatic, sc.crouchGhost, sc.stand, sc.key, sc.def]);
  if (camKey !== lastCamKey) { lastCamKey = camKey; viewer.setView(sc.cam, !lastCam, sc.camJoint); lastCam = sc.cam; markCam(sc.cam); }
  if (key !== lastSceneKey) {
    lastSceneKey = key;
    $('viewcap').innerHTML = caption(sc);
    viewer.setStand(sc.stand);
    viewer.setLabels(sc.labels);
    viewer.setFeet(null);
    viewer.highlight(sc.joint || sc.mark || null);
    viewer.animate(null);
    viewer.setGhost(null);
    viewer.setArrow(null);
    if (sc.joint) {
      const j = sc.joint, dir = sc.dir || 1, amp = sc.amp || 0.3;
      viewer.setPose(liveAngles(sc.def));
      viewer.setArrow(j, dir);
      const base = sc.def || {};
      viewer.animate(t => { const a = Object.assign({}, base); a[j] = (base[j] || 0) + dir * amp * profile(t); viewer.setGhost(a); });
    } else if (sc.crouchGhost) {
      const home = homePose();
      viewer.animate(t => { const p = profile(t, { rest: 0.8, move: 2.4, hold: 1.8, back: 1.4, rest2: 0.8 }); const a = {}; for (const n of S.leg) a[n] = (home[n] || 0) * p; viewer.setGhost(a); });
    } else if (sc.ghostStatic) {
      viewer.setGhost(sc.ghostStatic);
    }
    applyRot();
  }
  viewer.setPose(liveAngles(sc.def));
  viewer.setFeet(sc.feet && S.feet ? { left: S.feet[0], right: S.feet[1] } : null);
}

function render() {
  if (!S) return;
  renderSteps(); renderHeader(); renderLive();
  const k = viewKey();
  if (k !== lastKey) { lastKey = k; renderView(); }
  renderAdjLive();
  updateScene();
}

// ---- boot -------------------------------------------------------------------------------------
$('estop').onclick = () => post('/api/estop');
$('headHoldBtn').onclick = () => post('/api/head/hold');
$('headRelBtn').onclick = () => post('/api/head/release');
$('headZeroBtn').onclick = async () => {
  if (await ask('The position the head is in right now becomes its zero: it should look straight ahead and be level. Nothing moves. Save & apply writes it to the robot.', { title: 'Make this the head zero?', ok: 'Make this the zero' }))
    post('/api/head/zero');
};
$('resetBtn').onclick = async () => {
  if (await ask('The servo map, the directions and the zeros from the homing are cleared in this app, and the steps start again from the beginning.', { title: 'Clear the saved calibration?', ok: 'Clear it', danger: true }))
    post('/api/reset').then(() => { signJoint = null; verifyJoint = null; wiggled = {}; picker = false; hover = null; });
};
(async () => {
  try {
    viewer = new DuckViewer($('viewer'));
    viewerOk = await viewer.load('/static/model/duck.json', '/static/model/duck.bin');
  } catch (e) { console.error(e); viewerOk = false; }
  if (!viewerOk) { $('viewer').style.display = 'none'; $('viewbar').style.display = 'none'; $('legend').style.display = 'none'; }
  lastSceneKey = '';
  await poll();
  setInterval(poll, 400);
})();
