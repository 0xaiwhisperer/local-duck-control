// TNKR Robot Control · Open Duck, ODC walk. Phone-first; a Bluetooth gamepad paired with the phone drives it.
// Talks only to its own origin (walk_server + odc_dash on the duck). The duck's mixer zeroes the drive 0.5 s
// after the last packet, so a locked phone, a closed tab or lost Wi-Fi brings it to stepping in place.
const $ = (s) => document.querySelector(s);
const $$ = (s) => [...document.querySelectorAll(s)];
const LIM = { vx: 0.15, vy: 0.2, wz: 1.0 };
const HEAD = { head_yaw: ['Turn', 0.9], head_pitch: ['Tilt', 0.6], head_roll: ['Roll', 0.45], neck_pitch: ['Neck', 0.45] };
const deg = (r) => (r * 180 / Math.PI);
const rad = (d) => (d * Math.PI / 180);

let S = null;          // /api/status
const ODC = (window.ODC = { drive: { vx: 0, vy: 0, wz: 0 }, head: null, mode: () => mode(), status: () => S, telem: () => T,
  ballMode: false, ballStick: { x: 0, y: 0 },                       // 3D ball: the left stick rolls it (twin.js)
  fov: () => +$('#fov').value, mount: () => $('#mount').value, camBall: () => (F.cam ? F.det : null) });
let T = null;          // /api/telemetry
let toastT;
function toast(msg, err) {
  const t = $('#toast'); t.textContent = msg; t.className = err ? 'err' : ''; t.style.display = 'block';
  clearTimeout(toastT); toastT = setTimeout(() => (t.style.display = 'none'), err ? 4500 : 2200);
}
async function api(path, body, opt = {}) {
  const ctl = new AbortController(); const tm = setTimeout(() => ctl.abort(), opt.timeout || 8000);
  try {
    const r = await fetch(path, body === undefined ? { signal: ctl.signal } :
      { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body), signal: ctl.signal });
    const j = await r.json().catch(() => ({}));
    if (!r.ok) throw new Error(j.error || r.statusText);
    return j;
  } finally { clearTimeout(tm); }
}
const esc = (s) => String(s).replace(/[&<>]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;' }[c]));

// ------------------------------------------------------------------ windows: each tab pops up over the duck
let tab = null;
function openWin(name) {
  const b = document.querySelector(`#tabs button[data-p="${name}"]`); if (!b) return;
  tab = name;
  $$('#tabs button').forEach((x) => x.classList.toggle('on', x === b));
  $$('.tab').forEach((p) => p.classList.toggle('on', p.id === 'p-' + name));
  $('#winTitle').textContent = $('#p-' + name).dataset.title;
  const centre = $('#p-' + name).hasAttribute('data-center');   // big panels (Lights) sit in the middle, over a dimmed duck
  $('#win').classList.toggle('center', centre); $('#winShade').classList.toggle('on', centre);
  $('#win').classList.add('open'); $('.win-body').scrollTop = 0;
  if (name === 'led') ledLoad();
  if (name === 'ant') antLoad();
  if (name === 'head') hsLoad();
  if (name === 'sys') pollStatus();
  if (name === 'pol') polLoad();
}
$('#winShade').onclick = () => closeWin();
function closeWin() { tab = null; $('#win').classList.remove('open'); $('#winShade').classList.remove('on'); $$('#tabs button').forEach((x) => x.classList.remove('on')); }
$$('#tabs button').forEach((b) => (b.onclick = () => (tab === b.dataset.p ? closeWin() : openWin(b.dataset.p))));
$('#winClose').onclick = closeWin;
// the More menu and the toolbar extras
$('#moreBtn').onclick = (e) => { e.stopPropagation(); $('#moreMenu').hidden = !$('#moreMenu').hidden; $('#moreBtn').classList.toggle('on', !$('#moreMenu').hidden); };
document.addEventListener('pointerdown', (e) => {
  if (!$('#moreMenu').hidden && !e.target.closest('#moreMenu, #moreBtn')) { $('#moreMenu').hidden = true; $('#moreBtn').classList.remove('on'); }
});
let sticksOn = localStorage.getItem('odcSticks') !== 'off';
function setSticks(on) { sticksOn = on; localStorage.setItem('odcSticks', on ? 'on' : 'off'); $('#sticks').hidden = !on; $('#sticksBtn').classList.toggle('on', on); }
$('#sticksBtn').onclick = () => setSticks(!sticksOn);
setSticks(sticksOn);

// ------------------------------------------------------------------ state + safety buttons
const mode = () => !S ? 'offline' : S.walking ? (T && T.paused ? 'frozen' : 'walking') : S.standing ? 'standing' : 'idle';
async function stand() {
  try { await api('/api/stand/start', {}); toast('Standing up: easing into the crouch'); } catch (e) { toast(e.message, true); }
  pollStatus();
}
async function walk() {
  // never start walking straight into a chase: follow is switched on again on purpose, once the duck is walking
  if (F.on) { await api('/api/follow', { on: false }).catch(() => {}); toast('Follow switched off: turn it on once the duck is walking'); }
  try { const r = await api('/api/start', { policy: P.sel || undefined }); toast(polName(r.policy) + ' starting'); } catch (e) { toast(e.message, true); }
  pollStatus();
}
async function stopAll(why) {
  held.clear(); setSprint(false);
  try { await api('/api/stop', {}); } catch (e) { toast('STOP: ' + e.message, true); }
  if (why) toast(why);
  pollStatus();
}
async function freeze(on) {
  if (!S || !S.walking) return;
  try { await api('/api/pause', { paused: on === undefined ? !(T && T.paused) : on }); } catch (e) { toast(e.message, true); }
  pollTelem();
}
$('#standBtn').onclick = stand;
$('#walkBtn').onclick = walk;
$('#stop').onclick = () => stopAll('STOP: legs released');
$('#freeze').onclick = () => freeze();

// ------------------------------------------------------------------ sticks
function makeStick(el, onMove, opt = {}) {
  const knob = el.querySelector('.knob'); const st = { x: 0, y: 0, id: null };
  const set = (cx, cy) => {
    const r = el.getBoundingClientRect(); const rx = r.width / 2, ry = r.height / 2;
    let x = (cx - r.left - rx) / rx, y = (cy - r.top - ry) / ry;
    if (!opt.square) { const m = Math.hypot(x, y); if (m > 1) { x /= m; y /= m; } } else { x = Math.max(-1, Math.min(1, x)); y = Math.max(-1, Math.min(1, y)); }
    st.x = x; st.y = y; knob.style.transform = `translate(${x * rx * (opt.square ? 0.92 : 0.66)}px, ${y * ry * (opt.square ? 0.88 : 0.66)}px)`;
    onMove(st.x, st.y, true);
  };
  el.addEventListener('pointerdown', (e) => { e.preventDefault(); st.id = e.pointerId; el.setPointerCapture(e.pointerId); el.classList.add('held'); set(e.clientX, e.clientY); });
  el.addEventListener('pointermove', (e) => { if (e.pointerId === st.id) set(e.clientX, e.clientY); });
  const end = (e) => { if (e.pointerId !== st.id) return; st.id = null; el.classList.remove('held');
    if (!opt.sticky) { st.x = st.y = 0; knob.style.transform = ''; } onMove(st.x, st.y, false); };
  ['pointerup', 'pointercancel', 'lostpointercapture'].forEach((ev) => el.addEventListener(ev, end));
  const place = (x, y) => { const r = el.getBoundingClientRect(); knob.style.transform = `translate(${x * r.width / 2 * (opt.square ? 0.92 : 0.66)}px, ${y * r.height / 2 * (opt.square ? 0.88 : 0.66)}px)`; };
  let padShown = false;
  return {
    st, place,
    // a physical gamepad's stick, mirrored on this one while no finger is on it
    mirror(x, y) {
      if (st.id != null) return;
      const on = Math.abs(x) + Math.abs(y) > 0.01;
      if (on) { place(x, y); padShown = true; el.classList.add('pad'); }
      else if (padShown) { padShown = false; el.classList.remove('pad'); knob.style.transform = ''; }
    },
  };
}
const dz = (v, d = 0.12) => (Math.abs(v) < d ? 0 : Math.sign(v) * (Math.abs(v) - d) / (1 - d));
const curve = (v) => Math.sign(v) * Math.pow(Math.abs(v), 1.5);
const sticks = { L: makeStick($('#stickL'), () => {}), R: makeStick($('#stickR'), () => {}) };

// ------------------------------------------------------------------ head
const head = { head_yaw: 0, head_pitch: 0, head_roll: 0, neck_pitch: 0 };
window.ODC.head = head;
let headDirty = false, headSending = false;
$('#headSliders').innerHTML = Object.entries(HEAD).map(([k, [n, lim]]) =>
  `<div class="sl"><label>${n}</label><button class="nb" data-h="${k}:-3">−</button><input id="h_${k}" type="range" min="${-deg(lim).toFixed(0)}" max="${deg(lim).toFixed(0)}" step="1" value="0"><button class="nb" data-h="${k}:3">+</button><span class="v" id="hv_${k}">0°</span></div>`).join('');
function setHead(k, v, fromUI) {
  const lim = HEAD[k][1]; head[k] = Math.max(-lim, Math.min(lim, v)); headDirty = true;
  if (!fromUI) $('#h_' + k).value = deg(head[k]).toFixed(0);
  $('#hv_' + k).textContent = deg(head[k]).toFixed(0) + '°';
}
Object.keys(HEAD).forEach((k) => ($('#h_' + k).oninput = (e) => setHead(k, rad(+e.target.value), true)));
$$('[data-h]').forEach((b) => (b.onclick = () => { const [k, d] = b.dataset.h.split(':'); setHead(k, head[k] + rad(+d)); }));
function centreHead() { Object.keys(head).forEach((k) => setHead(k, 0)); look.place(0, 0); }
$('#headCenter').onclick = centreHead;
// head_yaw + = look left, head_pitch + = look up: drag right -> look right, drag up -> look up
const look = makeStick($('#lookPad'), (x, y) => { setHead('head_yaw', -x * HEAD.head_yaw[1]); setHead('head_pitch', -y * HEAD.head_pitch[1]); }, { square: true, sticky: true });
async function sendHead() {
  if (!headDirty || headSending) return;
  headDirty = false; headSending = true;
  try { await api('/api/head', { ...head }); } catch (e) { /* shown by the connection pill */ }
  headSending = false;
}
setInterval(sendHead, 50);
// head speed: the walk's own slew limit (was 40°/s); saved in the config, live while walking
let hsT;
async function hsLoad() {
  try { const r = await api('/api/head/speed'); $('#hSpeed').value = r.speed; $('#hSpeedV').textContent = Math.round(r.speed) + '°/s'; } catch (e) { $('#hSpeedInfo').textContent = e.message; }
}
function hsSet(v) {
  v = Math.max(30, Math.min(400, v)); $('#hSpeed').value = v; $('#hSpeedV').textContent = Math.round(v) + '°/s';
  clearTimeout(hsT); hsT = setTimeout(() => api('/api/head/speed', { speed: v }).catch((e) => toast('Head speed: ' + e.message, true)), 250);
}
$('#hSpeed').oninput = (e) => hsSet(+e.target.value);
$$('[data-hs]').forEach((b) => (b.onclick = () => hsSet(+$('#hSpeed').value + +b.dataset.hs)));
hsLoad();

// ------------------------------------------------------------------ drive loop: sticks + keyboard + gamepad
const held = new Set();
let sprint = false;
function setSprint(on) { sprint = on; $('#sprintBtn').classList.toggle('on', on); }
$('#sprintBtn').addEventListener('pointerdown', () => setSprint(true));
['pointerup', 'pointercancel', 'pointerleave'].forEach((ev) => $('#sprintBtn').addEventListener(ev, () => setSprint(false)));
$('#speed').oninput = () => ($('#speedV').textContent = Math.round($('#speed').value * 100) + '%');

const pad = { id: null, prev: [] };
addEventListener('gamepadconnected', (e) => { toast('Gamepad connected: ' + e.gamepad.id); });
addEventListener('gamepaddisconnected', () => toast('Gamepad disconnected', true));
function readPad() {
  const p = [...(navigator.getGamepads?.() || [])].find(Boolean);
  if (!p) { pad.id = null; return null; }
  pad.id = p.id;
  const b = (i) => !!(p.buttons[i] && p.buttons[i].pressed);
  const edge = (i) => b(i) && !pad.prev[i];
  const out = { lx: dz(p.axes[0] || 0), ly: dz(p.axes[1] || 0), rx: dz(p.axes[2] || 0), ry: dz(p.axes[3] || 0), lb: b(4),
    up: b(12), down: b(13), left: b(14), right: b(15), r3: edge(11) };                              // R3: right stick turn / head
  if (edge(0)) { const m = mode(); if (m === 'idle') stand(); else if (m === 'standing') walk(); }   // A
  if (edge(1)) stopAll('STOP (gamepad)');                                                           // B
  if (edge(2)) freeze();                                                                            // X
  if (edge(3)) antPost({ play: 'wave' });                                                           // Y
  if (edge(5)) followSet(!F.on);                                                                    // RB
  if (edge(9)) centreHead();                                                                        // Start
  pad.prev = p.buttons.map((x) => x.pressed);
  return out;
}
let sending = false, lastSent = 0, wasMoving = false;
// right stick: 'turn' rotates the duck, 'head' puppets its head. Remembered on this phone.
let rMode = localStorage.getItem('odcRMode') === 'head' ? 'head' : 'turn', rWas = false;
function setRMode(m, quiet) {
  rMode = m; localStorage.setItem('odcRMode', m);
  const b = $('#rMode'); b.dataset.mode = m; b.setAttribute('aria-checked', m === 'head');
  $('#stickR').classList.toggle('headmode', m === 'head'); $('#stickR .lbl').textContent = m === 'head' ? 'head' : 'turn';
  if (m === 'turn' && rWas) { setHead('head_yaw', 0); setHead('head_pitch', 0); rWas = false; }
  if (!quiet) toast(m === 'head' ? 'Right stick moves the head' : 'Right stick turns the duck');
}
$('#rMode').onclick = () => setRMode(rMode === 'turn' ? 'head' : 'turn');
setRMode(rMode, true);
function driveTick() {
  const g = readPad(); const k = +$('#speed').value; const now = performance.now(); const dt = 0.05;
  let lx = sticks.L.st.x, ly = sticks.L.st.y, rx = sticks.R.st.x, ry = sticks.R.st.y;
  if (g) { lx = lx || g.lx; ly = ly || g.ly; rx = rx || g.rx; ry = ry || g.ry; }
  if (g && g.r3) setRMode(rMode === 'turn' ? 'head' : 'turn');
  // the on-screen sticks follow the gamepad's (left: both axes; right: sideways when turning, both axes for the head)
  sticks.L.mirror(g ? g.lx : 0, g ? g.ly : 0);
  sticks.R.mirror(g ? g.rx : 0, g && rMode === 'head' ? g.ry : 0);
  if (rMode === 'head') {
    // head puppet: the stick's position is where the head looks (right -> look right, up -> look up); let go and it
    // eases back to centre. The duck's own head slew limit (Head window, head speed) keeps it smooth.
    const active = Math.hypot(rx, ry) > 0.04;
    if (active || rWas) {
      setHead('head_yaw', -rx * HEAD.head_yaw[1]); setHead('head_pitch', -ry * HEAD.head_pitch[1]);
      look.place(-head.head_yaw / HEAD.head_yaw[1], -head.head_pitch / HEAD.head_pitch[1]);
    }
    rWas = active; rx = 0;
  }
  if (ODC.ballMode) {   // 3D ball: the left stick (and W A S D) roll the ball instead of walking the duck
    const kx = (held.has('d') ? 1 : 0) - (held.has('a') ? 1 : 0), ky = (held.has('s') ? 1 : 0) - (held.has('w') ? 1 : 0);
    ODC.ballStick = { x: Math.max(-1, Math.min(1, lx + kx)), y: Math.max(-1, Math.min(1, ly + ky)) };
    lx = 0; ly = 0;
  }
  let vx = -curve(ly) * LIM.vx, vy = -curve(lx) * LIM.vy, wz = -curve(rx) * LIM.wz;
  if (!ODC.ballMode) {
    if (held.has('w')) vx += LIM.vx; if (held.has('s')) vx -= LIM.vx;
    if (held.has('a')) vy += LIM.vy; if (held.has('d')) vy -= LIM.vy;
  }
  if (held.has('q')) wz += LIM.wz; if (held.has('e')) wz -= LIM.wz;
  vx *= k; vy *= k; wz *= k;
  // head from the d-pad and the arrow keys: rate control, as fast as the head speed setting allows
  const tilt = ((g && g.up) || held.has('arrowup') ? 1 : 0) - ((g && g.down) || held.has('arrowdown') ? 1 : 0);
  const turn = ((g && g.left) || held.has('arrowleft') ? 1 : 0) - ((g && g.right) || held.has('arrowright') ? 1 : 0);
  const hRate = rad(+$('#hSpeed').value) * 0.9;
  if (tilt) setHead('head_pitch', head.head_pitch + tilt * hRate * dt);
  if (turn) setHead('head_yaw', head.head_yaw + turn * hRate * dt);
  const lb = sprint || (g && g.lb);
  ODC.drive = { vx, vy, wz, lb };
  const moving = Math.abs(vx) + Math.abs(vy) + Math.abs(wz) > 1e-4 || lb;
  // send while moving (and once more after), and keep a connected gamepad's zeros flowing
  if ((moving || wasMoving || (g && now - lastSent > 400)) && !sending && S && S.walking) {
    sending = true; lastSent = now;
    api('/api/drive', { vx, vy, wz, source: g ? 'gamepad' : 'phone', buttons: { LB: lb } }, { timeout: 1500 })
      .catch(() => {}).finally(() => (sending = false));
  }
  wasMoving = moving;
  $('#padLine').textContent = pad.id ? `Gamepad: ${pad.id}` : (window.isSecureContext ? 'Bluetooth gamepad: pair it with this phone, then press any button.' :
    'Bluetooth gamepad: open the secure page (https, port 5443) for full gamepad support on phones.');
}
setInterval(driveTick, 50);
addEventListener('keydown', (e) => {
  if (e.target.matches?.('input, select')) return;
  if (e.code === 'Escape') { stopAll('STOP (Esc)'); return; }
  if (e.code === 'Space') { e.preventDefault(); freeze(); return; }
  const k = e.key.toLowerCase(); if ('wasdqe'.includes(k) && k.length === 1 || k.startsWith('arrow')) { held.add(k); if (k.startsWith('arrow')) e.preventDefault(); }
});
addEventListener('keyup', (e) => held.delete(e.key.toLowerCase()));
addEventListener('blur', () => { held.clear(); setSprint(false); });

// ------------------------------------------------------------------ follow: phone camera ball tracker
const F = { on: false, cam: false, color: JSON.parse(localStorage.getItem('odcBall') || 'null'), det: null };
const vid = $('#vid'), ov = $('#ov'), off = document.createElement('canvas'); off.width = 160; off.height = 120;
const octx = off.getContext('2d', { willReadFrequently: true });
['tol', 'minpx', 'fov'].forEach((id) => {
  const saved = localStorage.getItem('odc_' + id); if (saved) $('#' + id).value = saved;
  const show = () => ($('#' + id + 'V').textContent = $('#' + id).value + (id === 'fov' ? '°' : ''));
  $('#' + id).oninput = () => { localStorage.setItem('odc_' + id, $('#' + id).value); show(); }; show();
});
$$('[data-n]').forEach((b) => (b.onclick = () => { const [id, d] = b.dataset.n.split(':'); const el = $('#' + id); el.value = +el.value + +d; el.oninput(); }));
function swatch() { $('#sw').style.background = F.color ? `hsl(${F.color.h}, ${F.color.s * 100}%, ${F.color.v * 50}%)` : 'transparent'; }
swatch();
function hsv(r, g, b) {
  r /= 255; g /= 255; b /= 255; const mx = Math.max(r, g, b), mn = Math.min(r, g, b), d = mx - mn;
  let h = 0; if (d) h = mx === r ? ((g - b) / d) % 6 : mx === g ? (b - r) / d + 2 : (r - g) / d + 4;
  return { h: (h * 60 + 360) % 360, s: mx ? d / mx : 0, v: mx };
}
$('#camBtn').onclick = async () => {
  if (F.cam) { vid.srcObject?.getTracks().forEach((t) => t.stop()); F.cam = false; $('#camBtn').textContent = 'Start camera'; $('#cam').hidden = true; return; }
  if (!navigator.mediaDevices?.getUserMedia) { toast('Camera needs the secure page: https://' + location.hostname + ':5443/', true); return; }
  try {
    vid.srcObject = await navigator.mediaDevices.getUserMedia({ video: { facingMode: 'environment', width: { ideal: 640 }, height: { ideal: 480 } }, audio: false });
    await vid.play(); F.cam = true; $('#camBtn').textContent = 'Stop camera'; $('#cam').hidden = false; $('#camMsg').style.display = F.color ? 'none' : '';
    if (!F.color) toast('Tap the ball in the picture to teach its colour');
  } catch (e) { toast('Camera: ' + e.message, true); }
};
ov.addEventListener('pointerdown', (e) => {
  if (!F.cam) return;
  const r = ov.getBoundingClientRect(); const { sx, sy } = mapToFrame((e.clientX - r.left) / r.width, (e.clientY - r.top) / r.height);
  const d = octx.getImageData(Math.max(0, sx - 3), Math.max(0, sy - 3), 7, 7).data;
  let R = 0, G = 0, B = 0; for (let i = 0; i < d.length; i += 4) { R += d[i]; G += d[i + 1]; B += d[i + 2]; }
  const n = d.length / 4; F.color = hsv(R / n, G / n, B / n);
  if (F.color.s < 0.25) toast('That colour is quite grey: a brightly coloured ball tracks much better', true);
  localStorage.setItem('odcBall', JSON.stringify(F.color)); swatch(); $('#camMsg').style.display = 'none'; toast('Ball colour learned');
});
// object-fit: cover maps the 4:3 frame into the box; tap coordinates go back through the same crop
function mapToFrame(u, v) {
  const r = ov.getBoundingClientRect(), fa = 4 / 3, ba = r.width / r.height;
  let fu = u, fv = v; if (ba > fa) fv = 0.5 + (v - 0.5) * (fa / ba); else fu = 0.5 + (u - 0.5) * (ba / fa);
  return { sx: Math.round(fu * 159), sy: Math.round(fv * 119) };
}
function detect() {
  if (!F.cam || vid.readyState < 2 || !F.color) { F.det = null; return; }
  octx.drawImage(vid, 0, 0, 160, 120);
  const d = octx.getImageData(0, 0, 160, 120).data, c = F.color, tol = +$('#tol').value;
  let n = 0, sx = 0, sy = 0, x0 = 160, x1 = 0, y0 = 120, y1 = 0;
  const smin = Math.max(0.18, c.s - 0.35), vmin = Math.max(0.12, c.v - 0.45);
  for (let y = 0, i = 0; y < 120; y++) for (let x = 0; x < 160; x++, i += 4) {
    const p = hsv(d[i], d[i + 1], d[i + 2]); let dh = Math.abs(p.h - c.h); if (dh > 180) dh = 360 - dh;
    if (dh < tol && p.s > smin && p.v > vmin) { n++; sx += x; sy += y; if (x < x0) x0 = x; if (x > x1) x1 = x; if (y < y0) y0 = y; if (y > y1) y1 = y; }
  }
  const fov = +$('#fov').value;
  if (n >= +$('#minpx').value / 4) {   // threshold is in full-res-ish pixels; the frame is 1/4 size each way
    const cx = sx / n, cy = sy / n;
    F.det = { seen: true, bx: (cx / 160 - 0.5) * fov, by: -(cy / 120 - 0.5) * fov * 0.75, size: (x1 - x0 + 1) / 160, box: [x0, y0, x1, y1], n };
  } else F.det = { seen: false, n };
}
function drawOverlay() {
  const r = ov.getBoundingClientRect(); if (ov.width !== Math.round(r.width)) { ov.width = Math.round(r.width); ov.height = Math.round(r.height); }
  const g = ov.getContext('2d'); g.clearRect(0, 0, ov.width, ov.height);
  if (!F.det || !F.det.seen) return;
  const fa = 4 / 3, ba = ov.width / ov.height; let sw = ov.width, sh = ov.height, ox = 0, oy = 0;
  if (ba > fa) { sh = ov.width / fa; oy = (ov.height - sh) / 2; } else { sw = ov.height * fa; ox = (ov.width - sw) / 2; }
  const [x0, y0, x1, y1] = F.det.box; g.strokeStyle = '#A94138'; g.lineWidth = 3;
  g.strokeRect(ox + x0 / 160 * sw, oy + y0 / 120 * sh, (x1 - x0) / 160 * sw, (y1 - y0) / 120 * sh);
  g.strokeStyle = 'rgba(250,245,239,.7)'; g.lineWidth = 1; g.beginPath(); g.moveTo(ov.width / 2, 0); g.lineTo(ov.width / 2, ov.height); g.stroke();
}
let ballSending = false;
setInterval(() => {
  detect(); drawOverlay();
  const d = F.det;
  $('#ballInfo').textContent = !F.cam ? 'camera off' : !F.color ? 'tap the ball to teach its colour' : d && d.seen ?
    `ball ${d.bx > 0 ? 'right' : 'left'} ${Math.abs(d.bx).toFixed(0)}° · ${(d.size * 100).toFixed(0)}% wide` : 'no ball';
  if (F.cam && F.color && d && !ballSending && !ODC.ballMode) {   // the 3D ball, when on, is the one the duck follows
    ballSending = true; api('/api/ball', { seen: d.seen, bx: d.bx || 0, by: d.by || 0, size: d.size || 0 }, { timeout: 1500 }).catch(() => {}).finally(() => (ballSending = false));
  }
}, 80);
document.addEventListener('visibilitychange', () => { if (document.hidden) { held.clear(); setSprint(false); if (F.on) followSet(false); } });

const FP = [ // key, label, min, max, step, unit
  ['near', 'Stop when ball fills', 0.1, 0.7, 0.01, '%'], ['far_speed', 'Walk speed', 0.03, 0.15, 0.01, 'm/s'],
  ['turn_start', 'Turn body past', 4, 40, 1, '°'], ['walk_cone', 'Walk when within', 8, 45, 1, '°'],
  ['turn_gain', 'Turn eagerness', 0.005, 0.06, 0.001, ''], ['head_gain', 'Head follows', 0, 1.2, 0.05, '×'],
];
$('#followParams').innerHTML = FP.map(([k, n, mn, mx, st]) =>
  `<div class="sl" style="grid-template-columns:120px 1fr 64px"><label>${n}</label><input id="fp_${k}" type="range" min="${mn}" max="${mx}" step="${st}"><span class="v" id="fpv_${k}"></span></div>`).join('');
let fpT;
FP.forEach(([k, , , , , u]) => ($('#fp_' + k).oninput = (e) => {
  $('#fpv_' + k).textContent = u === '%' ? Math.round(e.target.value * 100) + '%' : e.target.value + u;
  clearTimeout(fpT); fpT = setTimeout(() => api('/api/follow', { [k]: +e.target.value }).catch((er) => toast(er.message, true)), 200);
}));
$('#mount').onchange = (e) => api('/api/follow', { mount: e.target.value });
async function followSet(on) {
  const walking = S && S.walking;
  if (on && !walking && !ODC.ballMode) { toast('Start the walk first, or turn on the 3D ball to try following in 3D', true); return; }
  if (on && walking && !F.cam && !ODC.ballMode) toast('Start the camera (Follow window) or the 3D ball: the duck needs a ball to see', true);
  try {
    await api('/api/follow', { on });
    toast(!on ? 'Follow off' : walking ? (ODC.ballMode ? 'The duck is chasing the 3D ball' : 'Following the ball') :
      'Preview: the 3D duck chases the ball. The real duck stays still until you press Walk');
  } catch (e) { toast(e.message, true); }
}
$('#followBtn').onclick = () => followSet(!F.on);
$('#followQuick').onclick = () => followSet(!F.on);
// 3D ball mode
function setBallMode(on) {
  ODC.ballMode = on; ODC.ballStick = { x: 0, y: 0 };
  $('#ballBtn').classList.toggle('on', on); $('#ball3dBtn').classList.toggle('on', on);
  $('#ball3dBtn').textContent = '3D ball: ' + (on ? 'on' : 'off');
  $('#stickL').classList.toggle('ballmode', on); $('#stickL .lbl').textContent = on ? 'ball' : 'move';
  if (on) toast('3D ball: roll it with the left stick, then press Follow');
  else if (F.on && !(S && S.walking)) followSet(false);
}
$('#ballBtn').onclick = () => setBallMode(!ODC.ballMode);
$('#ball3dBtn').onclick = () => setBallMode(!ODC.ballMode);
$('#ballFrontBtn').onclick = () => { if (!ODC.ballMode) setBallMode(true); window.odcTwin?.ballFront(); };
let fpInit = false;
function renderFollow(f) {
  if (!f) return;
  F.on = f.on; $('#followBtn').textContent = 'Follow: ' + (f.on ? 'on' : 'off'); $('#followBtn').classList.toggle('on', f.on); $('#followQuick').classList.toggle('on', f.on);
  $('#fState').textContent = f.state;
  $('#fBall').textContent = !f.ball ? 'no camera data' : f.ball.age > 1.5 ? `no data for ${f.ball.age.toFixed(0)} s` :
    f.ball.seen ? `${f.ball.bx > 0 ? 'right' : 'left'} ${Math.abs(f.ball.bx).toFixed(0)}° · ${(f.ball.size * 100).toFixed(0)}% wide` : 'not in view';
  $('#fOut').textContent = `vx ${f.vel[0].toFixed(2)} · wz ${f.vel[2].toFixed(2)} · yaw ${deg(f.head.head_yaw).toFixed(0)}°`;
  if (!fpInit) { fpInit = true; $('#mount').value = f.params.mount; FP.forEach(([k, , , , , u]) => { $('#fp_' + k).value = f.params[k]; $('#fpv_' + k).textContent = u === '%' ? Math.round(f.params[k] * 100) + '%' : f.params[k] + u; }); }
}

// ------------------------------------------------------------------ antennas
let antT;
function antPost(body) { return api('/api/antennas', body).catch((e) => toast('Antennas: ' + e.message, true)); }
['antL', 'antR', 'antE'].forEach((id) => ($('#' + id).oninput = () => {
  $('#antLV').textContent = (+$('#antL').value).toFixed(2); $('#antRV').textContent = (+$('#antR').value).toFixed(2); $('#antEV').textContent = (+$('#antE').value).toFixed(1);
  clearTimeout(antT); antT = setTimeout(() => antPost({ left: +$('#antL').value, right: +$('#antR').value, energy: +$('#antE').value }), 60);
}));
$$('[data-a]').forEach((b) => (b.onclick = () => { const [s, d] = b.dataset.a.split(':'); const el = $(s === 'left' ? '#antL' : '#antR'); el.value = +el.value + +d; el.oninput(); }));
$('#antCenter').onclick = () => { $('#antL').value = 0; $('#antR').value = 0; $('#antL').oninput(); };
async function antLoad() {
  try {
    const a = await api('/api/antennas'); const cur = a.command || {}; const m = cur.mode || 'manual';
    $('#moods').innerHTML = [['manual', 'Manual'], ...Object.entries(a.moods)].map(([k, n]) => `<button class="btn sm ${k === m ? 'on' : ''}" data-m="${k}">${esc(n)}</button>`).join('');
    $('#anims').innerHTML = Object.entries(a.animations).map(([k, n]) => `<button class="btn sm" data-play="${k}">${esc(n)}</button>`).join('');
    $$('#moods [data-m]').forEach((b) => (b.onclick = async () => { await antPost({ mode: b.dataset.m }); antLoad(); }));
    $$('#anims [data-play]').forEach((b) => (b.onclick = () => antPost({ play: b.dataset.play })));
    if (cur.left !== undefined) { $('#antL').value = cur.left; $('#antR').value = cur.right; $('#antE').value = cur.energy ?? 1; }
    $('#antLV').textContent = (+$('#antL').value).toFixed(2); $('#antRV').textContent = (+$('#antR').value).toFixed(2); $('#antEV').textContent = (+$('#antE').value).toFixed(1);
  } catch (e) { toast('Antennas: ' + e.message, true); }
}

// ------------------------------------------------------------------ LEDs (LED server via /led): a centred, thumb-sized panel
let led = null, ledPatch = {}, ledT;
const LED_COLOURS = ['#FF3B30', '#FF8A2A', '#FFD60A', '#34C759', '#00C7BE', '#0A84FF', '#5E5CE6', '#BF5AF2', '#FF2D92', '#FFFFFF', '#FFB86B', '#A94138'];
const LED_FX = { solid: ['Solid', '●'], breathe: ['Breathe', '◐'], rainbow: ['Rainbow', '🌈'], rainbow_cycle: ['Rainbow cycle', '◎'],
  chase: ['Chase', '⇢'], theater: ['Theatre', '⋯'], sparkle: ['Sparkle', '✦'], fire: ['Fire', '🔥'], comet: ['Comet', '☄'], police: ['Police', '🚨'] };
const USES_C2 = new Set(['chase', 'theater', 'comet']);
const same = (a, b) => String(a || '').toLowerCase() === String(b || '').toLowerCase();
function swatchRow(el, key, input) {
  el.innerHTML = LED_COLOURS.map((c) => `<button class="sw" style="--c:${c}" data-c="${c}" aria-label="colour ${c}"></button>`).join('') +
    `<button class="sw custom" title="Pick any colour" aria-label="custom colour"><span>+</span></button>`;
  el.querySelector('.custom').onclick = () => input.click();
  el.querySelectorAll('[data-c]').forEach((b) => (b.onclick = () => ledSet({ [key]: b.dataset.c, ...(key === 'color' && led && !led.on ? { on: true } : {}) })));
}
swatchRow($('#ledSw1'), 'color', $('#ledC1'));
swatchRow($('#ledSw2'), 'color2', $('#ledC2'));
function markSwatches(el, c) {
  let hit = false;
  el.querySelectorAll('[data-c]').forEach((b) => { const on = same(b.dataset.c, c); b.classList.toggle('on', on); hit ||= on; });
  const cu = el.querySelector('.custom'); cu.classList.toggle('on', !hit); cu.style.setProperty('--c', hit ? 'transparent' : c);
}
function setSwitch(el, on) { el.classList.toggle('on', !!on); el.setAttribute('aria-checked', on ? 'true' : 'false'); }
function ledPreview(s) {
  const bar = $('#ledBar'); bar.className = 'ledbar fx-' + (s.on ? s.animation : 'off');
  bar.style.setProperty('--c1', s.color); bar.style.setProperty('--c2', s.color2);
  bar.style.setProperty('--b', s.on ? 0.35 + 0.65 * s.brightness : 0.15);
  bar.style.setProperty('--dur', (3 / Math.max(0.2, s.speed)).toFixed(2) + 's');
}
function ledRender(s) {
  led = s;
  setSwitch($('#ledOn'), s.on);
  $('#ledC1').value = s.color; $('#ledC2').value = s.color2;
  markSwatches($('#ledSw1'), s.color); markSwatches($('#ledSw2'), s.color2);
  $$('#ledAnims [data-fx]').forEach((b) => b.classList.toggle('on', b.dataset.fx === s.animation));
  $('#ledAccent').hidden = !USES_C2.has(s.animation);
  if (document.activeElement !== $('#ledB')) $('#ledB').value = s.brightness;
  if (document.activeElement !== $('#ledS')) $('#ledS').value = s.speed;
  $('#ledBV').textContent = Math.round(s.brightness * 100) + '%'; $('#ledSV').textContent = (+s.speed).toFixed(1) + '×';
  ledPreview(s);
}
function ledSet(p) {
  if (led) ledRender({ ...led, ...p });           // feels instant; the duck's answer follows
  Object.assign(ledPatch, p); clearTimeout(ledT);
  ledT = setTimeout(async () => { const q = ledPatch; ledPatch = {}; try { const r = await api('/led/api/settings', q); ledRender(r.on !== undefined ? r : { ...led, ...q }); } catch (e) { toast('LEDs: ' + e.message, true); } }, 80);
}
async function ledLoad() {
  try {
    if (!$('#ledAnims').children.length) {
      const list = await api('/led/api/animations');
      $('#ledAnims').innerHTML = list.map((a) => { const [n, i] = LED_FX[a] || [a.replace(/_/g, ' '), '✧'];
        return `<button class="fx" data-fx="${esc(a)}"><span class="i">${i}</span><span>${esc(n)}</span></button>`; }).join('');
      $$('#ledAnims [data-fx]').forEach((b) => (b.onclick = () => ledSet({ animation: b.dataset.fx, ...(led && !led.on ? { on: true } : {}) })));
    }
    ledRender(await api('/led/api/settings'));
    $('#ledInfo').textContent = `${led.num_leds} LEDs on the duck`;
  } catch (e) { $('#ledInfo').textContent = 'LED server: ' + e.message; }
}
$('#ledOn').onclick = () => led && ledSet({ on: !led.on });
$('#ledC1').oninput = (e) => ledSet({ color: e.target.value });
$('#ledC2').oninput = (e) => ledSet({ color2: e.target.value });
$('#ledB').oninput = (e) => ledSet({ brightness: +e.target.value });
$('#ledS').oninput = (e) => ledSet({ speed: +e.target.value });
let ledReactOn = localStorage.getItem('odcLedReact') === 'state';
setSwitch($('#ledReact'), ledReactOn);
$('#ledReact').onclick = () => { ledReactOn = !ledReactOn; localStorage.setItem('odcLedReact', ledReactOn ? 'state' : 'off'); setSwitch($('#ledReact'), ledReactOn); lastLedMood = null; ledReact(); };
const LED_MOODS = {
  idle: { on: true, animation: 'breathe', color: '#A94138', speed: 0.8 },
  standing: { on: true, animation: 'solid', color: '#DB783D' },
  walking: { on: true, animation: 'chase', color: '#024943', color2: '#FAF5EF', speed: 2.5 },
  frozen: { on: true, animation: 'breathe', color: '#2B6CB0', speed: 1.5 },
  following: { on: true, animation: 'comet', color: '#DB783D', speed: 3 },
};
let lastLedMood = null;
function ledReact() {
  if (!ledReactOn) return;
  const m = F.on && S && S.walking ? 'following' : mode(); if (m === lastLedMood || !LED_MOODS[m]) return;
  lastLedMood = m; api('/led/api/settings', LED_MOODS[m]).catch(() => {});
}

// ------------------------------------------------------------------ balance + IMU level
const balIds = { imu_bias_deg: ['#bias', '#biasV'], ankle_back_deg: ['#ank', '#ankV'], neck_back_deg: ['#neck', '#neckV'],
  hip_pitch_deg: ['#hip', '#hipV'], knee_bend_deg: ['#knee', '#kneeV'] };
const balLim = { imu_bias_deg: 10, ankle_back_deg: 10, neck_back_deg: 15, hip_pitch_deg: 10, knee_bend_deg: 10 };
let balTouched = 0, balT = {};
const sgn = (v) => (v > 0 ? '+' : '') + v + '°';
async function sendBal(key, v) {
  balTouched = Date.now(); v = Math.max(-balLim[key], Math.min(balLim[key], Math.round(v * 2) / 2));
  $(balIds[key][0]).value = v; $(balIds[key][1]).textContent = sgn(v);
  try { await api('/api/balance', { [key]: v }); $('#balMsg').textContent = ''; } catch (e) { $('#balMsg').textContent = e.message; }
}
Object.keys(balIds).forEach((k) => ($(balIds[k][0]).oninput = (e) => {
  balTouched = Date.now(); $(balIds[k][1]).textContent = sgn(+e.target.value);
  clearTimeout(balT[k]); balT[k] = setTimeout(() => sendBal(k, +e.target.value), 250);
}));
$$('[data-b]').forEach((b) => (b.onclick = () => { const [k, d] = b.dataset.b.split(':'); sendBal(k, +$(balIds[k][0]).value + +d); }));
$('#saveAnk').onclick = async () => { try { await api('/api/balance/save_ankles', {}); toast('Leg and neck leans saved to the config'); } catch (e) { toast(e.message, true); } };
// IMU sensitivity (push recovery)
const SENS_KEYS = { gyro_scale: (v) => '×' + v.toFixed(2), tilt_scale: (v) => '×' + v.toFixed(2), tilt_boost_deg: (v) => '+' + v.toFixed(0) + '°', tilt_boost_knee_deg: (v) => v.toFixed(0) + '°' };
let sens = null, sensT;
function sensRender(s) {
  sens = s; const on = !!s.enabled;
  setSwitch($('#sensOn'), on);
  $('#sensInfo').textContent = on ? `gyro ×${s.gyro_scale.toFixed(2)} · tilt +${s.tilt_boost_deg.toFixed(0)}° boost` : 'off: the policy sees the raw IMU';
  Object.entries(SENS_KEYS).forEach(([k, f]) => { $('#s_' + k).value = s[k]; $('#sv_' + k).textContent = f(s[k]); $('#s_' + k).disabled = !on; });
  const near = (a, b) => Math.abs(a - b) < 1e-3;
  $$('[data-sp]').forEach((b) => { const p = s.presets?.[b.dataset.sp] || sens.presets?.[b.dataset.sp];
    b.classList.toggle('on', on && p && Object.keys(SENS_KEYS).every((k) => near(p[k], s[k]))); });
}
async function sensSet(body) {
  try { const r = await api('/api/imu_sens', body); sensRender({ ...r, presets: sens?.presets }); toast(r.enabled ? 'IMU sensitivity: ' + $('#sensInfo').textContent : 'IMU sensitivity off: raw IMU'); }
  catch (e) { toast(e.message === 'NOT FOUND' || e.message === 'Not Found' ? 'Restart the dashboard to use this (System window)' : e.message, true); }
}
async function sensLoad() { try { sensRender(await api('/api/imu_sens')); } catch (e) { $('#sensInfo').textContent = 'not available until the dashboard restarts'; } }
$('#sensOn').onclick = () => sensSet(sens && sens.enabled ? { enabled: false } : sens && sens.gyro_scale !== 1 ? { enabled: true } : { preset: 'medium' });
$$('[data-sp]').forEach((b) => (b.onclick = () => sensSet({ preset: b.dataset.sp })));
Object.entries(SENS_KEYS).forEach(([k, f]) => ($('#s_' + k).oninput = (e) => {
  $('#sv_' + k).textContent = f(+e.target.value); clearTimeout(sensT); sensT = setTimeout(() => sensSet({ [k]: +e.target.value }), 300);
}));
$$('[data-s]').forEach((b) => (b.onclick = () => { if (!sens?.enabled) return; const [k, d] = b.dataset.s.split(':'); const el = $('#s_' + k);
  sensSet({ [k]: Math.round((+el.value + +d) * 100) / 100 }); }));
sensLoad();
// leg stiffness (servo Kp): saved in the config, used from the next walk start
let kpT;
function kpRender(r) {
  $('#kp').value = r.kp; $('#kpV').textContent = r.kp;
  $$('[data-kp]').forEach((b) => b.classList.toggle('on', +b.dataset.kp === r.kp));
  const run = r.running_kp;
  $('#kpRun').textContent = run != null && run !== r.kp ? `This walk runs at ${run}; ${r.kp} applies from the next walk start. ` :
    run != null ? `This walk runs at ${run}. ` : 'Applies from the next walk start. ';
}
async function kpSet(v) {
  try { const r = await api('/api/walk/kp', { kp: v }); kpRender(r); toast(r.running_kp != null && r.running_kp !== r.kp ? `Leg stiffness ${r.kp}: stop and start the walk to use it` : `Leg stiffness ${r.kp}`); }
  catch (e) { toast(e.message, true); }
}
async function kpLoad() { try { kpRender(await api('/api/walk/kp')); } catch (e) { $('#kpV').textContent = '–'; } }
$('#kp').oninput = (e) => { $('#kpV').textContent = e.target.value; clearTimeout(kpT); kpT = setTimeout(() => kpSet(+e.target.value), 300); };
$$('[data-kp]').forEach((b) => (b.onclick = () => kpSet(+b.dataset.kp)));
$$('[data-kpn]').forEach((b) => (b.onclick = () => kpSet(+$('#kp').value + +b.dataset.kpn)));
kpLoad(); setInterval(kpLoad, 5000);
const fmtT =(d) => `pitch ${d.pitch.toFixed(1)}° · roll ${d.roll.toFixed(1)}°`;
$('#imuRead').onclick = async () => { $('#imuOut').textContent = 'reading…'; try { const d = await api('/api/imu', undefined, { timeout: 30000 }); $('#imuOut').textContent = (d.corrected ? 'walk sees ' + fmtT(d.corrected) : 'raw ' + fmtT(d)); } catch (e) { $('#imuOut').textContent = e.message; } };
$('#imuZero').onclick = async () => { $('#imuOut').textContent = 'measuring, keep still…'; try { const r = await api('/api/imu/zero', {}, { timeout: 30000 }); $('#imuOut').textContent = `zero saved (${r.imu_level.tilt_deg}° corrected)`; } catch (e) { $('#imuOut').textContent = e.message; } pollStatus(); };
$('#imuClear').onclick = async () => { try { await api('/api/imu/clear', {}); $('#imuOut').textContent = 'zero cleared'; } catch (e) { $('#imuOut').textContent = e.message; } pollStatus(); };

// ------------------------------------------------------------------ policies: pick a trained policy and run it
// The ODC walk (~/odc/runtime) or one of the Isaac Lab bundles in ~/puppet_policy (the TNKR runtime's Policies).
const P = { list: [], sel: null, running: null, status: null, last: null, filter: 'all', touched: false, noImu: false, imuBusy: false };
const KIND = { walk: ['Walk', 'k-walk'], step: ['Step', 'k-step'], jump: ['Jump', 'k-jump'], dance: ['Dance', 'k-dance'], puppet: ['Balance', 'k-bal'] };
const polById = (id) => P.list.find((p) => p.id === id);
const polName = (id) => (polById(id) || {}).name || (id ? String(id).replace(/^walk:/, '').replace(/^\d{4}-\d\d-\d\d_[\d-]+_/, '').replace(/@.*/, '') : 'walk');
const polKind = (id) => (polById(id) || {}).kind || 'walk';
function polTune(t) {
  if (!t) return '';
  const bits = [`stiffness ${t.kp}`, `amplitude ${Math.round(t.amplitude * 100)}%`];
  if (t.smoothing) bits.push(`smoothing ${t.smoothing}`);
  if (t.gait_period) bits.push(`step ${t.gait_period}s`);
  return bits.join(' · ');
}
function polRender() {
  const walking = S && S.walking, runId = walking ? (S.policy || P.running) : null;
  const list = P.list.filter((p) => P.filter === 'all' || p.kind === P.filter);
  const listHtml = list.map((p) => {
    const [kl, kc] = KIND[p.kind] || KIND.puppet;
    const meta = p.source === 'odc' ? 'ODC runtime · calibrated walk' : `trained ${p.created} · iteration ${p.iteration}`;
    return `<button class="polcard${p.id === P.sel ? ' on' : ''}${p.id === runId ? ' run' : ''}" data-id="${esc(p.id)}">
      <span class="pc-top"><span class="kind ${kc}">${kl}</span>${p.stock ? '<span class="kind k-home">home</span>' : ''}${p.id === runId ? '<span class="kind k-run">running</span>' : ''}<span class="radio"></span></span>
      <b>${esc(p.name)}</b><small>${esc(meta)}</small>
      <span class="pc-note">${esc(p.note)}</span>
      ${p.tune ? `<span class="pc-tune">${esc(polTune(p.tune))}</span>` : ''}
    </button>`;
  }).join('') || '<p class="hint">No policies of this kind.</p>';
  if (listHtml !== P.html) { P.html = listHtml; $('#polList').innerHTML = listHtml; }   // redraw only on a change: a tap mid-redraw is lost
  $$('#polList .polcard').forEach((b) => (b.onclick = () => polSelect(b.dataset.id)));
  $$('#polFilter button').forEach((b) => b.classList.toggle('on', b.dataset.k === P.filter));
  // the strip at the top: what runs now, and its live numbers
  const st = P.status, sel = polById(P.sel);
  let h = '';
  if (walking) {
    h = `<div class="pn-row"><span class="dot"></span><b>Running: ${esc(polName(runId))}</b>${runId !== P.sel ? '<small>stop it to run the selected one</small>' : ''}</div>`;
    if (st) {
      const pw = st.power && st.power.v5 ? ` · 5 V ${st.power.v5.toFixed(2)}${st.power.factor < 1 ? ' (sagging)' : ''}` : '';
      h += `<div class="pn-kv">${st.imu_missing ? '<b class="warn">IMU missing · no fall detection</b> · ' : st.no_imu ? `IMU off${st.imu_mix < 1 ? ' (blending)' : ''} · ` : ''}tilt ${st.tilt_deg}° · amplitude ${Math.round(st.amplitude * st.soft_start * 100)}%${st.soft_start < 1 ? ' (soft start)' : ''} · loop ${st.loop_ms} ms${pw}</div>`;
    }
  } else if (P.last && P.last.reason && Date.now() / 1000 - P.last.timestamp < 600) {
    h = `<div class="pn-row"><b>Last run: ${esc(polName(P.last.policy))}</b><small>${esc(P.last.reason)}</small></div>`;
  }
  if (h !== P.nowHtml) { P.nowHtml = h; $('#polNow').innerHTML = h; }
  $('#polNow').hidden = !h; $('#polNow').classList.toggle('live', !!walking);
  $('#polJumpRow').hidden = !(walking && st && st.caps && st.caps.jump);
  const ni = $('#polNoImu'), odcSel = String(P.sel || '').startsWith('walk:');
  ni.classList.toggle('on', P.noImu); ni.setAttribute('aria-checked', String(P.noImu));
  $('#polNoImuInfo').textContent = !P.noImu ? 'off: trained policies see the real IMU'
    : odcSel ? 'on for trained policies (the ODC walk always uses the IMU)'
    : 'on: the policy sees a level, still body. It can\'t sense tilt or catch a push, so hold the duck';
  const run = $('#polRun');
  run.disabled = !S || !S.port || (walking && runId === P.sel);
  run.textContent = !walking ? `Load and run ${sel ? sel.name : ''}` : runId === P.sel ? `${polName(runId)} is running` : `Stop ${polName(runId)}, then run ${sel ? sel.name : ''}`;
}
async function polLoad() {
  try {
    const r = await api('/api/policies');
    P.list = r.policies; P.running = r.running; P.status = r.status; P.last = r.last_exit;
    if (!P.imuBusy) P.noImu = !!r.no_imu;
    if (!P.touched) P.sel = r.selected;
    polRender(); polBar();
  } catch (e) { P.html = null; $('#polList').innerHTML =`<p class="warn">${esc(e.message)}</p>`; }
}
async function polSelect(id) {
  P.sel = id; P.touched = true; polRender(); polBar();
  try { await api('/api/policies/select', { id }); } catch (e) { toast(e.message, true); }
  setTimeout(() => (P.touched = false), 1500);
}
$('#polRun').onclick = async () => {
  if (S && S.walking) {   // switching: the legs go limp in between, so hold the duck
    if (!confirm(`Stop ${polName(S.policy)} and start ${polName(P.sel)}?\nThe legs go limp for a moment in between: hold the duck.`)) return;
    await stopAll('switching policy');
    for (let i = 0; i < 20 && S && S.walking; i++) { await new Promise((r) => setTimeout(r, 300)); await pollStatus(); }
  }
  await walk(); setTimeout(polLoad, 1200);
};
$$('#polFilter button').forEach((b) => (b.onclick = () => { P.filter = b.dataset.k; polRender(); }));
$('#sPolBtn').onclick = () => openWin('pol');
$('#polNoImu').onclick = async () => {
  const want = !P.noImu;
  P.noImu = want; P.imuBusy = true; polRender();
  try {
    const r = await api('/api/policies/imu', { no_imu: want });
    toast(want ? (r.live ? 'IMU off: blending to a level body over 1 s' : 'Trained policies will run without the IMU')
               : (r.live ? 'IMU back on' : 'Trained policies will use the IMU'));
  } catch (e) { P.noImu = !want; toast(e.message, true); }
  P.imuBusy = false; polRender();
};
$('#polJump').onclick = async () => { try { await api('/api/policies/jump', {}); toast('Jump!'); } catch (e) { toast(e.message, true); } };
function polBar() {
  if ($('#sPol')) $('#sPol').textContent = polName(P.sel);
  $('#walkBtn').title = `Run the selected policy: ${polName(P.sel)} (gamepad A when standing). Change it in Policy.`;
}
setInterval(() => { if (tab === 'pol') polLoad(); }, 1500);
polLoad();

// ------------------------------------------------------------------ polling
async function pollStatus() {
  try { S = await api('/api/status', undefined, { timeout: 4000 }); setConn(true); } catch (e) { setConn(false); return; }
  const m = mode();
  $('#state').className = 'pill ' + (m === 'walking' ? 'act' : m === 'frozen' || m === 'standing' ? 'live' : '');
  $('#state').lastChild.textContent = { idle: 'idle · legs limp', standing: S.stand?.phase === 'holding' ? 'standing' : 'standing up…', walking: S.policy && !S.policy.startsWith('walk:') ? 'running · ' + polName(S.policy) : 'walking', frozen: 'frozen' }[m] || m;
  const ownsOk = !S.holders.length || S.holders.every((h) => h.pid === S.pid || h.pid === S.stand_pid);
  $('#standBtn').disabled = S.walking || S.standing || !S.port || !ownsOk;
  $('#walkBtn').disabled = S.walking || !S.port || !ownsOk;
  $('#walkBtn span').textContent = polKind(P.sel) === 'walk' ? 'Walk' : 'Run';
  $('#freeze').disabled = !S.walking;
  let w = '';
  if (!S.port) w += '<div class="warn">No servo board found.</div>';
  else if (!ownsOk) w += `<div class="warn">Servo board in use by ${esc(S.holders.map((h) => h.cmd).join('; '))}. Old runtime: <code>sudo systemctl stop tnkr-robot</code>.</div>`;
  if (!S.calibrated_by_wizard) w += '<div class="warn">Not calibrated by the wizard yet (<code>~/odc/odc.sh calib</code>).</div>';
  if (S.stand && S.stand.error) w += `<div class="warn">Stand: ${esc(S.stand.error)}</div>`;
  $('#driveWarn').innerHTML = w; $('#holders').innerHTML = w;
  $('#sPort').textContent = S.port ? (S.holders.length ? (ownsOk ? 'held by the ODC runtime' : 'in use') : 'free') : 'not found';
  $('#sCfg').textContent = S.config; $('#sCal').textContent = S.calibrated_by_wizard ? 'yes' : 'no';
  if (S.selected_policy && !P.touched) P.sel = S.selected_policy;
  polBar();
  const L = S.imu_level; $('#lvl').textContent = L ? `pitch ${L.pitch_deg}° · roll ${L.roll_deg}°` + (L.pitch_bias_deg ? ` (+${L.pitch_bias_deg}° bias)` : '') : 'none';
  if (S.balance && Date.now() - balTouched > 1500) for (const k of Object.keys(balIds)) { const v = S.balance[k] ?? 0; $(balIds[k][0]).value = v; $(balIds[k][1]).textContent = sgn(v); }
  if (tab === 'sys') { const lg = $('#log'); const end = lg.scrollTop + lg.clientHeight >= lg.scrollHeight - 20; lg.textContent = S.log.join('\n'); if (end) lg.scrollTop = lg.scrollHeight; }
  ledReact();
}
async function pollTelem() {
  try { T = await api('/api/telemetry', undefined, { timeout: 3000 }); } catch (e) { return; }
  const imu = T.imu && T.imu.walk;
  if (imu) {
    $('#tPitch').textContent = imu.pitch.toFixed(1) + '°'; $('#tRoll').textContent = imu.roll.toFixed(1) + '°';
  } else { $('#tPitch').textContent = '–'; $('#tRoll').textContent = '–' }
  $('#tCmd').textContent = `${T.cmd[0].toFixed(2)} ${T.cmd[1].toFixed(2)} ${T.cmd[2].toFixed(2)}`;
  $('#freeze span').textContent = T.paused ? 'Unfreeze' : 'Freeze'; $('#freeze').classList.toggle('on', !!T.paused);
  renderFollow(T.follow);
}
function setConn(ok) {
  $('#conn').className = 'pill ' + (ok ? 'live' : 'bad');
  $('#conn').lastChild.textContent = ok ? (location.protocol === 'https:' ? 'secure' : 'live') : 'no connection';
}
setInterval(pollStatus, 800); setInterval(pollTelem, 250); pollStatus(); pollTelem();
$('#secureHint').innerHTML = window.isSecureContext ? 'Secure page: camera and gamepad available.' :
  `For the phone's camera and gamepad open <a href="https://${location.hostname}:5443/">https://${location.hostname}:5443/</a> and accept the certificate warning once.`;
