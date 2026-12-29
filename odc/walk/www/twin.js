// The duck's 3D twin: the real Open Duck Mini model (URDF + meshes from the duck's own runtime) moving with the real duck.
//   walking   joint angles the walk loop reads at 50 Hz, body tilt from the IMU (with the level zero the walk uses)
//   standing  the pose the stand is commanding (it eases into the crouch, then holds)
//   idle      the legs are limp, so nothing is measured: the model rests in the home crouch; push the sticks and it
//             previews the walking policy's own reference gait for that command (dashed "preview" badge)
// Samples arrive over server-sent events (/api/twin/stream, 30 Hz) and are played back 110 ms behind, interpolated
// between samples, so Wi-Fi jitter never shows as stutter. Leg odometry walks the model across the grid: the
// lower foot is planted, and the body moves over it.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { parseURDF, buildRobot } from './duckrobot.js';

const $ = (s) => document.querySelector(s);
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const lerp = (a, b, k) => a + (b - a) * k;
const RAD = Math.PI / 180;
const mobile = matchMedia('(pointer: coarse)').matches;
const store = {
  get: (k, d) => { try { return JSON.parse(localStorage.getItem('odcTwin.' + k)) ?? d; } catch { return d; } },
  set: (k, v) => { try { localStorage.setItem('odcTwin.' + k, JSON.stringify(v)); } catch {} },
};

// ------------------------------------------------------------------ scene: TNKR paper, red grid, soft light
const box = $('#twin'), canvas = $('#twinCanvas');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: false, powerPreference: 'high-performance' });
renderer.setPixelRatio(Math.min(mobile ? 2 : 2, devicePixelRatio));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.05;
renderer.outputColorSpace = THREE.SRGBColorSpace;
const scene = new THREE.Scene();
scene.background = new THREE.Color(0xfaf5ef);
scene.fog = new THREE.Fog(0xfaf5ef, 1.6, 4.6);
const camera = new THREE.PerspectiveCamera(34, 1, 0.01, 30);
const controls = new OrbitControls(camera, canvas);
controls.enableDamping = true; controls.dampingFactor = 0.08;
controls.minDistance = 0.28; controls.maxDistance = 3.5;
controls.maxPolarAngle = Math.PI * 0.495;
controls.enablePan = false;
scene.add(new THREE.HemisphereLight(0xfffaf2, 0xc9b9a6, 0.8));
const key = new THREE.DirectionalLight(0xffffff, 1.3);
key.castShadow = true;
key.shadow.mapSize.set(mobile ? 1024 : 2048, mobile ? 1024 : 2048);
Object.assign(key.shadow.camera, { left: -0.5, right: 0.5, top: 0.5, bottom: -0.5, near: 0.1, far: 5 });
key.shadow.bias = -0.0004; key.shadow.radius = 4;
const rim = new THREE.DirectionalLight(0xffe2cc, 0.45); rim.position.set(1.2, 0.8, -1.5);
scene.add(key, key.target, rim);

const ground = new THREE.Group(); scene.add(ground);
{
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(20, 20), new THREE.MeshStandardMaterial({ color: 0xf3ebdf, roughness: 0.95 }));
  floor.rotation.x = -Math.PI / 2; floor.receiveShadow = true; ground.add(floor);
  const minor = new THREE.GridHelper(20, 400, 0xa94138, 0xa94138);
  minor.material.transparent = true; minor.material.opacity = 0.08; minor.position.y = 0.0004; ground.add(minor);
  const major = new THREE.GridHelper(20, 80, 0xa94138, 0xa94138);
  major.material.transparent = true; major.material.opacity = 0.22; major.position.y = 0.0006; ground.add(major);
}
// a soft glow ring under the duck: green while it is live, red while frozen
const ring = new THREE.Mesh(new THREE.RingGeometry(0.11, 0.135, 64).rotateX(-Math.PI / 2),
  new THREE.MeshBasicMaterial({ color: 0x024943, transparent: true, opacity: 0, depthWrite: false }));
ring.position.y = 0.0015; scene.add(ring);

// ------------------------------------------------------------------ the duck
// URDF: x forward, y left, z up. Scene: +z forward, +x left, +y up.
const duck = new THREE.Group(); scene.add(duck);
const urdfRoot = new THREE.Group(); duck.add(urdfRoot);
urdfRoot.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(
  new THREE.Vector3(0, 0, 1), new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 1, 0)));
const JOINTS = ['left_hip_yaw', 'left_hip_roll', 'left_hip_pitch', 'left_knee', 'left_ankle',
  'right_hip_yaw', 'right_hip_roll', 'right_hip_pitch', 'right_knee', 'right_ankle',
  'neck_pitch', 'head_pitch', 'head_yaw', 'head_roll'];
// the walk policy's home pose (HWI init_pos)
const INIT = { left_hip_yaw: 0.002, left_hip_roll: 0.053, left_hip_pitch: -0.63, left_knee: 1.368, left_ankle: -0.784,
  neck_pitch: 0, head_pitch: 0, head_yaw: 0, head_roll: 0,
  right_hip_yaw: -0.003, right_hip_roll: -0.065, right_hip_pitch: 0.635, right_knee: 1.379, right_ankle: -0.796 };
const pose = { ...INIT, left_antenna: 0, right_antenna: 0 };
let model = null;
const feet = [];
const ledMats = [];
const matCache = new Map();
function materialFor(file, rgba) {
  const k = rgba ? rgba.join(',') : 'none';
  if (!matCache.has(k)) {
    const c = new THREE.Color(0xd8d4cc);
    if (rgba) c.setRGB(rgba[0], rgba[1], rgba[2], THREE.SRGBColorSpace);
    const clear = rgba && rgba[3] < 1;
    matCache.set(k, new THREE.MeshStandardMaterial({ color: c, roughness: clear ? 0.15 : 0.5, metalness: 0.04, transparent: clear, opacity: rgba?.[3] ?? 1 }));
  }
  return matCache.get(k);
}
const loadMsg = $('#twinLoad span');
const modelReady = (async () => {
  const desc = await parseURDF('/ui/robot/open_duck_lamp.urdf');
  let done = 0;
  model = buildRobot(desc, '/ui/robot/', materialFor, () => { loadMsg.textContent = `Loading the duck · ${Math.round((100 * ++done) / model.visualCount)}%`; });
  urdfRoot.add(model.root);
  await model.ready;
  model.set(INIT);
  duck.updateMatrixWorld(true);
  const fwd = new THREE.Vector3(0, 0, 1);
  for (const side of ['left', 'right']) {
    const link = model.links[desc.joints.find((j) => j.name === side + '_ankle').child];
    const inv = link.matrixWorld.clone().invert();
    const pts = [];
    link.traverse((o) => {
      if (!o.isMesh || !/foot_bottom/.test(o.userData.file)) return;
      const m = new THREE.Matrix4().multiplyMatrices(inv, o.matrixWorld), p = o.geometry.attributes.position;
      for (let i = 0, step = Math.max(1, Math.floor(p.count / 120)); i < p.count; i += step) pts.push(new THREE.Vector3().fromBufferAttribute(p, i).applyMatrix4(m));
    });
    feet.push({ side, link, pts, fwd: fwd.clone().transformDirection(inv) });
  }
  model.root.traverse((o) => {
    if (o.isMesh && /led_strip|diffuser/.test(o.userData.file)) { o.material = o.material.clone(); o.material.emissive = new THREE.Color(0); ledMats.push(o.material); }
  });
})();
modelReady.then(() => $('#twinLoad').classList.add('done'))
  .catch((e) => { loadMsg.textContent = 'Could not load the duck model: ' + e.message; });

// ------------------------------------------------------------------ the walking policy's reference gait (preview)
const gaitRef = { ready: false };
fetch('/ui/robot/policy_gait.json').then((r) => r.json()).then((g) => {
  const bin = atob(g.data), u8 = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) u8[i] = bin.charCodeAt(i);
  Object.assign(gaitRef, g, { a: new Int16Array(u8.buffer), C: 21, ready: true });
}).catch(() => {});
const gaitAxis = (arr, v) => {
  v = clamp(v, arr[0], arr[arr.length - 1]);
  let i = 0; while (i < arr.length - 2 && v > arr[i + 1]) i++;
  return [i, (v - arr[i]) / (arr[i + 1] - arr[i])];
};
const gaitOut = new Float32Array(21);
function sampleGait(dx, dy, dth, phase) {
  const g = gaitRef, C = g.C, N = g.steps, ny = g.dys.length, nt = g.dthetas.length;
  const [x0, wx] = gaitAxis(g.dxs, dx), [y0, wy] = gaitAxis(g.dys, dy), [t0, wt] = gaitAxis(g.dthetas, dth);
  const f = (((phase % 1) + 1) % 1) * N, f0 = Math.floor(f) % N, f1 = (f0 + 1) % N, wf = f - Math.floor(f);
  gaitOut.fill(0);
  for (let cx = 0; cx < 2; cx++) for (let cy = 0; cy < 2; cy++) for (let ct = 0; ct < 2; ct++) {
    const w = (cx ? wx : 1 - wx) * (cy ? wy : 1 - wy) * (ct ? wt : 1 - wt);
    if (w < 1e-6) continue;
    const base = (((x0 + cx) * ny + (y0 + cy)) * nt + (t0 + ct)) * N;
    const A = (base + f0) * C, B = (base + f1) * C;
    for (let k = 0; k < C; k++) gaitOut[k] += (w * ((1 - wf) * g.a[A + k] + wf * g.a[B + k])) / g.scale;
  }
  return gaitOut;
}
const GAIT_ORDER = ['left_hip_yaw', 'left_hip_roll', 'left_hip_pitch', 'left_knee', 'left_ankle',
  'neck_pitch', 'head_pitch', 'head_yaw', 'head_roll', 'left_antenna', 'right_antenna',
  'right_hip_yaw', 'right_hip_roll', 'right_hip_pitch', 'right_knee', 'right_ankle'];
const preview = { phase: 0, contacts: [true, true], idleT: -99, active: false };

// ------------------------------------------------------------------ standing on the floor, walking across it
const _v = new THREE.Vector3(), _d = new THREE.Vector3();
function footState(f) {
  let low = Infinity, x = 0, z = 0;
  for (const p of f.pts) { _v.copy(p).applyMatrix4(f.link.matrixWorld); low = Math.min(low, _v.y); x += _v.x; z += _v.z; }
  _d.copy(f.fwd).transformDirection(f.link.matrixWorld);
  return { low, x: x / f.pts.length, z: z / f.pts.length, heading: Math.atan2(_d.x, _d.z) };
}
const odo = { stance: null, x: 0, z: 0, heading: 0 };
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
function applyPose(walking, contacts, yaw = null) {
  if (!model || feet.length < 2) return;
  if (yaw != null) duck.rotation.y = yaw;
  model.set(pose);
  duck.updateMatrixWorld(true);
  let st = feet.map(footState);
  const low = Math.min(st[0].low, st[1].low);
  duck.position.y -= low;
  if (!walking) { odo.stance = null; return; }
  const c = contacts || st.map((f) => f.low - low < 0.004);
  let k = odo.stance;
  if (k == null || !c[k]) k = c[1 - (k ?? 1)] ? 1 - (k ?? 1) : c[0] ? 0 : c[1] ? 1 : k;
  if (k == null) return;
  if (k !== odo.stance) {
    odo.stance = k; Object.assign(odo, { x: st[k].x, z: st[k].z, heading: st[k].heading });
    dropFootprint(st[k], feet[k].side);
    return;
  }
  const dyaw = yaw != null ? 0 : wrap(odo.heading - st[k].heading);
  if (Math.abs(dyaw) > 1e-5) {
    const px = duck.position.x - st[k].x, pz = duck.position.z - st[k].z, cs = Math.cos(dyaw), sn = Math.sin(dyaw);
    duck.position.x = st[k].x + px * cs + pz * sn; duck.position.z = st[k].z - px * sn + pz * cs;
    duck.rotation.y += dyaw;
    duck.updateMatrixWorld(true); st = feet.map(footState);
  }
  duck.position.x += odo.x - st[k].x; duck.position.z += odo.z - st[k].z;
}

// footprints + the command arrow (where the sticks / the ball follower are asking the duck to go)
const trail = new THREE.Group(); scene.add(trail);
let showTrail = store.get('trail', true); trail.visible = showTrail;
$('#twinTrail').classList.toggle('on', showTrail);
$('#twinTrail').onclick = () => { showTrail = !showTrail; store.set('trail', showTrail); trail.visible = showTrail; $('#twinTrail').classList.toggle('on', showTrail); };
const printGeo = new THREE.CircleGeometry(0.012, 18).rotateX(-Math.PI / 2);
const printMat = { left: new THREE.MeshBasicMaterial({ color: 0x024943, transparent: true, opacity: 0.55, depthWrite: false }),
  right: new THREE.MeshBasicMaterial({ color: 0xa94138, transparent: true, opacity: 0.55, depthWrite: false }) };
function dropFootprint(f, side) {
  const m = new THREE.Mesh(printGeo, printMat[side].clone());
  m.position.set(f.x, 0.0012, f.z); m.userData.born = performance.now(); trail.add(m);
  while (trail.children.length > 120) trail.remove(trail.children[0]);
}
const arrow = new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(), 0.2, 0x024943, 0.05, 0.03);
arrow.visible = false; scene.add(arrow);

// ------------------------------------------------------------------ camera
const VIEWS = { chase: null, iso: [0.75, 0.5, 1.0], front: [0, 0.3, 1.25], side: [1.25, 0.3, 0], top: [0.001, 1.5, 0.001] };
const VIEW_NAMES = Object.keys(VIEWS);
let view = store.get('view', 'chase');
if (!VIEW_NAMES.includes(view)) view = 'chase';
function setView(v, snap = true) {
  view = v; store.set('view', v);
  $('#twinView span').textContent = v;
  if (!snap) return;
  const c = duck.position.clone(); c.y = 0;
  const off = v === 'chase' ? chaseOffset() : new THREE.Vector3(...VIEWS[v]).multiplyScalar(distScale());
  camera.position.copy(c).add(off);
  controls.target.set(c.x, v === 'top' ? 0 : aimY(), c.z);
  controls.update();
}
// tall phone screens show little width: back the camera off so the whole duck fits beside the sticks
const distScale = () => Math.max(1, 0.95 / Math.max(0.2, camera.aspect));
const aimY = () => (box.clientHeight > box.clientWidth * 1.3 ? 0.1 : 0.17);
const chaseOffset = () => new THREE.Vector3().multiplyScalar(0).add(new THREE.Vector3(-Math.sin(duck.rotation.y) * 0.95 + Math.cos(duck.rotation.y) * 0.35, 0.5,
  -Math.cos(duck.rotation.y) * 0.95 - Math.sin(duck.rotation.y) * 0.35)).multiplyScalar(distScale());
$('#twinView').onclick = () => setView(VIEW_NAMES[(VIEW_NAMES.indexOf(view) + 1) % VIEW_NAMES.length]);
let userOrbit = 0; // the person dragged the view: chase mode pauses its own swing for a while
controls.addEventListener('start', () => (userOrbit = performance.now()));
$('#twinFull').onclick = () => {   // real full screen (Android Chrome; on iPhone add the page to the home screen instead)
  const d = document, el = d.documentElement;
  if (d.fullscreenElement || d.webkitFullscreenElement) (d.exitFullscreen || d.webkitExitFullscreen).call(d);
  else (el.requestFullscreen || el.webkitRequestFullscreen)?.call(el)?.catch?.(() => {});
};
document.addEventListener('fullscreenchange', () => $('#twinFull').classList.toggle('on', !!document.fullscreenElement));
function resetPlace() { duck.position.set(0, 0, 0); duck.rotation.y = 0; odo.stance = null; trail.clear(); setView(view); }
$('#twinReset').onclick = resetPlace;
function resize() {
  const r = box.getBoundingClientRect();
  if (!r.width || !r.height) return;
  renderer.setSize(r.width, r.height, false);
  camera.aspect = r.width / r.height; camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe(box);
addEventListener('orientationchange', () => setTimeout(() => { resize(); setView(view); }, 300));
resize(); setView(view);

// ------------------------------------------------------------------ live samples: SSE, played back with a small delay
const DELAY = 0.11;
const buf = [];                 // { t (duck clock), j, p, r }
let offMin = null;              // local clock − duck clock, the fastest path seen (jitter only ever adds delay)
let live = { src: null, paused: false, cmd: [0, 0, 0, 0, 0, 0, 0], ant: null, follow: false, t: 0 };
let es = null, lastMsg = 0;
function openStream() {
  if (es) return;
  es = new EventSource('/api/twin/stream');
  es.onmessage = (ev) => {
    let s; try { s = JSON.parse(ev.data); } catch { return; }
    const nowS = performance.now() / 1000; lastMsg = nowS;
    const off = nowS - s.t;
    offMin = offMin == null || off < offMin ? off : offMin + 0.0005;   // creep up slowly to follow clock drift
    if (s.src !== live.src) { buf.length = 0; if (s.src === 'walk' && live.src !== 'walk') resetOdo(); }
    live = { ...s, rx: nowS };
    if (s.src && s.j) {
      if (!buf.length || s.t > buf[buf.length - 1].t) buf.push({ t: s.t, j: s.j, p: s.p, r: s.r });
      while (buf.length > 90) buf.shift();
    }
  };
  es.onerror = () => {};  // the browser reconnects by itself (retry: 1 s)
}
function closeStream() { if (es) { es.close(); es = null; } }
function resetOdo() { odo.stance = null; }
const sampleAt = (rt) => {
  if (!buf.length) return null;
  if (rt <= buf[0].t) return buf[0];
  for (let i = buf.length - 1; i > 0; i--) {
    const a = buf[i - 1], b = buf[i];
    if (rt >= a.t && rt <= b.t) {
      const k = (rt - a.t) / Math.max(1e-6, b.t - a.t), j = {};
      for (const n in b.j) j[n] = a.j[n] == null ? b.j[n] : lerp(a.j[n], b.j[n], k);
      return { j, p: a.p == null ? b.p : lerp(a.p, b.p ?? a.p, k), r: a.r == null ? b.r : lerp(a.r, b.r ?? a.r, k) };
    }
  }
  return buf[buf.length - 1];
};

// LEDs: the model's strip glows in the real strip's colour while it is on
const led = { on: false, color: new THREE.Color(0), t: 0 };
async function pollLed() {
  try {
    const s = await (await fetch('/led/api/settings', { cache: 'no-store' })).json();
    led.on = !!s.on && (s.brightness ?? 1) > 0.02; led.color.set(s.color || '#000000'); led.anim = s.animation; led.b = s.brightness ?? 1;
  } catch { led.on = false; }
}
setInterval(() => { if (!document.hidden) pollLed(); }, 3000); pollLed();
const hsl = { h: 0, s: 0, l: 0 };
function glowLeds(now) {
  if (!ledMats.length) return;
  let c = led.color, k = led.on ? 0.6 + 1.6 * led.b : 0;
  if (led.on && /rainbow/.test(led.anim || '')) { c = new THREE.Color().setHSL((now / 4000) % 1, 0.85, 0.55); }
  else if (led.on && /breathe/.test(led.anim || '')) k *= 0.45 + 0.55 * (0.5 + 0.5 * Math.sin(now / 600));
  for (const m of ledMats) { m.emissive.copy(c); m.emissiveIntensity = k; }
  c.getHSL(hsl);
}

// antennas: the commanded position, plus a lively wiggle for the moods (the walk animates them on the duck)
function antennaTarget(now) {
  const a = live.ant; if (!a) return [0, 0];
  let [l, r, mode, play] = a; l = +l || 0; r = +r || 0;
  const t = now / 1000;
  if (play) { const w = Math.sin(t * 9) * 0.5; return [w, -w]; }
  const wig = { happy: [0.25, 3.2], party: [0.5, 6], curious: [0.18, 1.4], alert: [0.08, 7], calm: [0.06, 0.8],
    sleepy: [0.05, 0.5], shy: [0.1, 1.1], grumpy: [0.12, 4], cycle: [0.2, 1.8] }[mode];
  if (wig) {
    const base = { sleepy: -0.6, shy: -0.35, grumpy: -0.2, alert: 0.25 }[mode] ?? 0;
    return [base + wig[0] * Math.sin(t * wig[1]), base + wig[0] * Math.sin(t * wig[1] + 1.3)];
  }
  return [l * 0.7, r * 0.7];
}

// ------------------------------------------------------------------ the ball
// 3D ball mode: the left stick rolls a ball around the floor (relative to the view: up = away from you). Its bearing,
// height and apparent size from the duck go to the follower exactly like a camera detection, so the duck chases it:
// the real duck while walking, the 3D one (previewing the policy's gait) while the legs are limp.
// Camera mode: the ball the phone's camera sees is placed where it must be (bearing + apparent size).
const BALL_R = 0.033, BALL_D = BALL_R * 2, EYE_H = 0.24;
const ballTex = (() => {
  const c = document.createElement('canvas'); c.width = 256; c.height = 128; const g = c.getContext('2d');
  g.fillStyle = '#ff8a2a'; g.fillRect(0, 0, 256, 128);
  g.strokeStyle = '#FAF5EF'; g.lineWidth = 9;
  for (const off of [0, 128]) { g.beginPath(); for (let x = 0; x <= 128; x += 4) g.lineTo(off + x, 64 + Math.sin((x / 128) * Math.PI * 2) * 34); g.stroke(); }
  const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; return t;
})();
const ball = new THREE.Mesh(new THREE.SphereGeometry(BALL_R, 40, 24), new THREE.MeshStandardMaterial({ map: ballTex, roughness: 0.55 }));
ball.castShadow = true; ball.visible = false; scene.add(ball);
const camBall = new THREE.Mesh(new THREE.SphereGeometry(BALL_R, 32, 20),
  new THREE.MeshStandardMaterial({ color: 0x024943, transparent: true, opacity: 0.55, roughness: 0.4 }));
camBall.visible = false; scene.add(camBall);
const ballRing = new THREE.Mesh(new THREE.RingGeometry(BALL_R * 1.5, BALL_R * 1.9, 40).rotateX(-Math.PI / 2),
  new THREE.MeshBasicMaterial({ color: 0xa94138, transparent: true, opacity: 0, depthWrite: false }));
ballRing.position.y = 0.0016; scene.add(ballRing);
const tether = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
  new THREE.LineDashedMaterial({ color: 0xa94138, dashSize: 0.025, gapSize: 0.02, transparent: true, opacity: 0.7 }));
tether.visible = false; scene.add(tether);
const B = { vel: new THREE.Vector3(), lastPost: 0, posting: false, placed: false };
const _f = new THREE.Vector3(), _r = new THREE.Vector3(), _up = new THREE.Vector3(0, 1, 0), _ax = new THREE.Vector3();
const duckFwd = () => new THREE.Vector3(Math.sin(duck.rotation.y), 0, Math.cos(duck.rotation.y));
const duckLeft = () => new THREE.Vector3(Math.cos(duck.rotation.y), 0, -Math.sin(duck.rotation.y));
function ballFront(dist = 0.6) {
  ball.position.copy(duck.position).addScaledVector(duckFwd(), dist).setY(BALL_R); B.vel.set(0, 0, 0); B.placed = true;
}
// what a camera on the duck's body would measure: bearing (+ right), elevation (+ up), size (fraction of the frame width)
function ballSeen() {
  const d = ball.position.clone().sub(duck.position).setY(0);
  const z = d.dot(duckFwd()), x = d.dot(duckLeft()), dist = Math.max(0.03, Math.hypot(x, z));
  const fov = (window.ODC?.fov?.() || 66) * RAD;
  return { bx: Math.atan2(-x, z) / RAD, by: Math.atan2(BALL_R - EYE_H, dist) / RAD, size: Math.min(1, BALL_D / (dist * 2 * Math.tan(fov / 2))), dist };
}
function tickBall(dt, now) {
  const O = window.ODC || {};
  if (O.ballMode) {
    if (!B.placed) ballFront();
    ball.visible = true; camBall.visible = false;
    // the stick pushes the ball, relative to the view
    const s = O.ballStick || { x: 0, y: 0 };
    _f.copy(controls.target).sub(camera.position).setY(0).normalize();
    _r.crossVectors(_f, _up);
    const want = _r.clone().multiplyScalar(s.x).addScaledVector(_f, -s.y).multiplyScalar(0.75);
    if (want.lengthSq() > 1e-4) B.vel.lerp(want, 1 - Math.exp(-dt * 8));
    else B.vel.multiplyScalar(Math.exp(-dt * 2.2));                // rolls to a stop
    // the duck's feet push it out of the way
    const d = ball.position.clone().sub(duck.position).setY(0), dl = d.length(), minD = 0.1;
    if (dl < minD) { d.normalize(); ball.position.addScaledVector(d, minD - dl); B.vel.addScaledVector(d, 0.25); }
    ball.position.addScaledVector(B.vel, dt); ball.position.y = BALL_R;
    const v = B.vel.length();
    if (v > 1e-4) { _ax.crossVectors(_up, B.vel).normalize(); ball.rotateOnWorldAxis(_ax, (v * dt) / BALL_R); }
    // report it to the follower, like a camera detection (10 Hz)
    if (now - B.lastPost > 100 && !B.posting) {
      B.lastPost = now; B.posting = true;
      const m = ballSeen();
      fetch('/api/ball', { method: 'POST', headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ seen: true, bx: m.bx, by: m.by, size: m.size, frame: 'body', src: '3d' }) })
        .catch(() => {}).finally(() => (B.posting = false));
    }
  } else {
    ball.visible = false; B.placed = false;
    // the ball the phone camera sees, placed from its bearing and apparent size
    const cb = O.camBall?.();
    if (cb && cb.seen && cb.size > 0.005) {
      const fov = (O.fov?.() || 66) * RAD;
      const dist = clamp(BALL_D / (cb.size * 2 * Math.tan(fov / 2)), 0.08, 4);
      const brg = (cb.bx - (O.mount?.() === 'head' ? pose.head_yaw / RAD : 0)) * RAD;   // head mount: the camera turns with the head
      const want = duck.position.clone().addScaledVector(duckFwd(), dist * Math.cos(brg)).addScaledVector(duckLeft(), -dist * Math.sin(brg)).setY(BALL_R);
      if (!camBall.visible) camBall.position.copy(want); else camBall.position.lerp(want, 1 - Math.exp(-dt * 8));
      camBall.visible = true;
    } else camBall.visible = false;
  }
  // a pulsing ring under the ball and a dashed line to it while the duck follows
  const shown = ball.visible ? ball : camBall.visible ? camBall : null;
  const following = !!live.follow && !!shown;
  ballRing.position.x = shown ? shown.position.x : 0; ballRing.position.z = shown ? shown.position.z : 0;
  ballRing.material.opacity = following ? 0.45 + 0.25 * Math.sin(now / 220) : shown ? 0.2 : 0;
  tether.visible = following;
  if (following) {
    const a = tether.geometry.attributes.position;
    a.setXYZ(0, duck.position.x, 0.004, duck.position.z); a.setXYZ(1, shown.position.x, 0.004, shown.position.z);
    a.needsUpdate = true; tether.computeLineDistances();
  }
}

// ------------------------------------------------------------------ badge + readouts
const badge = $('#twinBadge');
function setBadge(text, cls) { if (badge.textContent !== text) badge.textContent = text; const c = 'badge ' + cls; if (badge.className !== c) badge.className = c; }

// ------------------------------------------------------------------ render loop
let last = performance.now(), tiltP = 0, tiltR = 0;
const visible = () => !document.hidden;
function frame(now) {
  requestAnimationFrame(frame);
  if (!visible()) { closeStream(); last = now; return; }
  openStream();
  const dt = Math.min(0.1, (now - last) / 1000); last = now;
  const nowS = now / 1000;
  const stale = nowS - lastMsg > 2.5;
  const src = stale ? null : live.src;
  const k = 1 - Math.exp(-dt * 18);
  // following the 3D ball with the legs limp: the 3D duck walks what the follower on the duck commands
  const simFollow = !src && !!window.ODC?.ballMode && !!live.follow;
  const cmdNow = live.cmd || [0, 0, 0, 0, 0, 0, 0];
  const drive = simFollow ? { vx: cmdNow[0], vy: cmdNow[1], wz: cmdNow[2], lb: false } : window.ODC?.drive || { vx: 0, vy: 0, wz: 0 };
  const sticks = Math.abs(drive.vx) + Math.abs(drive.vy) + Math.abs(drive.wz) > 1e-4;

  // preview: idle duck + sticks pushed -> walk the policy's own gait for that command
  if (!src && (sticks || simFollow)) preview.idleT = nowS;
  const pv = !src && gaitRef.ready && nowS - preview.idleT < 1.2;
  let walking = false, contacts = null, yaw = null, p = 0, r = 0;
  if (pv) {
    const g = gaitRef, rate = drive.lb ? 1.3 : 1;
    preview.phase = (preview.phase + (dt * g.fps * rate) / g.steps) % 1;
    const ref = sampleGait(drive.vx, drive.vy, drive.wz, preview.phase);
    const hd = simFollow ? { neck_pitch: cmdNow[3], head_pitch: cmdNow[4], head_yaw: cmdNow[5], head_roll: cmdNow[6] } : window.ODC?.head || {};
    GAIT_ORDER.forEach((n, i) => { if (!n.endsWith('antenna')) pose[n] = lerp(pose[n], ref[i] + (hd[n] || 0), Math.min(1, k * 2)); });
    yaw = duck.rotation.y + clamp(drive.wz, g.dthetas[0], g.dthetas[g.dthetas.length - 1]) * rate * dt;
    contacts = [ref[16] > 0.5, ref[17] > 0.5]; walking = true;
    setBadge(simFollow ? '◌ preview · chasing the ball' : '◌ preview · policy gait', 'ghost');
  } else if (src) {
    const s = sampleAt(nowS - offMin - DELAY);
    if (s) {
      for (const n of JOINTS) if (s.j[n] != null) pose[n] = lerp(pose[n], s.j[n], Math.min(1, k * 2.2));
      p = s.p ?? 0; r = s.r ?? 0;
    }
    walking = src === 'walk' && !live.paused;
    setBadge(src === 'walk' ? (live.paused ? '❚❚ frozen' : live.follow ? '● walking · following' : '● live · walking') : '● live · standing',
      src === 'walk' && live.paused ? 'act' : 'live');
  } else {
    for (const n of JOINTS) pose[n] = lerp(pose[n], INIT[n], k * 0.5);
    setBadge(stale && lastMsg ? '○ no data from the duck' : '○ legs limp · home pose', '');
  }
  const at = antennaTarget(now);
  pose.left_antenna = lerp(pose.left_antenna, at[0], Math.min(1, k * 1.5));
  pose.right_antenna = lerp(pose.right_antenna, at[1], Math.min(1, k * 1.5));

  // body tilt: pitch + nose down, roll + right side down (as the walk sees it, level zero applied)
  tiltP = lerp(tiltP, clamp(p, -45, 45), Math.min(1, k * 0.8)); tiltR = lerp(tiltR, clamp(r, -45, 45), Math.min(1, k * 0.8));
  duck.rotation.set(tiltP * RAD, duck.rotation.y, tiltR * RAD, 'YXZ');
  duck.position.y = 0;
  applyPose(walking, contacts, yaw);
  glowLeds(now);
  tickBall(dt, now);

  // the command arrow, the glow ring, fading footprints
  const cmd = src === 'walk' ? live.cmd : pv ? [drive.vx, drive.vy, drive.wz] : [0, 0, 0];
  const mag = Math.hypot(cmd[0] / 0.15, cmd[1] / 0.2, cmd[2] / 2);
  arrow.visible = mag > 0.05;
  if (arrow.visible) {
    const dir = new THREE.Vector3(cmd[1], 0, cmd[0]);
    if (dir.lengthSq() < 1e-6) dir.set(0, 0, 1);
    dir.applyAxisAngle(new THREE.Vector3(0, 1, 0), duck.rotation.y).normalize();
    arrow.position.set(duck.position.x, 0.01, duck.position.z);
    arrow.setDirection(dir); arrow.setLength(0.1 + 0.22 * clamp(mag, 0, 1.4), 0.05, 0.03);
  }
  ring.position.x = duck.position.x; ring.position.z = duck.position.z;
  ring.material.color.set(src === 'walk' && live.paused ? 0xa94138 : 0x024943);
  ring.material.opacity = lerp(ring.material.opacity, src ? 0.35 + 0.15 * Math.sin(now / 300) : pv ? 0.15 : 0, k);
  for (const m of trail.children) m.material.opacity = 0.55 * clamp(1 - (now - m.userData.born) / 30000, 0.12, 1);

  // camera: slide with the duck; chase view swings behind it unless the person is orbiting
  ground.position.set(Math.round(duck.position.x / 0.25) * 0.25, 0, Math.round(duck.position.z / 0.25) * 0.25);
  key.position.set(duck.position.x - 0.9, 1.8, duck.position.z + 1.2); key.target.position.set(duck.position.x, 0, duck.position.z);
  const c = duck.position;
  const mx = (c.x - controls.target.x) * k, mz = (c.z - controls.target.z) * k;
  controls.target.x += mx; controls.target.z += mz; camera.position.x += mx; camera.position.z += mz;
  if (view === 'chase' && now - userOrbit > 4000) {
    const want = chaseOffset().add(new THREE.Vector3(c.x, 0, c.z));
    camera.position.lerp(want, 1 - Math.exp(-dt * 1.6));
  }
  controls.update();
  renderer.render(scene, camera);
}
requestAnimationFrame(frame);
window.odcTwin = { duck, odo, pose, buf, camera, controls, ball, ballFront, ballSeen, get live() { return live; }, get model() { return model; } };   // for checking from the console
