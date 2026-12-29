// 3D viewer for the calibration wizard: the duck model from MuJoCo (static/model/duck.json
// + duck.bin) rendered with three.js. Frame = MuJoCo's: x forward, y left, z up, metres.
//   solid duck  = the real robot (live joint angles from the wizard)
//   orange ghost = what to expect (an animation)
//   bright arrow = the direction a joint is about to move
// Colours follow the page: black scene, white duck, orange for everything "expected".
import * as THREE from 'three';
import { OrbitControls } from './vendor/OrbitControls.js';

const mjq = q => new THREE.Quaternion(q[1], q[2], q[3], q[0]);   // MuJoCo (w,x,y,z) -> three (x,y,z,w)
const V = (x, y, z) => new THREE.Vector3(x, y, z);
const RAD = Math.PI / 180;

const PRESETS = {   // camera directions from the look-at point; the duck faces +x, so -x is behind it
  behind: [-1.0, 0.0, 0.24],
  left:   [-0.72, 0.72, 0.22],   // behind-left: the duck's left leg is the near one
  right:  [-0.72, -0.72, 0.22],
  above:  [-0.62, 0.0, 0.95],    // behind and above, for the hip yaws
  side:   [0.02, 1.0, 0.16],     // the duck's left side, for pitch angles
};
const DIST = 0.98;                                   // camera distance for the whole duck
const FOCUS = { hip_yaw: 0.8, hip_roll: 0.8, hip_pitch: 0.76, knee: 0.7, ankle: 0.66 };   // closer, on one joint
const ARROW_RADIUS = { hip_yaw: 0.055, hip_roll: 0.05, hip_pitch: 0.05, knee: 0.042, ankle: 0.036 };

export class DuckViewer {
  constructor(el) {
    this.el = el;
    this.ready = false;
    this.error = null;
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x050506);
    this.scene.fog = new THREE.Fog(0x050506, 1.7, 3.3);
    this.camera = new THREE.PerspectiveCamera(36, 4 / 3, 0.02, 20);
    this.camera.up.set(0, 0, 1);
    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.domElement.className = 'gl';
    el.appendChild(this.renderer.domElement);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.09;
    this.controls.minDistance = 0.3;
    this.controls.maxDistance = 2.4;
    this.controls.maxPolarAngle = Math.PI * 0.55;
    this.controls.autoRotateSpeed = 0.7;
    this.controls.target.set(-0.01, 0, 0.18);
    this.camera.position.set(-0.82, 0, 0.36);

    this.scene.add(new THREE.HemisphereLight(0xffffff, 0x1c1c20, 1.05));
    const key = new THREE.DirectionalLight(0xffffff, 1.7);
    key.position.set(-0.7, 0.6, 1.4);
    this.scene.add(key);
    const fill = new THREE.DirectionalLight(0xffe6d0, 0.55);
    fill.position.set(0.8, -0.8, 0.6);
    this.scene.add(fill);

    const grid = new THREE.GridHelper(3, 60, 0x37373d, 0x1c1c20);
    grid.rotation.x = Math.PI / 2;
    this.scene.add(grid);
    const floor = new THREE.Mesh(new THREE.CircleGeometry(1.6, 64),
      new THREE.MeshStandardMaterial({ color: 0x0b0b0d, roughness: 1 }));
    floor.position.z = -0.0015;
    this.scene.add(floor);

    this.stand = new THREE.Mesh(new THREE.BoxGeometry(0.10, 0.048, 0.27),
      new THREE.MeshStandardMaterial({ color: 0x3d3d44, roughness: 0.85 }));
    this.stand.position.set(-0.012, 0, 0.135);
    this.scene.add(this.stand);

    this.root = new THREE.Group();          // the real duck
    this.ghostRoot = new THREE.Group();     // the expectation
    this.ghostRoot.visible = false;
    this.scene.add(this.root, this.ghostRoot);

    // The ghost is pushed a hair behind in depth: where it lies exactly on the solid duck it is hidden,
    // so the duck keeps its own colours and only the part that differs shows as an orange shape.
    this.ghostMat = new THREE.MeshStandardMaterial({ color: 0xff7a1a, emissive: 0xff6a00, emissiveIntensity: 0.7,
      transparent: true, opacity: 0.5, depthWrite: false, flatShading: true,
      polygonOffset: true, polygonOffsetFactor: 1.5, polygonOffsetUnits: 6 });
    this.arrowMat = new THREE.MeshStandardMaterial({ color: 0xfff1e0, emissive: 0xff7a1a, emissiveIntensity: 0.55,
      depthTest: false, depthWrite: false, transparent: true });
    // Part outlines. Lines get no polygon offset, so each line material carries its own small depth
    // bias: the duck's own outlines sit a hair in front of their faces, the ghost's a hair behind,
    // so a ghost lying exactly on the duck stays hidden, outlines included.
    const biased = (mat, bias) => {
      mat.onBeforeCompile = sh => {
        sh.vertexShader = sh.vertexShader.replace('#include <project_vertex>',
          '#include <project_vertex>\n  gl_Position.z += ' + bias.toExponential(3) + ' * gl_Position.w;');
      };
      mat.customProgramCacheKey = () => 'zbias' + bias;
      return mat;
    };
    this.edgeMat = biased(new THREE.LineBasicMaterial({ color: 0x08080a, transparent: true, opacity: 0.5 }), -1.2e-4);
    this.edgeHiMat = biased(new THREE.LineBasicMaterial({ color: 0xb04a00 }), -1.2e-4);
    this.ghostEdgeMat = biased(new THREE.LineBasicMaterial({ color: 0xffa25a, transparent: true, opacity: 0.62, depthWrite: false }), 2.5e-4);
    this.hiColor = new THREE.Color(0xff9d4d);
    this.edgeCache = {};
    this.marker = new THREE.Mesh(new THREE.SphereGeometry(0.008, 20, 14),
      new THREE.MeshStandardMaterial({ color: 0xfff1e0, emissive: 0xff7a1a, emissiveIntensity: 0.6,
        depthTest: false, depthWrite: false, transparent: true }));
    this.marker.renderOrder = 21;
    this.marker.visible = false;
    this.scene.add(this.marker);
    this.axisLine = null;

    this.feet = {};
    for (const side of ['left', 'right']) {
      const ring = new THREE.Mesh(new THREE.TorusGeometry(0.034, 0.0045, 10, 40),
        new THREE.MeshStandardMaterial({ color: 0x5c5c64, emissive: 0x000000 }));
      ring.position.z = 0.003;
      ring.visible = false;
      this.scene.add(ring);
      this.feet[side] = ring;
    }
    this.labels = {};
    for (const side of ['left', 'right']) {
      const d = document.createElement('div');
      d.className = 'glabel';
      d.textContent = side.toUpperCase();
      d.style.display = 'none';
      el.appendChild(d);
      this.labels[side] = d;
    }
    this.labelsOn = true;
    this.matCache = {};
    this.highlighted = [];
    this.arrow = null;
    this.motion = null;
    this.camTween = null;
    this.t0 = performance.now();
    this._tick = this._tick.bind(this);
    new ResizeObserver(() => this._resize()).observe(el);
    this._resize();
    requestAnimationFrame(this._tick);
  }

  async load(jsonUrl, binUrl) {
    try {
      const [model, buf] = await Promise.all([
        fetch(jsonUrl).then(r => { if (!r.ok) throw new Error(jsonUrl + ' ' + r.status); return r.json(); }),
        fetch(binUrl).then(r => { if (!r.ok) throw new Error(binUrl + ' ' + r.status); return r.arrayBuffer(); }),
      ]);
      this.model = model;
      const geoms = {};
      for (const [name, m] of Object.entries(model.meshes)) {
        const verts = new Float32Array(buf, m.vert_offset, m.vert_count * 3);
        const faces = new Uint32Array(buf, m.face_offset, m.face_count * 3);
        const g = new THREE.BufferGeometry();
        g.setAttribute('position', new THREE.BufferAttribute(verts, 3));
        g.setIndex(new THREE.BufferAttribute(faces, 1));
        g.computeVertexNormals();
        geoms[name] = g;
      }
      this.solid = this._build(model, geoms, false);
      this.root.add(this.solid.root);
      this.ghost = this._build(model, geoms, true);
      this.ghostRoot.add(this.ghost.root);
      this.home = model.keyframes.home || { base_z: 0.15, joints: {} };
      this.ready = true;
    } catch (e) {
      this.error = e;
      console.error('viewer: model failed to load', e);
    }
    return this.ready;
  }

  _solidMat(rgba) {
    const key = rgba.map(x => Math.round(x * 100)).join(',');
    if (!this.matCache[key]) {
      // the model's yellow and tan parts (feet, antenna holders, hip brackets) are drawn in the page's orange
      const yellow = rgba[0] > 0.9 && rgba[1] > 0.6 && rgba[1] < 0.8 && rgba[2] < 0.1;
      const tan = !yellow && rgba[0] > 0.85 && rgba[1] > 0.45 && rgba[1] < 0.7 && rgba[2] < 0.3;
      const c = yellow ? new THREE.Color(0xff7a1a) : tan ? new THREE.Color(0xd9661a) : new THREE.Color(rgba[0], rgba[1], rgba[2]);
      this.matCache[key] = new THREE.MeshStandardMaterial({ color: c, roughness: 0.62, metalness: 0.04,
        flatShading: true, transparent: rgba[3] < 0.99, opacity: rgba[3] });
    }
    return this.matCache[key];
  }

  _build(model, geoms, ghost) {
    const root = new THREE.Group();
    const nodes = { 0: root }, joints = {}, sites = {}, bodies = {};
    for (const b of model.bodies) {
      const node = new THREE.Group();
      node.name = b.name;
      node.position.fromArray(b.pos);
      node.quaternion.copy(mjq(b.quat));
      nodes[b.parent].add(node);
      let inner = node;
      for (const j of b.joints) {
        const pivot = new THREE.Group();
        pivot.position.fromArray(j.pos);
        const back = new THREE.Group();
        back.position.set(-j.pos[0], -j.pos[1], -j.pos[2]);
        inner.add(pivot);
        pivot.add(back);
        inner = back;
        joints[j.name] = { pivot, axis: V(...j.axis).normalize(), range: j.range, frame: node,
          pos: V(...j.pos), meshes: [], angle: 0 };
      }
      const own = [];
      for (const g of b.geoms) {
        const mesh = new THREE.Mesh(geoms[g.mesh], ghost ? this.ghostMat : this._solidMat(g.rgba));
        mesh.position.fromArray(g.pos);
        mesh.quaternion.copy(mjq(g.quat));
        inner.add(mesh);
        if (!this.edgeCache[g.mesh]) this.edgeCache[g.mesh] = new THREE.EdgesGeometry(geoms[g.mesh], 26);
        const edge = new THREE.LineSegments(this.edgeCache[g.mesh], ghost ? this.ghostEdgeMat : this.edgeMat);
        mesh.add(edge);
        mesh.userData.edge = edge;
        own.push(mesh);
      }
      for (const j of b.joints) joints[j.name].meshes = own;
      for (const s of b.sites) {
        const o = new THREE.Object3D();
        o.position.fromArray(s.pos);
        inner.add(o);
        sites[s.name] = o;
      }
      bodies[b.name] = inner;
      nodes[b.id] = inner;
    }
    return { root, joints, sites, bodies };
  }

  // ---- poses -------------------------------------------------------------------------
  _apply(tree, angles) {
    for (const [name, j] of Object.entries(tree.joints)) {
      const q = (angles && angles[name] != null) ? angles[name] : 0;
      if (q !== j.angle) { j.pivot.quaternion.setFromAxisAngle(j.axis, q); j.angle = q; }
    }
  }
  setPose(angles) { if (this.ready) this._apply(this.solid, angles); }
  setGhost(angles) {
    if (!this.ready) return;
    if (!angles) { this.ghostRoot.visible = false; return; }
    this.ghostRoot.visible = true;
    this._apply(this.ghost, angles);
  }
  setBase(z, tilt) {
    this.root.position.z = z;
    this.ghostRoot.position.z = z;
    const p = tilt && tilt.pitch != null ? tilt.pitch * RAD : 0;
    const r = tilt && tilt.roll != null ? tilt.roll * RAD : 0;
    this.root.rotation.set(r, p, 0, 'XYZ');
  }
  setStand(on) { this.stand.visible = !!on; }
  setLabels(on) { this.labelsOn = !!on; }
  setFeet(contact) {
    for (const side of ['left', 'right']) {
      const ring = this.feet[side];
      if (!contact) { ring.visible = false; continue; }
      ring.visible = true;
      const on = contact[side];
      ring.material.color.set(on ? 0x2fd27a : 0x66666e);
      ring.material.emissive.set(on ? 0x0f6a3a : 0x000000);
    }
  }
  setAutoRotate(on) { this.controls.autoRotate = !!on; }

  // ---- highlight + arrow -----------------------------------------------------------------
  highlight(jointName) {
    for (const m of this.highlighted) { m.material = m.userData.baseMat; if (m.userData.edge) m.userData.edge.material = this.edgeMat; }
    this.highlighted = [];
    if (this.arrow) { this.arrow.parent.remove(this.arrow); this.arrow = null; }
    this.marker.visible = false;
    this.markerJoint = null;
    if (!this.ready || !jointName || !this.solid.joints[jointName]) return;
    const j = this.solid.joints[jointName];
    for (const m of j.meshes) {
      m.userData.baseMat = m.material;
      const hm = m.material.clone();          // the link that is about to move: one light orange, whatever its parts' own colours
      hm.color.copy(this.hiColor);
      hm.emissive = new THREE.Color(0xff6a1a);
      hm.emissiveIntensity = 0.1;
      m.material = hm;
      if (m.userData.edge) m.userData.edge.material = this.edgeHiMat;
      this.highlighted.push(m);
    }
    this.marker.visible = true;
    this.markerJoint = j;
  }

  // Curved arrow around the joint axis: dir=+1 shows the joint's positive rotation.
  setArrow(jointName, dir) {
    if (this.arrow) { this.arrow.parent.remove(this.arrow); this.arrow = null; }
    if (!this.ready || !jointName || !dir || !this.solid.joints[jointName]) return;
    const j = this.solid.joints[jointName];
    const kind = jointName.replace(/^(left|right)_/, '');
    const r = ARROW_RADIUS[kind] || 0.045;
    const qw = j.frame.getWorldQuaternion(new THREE.Quaternion());
    const axisW = j.axis.clone().applyQuaternion(qw);
    const refW = Math.abs(axisW.z) > 0.8 ? V(1, 0, 0) : V(0, 0, -1);
    const uW = refW.sub(axisW.clone().multiplyScalar(refW.dot(axisW))).normalize();
    const u = uW.applyQuaternion(qw.clone().invert()).normalize();
    const v = j.axis.clone().cross(u).normalize();        // +rotation goes from u toward v
    const sweep = 115 * RAD, N = 30, pts = [];
    for (let i = 0; i <= N; i++) {
      const th = dir * sweep * i / N;
      pts.push(j.pos.clone().addScaledVector(u, r * Math.cos(th)).addScaledVector(v, r * Math.sin(th)));
    }
    const tube = new THREE.Mesh(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(pts), 48, 0.0042, 10, false), this.arrowMat);
    const end = pts[N], tangent = end.clone().sub(pts[N - 1]).normalize();
    const cone = new THREE.Mesh(new THREE.ConeGeometry(0.0115, 0.027, 18), this.arrowMat);
    cone.position.copy(end).addScaledVector(tangent, 0.011);
    cone.quaternion.setFromUnitVectors(V(0, 1, 0), tangent);
    // a thin axis line through the joint
    const axisGeom = new THREE.BufferGeometry().setFromPoints([
      j.pos.clone().addScaledVector(j.axis, -0.07), j.pos.clone().addScaledVector(j.axis, 0.07)]);
    const axisLine = new THREE.Line(axisGeom, new THREE.LineDashedMaterial({ color: 0xffc08a, dashSize: 0.006, gapSize: 0.004,
      depthTest: false, depthWrite: false, transparent: true }));
    axisLine.computeLineDistances();
    axisLine.renderOrder = 19;
    tube.renderOrder = 20;
    cone.renderOrder = 20;
    const g = new THREE.Group();
    g.add(tube, cone, axisLine);
    j.frame.add(g);
    this.arrow = g;
  }

  // ---- camera ---------------------------------------------------------------------------
  // Frame the duck from a preset direction; with focusJoint, look closer at that joint.
  setView(name, instant, focusJoint) {
    const dirv = V(...(PRESETS[name] || PRESETS.behind)).normalize();
    let look = V(-0.01, 0, this.root.position.z), dist = DIST;
    const j = focusJoint && this.ready && this.solid.joints[focusJoint];
    if (j) {
      look.lerp(j.pivot.getWorldPosition(new THREE.Vector3()), 0.55);
      dist = DIST * (FOCUS[focusJoint.replace(/^(left|right)_/, '')] || 0.8);
    }
    const pos = look.clone().addScaledVector(dirv, dist);
    if (instant) {
      this.camera.position.copy(pos);
      this.controls.target.copy(look);
      this.camTween = null;
      return;
    }
    this.camTween = { p0: this.camera.position.clone(), p1: pos, t0: this.controls.target.clone(), t1: look,
      start: performance.now(), ms: 750 };
  }
  animate(fn) { this.motion = fn; }

  // ---- loop -----------------------------------------------------------------------------
  _resize() {
    const w = this.el.clientWidth, h = this.el.clientHeight;
    if (!w || !h) return;
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }
  _tick(now) {
    requestAnimationFrame(this._tick);
    const t = (now - this.t0) / 1000;
    if (this.camTween) {
      const c = this.camTween, k = Math.min(1, (now - c.start) / c.ms), e = 0.5 - 0.5 * Math.cos(Math.PI * k);
      this.camera.position.lerpVectors(c.p0, c.p1, e);
      this.controls.target.lerpVectors(c.t0, c.t1, e);
      if (k >= 1) this.camTween = null;
    }
    if (this.motion) { try { this.motion(t); } catch (e) { console.error(e); this.motion = null; } }
    if (this.markerJoint) {
      this.markerJoint.pivot.getWorldPosition(this.marker.position);
      const s = 1 + 0.25 * Math.sin(t * 5);
      this.marker.scale.set(s, s, s);
    }
    this.arrowMat.emissiveIntensity = 0.45 + 0.35 * (0.5 + 0.5 * Math.sin(t * 4));
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
    this._updateLabels();
    this._updateFeet();
  }
  _updateLabels() {
    const w = this.el.clientWidth, h = this.el.clientHeight, pts = {};
    for (const side of ['left', 'right']) {
      const site = this.ready && this.solid.sites[side + '_foot'];
      if (!this.labelsOn || !site) continue;
      const wp = site.getWorldPosition(new THREE.Vector3());
      const far = wp.distanceTo(this.camera.position);
      const p = wp.project(this.camera);
      if (p.z <= 1) pts[side] = { x: (p.x + 1) / 2 * w, y: (1 - p.y) / 2 * h - 36, far };   // above the foot
    }
    // seen from the side both feet overlap: lift the far one's label out of the way
    if (pts.left && pts.right && Math.abs(pts.left.x - pts.right.x) < 72 && Math.abs(pts.left.y - pts.right.y) < 30) {
      const farSide = pts.left.far > pts.right.far ? 'left' : 'right';
      pts[farSide].y -= 30;
    }
    for (const side of ['left', 'right']) {
      const d = this.labels[side], p = pts[side];
      if (!p) { d.style.display = 'none'; continue; }
      d.style.display = 'block';
      d.style.left = p.x + 'px';
      d.style.top = p.y + 'px';
    }
  }
  _updateFeet() {
    if (!this.ready) return;
    for (const side of ['left', 'right']) {
      const ring = this.feet[side];
      if (!ring.visible) continue;
      const p = this.solid.sites[side + '_foot'].getWorldPosition(new THREE.Vector3());
      ring.position.set(p.x, p.y, 0.003);
    }
  }
}

// 0 -> 1 -> 0 motion profile with rests, like the instruction clips (period ~3.6 s)
export function profile(t, opts) {
  const o = Object.assign({ rest: 0.5, move: 0.9, hold: 0.8, back: 0.9, rest2: 0.5 }, opts || {});
  const T = o.rest + o.move + o.hold + o.back + o.rest2;
  let x = t % T;
  const ease = k => 0.5 - 0.5 * Math.cos(Math.PI * Math.min(1, Math.max(0, k)));
  if (x < o.rest) return 0;
  x -= o.rest;
  if (x < o.move) return ease(x / o.move);
  x -= o.move;
  if (x < o.hold) return 1;
  x -= o.hold;
  if (x < o.back) return 1 - ease(x / o.back);
  return 0;
}
