// URDF loader for the duck (adapted from Orion's robot.js): builds a three.js kinematic tree from
// robot/open_duck_lamp.urdf and its STL meshes, with the colours the URDF gives each part.
// URDF is Z-up; the caller rotates the returned root into the three.js scene.
import * as THREE from 'three';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { mergeVertices, toCreasedNormals } from 'three/addons/utils/BufferGeometryUtils.js';

const num = (s, d = [0, 0, 0]) => (s ? s.trim().split(/\s+/).map(Number) : d);

export async function parseURDF(url) {
  const r = await fetch(url);
  if (!r.ok) throw new Error(`${url}: ${r.status}`);
  const xml = new DOMParser().parseFromString(await r.text(), 'text/xml');
  const named = {};
  for (const m of xml.querySelectorAll('robot > material')) named[m.getAttribute('name')] = num(m.querySelector('color')?.getAttribute('rgba'), null);
  const links = {};
  for (const l of xml.querySelectorAll('robot > link')) {
    const visuals = [];
    for (const v of l.querySelectorAll(':scope > visual')) {
      const o = v.querySelector('origin');
      const m = v.querySelector('geometry > mesh');
      if (!m) continue;
      const mat = v.querySelector('material');
      visuals.push({
        file: m.getAttribute('filename').replace(/^(\.\.\/)+/, ''),
        xyz: num(o?.getAttribute('xyz')),
        rpy: num(o?.getAttribute('rpy')),
        rgba: num(mat?.querySelector('color')?.getAttribute('rgba'), null) || named[mat?.getAttribute('name')] || null,
      });
    }
    links[l.getAttribute('name')] = { name: l.getAttribute('name'), visuals };
  }
  const joints = [];
  for (const j of xml.querySelectorAll('robot > joint')) {
    const o = j.querySelector('origin');
    const lim = j.querySelector('limit');
    joints.push({
      name: j.getAttribute('name'),
      type: j.getAttribute('type'),
      parent: j.querySelector('parent').getAttribute('link'),
      child: j.querySelector('child').getAttribute('link'),
      xyz: num(o?.getAttribute('xyz')),
      rpy: num(o?.getAttribute('rpy')),
      axis: num(j.querySelector('axis')?.getAttribute('xyz'), [1, 0, 0]),
      lower: lim ? +lim.getAttribute('lower') : 0,
      upper: lim ? +lim.getAttribute('upper') : 0,
    });
  }
  const childOf = new Set(joints.map((j) => j.child));
  const root = Object.keys(links).find((n) => !childOf.has(n));
  return { links, joints, root };
}

// URDF rpy = fixed-axis roll/pitch/yaw = intrinsic ZYX
const setOrigin = (obj, xyz, rpy) => {
  obj.position.set(...xyz);
  obj.quaternion.setFromEuler(new THREE.Euler(rpy[0], rpy[1], rpy[2], 'ZYX'));
};

// the meshes are simplified, so smooth the curved shells but keep hard edges (creases above 40°)
const geomCache = new Map();
function loadGeometry(url) {
  if (!geomCache.has(url)) {
    geomCache.set(url, new Promise((res) => {
      new STLLoader().load(url, (g) => {
        g.deleteAttribute('normal');
        res(toCreasedNormals(mergeVertices(g, 1e-6), THREE.MathUtils.degToRad(40)));
      }, undefined, () => res(null));
    }));
  }
  return geomCache.get(url);
}

/**
 * materialFor(file, rgba) -> THREE.Material (or null to skip that visual).
 * Returns { root, joints, links, visualCount, ready, set(angles), get() }.
 */
export function buildRobot(desc, base, materialFor, onMeshProgress) {
  const linkObjs = {};
  const jointObjs = {};
  const pending = [];
  for (const [name, l] of Object.entries(desc.links)) {
    const obj = new THREE.Group();
    obj.name = name;
    linkObjs[name] = obj;
    for (const v of l.visuals) {
      const mat = materialFor(v.file, v.rgba);
      if (!mat) continue;
      const holder = new THREE.Group();
      setOrigin(holder, v.xyz, v.rpy);
      obj.add(holder);
      pending.push(loadGeometry(base + v.file).then((g) => {
        if (g) {
          const mesh = new THREE.Mesh(g, mat);
          mesh.castShadow = true;
          mesh.receiveShadow = true;
          mesh.userData.file = v.file;
          holder.add(mesh);
        }
        onMeshProgress?.();
      }));
    }
  }
  for (const j of desc.joints) {
    const origin = new THREE.Group();
    origin.name = j.name + '_origin';
    setOrigin(origin, j.xyz, j.rpy);
    const rot = new THREE.Group();
    rot.name = j.name;
    origin.add(rot);
    rot.add(linkObjs[j.child]);
    linkObjs[j.parent].add(origin);
    if (j.type !== 'fixed') {
      jointObjs[j.name] = { rot, axis: new THREE.Vector3(...j.axis).normalize(), lower: j.lower, upper: j.upper, angle: 0 };
    }
  }
  const root = new THREE.Group();
  root.add(linkObjs[desc.root]);
  return {
    root, joints: jointObjs, links: linkObjs, visualCount: pending.length, ready: Promise.all(pending),
    set(angles) {
      for (const [n, a] of Object.entries(angles)) {
        const j = jointObjs[n];
        if (!j || a == null || !Number.isFinite(a)) continue;
        j.angle = a;
        j.rot.quaternion.setFromAxisAngle(j.axis, a);
      }
    },
  };
}
