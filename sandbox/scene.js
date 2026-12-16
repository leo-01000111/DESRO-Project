// three.js scene + robot meshes. All robot meshes live in `group` (robot frame: mm, Z up, origin at
// base centre); group.rotation.x = -90 deg maps robot Z to three.js Y-up. Mesh transforms are
// therefore written directly in robot coordinates.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { legFrame } from './kinematics.js';

const COL = { grey: 0x9aa1ab, dark: 0x5a6068, joint: 0x2f343b, accent: 0xff8a1f, red: 0xd32f2f, path: 0x1565c0 };
const mat = (c) => new THREE.MeshStandardMaterial({ color: c, roughness: 0.6, metalness: 0.15 });
export const MATS = { grey: mat(COL.grey), dark: mat(COL.dark), joint: mat(COL.joint), accent: mat(COL.accent), red: mat(COL.red) };

// Unit geometries, scaled per frame. Cylinder: radius 1, height 1, axis along local Y.
const GEO_CYL = new THREE.CylinderGeometry(1, 1, 1, 24);
const GEO_BOX = new THREE.BoxGeometry(1, 1, 1);
const GEO_SPH = new THREE.SphereGeometry(1, 16, 12);

const _up = new THREE.Vector3(0, 1, 0);
const _a = new THREE.Vector3(), _b = new THREE.Vector3(), _d = new THREE.Vector3();

/** Stretch a unit cylinder between robot-frame points p0 and p1 (arrays, mm) with radius (mm). */
export function placeCyl(mesh, p0, p1, radius) {
  _a.set(p0[0], p0[1], p0[2]);
  _b.set(p1[0], p1[1], p1[2]);
  _d.subVectors(_b, _a);
  const len = _d.length();
  if (len < 1e-6) { mesh.visible = false; return; }
  mesh.visible = true;
  mesh.position.addVectors(_a, _b).multiplyScalar(0.5);
  mesh.quaternion.setFromUnitVectors(_up, _d.divideScalar(len));
  mesh.scale.set(radius, len, radius);
}

const addMesh = (parent, geo, material) => {
  const m = new THREE.Mesh(geo, material);
  parent.add(m);
  return m;
};

export function createScene(container) {
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  container.appendChild(renderer.domElement);

  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0xeef1f5);
  scene.add(new THREE.HemisphereLight(0xffffff, 0x8890a0, 1.1));
  const sun = new THREE.DirectionalLight(0xffffff, 1.6);
  sun.position.set(800, 1500, 1000);
  scene.add(sun);

  // Camera: frame the whole robot, base (z = 0) to floor (z = -1100); robot z -> three.js y.
  const target = new THREE.Vector3(0, -480, 0);
  const camera = new THREE.PerspectiveCamera(40, 1, 1, 20000);
  camera.position.set(1700, 0, 2100); // ~2800 mm away, oblique, slightly above the target
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.target.copy(target);
  // Left button is reserved for dragging the platform (see main.js for Ctrl/Cmd + left = orbit).
  controls.mouseButtons = { LEFT: null, MIDDLE: THREE.MOUSE.ROTATE, RIGHT: THREE.MOUSE.PAN };
  controls.enableDamping = false;
  controls.update();

  // Floor grid at robot z = -1100 (three.js y = -1100); GridHelper lies in the XZ plane already.
  const grid = new THREE.GridHelper(3000, 30, 0x8a93a3, 0xc5ccd8);
  grid.position.y = -1100;
  scene.add(grid);

  const group = new THREE.Group();
  group.rotation.x = -Math.PI / 2;
  scene.add(group);
  group.add(new THREE.AxesHelper(150));

  const robot = buildRobot(group);

  // Test-cycle polyline (robot frame).
  const pathLine = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: COL.path }));
  pathLine.visible = false;
  pathLine.frustumCulled = false;
  group.add(pathLine);
  function setPath(wps) {
    if (!wps) { pathLine.visible = false; return; }
    pathLine.geometry.setFromPoints(wps.map((w) => new THREE.Vector3(w.x, w.y, w.z)));
    pathLine.visible = true;
  }

  function resize() {
    const w = container.clientWidth, h = container.clientHeight;
    renderer.setSize(w, h, false);
    camera.aspect = w / Math.max(h, 1);
    camera.updateProjectionMatrix();
  }
  window.addEventListener('resize', resize);
  resize();

  return {
    renderer, scene, camera, controls, group, robot, setPath, resize,
    pickables: robot.pickables,
    render: () => renderer.render(scene, camera),
  };
}

function buildRobot(group) {
  // Fixed base plate: axis along robot Z (cylinder Y axis rotated to Z).
  const base = addMesh(group, GEO_CYL, MATS.dark);
  base.rotation.x = Math.PI / 2;
  base.position.z = 30; // plate centre; thickness 20 mm

  const legs = [0, 1, 2, 3].map(() => ({
    housing: addMesh(group, GEO_CYL, MATS.dark),
    arm: addMesh(group, GEO_CYL, MATS.grey),
    railP: addMesh(group, GEO_CYL, MATS.grey), // forearm rail at +w/2 along u
    railM: addMesh(group, GEO_CYL, MATS.grey), // rail at -w/2
    rungE: addMesh(group, GEO_CYL, MATS.grey), // rung at the elbow
    rungP: addMesh(group, GEO_CYL, MATS.grey), // rung at the platform
    joints: [0, 1, 2, 3].map(() => addMesh(group, GEO_SPH, MATS.joint)),
    direct: addMesh(group, GEO_CYL, MATS.red), // only shown when the leg is out of reach
  }));

  const halfA = addMesh(group, GEO_BOX, MATS.accent);
  const halfB = addMesh(group, GEO_BOX, MATS.accent);

  // End effector: rotates with phi about the vertical axis through p.
  const ee = new THREE.Group();
  group.add(ee);
  const pinion = addMesh(ee, GEO_CYL, MATS.dark);
  pinion.rotation.x = Math.PI / 2;
  const tool = addMesh(ee, GEO_CYL, MATS.joint);
  tool.rotation.x = Math.PI / 2;
  tool.scale.set(6, 80, 6);
  tool.position.z = -40; // 80 mm long, hanging down from p
  const marker = addMesh(ee, GEO_BOX, MATS.red);
  marker.scale.set(40, 8, 8); // sticks out along +x only, so the turn is visible
  marker.position.set(20, 0, -74);

  const pickables = [halfA, halfB, pinion, tool, marker];

  function update(sol, P, X) {
    base.scale.set(P.R + 80, 20, P.R + 80);

    sol.legs.forEach((leg, i) => {
      const L = legs[i];
      const { u } = legFrame(i);
      const m = leg.ok ? MATS.grey : MATS.red;
      const half = P.w / 2;
      // Actuator housing: short cylinder along u, centred on the base joint.
      placeCyl(L.housing, [leg.base[0] - 30 * u[0], leg.base[1] - 30 * u[1], leg.base[2]],
                          [leg.base[0] + 30 * u[0], leg.base[1] + 30 * u[1], leg.base[2]], 28);
      const at = leg.attach;
      const reachable = !!leg.elbow;
      [L.arm, L.railP, L.railM, L.rungE, L.rungP, ...L.joints].forEach((o) => { o.visible = reachable; });
      L.direct.visible = !reachable;
      if (!reachable) {
        // Out of reach: no valid elbow, show a red straight line from base to platform instead.
        placeCyl(L.direct, leg.base, at, 4);
        return;
      }
      const el = leg.elbow;
      const off = (p, s) => [p[0] + s * half * u[0], p[1] + s * half * u[1], p[2] + s * half * u[2]];
      [L.arm, L.railP, L.railM, L.rungE, L.rungP].forEach((o) => { o.material = m; });
      placeCyl(L.arm, leg.base, el, 10);
      placeCyl(L.railP, off(el, +1), off(at, +1), 5);
      placeCyl(L.railM, off(el, -1), off(at, -1), 5);
      placeCyl(L.rungE, off(el, -1), off(el, +1), 5);
      placeCyl(L.rungP, off(at, -1), off(at, +1), 5);
      // Universal joints at the four corners of the parallelogram.
      [off(el, +1), off(el, -1), off(at, +1), off(at, -1)].forEach((p, k) => {
        L.joints[k].position.set(p[0], p[1], p[2]);
        L.joints[k].scale.setScalar(8);
      });
    });

    const { cA, cB, p } = sol.plat;
    halfA.position.set(cA[0], cA[1] + P.b, cA[2]);
    halfA.scale.set(2 * P.a, 20, 15);
    halfB.position.set(cB[0], cB[1] - P.b, cB[2]);
    halfB.scale.set(2 * P.a, 20, 15);

    ee.position.set(p[0], p[1], p[2]);
    ee.rotation.z = X.phi;
    pinion.scale.set(P.r, 22, P.r);
  }

  return { update, pickables };
}
