// Sandbox entry point: state, pose validation, mouse/keyboard interaction, animation loop.
// Units: mm and rad in state (X.phi in rad); degrees only in the UI.
import * as THREE from 'three';
import {
  DEFAULT_PARAMS, ik, conditioning, testCycleWaypoints, testCyclePose, analyseTestCycle,
} from './kinematics.js';
import { createScene } from './scene.js';
import { buildUI } from './ui.js';

const STORAGE_KEY = 'parallel-robot-sandbox-v1';
const DEFAULT_POSE = { x: 0, y: 0, z: -750, phi: 0 };
const CYCLE_PERIOD_MS = 500; // one test cycle at 1x speed (brief: 0.5 s)

// ---------------------------------------------------------------- state
let P = { ...DEFAULT_PARAMS };
let X = { ...DEFAULT_POSE };
let zCycle = DEFAULT_POSE.z;   // z of the test-cycle bottom plane (mm)
let showPath = false;
let slow = 1;
let playing = false;
let playT0 = 0;
let prePlayX = null;

try {
  const saved = JSON.parse(localStorage.getItem(STORAGE_KEY) || 'null');
  if (saved) {
    for (const k of Object.keys(DEFAULT_PARAMS)) if (Number.isFinite(saved.P?.[k])) P[k] = saved.P[k];
    for (const k of Object.keys(DEFAULT_POSE)) if (Number.isFinite(saved.X?.[k])) X[k] = saved.X[k];
    if (Number.isFinite(saved.zCycle)) zCycle = saved.zCycle;
  }
} catch { /* corrupt or unavailable storage: use defaults */ }

function save() {
  try { localStorage.setItem(STORAGE_KEY, JSON.stringify({ P, X, zCycle })); } catch { /* ignore */ }
}

// ---------------------------------------------------------------- scene + ui
const view = document.getElementById('view');
const S = createScene(view);
const { camera, controls, group, renderer } = S;
const canvas = renderer.domElement;

const wps = () => testCycleWaypoints(0, 0, zCycle);

/** Human-readable reason why a solution is invalid. */
function reasons(sol) {
  return sol.legs.map((l, i) => {
    if (l.ok) return null;
    if (!Number.isFinite(l.q)) return `leg ${i + 1} out of reach`;
    return `leg ${i + 1} out of range (q = ${(l.q * 180 / Math.PI).toFixed(1)}°, allowed ${P.qMin}…${P.qMax}°)`;
  }).filter(Boolean).join('; ');
}

const ui = buildUI(document.getElementById('panel'), {
  setPose: (partial) => tryPose({ ...X, ...partial }),
  setParam(k, v) {
    P[k] = v;
    refresh();
    scheduleAnalysis();
    const sol = ik(X, P);
    if (!sol.ok) ui.setStatus(`Warning: current pose is invalid with this geometry: ${reasons(sol)}`, 'warn');
    else ui.setStatus('Geometry updated.');
  },
  resetDefaults() {
    P = { ...DEFAULT_PARAMS };
    X = { ...DEFAULT_POSE };
    zCycle = DEFAULT_POSE.z;
    if (playing) stopPlay(false);
    try { localStorage.removeItem(STORAGE_KEY); } catch { /* ignore */ }
    syncAll(true);
    refresh(false);
    updatePath();
    scheduleAnalysis();
    ui.setStatus('Defaults restored.');
  },
  syncAll: () => syncAll(true),
  setShowPath(v) {
    showPath = v;
    if (v) { zCycle = X.z; ui.setZCycle(zCycle); scheduleAnalysis(); save(); }
    updatePath();
  },
  setZCycle(z) { zCycle = z; updatePath(); scheduleAnalysis(); save(); },
  useCurrentZ() { zCycle = X.z; ui.setZCycle(zCycle); updatePath(); scheduleAnalysis(); save(); },
  togglePlay: () => (playing ? stopPlay(true) : startPlay()),
  setSlow(f) { slow = f; },
  copyJSON: async () => {
    const text = exportJSON();
    try { await navigator.clipboard.writeText(text); return true; } catch { /* fall through */ }
    const ta = Object.assign(document.createElement('textarea'), { value: text });
    document.body.append(ta);
    ta.select();
    let ok = false;
    try { ok = document.execCommand('copy'); } catch { /* ignore */ }
    ta.remove();
    return ok;
  },
  downloadJSON() {
    const url = URL.createObjectURL(new Blob([exportJSON()], { type: 'application/json' }));
    const a = Object.assign(document.createElement('a'), { href: url, download: 'robot_params.json' });
    document.body.append(a);
    a.click();
    a.remove();
    URL.revokeObjectURL(url);
  },
});

const exportJSON = () => JSON.stringify({ params: P, pose: X }, null, 2); // phi in rad

function syncAll(force = false) {
  ui.syncPose(X, force);
  ui.syncParams(P, force);
  ui.setZCycle(zCycle);
  ui.setShowPath(showPath);
  ui.setPlaying(playing);
  ui.setSlow(slow);
}

/** Re-solve IK for the current P, X and update meshes + readout. */
function refresh(persist = true) {
  const sol = ik(X, P);
  S.robot.update(sol, P, X);
  ui.setReadout(sol, sol.ok ? conditioning(X, P).kappa : Infinity);
  if (persist && !playing) save();
  return sol;
}

/** Accept a pose only if it is valid; otherwise keep the last valid one and say why. */
function tryPose(Xn) {
  if (playing) { ui.setStatus('Stop the test cycle to move the robot.', 'warn'); return false; }
  const sol = ik(Xn, P);
  if (!sol.ok) {
    ui.setStatus(`Rejected: ${reasons(sol)}`, 'err');
    ui.syncPose(X);
    return false;
  }
  X = { x: Xn.x, y: Xn.y, z: Xn.z, phi: Xn.phi };
  ui.syncPose(X);
  ui.setStatus('OK');
  refresh();
  return true;
}

// ---------------------------------------------------------------- test cycle
function updatePath() { S.setPath(showPath ? wps() : null); }

let analysisTimer = 0;
function scheduleAnalysis() {
  ui.setAnalysis(null);
  clearTimeout(analysisTimer);
  analysisTimer = setTimeout(() => ui.setAnalysis(analyseTestCycle(P, wps(), 0.5)), 150);
}

function startPlay() {
  prePlayX = { ...X };
  playing = true;
  playT0 = performance.now();
  canvas.style.cursor = '';
  ui.setPlaying(true);
  ui.setStatus('Playing test cycle (dragging disabled).');
}
function stopPlay(restore) {
  playing = false;
  if (restore && prePlayX) X = prePlayX; // always return to the last valid pose
  prePlayX = null;
  ui.setPlaying(false);
  ui.syncPose(X, true);
  refresh();
  ui.setStatus('Stopped.');
}

// ---------------------------------------------------------------- mouse interaction
const raycaster = new THREE.Raycaster();
const ndc = new THREE.Vector2();
let hoverPlatform = false;
let drag = null; // {mode: 'h' | 'v', offX, offY, offZ, n: [nx, ny]}

function setRay(ev) {
  const r = canvas.getBoundingClientRect();
  ndc.set(((ev.clientX - r.left) / r.width) * 2 - 1, -((ev.clientY - r.top) / r.height) * 2 + 1);
  raycaster.setFromCamera(ndc, camera);
}
const pickPlatform = (ev) => {
  setRay(ev);
  group.updateMatrixWorld(true);
  return raycaster.intersectObjects(S.pickables, false)[0] || null;
};

/** Current mouse ray expressed in the robot frame (group is rotated, so Y-up -> Z-up). */
function rayInRobotFrame() {
  const inv = new THREE.Matrix4().copy(group.matrixWorld).invert();
  const o = raycaster.ray.origin.clone().applyMatrix4(inv);
  const d = raycaster.ray.direction.clone().transformDirection(inv);
  return { o, d };
}

/** Where the mouse ray hits the drag surface for the given mode; null if parallel / behind. */
function dragPoint(ev, mode, anchor) {
  setRay(ev);
  const { o, d } = rayInRobotFrame();
  if (mode === 'h') { // horizontal plane z = anchor.z
    if (Math.abs(d.z) < 1e-6) return null;
    const t = (anchor.z - o.z) / d.z;
    return t > 0 ? o.addScaledVector(d, t) : null;
  }
  // vertical mode: a vertical plane through the anchor, facing the camera
  const [nx, ny] = anchor.n;
  const den = d.x * nx + d.y * ny;
  if (Math.abs(den) < 1e-6) return null;
  const t = ((anchor.x - o.x) * nx + (anchor.y - o.y) * ny) / den;
  return t > 0 ? o.addScaledVector(d, t) : null;
}

function cameraHorizontalNormal() {
  const inv = new THREE.Matrix4().copy(group.matrixWorld).invert();
  const f = camera.getWorldDirection(new THREE.Vector3()).transformDirection(inv);
  const len = Math.hypot(f.x, f.y);
  return len < 1e-6 ? [1, 0] : [f.x / len, f.y / len];
}

/** (Re)start the grab so the platform does not jump when the mode changes. */
function anchorDrag(ev, mode) {
  const anchor = { x: X.x, y: X.y, z: X.z, n: cameraHorizontalNormal() };
  const hit = dragPoint(ev, mode, anchor);
  if (!hit) return false;
  drag = { mode, anchor, offX: X.x - hit.x, offY: X.y - hit.y, offZ: X.z - hit.z };
  return true;
}

// Capture phase on the container so we run before OrbitControls' own listeners.
view.addEventListener('pointerdown', (ev) => {
  if (ev.button !== 0) return;
  const onPlatform = !playing && pickPlatform(ev);
  if (onPlatform && !(ev.ctrlKey || ev.metaKey)) {
    if (anchorDrag(ev, ev.shiftKey ? 'v' : 'h')) {
      canvas.setPointerCapture(ev.pointerId);
      canvas.style.cursor = 'grabbing';
      ev.stopPropagation();
    }
  } else if ((ev.ctrlKey || ev.metaKey) && !onPlatform) {
    // Trackpad orbit: OrbitControls turns a PAN mapping into ROTATE when Ctrl/Cmd is held.
    controls.mouseButtons.LEFT = THREE.MOUSE.PAN;
  }
}, true);

window.addEventListener('pointermove', (ev) => {
  if (drag) {
    const mode = ev.shiftKey ? 'v' : 'h';
    if (mode !== drag.mode) { anchorDrag(ev, mode); return; }
    const hit = dragPoint(ev, mode, drag.anchor);
    if (!hit) return;
    if (mode === 'h') tryPose({ ...X, x: hit.x + drag.offX, y: hit.y + drag.offY });
    else tryPose({ ...X, z: hit.z + drag.offZ });
    return;
  }
  if (ev.target === canvas && !playing) {
    hoverPlatform = !!pickPlatform(ev);
    canvas.style.cursor = hoverPlatform ? 'grab' : '';
  }
});

window.addEventListener('pointerup', () => {
  controls.mouseButtons.LEFT = null; // undo the temporary Ctrl/Cmd orbit mapping
  if (drag) { drag = null; canvas.style.cursor = hoverPlatform ? 'grab' : ''; }
});

canvas.addEventListener('contextmenu', (e) => e.preventDefault()); // Ctrl+click on macOS

// Alt + wheel over the platform rotates it instead of zooming (capture: before OrbitControls).
view.addEventListener('wheel', (ev) => {
  if (!ev.altKey || !hoverPlatform || playing) return;
  ev.preventDefault();
  ev.stopPropagation();
  tryPose({ ...X, phi: X.phi + (ev.deltaY < 0 ? 1 : -1) * (5 * Math.PI) / 180 });
}, { capture: true, passive: false });

window.addEventListener('keydown', (ev) => {
  const t = ev.target;
  if (t && (t.tagName === 'SELECT' || (t.tagName === 'INPUT' && t.type === 'number'))) return;
  if (ev.ctrlKey || ev.metaKey || ev.altKey) return;
  const step = (5 * Math.PI) / 180;
  if (ev.key === 'q' || ev.key === 'Q') tryPose({ ...X, phi: X.phi + step });
  else if (ev.key === 'e' || ev.key === 'E') tryPose({ ...X, phi: X.phi - step });
});

// ---------------------------------------------------------------- loop
function frame(now) {
  if (playing) {
    const period = CYCLE_PERIOD_MS * slow;
    X = testCyclePose(((now - playT0) % period) / period, wps()); // may be invalid; legs turn red
    refresh(false);
  }
  controls.update();
  S.render();
  requestAnimationFrame(frame);
}

// ---------------------------------------------------------------- init
syncAll(true);
updatePath();
{
  const sol = refresh(false);
  if (!sol.ok) ui.setStatus(`Warning: stored pose is invalid with this geometry: ${reasons(sol)}`, 'warn');
  else ui.setStatus('Ready.');
}
scheduleAnalysis();
requestAnimationFrame(frame);
