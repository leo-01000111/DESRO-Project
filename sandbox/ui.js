// Side panel (plain DOM). main.js owns the state; this module only builds controls and calls back.
// Pose units in the UI: mm and degrees. The callbacks receive phi in radians.
import { DEFAULT_PARAMS } from './kinematics.js';

const POSE_SPEC = [
  { key: 'x', label: 'x', min: -400, max: 400, step: 1, unit: 'mm' },
  { key: 'y', label: 'y', min: -400, max: 400, step: 1, unit: 'mm' },
  { key: 'z', label: 'z', min: -1000, max: -400, step: 1, unit: 'mm' },
  { key: 'phi', label: 'phi', min: -135, max: 135, step: 1, unit: 'deg' },
];

// [min, max, unit] per geometry parameter
const PARAM_SPEC = {
  R: [50, 400, 'mm'], L1: [100, 600, 'mm'], L2: [300, 1200, 'mm'], w: [20, 200, 'mm'],
  a: [20, 200, 'mm'], b: [10, 150, 'mm'], r: [5, 80, 'mm'], Lc: [20, 400, 'mm'],
  qMin: [-90, 0, 'deg'], qMax: [60, 180, 'deg'],
};

const el = (tag, props = {}, ...kids) => {
  const e = Object.assign(document.createElement(tag), props);
  kids.forEach((k) => e.append(k));
  return e;
};

/** A labelled slider + number input pair. Returns {set(v), numberInput}. */
function makeRow(parent, { label, min, max, step, unit }, onChange, onCommit) {
  const slider = el('input', { type: 'range', min, max, step });
  const num = el('input', { type: 'number', min, max, step });
  parent.append(el('div', { className: 'row' }, el('label', { textContent: label }), slider, num,
    el('span', { className: 'unit', textContent: unit })));
  const fire = (src) => {
    const v = parseFloat(src.value);
    if (Number.isFinite(v)) onChange(Math.min(max, Math.max(min, v)));
  };
  slider.addEventListener('input', () => fire(slider));
  num.addEventListener('input', () => fire(num));
  num.addEventListener('change', () => onCommit && onCommit()); // blur / Enter: re-sync to the true state
  return {
    set(v, force) {
      slider.value = v;
      if (force || document.activeElement !== num) num.value = Number(v.toFixed(2));
    },
  };
}

export function buildUI(root, api) {
  const section = (title) => {
    root.append(el('h2', { textContent: title }));
    const body = el('div');
    root.append(body);
    return body;
  };
  const rad = (d) => (d * Math.PI) / 180;
  const deg = (r) => (r * 180) / Math.PI;

  // ---- 1. Pose
  const poseRows = {};
  const poseBody = section('Pose');
  POSE_SPEC.forEach((s) => {
    poseRows[s.key] = makeRow(poseBody, s, (v) => {
      api.setPose({ [s.key]: s.key === 'phi' ? rad(v) : v });
    }, () => api.syncAll());
  });

  // ---- 2. Geometry
  const paramRows = {};
  const geoBody = section('Geometry');
  Object.keys(DEFAULT_PARAMS).forEach((k) => {
    const [min, max, unit] = PARAM_SPEC[k];
    paramRows[k] = makeRow(geoBody, { label: k, min, max, step: 1, unit }, (v) => api.setParam(k, v),
      () => api.syncAll());
  });
  geoBody.append(el('div', { className: 'btns' },
    el('button', { textContent: 'Reset defaults', onclick: () => api.resetDefaults() })));

  // ---- 3. Readout
  const roBody = section('Readout');
  const qBoxes = [0, 1, 2, 3].map(() => el('span'));
  roBody.append(el('div', { className: 'q' }, ...qBoxes));
  const kappaEl = el('span');
  roBody.append(el('div', {}, 'kappa: ', kappaEl));
  const statusEl = el('div', { id: 'status' });
  roBody.append(statusEl);

  // ---- 4. Test cycle
  const tcBody = section('Test cycle');
  const showPath = el('input', { type: 'checkbox', onchange: () => api.setShowPath(showPath.checked) });
  tcBody.append(el('label', {}, showPath, ' Show path (A-B-C-D)'));
  const zInput = el('input', { type: 'number', step: 1, style: 'width:70px' });
  zInput.addEventListener('input', () => {
    const v = parseFloat(zInput.value);
    if (Number.isFinite(v)) api.setZCycle(v);
  });
  tcBody.append(el('div', { className: 'btns' }, 'z cycle: ', zInput, ' mm',
    el('button', { textContent: 'Use current z', onclick: () => api.useCurrentZ() })));
  const playBtn = el('button', { textContent: 'Play', onclick: () => api.togglePlay() });
  const slow = el('select', {}, ...[1, 5, 20].map((f) => el('option', { value: f, textContent: `${f}x` })));
  slow.addEventListener('change', () => api.setSlow(parseFloat(slow.value)));
  tcBody.append(el('div', { className: 'btns' }, playBtn, 'slow motion: ', slow));
  const results = el('div', { id: 'results' });
  tcBody.append(results);

  // ---- 5. Export
  const exBody = section('Export');
  const copyBtn = el('button', { textContent: 'Copy parameters (JSON)', onclick: async () => {
    const ok = await api.copyJSON();
    copyBtn.textContent = ok ? 'Copied' : 'Copy failed';
    setTimeout(() => { copyBtn.textContent = 'Copy parameters (JSON)'; }, 1200);
  } });
  exBody.append(el('div', { className: 'btns' }, copyBtn,
    el('button', { textContent: 'Download JSON', onclick: () => api.downloadJSON() })));

  root.append(el('div', { className: 'help',
    textContent: 'Middle mouse: orbit · Right: pan · Wheel: zoom · Left-drag platform: move (Shift: vertical) · ' +
      'Q/E: rotate (Alt+wheel on the platform too) · Trackpad: Ctrl/Cmd + left-drag on empty space orbits' }));

  return {
    syncPose(X, force = false) {
      poseRows.x.set(X.x, force); poseRows.y.set(X.y, force); poseRows.z.set(X.z, force);
      poseRows.phi.set(deg(X.phi), force);
    },
    syncParams(P, force = false) {
      Object.keys(paramRows).forEach((k) => paramRows[k].set(P[k], force));
    },
    setReadout(sol, kappa) {
      sol.legs.forEach((l, i) => {
        qBoxes[i].textContent = `q${i + 1} ${Number.isFinite(l.q) ? deg(l.q).toFixed(1) : '--'}°`;
        qBoxes[i].className = l.ok ? '' : 'bad';
      });
      const good = Number.isFinite(kappa) && kappa < 10;
      kappaEl.textContent = Number.isFinite(kappa) ? kappa.toFixed(2) : 'inf';
      kappaEl.className = good ? 'good' : 'bad';
    },
    setStatus(msg, kind = '') {
      statusEl.textContent = msg;
      statusEl.className = kind;
    },
    setPlaying(p) { playBtn.textContent = p ? 'Stop' : 'Play'; },
    setZCycle(z) { if (document.activeElement !== zInput) zInput.value = Number(z.toFixed(1)); },
    setShowPath(v) { showPath.checked = v; },
    setSlow(f) { slow.value = String(f); },
    setAnalysis(r) {
      if (!r) { results.textContent = 'computing...'; return; }
      results.innerHTML = '';
      results.append(
        el('div', {}, 'Reachable: ', el('span', { className: r.allOk ? 'good' : 'bad', textContent: r.allOk ? 'yes' : 'no' })),
        el('div', {}, 'Worst kappa: ', el('span', {
          className: r.worstKappa < 10 ? 'good' : 'bad',
          textContent: Number.isFinite(r.worstKappa) ? r.worstKappa.toFixed(2) : 'inf' })),
        el('div', {}, `Peak actuator speed (0.5 s cycle): ${r.peakQdDeg.toFixed(0)} deg/s`));
    },
  };
}
