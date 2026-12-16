// Kinematics of the sandbox robot: a Par4-style parallel Schönflies motion generator.
//
// Pure maths, no three.js, so it can be tested with Node (`node sandbox/test_kinematics.mjs`).
//
// Frame (robot frame, mm and rad): origin at the centre of the base, Z up, the robot hangs below
// the base (z < 0 in the workspace).
//
// Architecture (a "general model", meant for exploring proportions, not the final design):
//  - 4 actuated revolute joints on the base, at radius R, at angles 45°, 135°, 225°, 315°.
//    Actuator i's axis is tangential (u_i); its upper arm of length L1 swings in the vertical
//    plane spanned by the radial direction e_i and Z. q_i is the arm angle below the horizontal.
//  - Each forearm is a parallelogram of length L2 and width w, with universal joints at its four
//    corners. Its rungs stay parallel to u_i, so it removes the platform's tilts.
//  - The moving platform is in two halves. Half A (+Y side) carries legs 1 and 2, half B (-Y side)
//    carries legs 3 and 4. Each half only translates. They slide relative to each other along X,
//    and a pinion of radius r meshing with a rack on each half turns the end effector:
//        half A centre = p + (-r*phi, 0, 0),  half B centre = p + (+r*phi, 0, 0)
//    so a relative slide of 2*r*phi gives a rotation phi about Z.
//  - Leg attachment points on the platform: A: (+a, +b), (-a, +b); B: (-a, -b), (+a, -b).

export const DEFAULT_PARAMS = {
  R: 200,      // actuator radius on the base (mm)
  L1: 300,     // upper arm length (mm)
  L2: 700,     // forearm (parallelogram) length (mm)
  w: 60,       // parallelogram width (mm)
  a: 70,       // half-length of each platform half along X (mm)
  b: 45,       // offset of each platform half from the centre along Y (mm)
  r: 25,       // pinion radius (mm): 90° of turn needs 2*r*pi/2 of relative slide
  Lc: 100,     // characteristic length used to normalise the rotation in the Jacobian (mm)
  qMin: -60,   // actuator range (deg), below horizontal is positive
  qMax: 110,
};

const LEG_ANGLES = [45, 135, 225, 315].map((d) => (d * Math.PI) / 180);

// unit vectors of leg i: radial e, tangential u (actuator axis)
export function legFrame(i) {
  const al = LEG_ANGLES[i];
  return {
    e: [Math.cos(al), Math.sin(al), 0],
    u: [-Math.sin(al), Math.cos(al), 0],
  };
}

const add = (p, q) => [p[0] + q[0], p[1] + q[1], p[2] + q[2]];
const sub = (p, q) => [p[0] - q[0], p[1] - q[1], p[2] - q[2]];
const mul = (s, p) => [s * p[0], s * p[1], s * p[2]];
const dot = (p, q) => p[0] * q[0] + p[1] * q[1] + p[2] * q[2];

/** Platform geometry for pose X = {x, y, z, phi}. */
export function platform(X, P = DEFAULT_PARAMS) {
  const p = [X.x, X.y, X.z];
  const s = P.r * X.phi;
  const cA = add(p, [-s, 0, 0]);
  const cB = add(p, [+s, 0, 0]);
  const attach = [
    add(cA, [+P.a, +P.b, 0]), // leg 1
    add(cA, [-P.a, +P.b, 0]), // leg 2
    add(cB, [-P.a, -P.b, 0]), // leg 3
    add(cB, [+P.a, -P.b, 0]), // leg 4
  ];
  return { p, cA, cB, attach };
}

/**
 * Inverse kinematics of one leg: actuator angle that brings the forearm end to point Pt.
 * Returns {q, base, elbow, ok}; ok = false if the point is out of reach (q is then NaN).
 * Picks the "elbow out" branch (the larger cos q).
 */
export function legIK(i, Pt, P = DEFAULT_PARAMS) {
  const { e, u } = legFrame(i);
  const base = mul(P.R, e);
  const d = sub(Pt, base);
  const A = dot(d, e);       // radial
  const C = d[2];            // vertical
  const T = dot(d, u);       // out of the arm's plane
  // (A - L1 cos q)^2 + T^2 + (C + L1 sin q)^2 = L2^2  =>  A cos q - C sin q = K
  const K = (A * A + C * C + T * T + P.L1 * P.L1 - P.L2 * P.L2) / (2 * P.L1);
  const rho = Math.hypot(A, C);
  if (rho < 1e-9 || Math.abs(K / rho) > 1) {
    return { q: NaN, base, elbow: null, ok: false };
  }
  const beta = Math.atan2(C, A);
  const g = Math.acos(K / rho);
  const cands = [-beta + g, -beta - g].map(wrap);
  const q = Math.cos(cands[0]) >= Math.cos(cands[1]) ? cands[0] : cands[1];
  const elbow = add(base, add(mul(P.L1 * Math.cos(q), e), [0, 0, -P.L1 * Math.sin(q)]));
  const deg = (q * 180) / Math.PI;
  const inRange = deg >= P.qMin && deg <= P.qMax;
  return { q, base, elbow, ok: inRange };
}

function wrap(a) {
  return Math.atan2(Math.sin(a), Math.cos(a));
}

/** Full inverse kinematics. Returns platform geometry, the 4 legs, q[4] and ok. */
export function ik(X, P = DEFAULT_PARAMS) {
  const plat = platform(X, P);
  const legs = plat.attach.map((Pt, i) => ({ ...legIK(i, Pt, P), attach: Pt }));
  return {
    plat,
    legs,
    q: legs.map((l) => l.q),
    ok: legs.every((l) => l.ok),
  };
}

/**
 * Normalised inverse Jacobian dq/dX' with X' = (x, y, z, Lc*phi), by central differences,
 * and its condition number (2-norm). kappa = Infinity if out of reach.
 */
export function conditioning(X, P = DEFAULT_PARAMS, h = 1e-3) {
  const cols = [];
  const keys = ["x", "y", "z", "phi"];
  for (const k of keys) {
    const step = k === "phi" ? h / P.Lc : h;
    const Xp = { ...X, [k]: X[k] + step };
    const Xm = { ...X, [k]: X[k] - step };
    const qp = ik(Xp, P), qm = ik(Xm, P);
    if (!qp.ok || !qm.ok) return { Jinv: null, kappa: Infinity };
    cols.push(qp.q.map((v, j) => (v - qm.q[j]) / (2 * h))); // per mm of X'
  }
  // Jinv[row j][col k] = dq_j / dX'_k ; dimensions: rad/mm. Scale by L1 to make it dimensionless.
  const Jinv = [0, 1, 2, 3].map((j) => cols.map((c) => c[j] * P.L1));
  const sv = singularValues4(Jinv);
  const kappa = sv[3] > 1e-12 ? sv[0] / sv[3] : Infinity;
  return { Jinv, kappa, sv };
}

/** Singular values of a 4x4 matrix, descending (Jacobi eigenvalues of M^T M). */
export function singularValues4(M) {
  const n = 4;
  const A = [...Array(n)].map((_, i) =>
    [...Array(n)].map((_, j) => {
      let s = 0;
      for (let k = 0; k < n; k++) s += M[k][i] * M[k][j];
      return s;
    })
  );
  for (let sweep = 0; sweep < 50; sweep++) {
    let off = 0;
    for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) off += A[i][j] * A[i][j];
    if (off < 1e-24) break;
    for (let p = 0; p < n; p++) {
      for (let q = p + 1; q < n; q++) {
        if (Math.abs(A[p][q]) < 1e-30) continue;
        const theta = (A[q][q] - A[p][p]) / (2 * A[p][q]);
        const t = Math.sign(theta || 1) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
        const c = 1 / Math.sqrt(t * t + 1), s = t * c;
        for (let k = 0; k < n; k++) {
          const akp = A[k][p], akq = A[k][q];
          A[k][p] = c * akp - s * akq;
          A[k][q] = s * akp + c * akq;
        }
        for (let k = 0; k < n; k++) {
          const apk = A[p][k], aqk = A[q][k];
          A[p][k] = c * apk - s * aqk;
          A[q][k] = s * apk + c * aqk;
        }
      }
    }
  }
  return [0, 1, 2, 3].map((i) => Math.sqrt(Math.max(A[i][i], 0))).sort((x, y) => y - x);
}

// ---------------------------------------------------------------------------------------------
// The SCARA test cycle from the brief: 25 mm up, 300 mm across with a 90° turn, 25 mm down,
// then back the same way with the reverse turn. Total time T (s), cycloidal profile per segment.

/** Waypoints of the cycle around a centre point (cx, cy, z0): A, B, C, D, C, B, A. */
export function testCycleWaypoints(cx = 0, cy = 0, z0 = -750) {
  const half = 150, up = 25, turn = Math.PI / 2;
  const A = { x: cx - half, y: cy, z: z0, phi: -turn / 2 };
  const B = { ...A, z: z0 + up };
  const C = { x: cx + half, y: cy, z: z0 + up, phi: turn / 2 };
  const D = { ...C, z: z0 };
  return [A, B, C, D, C, B, A];
}

/**
 * Pose along the cycle at normalised time s in [0, 1]. Each segment gets a share of the time
 * proportional to sqrt(length) (short vertical moves still need time to accelerate).
 */
export function testCyclePose(s, wps) {
  const segs = [];
  for (let i = 0; i < wps.length - 1; i++) {
    const p = wps[i], q = wps[i + 1];
    const len = Math.hypot(q.x - p.x, q.y - p.y, q.z - p.z) + 100 * Math.abs(q.phi - p.phi);
    segs.push(Math.sqrt(Math.max(len, 1e-6)));
  }
  const total = segs.reduce((x, y) => x + y, 0);
  let t = Math.min(Math.max(s, 0), 1) * total;
  for (let i = 0; i < segs.length; i++) {
    if (t <= segs[i] || i === segs.length - 1) {
      const tau = Math.min(t / segs[i], 1);
      const c = tau - Math.sin(2 * Math.PI * tau) / (2 * Math.PI); // cycloidal 0..1
      const p = wps[i], q = wps[i + 1];
      return {
        x: p.x + c * (q.x - p.x),
        y: p.y + c * (q.y - p.y),
        z: p.z + c * (q.z - p.z),
        phi: p.phi + c * (q.phi - p.phi),
      };
    }
    t -= segs[i];
  }
  return { ...wps[wps.length - 1] };
}

/**
 * Sample the cycle at total duration T (s): peak actuator speed (deg/s), worst kappa, and
 * whether every sample is reachable.
 */
export function analyseTestCycle(P = DEFAULT_PARAMS, wps = testCycleWaypoints(), T = 0.5, N = 400) {
  let prev = null, peakQd = 0, worstKappa = 0, allOk = true;
  const dt = T / N;
  for (let k = 0; k <= N; k++) {
    const X = testCyclePose(k / N, wps);
    const sol = ik(X, P);
    if (!sol.ok) { allOk = false; prev = null; continue; }
    const { kappa } = conditioning(X, P);
    worstKappa = Math.max(worstKappa, kappa);
    if (prev) {
      for (let j = 0; j < 4; j++) {
        peakQd = Math.max(peakQd, Math.abs(sol.q[j] - prev[j]) / dt);
      }
    }
    prev = sol.q;
  }
  return { allOk, worstKappa, peakQdDeg: (peakQd * 180) / Math.PI };
}
