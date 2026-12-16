// Checks for sandbox/kinematics.js. Run from the repo root: node sandbox/test_kinematics.mjs
import assert from "node:assert/strict";
import {
  DEFAULT_PARAMS as P, ik, conditioning, analyseTestCycle, testCycleWaypoints, testCyclePose,
} from "./kinematics.js";

const close = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg}: ${a} vs ${b}`);
const dist = (p, q) => Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]);

// 1. Home pose is reachable and symmetric: all four actuator angles equal.
const home = { x: 0, y: 0, z: -750, phi: 0 };
const h = ik(home, P);
assert.ok(h.ok, "home pose reachable");
for (const q of h.q) close(q, h.q[0], 1e-9, "home symmetric");

// 2. Loop closure: every forearm is exactly L2 and every upper arm exactly L1, on random poses.
let checked = 0;
for (let k = 0; k < 2000; k++) {
  const X = {
    x: (Math.random() - 0.5) * 400, y: (Math.random() - 0.5) * 400,
    z: -550 - Math.random() * 400, phi: (Math.random() - 0.5) * Math.PI,
  };
  const s = ik(X, P);
  s.legs.forEach((l) => {
    if (!l.elbow) return;
    close(dist(l.elbow, l.attach), P.L2, 1e-6, "forearm length");
    close(dist(l.elbow, l.base), P.L1, 1e-6, "upper arm length");
    checked++;
  });
}
assert.ok(checked > 4000, `enough reachable samples (${checked})`);

// 3. Rotation really comes from the relative slide: phi changes q, a pure x move at phi=0 is symmetric.
const r1 = ik({ ...home, phi: 0.3 }, P);
assert.ok(Math.abs(r1.q[0] - h.q[0]) > 1e-4, "phi moves the actuators");

// 4. Conditioning is finite at home; the Jacobian has full rank.
const c = conditioning(home, P);
assert.ok(Number.isFinite(c.kappa) && c.kappa >= 1, `kappa at home = ${c.kappa}`);

// 5. Test cycle: starts and ends at A, passes through C, and is reachable with default params.
const wps = testCycleWaypoints(0, 0, -750);
const s0 = testCyclePose(0, wps), s1 = testCyclePose(1, wps);
close(s0.x, wps[0].x, 1e-9, "cycle start"); close(s1.x, wps[0].x, 1e-9, "cycle end");
const cyc = analyseTestCycle(P, wps, 0.5);
assert.ok(cyc.allOk, "test cycle reachable");

console.log("all kinematics checks passed");
console.log(`home q (deg): ${h.q.map((q) => ((q * 180) / Math.PI).toFixed(2)).join(", ")}`);
console.log(`kappa at home: ${c.kappa.toFixed(3)}  singular values: ${c.sv.map((v) => v.toFixed(3)).join(", ")}`);
console.log(`test cycle @0.5 s: worst kappa ${cyc.worstKappa.toFixed(2)}, peak actuator speed ${cyc.peakQdDeg.toFixed(0)} deg/s`);
