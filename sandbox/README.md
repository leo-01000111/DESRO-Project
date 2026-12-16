# Sandbox: interactive 3D model of the robot

A browser playground for getting a feel for the architecture and its proportions before the real
optimization. Drag the platform around, change lengths, play the test cycle, and watch the
actuator angles and the conditioning number update live.

## Run it

From the repo root, on Windows or macOS:

```sh
uv run python -m http.server 8000 -d sandbox
```

Then open <http://localhost:8000>. (The page loads three.js from a CDN, so it needs internet the
first time.) Opening `index.html` by double-clicking doesn't work: browsers block ES modules
loaded from `file://`.

## Controls

| Action | How |
|---|---|
| Orbit the view | Middle mouse drag (trackpad: Ctrl/Cmd + left drag on empty space) |
| Pan / zoom | Right mouse drag / wheel |
| Move the platform horizontally | Left-drag the moving platform |
| Move it vertically | Shift + left-drag the platform |
| Turn the end effector | Q / E (±5°) or the φ slider |
| Change dimensions | Geometry sliders in the side panel |

A move that would put a leg out of reach, or outside the actuator range, is refused. Legs drawn
in red are out of reach after a geometry change.

## The model

A Par4-style parallel Schönflies motion generator (3 translations + 1 rotation about vertical):

- 4 actuated revolute joints on the base at 45°, 135°, 225°, 315°, radius `R`, axes tangential.
  Each drives an upper arm of length `L1`.
- Each forearm is a parallelogram of length `L2` and width `w` with universal joints at the
  corners, so the platform can't tilt.
- The platform is in two halves (legs 1–2 and legs 3–4) that slide relative to each other along X.
  A pinion of radius `r` between them turns the end effector: a relative slide of `2·r·φ` gives a
  turn `φ`.

It's a general model for exploring proportions, not the final design. The maths lives in
[`kinematics.js`](kinematics.js) (inverse kinematics, numerical Jacobian, κ, test cycle); the 3D
and UI code only calls it.

### κ (conditioning)

κ is the 2-norm condition number of the inverse Jacobian `dq/dX'`, with
`X' = (x, y, z, Lc·φ)` so that the rotation is comparable with the translations, and scaled by
`L1` to be dimensionless. It's computed by finite differences. Treat it as indicative: the
report's κ will come from the analytical Jacobians in the Python analysis, and its value depends on
the choice of `Lc`.

### Test cycle

The SCARA cycle from the brief (25 mm up, 300 mm across with a 90° turn, 25 mm down, and back),
timed at 0.5 s with a cycloidal profile per segment. The panel reports whether the whole cycle is
reachable, the worst κ along it, and the peak actuator speed.

## Checks

```sh
node sandbox/test_kinematics.mjs
```

Checks loop closure (every arm keeps its length) on random poses, symmetry at home, a finite κ,
and that the default geometry can run the test cycle.

"Copy parameters (JSON)" in the panel exports the current geometry and pose, ready to paste into
the Python analysis.
