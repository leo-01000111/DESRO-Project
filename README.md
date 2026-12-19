# DESRO Project 3: parallel Schönflies motion generator

Course project for Mechanical Design Methods in Robotics (DESRO), ECN.

The goal is a 4-DOF parallel Schönflies motion generator (3 translations + 1 rotation about the
vertical axis) for pick-and-place. Our architecture has 4 actuated revolute joints; each leg carries
a parallelogram built with universal joints.

Specifications from the brief:

- run the standard SCARA test cycle (25 mm up, 300 mm across with a 90° turn, 25 mm down, then back
  with the reverse turn) in at most 500 ms;
- reach a configuration where the condition number of the normalized forward and inverse Jacobians
  is κ < 10;
- stay compact.

## Layout

| Path | What |
|---|---|
| `TODO.md` | The plan, task by task, with who did what. Claim a task before starting it. |
| `cad/` | Parametric parts in CadQuery (Python). Each script writes a STEP file to `cad/out/`. |
| `cad/check_step.py` | Re-imports a STEP file, prints validity, volume and bounding box, and writes an SVG preview. |
| `cad/out/` | Generated STEP files, imported into the shared Onshape document. |
| `sandbox/` | Interactive 3D model of the robot in the browser: drag the platform, change lengths, play the test cycle. Run `uv run python -m http.server 8000 -d sandbox` and open <http://localhost:8000>. See [sandbox/README.md](sandbox/README.md). |

The assembly, mates and animation live in Onshape. Parts made here are imported as STEP.

## The stack

| Job | Library |
|---|---|
| Kinematics, Jacobians, κ along the test path | NumPy |
| Optimization of the dimensions, single objective | SciPy (`differential_evolution`, then `minimize` to polish) |
| Multi-objective optimization (Pareto front: compactness vs κ vs speed) | pymoo (NSGA-II) |
| Deriving the Jacobians symbolically (and LaTeX for the report) | SymPy |
| Plots for the report | Matplotlib |
| Parametric CAD → STEP | CadQuery |
| Tests | pytest (dev only) |
| Report | LaTeX (MiKTeX on Windows, MacTeX on macOS) |

The team works on Windows (x64) and macOS (Apple Silicon). Python is pinned to **3.12** and
`uv.lock` is resolved for both platforms.

## Setup

### 1. Install uv

[uv](https://docs.astral.sh/uv/) manages Python, the virtual environment and the packages.

- **Windows:** `winget install astral-sh.uv`
- **macOS:** `brew install uv`

You don't need to install Python yourself: uv downloads 3.12 if your machine doesn't have it.

### 2. Create the environment

From the repo root, on either system:

```sh
uv sync
```

This builds `.venv` exactly as `uv.lock` says, including pytest. Run it again whenever someone
changes `pyproject.toml` or `uv.lock` (after a `git pull`, for example).

### 3. Install LaTeX (for the report)

- **Windows:** [MiKTeX](https://miktex.org/download) (`winget install MiKTeX.MiKTeX`). Turn on
  "install missing packages on the fly". `pdflatex` works out of the box. `latexmk` also needs Perl:
  `winget install StrawberryPerl.StrawberryPerl`.
- **macOS:** MacTeX (`brew install --cask mactex-no-gui`), which includes `latexmk` and every
  package we'll need. Open a new terminal afterwards so `pdflatex` is on the PATH.

### Without uv

`requirements.txt` is exported from the lock file for anyone who can't use uv:
`python -m pip install -r requirements.txt` in a Python 3.12 virtual environment.

## Running things

Always go through `uv run`: it uses the project environment on any OS, with no activation step.

```sh
uv run python cad/ujoint_fork.py
uv run python cad/check_step.py cad/out/ujoint_fork.step
uv run pytest
```

## Adding or updating a package

```sh
uv add <package>          # runtime dependency
uv add --dev <package>    # tool only needed for development
uv export --format requirements-txt --no-hashes --no-dev --no-emit-project -o requirements.txt
```

Commit `pyproject.toml`, `uv.lock` and `requirements.txt` together. Don't `pip install` into
`.venv` by hand: the next `uv sync` removes anything not in the lock.

Units are millimetres throughout.
