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
| `cad/` | Parametric parts in CadQuery (Python). Each script writes a STEP file to `cad/out/`. |
| `cad/check_step.py` | Re-imports a STEP file, prints validity, volume and bounding box, and writes an SVG preview. |
| `cad/out/` | Generated STEP files, imported into the shared Onshape document. |

The assembly, mates and animation live in Onshape. Parts made here are imported as STEP.

## Setup

The team works on Windows and macOS (Apple Silicon). Use Python 3.10 to 3.12; CadQuery ships
native wheels for both, including arm64 Macs, so no Rosetta or conda is needed.

**Windows (PowerShell)**

```powershell
python -m venv .venv
.venv\Scripts\python.exe -m pip install -r requirements.txt
```

**macOS (Terminal, zsh)**

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
```

If `python3 --version` is older than 3.10, install a newer one first (for example
`brew install python@3.12`, then use `python3.12 -m venv .venv`).

## Build and check a part

Run from the repo root. Forward slashes work on both systems.

**Windows**

```powershell
.venv\Scripts\python.exe cad/ujoint_fork.py
.venv\Scripts\python.exe cad/check_step.py cad/out/ujoint_fork.step
```

**macOS**

```sh
.venv/bin/python cad/ujoint_fork.py
.venv/bin/python cad/check_step.py cad/out/ujoint_fork.step
```

Units are millimetres throughout.
