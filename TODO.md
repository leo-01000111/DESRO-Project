# TODO

DESRO Project 3: parallel Schönflies motion generator. Team: Leon, Julian, Igor.

- **Deadline:** report due **15 Jan 2027** (from Igor, 2026-12-19).
- **Report format / length:** not specified in the brief.
- **Submission:** by email to Prof. Caro, unless Hippocampus has a submission space for it.
- **Phase leads:**
  - Organisation, architecture survey (literature review) and report: shared by all 3
  - Kinematic model (phase 3): **Leon**
  - Optimisation (phase 4): **Julian**
  - Detailed design, CAD & animation (phase 5): **Igor**

## How to use this file

- One line per task. Never put two tasks on one line, and never split a task across lines.
- **Claim before you start:** add  `— doing: <name>` at the end of the line, commit and push straight
away (`git pull --rebase` first), so nobody else starts the same task.
- **When it's finished:** tick the box and replace the claim with  `— <name> · <YYYY-MM-DD>`, in the
same commit as the work itself.
- **IDs never change.** New tasks take the next free number in their phase; dropped tasks are
struck through (`~~…~~`) rather than deleted. Refer to tasks by ID in commits ("done 3.4").
- Several people on one task: list them all ( `— Leon, Igor · 2026-12-21`).
- Unclaiming: remove your  `— doing: <name>` and push.

```markdown
- [ ] 3.4 Constraint equations → A, B Jacobians in SymPy
- [ ] 3.5 Characteristic length + normalized κ — doing: Julian
- [x] 3.2 Analytic inverse kinematics — Leon · 2026-12-21
```

## 1 · Organisation — all 3

- [x] 1.1 Repo, uv environment, AGENTS.md, sandbox — Leon · 2026-12-16
- [x] 1.2a Clone, `uv sync`, open the sandbox: Leon — Leon · 2026-12-19
- [x] 1.2b Clone, `uv sync`, open the sandbox: Julian — Julian · 2026-12-19
- [ ] 1.2c Clone, `uv sync`, open the sandbox: Igor
- [x] 1.3a LaTeX installed and a test document builds: Leon — Leon · 2026-12-19
- [x] 1.3b LaTeX installed and a test document builds: Julian — Julian · 2026-12-28
- [ ] 1.3c LaTeX installed and a test document builds: Igor
- [x] 1.4 Shared Onshape document created and shared with all 3 — Leon · 2026-12-19
- [x] 1.5 Deadline, report format/length and submission looked up (see header) — Leon · 2026-12-19
- [x] 1.6 A lead agreed for each phase (fill in the header) — Leon, Julian, Igor · 2026-12-21
- [ ] 1.7 Check Hippocampus for a submission space; otherwise email to Prof. Caro

## 2 · Architecture survey & selection — all 3

- [ ] 2.1 References gathered: McGill SMG [4], H4 [7], T3R1 [6], Carricato [5], Par4/Quattro, serial SCARA baseline — doing: Leon
- [ ] 2.2 Fact sheet per candidate (≥ 5): chain, actuator placement, rotation range, pros/cons — doing: Leon
- [ ] 2.3 Mobility check of the chosen architecture (Schönflies motion of the platform)
- [ ] 2.4 Comparison table: rotation range, conditioning, compactness, moving inertia, complexity — doing: Leon
- [ ] 2.5 Selection agreed by all 3, justification written down

## 3 · Kinematic model (`analysis/`) — lead: Leon

- [ ] 3.1 Parameters and frames, consistent with the sandbox — doing: Leon (equations and code done; report figure missing)
- [x] 3.2 Analytic inverse kinematics — Leon · 2026-12-25
- [ ] 3.3 Numerical forward kinematics — doing: Leon (code done; report missing)
- [x] 3.4 Constraint equations → A, B Jacobians in SymPy — Leon · 2026-12-25
- [ ] 3.5 Characteristic length (justified) + κ of the normalized forward and inverse Jacobians — doing: Leon (code done, with the characteristic length as an input; its choice and the report missing)
- [ ] 3.6 Singularity analysis (serial and parallel)
- [ ] 3.7 Test cycle: path, motion law, 500 ms timing → joint speeds and accelerations — doing: Leon (code done; joint speeds and accelerations missing in the report)
- [x] 3.8 Tests: IK↔FK round trip, Jacobians vs finite differences, agreement with the sandbox — Leon · 2026-12-29

## 4 · Optimisation — lead: Julian

- [ ] 4.1 Problem written out: design variables, bounds, constraints, objectives — doing: Julian
- [ ] 4.2 Compactness metric defined — doing: Julian 
- [ ] 4.3 Constraint functions: cycle reachable, κ < 10, joint ranges, peak speed — doing: Julian
- [ ] 4.4 Single objective: SciPy differential evolution + polish 
- [ ] 4.5 Multi-objective: pymoo NSGA-II Pareto front
- [ ] 4.6 Final design picked from the front, with justification
- [ ] 4.7 Sensitivity: change of κ for ±5 % on each dimension
- [ ] 4.8 Figures: Pareto front, isoconditioning map, joint speeds over the cycle
- [ ] 4.9 Final dimensions exported to `design.json` (read by CAD and sandbox)

## 5 · Detailed design, CAD & animation — lead: Igor

- [ ] 5.1 Rough inverse dynamics over the cycle → actuator torques
- [ ] 5.2 Motor and gearbox chosen from a catalogue
- [ ] 5.3 Materials and part list
- [ ] 5.4 CadQuery parts from `design.json`: base, actuator mount, upper arm, forearm bars, universal joints, platform halves, rack/pinion, end effector
- [ ] 5.5 One leg assembled in Onshape, mobility checked
- [ ] 5.6 Full assembly with mates
- [ ] 5.7 Interference check along the test cycle
- [ ] 5.8 Animation of the test cycle, exported to video
- [ ] 5.9 Renders for the report

## 6 · Report (`report/`) — all 3

- [ ] 6.1 LaTeX skeleton that builds on Windows and macOS, with BibTeX — doing: Leon (builds on Windows; macOS not checked)
- [ ] 6.2 Introduction and specifications
- [ ] 6.3 Architecture survey
- [ ] 6.4 Kinematic model
- [ ] 6.5 Optimization: formulation and results
- [ ] 6.6 Detailed design and CAD
- [ ] 6.7 Conclusion
- [ ] 6.8 Figures and references pass
- [ ] 6.9a Full proofread: Leon
- [ ] 6.9b Full proofread: Julian
- [ ] 6.9c Full proofread: Igor
- [ ] 6.10 Submitted
