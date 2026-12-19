# AGENTS.md

Instructions for anyone working in this repo, humans and AI coding agents alike (Claude Code,
Codex, Cursor, Copilot…). Three people share it, so the git rules below are not optional.

## The project

DESRO Project 3 (ECN, Mechanical Design Methods in Robotics): design a 4-DOF parallel Schönflies
motion generator (3 translations + 1 rotation about the vertical axis). Architecture: 4 actuated
revolute joints, each leg with a parallelogram built from universal joints. Full specifications
are in [README.md](README.md).

Deliverables: optimization problem, ~5 candidate architectures, detailed CAD of the chosen one,
an animation, and a report.

Reference papers are kept **outside git** (they're copyrighted) in a `papers/` folder next to the
repo (`../papers/` from the repo root). Ask a teammate for them. Never commit PDFs of papers;
cite them in the report's BibTeX instead.

## How the work flows

- **Geometry is code.** Parts are parametric CadQuery scripts in `cad/`. Each script writes a STEP
  file to `cad/out/`.
- **Onshape is where the assembly lives.** STEP files are imported into the shared Onshape
  document by hand. Mates and the animation are done in Onshape, not here.
- **Numbers come from the analysis.** Dimensions should eventually come from the kinematics and
  optimization code, not be typed into several places by hand.

## The TODO list

[TODO.md](TODO.md) is the plan and the record of who did what. Its own header explains the
format; in short, one line per task, claim with ` — doing: <name>`, finish with
` — <name> · <YYYY-MM-DD>`.

- **Before starting work,** read TODO.md and find the task(s) the work belongs to. If none fits,
  add one with the next free ID in the right phase (and tell your human) rather than working
  off-list.
- **Claim first.** Add ` — doing: <name>` to the task, then `git pull --rebase`, commit only that
  line ("claim 3.4") and push, before doing the work. If someone else's name is already on it,
  stop and ask.
- **Finish in the same commit.** When the work is done and checked, tick the box and replace the
  claim with ` — <name> · <YYYY-MM-DD>` in the commit that delivers the work, and mention the ID in
  the message ("done 3.4: …").
- **Partly done?** Leave the box unticked and the claim in place; add a short status after it if
  useful (` — doing: Igor (A, B derived; tests missing)`).
- **The name is the person, not the tool.** An agent writes the name of the human it works for,
  never its own. Ask your human for their name if you don't know it.
- Never tick, unclaim or edit someone else's task line without their OK. Never renumber or delete
  tasks: strike them through (`~~…~~`) instead.
- Keep the header (deadline, phase leads) up to date when that information changes.

## Conventions

- Units: **millimetres** and **radians** in code (degrees only in printed output and plots).
- Part frame: state it in the script's docstring (for example "hub axis +Z, pin axis +X").
- Every part script keeps its parameters in one dict or block at the top.
- After changing a part, run `cad/check_step.py` on its STEP file: it must say `valid: True`
  and `solids: 1`.
- **Python is managed with uv** (setup in the README). Run everything with `uv run …`
  (`uv run python cad/part.py`, `uv run pytest`); after a pull that touches `pyproject.toml` or
  `uv.lock`, run `uv sync`.
- **Dependencies:** add them with `uv add` (or `uv add --dev`), never with `pip install`. Then
  re-export `requirements.txt` with the command in the README, and commit `pyproject.toml`,
  `uv.lock` and `requirements.txt` in the same commit as the code that needs the package.
- The agreed stack is NumPy, SciPy, SymPy, Matplotlib, pymoo, CadQuery and pytest. Optimization
  plan: SciPy differential evolution (+ local polish) for the single-objective design, pymoo
  NSGA-II for the Pareto front. Ask the team before
  adding anything heavy (PyTorch, JAX, …).
- **`uv.lock` conflicts:** don't edit them by hand. Take `main`'s version, re-apply your
  `uv add`, and let uv rewrite the lock.

## Windows and macOS

The team is on Windows and on macOS (Apple Silicon). Everything committed must work on both.

- **Paths in code:** use `pathlib.Path` and paths relative to the script
  (`Path(__file__).parent / "out"`), never absolute paths like `C:\...` or `/Users/...`.
- **Commands in docs:** write them with `uv run` and forward slashes (`uv run python cad/part.py`):
  that form works unchanged on both systems, as do git commands. Give two forms only when a
  command really differs.
- **Dependencies:** `uv.lock` is resolved for Windows x64 and macOS arm64 (see `[tool.uv]` in
  `pyproject.toml`). If `uv add` can't resolve a package for both, don't force it: discuss it.
  Nothing that needs conda, Rosetta or a Windows-only binary.
- **LaTeX:** the report must build with `pdflatex` on MiKTeX and on MacTeX. Stick to common
  packages that both ship with.
- **Line endings:** `.gitattributes` normalises them; don't change `core.autocrlf` per repo or
  commit files with mixed endings.
- **File names:** both systems ignore case by default, so `Part.py` and `part.py` collide. Use
  lower-case `snake_case` names, and never rename a file by changing only its case.
- **Junk files:** `.DS_Store` and `Thumbs.db` are ignored; don't force-add them.

## Git rules (three people, one repo)

### Every time you start

```sh
git switch main
git pull --rebase
```

Never start work on a stale `main`.

### Work on a branch, not on main

- One branch per task, named `<your-name>/<topic>`, for example `leon/ujoint-cross`.
- Keep branches short-lived: merge within a day or two. Long branches are where conflicts come
  from.
- Merge to `main` through a GitHub pull request, so the others see what changed. Small, obviously
  safe changes (a typo, a note) may go straight to `main` after `git pull --rebase`.

### Committing

- Small commits that each do one thing, with a message that says what and why.
- Run `git status` and read `git diff --staged` before every commit. Stage files by name rather
  than `git add -A` when there is anything unexpected in the working tree.
- Never commit `.venv/`, caches, secrets, API keys or personal files. `.gitignore` covers the
  usual ones; check before adding new kinds of files.
- Regenerate a STEP file from its script in the same commit as the script change, so the two never
  disagree.

### Syncing a branch

```sh
git fetch
git rebase origin/main
```

Rebase your own branch onto `main` before opening a PR. Only rebase branches that nobody else is
working on.

### Never do these

- `git push --force` to `main` (on your own branch, use `--force-with-lease` only, and only if
  nobody else uses that branch).
- `git reset --hard`, `git clean -fd`, `git checkout -- .` or `git stash drop` on work that isn't
  yours or that you haven't looked at.
- Rewriting history that is already on GitHub `main`.
- Committing a merge with conflict markers (`<<<<<<<`) left in.

### Conflicts

- **Scripts and notes:** resolve them by hand, run the script, check the output, then continue.
- **STEP files (`cad/out/*.step`):** never merge them. Take either version, then rerun the
  script that produces the file and commit the regenerated output. `.gitattributes` marks them
  as binary so git won't try to merge them line by line.
- If you're unsure what the other person meant, ask them before resolving.

### Who owns what

Avoid two people editing the same file at the same time. Say in the group chat which part or
script you're taking. If you need to change someone else's file, tell them first.

## Rules for AI agents

- Follow everything above. In particular: pull before starting, work on a branch, and never
  force-push, hard-reset or delete files you didn't create in this session.
- Don't commit or push unless the person driving you asks for it.
- Don't merge pull requests; a human does that.
- End commit messages and PR descriptions with:
  `AI-assisted: drafted with <tool name>, reviewed and validated by a human.`
- Keep agent notes and design notes as `.md` files in this repo, next to what they describe (or
  in `notes/` if they're general). Don't leave important context only in a chat.
