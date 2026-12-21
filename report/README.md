# Report

LaTeX sources of the report. `main.tex` holds the preamble, the shared notation and the list of
chapters. Each chapter is its own file in `chapters/`, so each of us mostly edits a different file.

| File | Task | Lead |
|---|---|---|
| `chapters/introduction.tex` | 6.2 | all 3 |
| `chapters/architecture.tex` | 6.3 | all 3 |
| `chapters/kinematics.tex` | 6.4 | Leon |
| `chapters/optimisation.tex` | 6.5 | Julian |
| `chapters/design.tex` | 6.6 | Igor |
| `chapters/conclusion.tex` | 6.7 | all 3 |

Figures go in `figures/` (`\includegraphics{name}` finds them without the folder name).
References go in `refs.bib`. Never commit the PDFs of papers.

## Build

From this folder, on Windows (MiKTeX) or macOS (MacTeX):

```sh
pdflatex main
bibtex main
pdflatex main
pdflatex main
```

Where `latexmk` works (macOS out of the box; Windows needs Strawberry Perl), `latexmk -pdf main`
does all four. Build files are ignored by git. Commit `main.pdf` only for the final version.

## Conventions

- Use the macros from `main.tex` (`\pose`, `\joints`, `\JA`, `\JB`, `\Lc`) so the notation
  matches across chapters. Add new shared symbols there, not in a chapter.
- Units through `siunitx`: `\SI{300}{mm}`, `\SI{90}{\degree}`.
- Cross-references with `\cref{sec:ik}`. Label as `sec:`, `fig:`, `tab:`, `eq:`.
- `\todo{...}` prints a red marker. There should be none left before submission.
