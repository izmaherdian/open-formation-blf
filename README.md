# open-formation-blf

Velocity-free safe formation control for open multi-robot systems based on Barrier Lyapunov Functions (BLF) and a first-order passive damping filter, building upon and benchmarking against Şekercioğlu, De Carli, and Dimarogonas (2026).

## Structure

- `derivation/` — Theoretical derivation reports (`derivation-report-v0.{tex,pdf}`, `derivation-report-v1.{tex,pdf}`).
- `paper/` — Modular 6-page IEEE L-CSS manuscript (`main.tex`, `macros.tex`, `sections/`, `figures/`, `main.pdf`).
- `references/` — Local curated reference PDFs (not tracked in git; see `references/README.md`).
- `refs.bib` — Curated BibTeX bibliography for BLF and open multi-agent formation control.
- `sim/` — Python simulation workspace, verification tests, notes (`sim/NOTES.md`), and upstream baseline submodule (`sim/baselines/sekercioglu`; see `sim/README.md`).

## Status

Theoretical derivations, staged Python simulations (including 6-DoF quadrotor benchmarks and 15/15 automated `pytest` checks), and the 6-page IEEE L-CSS manuscript draft are complete.
