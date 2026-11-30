# Rubik's Cube Solver

A deterministic two-phase Rubik's Cube solver, written for make.fun's
"Build the best Rubik's Cube solver, 29 November 2026" bounty.

The program reads a set of scrambled 3x3 cubes (`<id>/cube.txt`, a 54-letter
facelet string in Kociemba's U, R, F, D, L, B order) and writes a solution
for each one (`<id>/solution.txt`, moves in the half-turn metric), budgeting
one run across the whole set.

## How it works

- **Cubie model** (`cube.mjs`, `facelet.mjs`): corner/edge permutation and
  orientation, parsed from the facelet string; an independent geometric
  facelet simulation replays and verifies every solution before it is
  written out.
- **Coordinates and tables** (`coords.mjs`): twist, flip, slice, corner
  permutation, U/D edge permutation and slice permutation coordinates with
  generated move tables. Pruning comes from pair tables (twist×slice,
  flip×slice, twist×flip, cornerPerm×slicePerm, edgePerm×slicePerm) plus an
  exact joint (twist, flip, slice) table built by breadth-first search
  through depth 7 — 13.2 million entries in a sparse hash — whose bound is
  combined with the pair bounds by maximum.
- **Search** (`search.mjs`): a standard two-phase seed solve guarantees an
  answer for every cube; a budgeted improvement hunt then looks for shorter
  solutions across six views of the cube (three phase axes × the cube and
  its inverse), iterating over (view, phase-1 depth) jobs that are resumable
  in fixed node slices, with a concentration phase that finishes the most
  promising jobs first.
- **Deterministic by construction**: every budget is a node count, never a
  wall-clock reading, so two executions write byte-identical outputs.

## Measured on the competition's practice set

- Score 749,299 of 1,000,000 (the house two-phase baseline scores 564,967)
- Solution lengths 16–20 moves against pars of 14–16
- Full set answered in about 35 seconds of the 60-second budget

## Running it

```
MAKEFUN_INPUT_DIR=<dir with i001..i010/cube.txt> \
MAKEFUN_OUTPUT_DIR=<output dir> \
node main.ts
```

Node 22, built-in modules only, no dependencies. MIT licensed.
