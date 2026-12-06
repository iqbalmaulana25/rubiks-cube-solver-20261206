# Rubik's Cube Solver — make.fun rubiks-cube-solver-01-run-20261206

[![make.fun](https://img.shields.io/badge/make.fun-bounty-blue)](https://make.fun/c/rubiks-cube-solver-01-run-20261206)

Entry for the [make.fun Rubik's Cube solver bounty](https://make.fun/c/rubiks-cube-solver-01-run-20261206)
(rubiks-cube-solver-01-run-20261206): one program answers 10 scrambled
3x3x3 cubes in a single run, writing the shortest solving move string
it can find for each to `/output/<id>/solution.txt`.

## How it works

Kociemba's two-phase algorithm, implemented from scratch in
`solver.mjs`, driven by `main.ts`:

- **Phase 1** drives the cube into the subgroup `<U, D, R2, F2, L2, B2>`
  (edges oriented, corners oriented, middle-slice edges in the slice)
  with iterative deepening and pruning tables; **phase 2** finishes
  inside that subgroup.
- **Lean phase 1:** only flip/twist/slice are tracked per search node
  (3 table lookups). The phase-2 coordinates are replayed from the
  path only when a phase-1 solution is reached, once per solution —
  the previous build tracked 7 coordinates per node and ran ~7x
  slower per node, which timed it out on the wall.
- **Six orientations:** the cube as drawn, its inverse, and whole-cube
  rotations of both (the other two U/D axes). The same position
  decomposes differently against a different axis, and the shortest
  of the answers wins. Every later orientation hunts only for
  solutions strictly shorter than the best so far.
- **Self-limiting and deterministic:** the search is budgeted purely
  by counted search nodes (12,000,000 per cube), never by the wall
  clock, so two executions on the same set write byte-identical
  answers. No clock reads, no network, no I/O beyond `/input` and
  `/output`.

## Local results (kit practice set)

```
node cli/makefun.mjs grade-local --kit . --bot . --driver process
score 700906 (house baseline two-phase 1.0.0: 585405)
answered 10/10, passed 1
execution 1: 7.9 s, execution 2: 8.5 s of the 60 s wall budget
```

30M nodes/cube was measured at 17.1 s with an identical score, so
the improvement search saturates — the extra nodes buy nothing and
12M keeps the larger runtime margin for a harder final set and a
slower grading machine.

## Layout

- `main.ts` — entrypoint: reads every `/input/<id>/cube.txt`, writes
  `/output/<id>/solution.txt`.
- `solver.mjs` — the two-phase solver (cube model, coordinates, move
  and pruning tables, search, orientations).
- `LICENSE` — MIT (starter licence).
