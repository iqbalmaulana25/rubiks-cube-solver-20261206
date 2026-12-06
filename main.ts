// Rubik's Cube solver entry for rubiks-cube-solver-01-run-20261206.
// Reads every instance under /input/<id>/cube.txt, writes the solving
// move string to /output/<id>/solution.txt. One fixed node budget per
// cube, counted in search nodes, never the wall clock, so two runs on
// the same set write byte-identical answers.
import { mkdirSync, readdirSync, readFileSync, statSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { cubeFromFacelets, initTables, moveName, solveCube } from './solver.mjs';

const INPUT = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUTPUT = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
// Search nodes per cube, split by solveCube over six orientations of
// the cube. Budget is counted in nodes, never the clock, so both
// grading executions write identical answers. Sized from measurement
// on the practice set: the lean phase-1 search runs ~17M nodes/s on
// this machine, so 12M nodes/cube keeps a 10-cube run near 8 s,
// inside the 60 s wall with room for a harder final set and a slower
// grading machine. (30M nodes/cube was measured at 17.1 s with an
// identical score of 700906: the improvement search saturates, so the
// extra nodes buy nothing.)
const NODES_PER_CUBE = 12000000;

initTables();
for (const id of readdirSync(INPUT).sort().filter((e) => statSync(join(INPUT, e)).isDirectory())) {
  const facelets = readFileSync(join(INPUT, id, 'cube.txt'), 'utf8').trim();
  const cube = cubeFromFacelets(facelets);
  if (cube === null) throw new Error(`${id}/cube.txt names no cube`);
  const moves = solveCube(cube, NODES_PER_CUBE) ?? [];
  mkdirSync(join(OUTPUT, id), { recursive: true });
  writeFileSync(join(OUTPUT, id, 'solution.txt'), moves.map(moveName).join(' ') + '\n');
}
