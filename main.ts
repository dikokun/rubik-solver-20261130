// Rubik's cube solver entry: reads every instance under the input directory, solves each
// cube with a two-phase search plus a budgeted improvement hunt, and writes solution.txt
// for each. All search budgets are deterministic node-attempt counts (see search.mjs), so
// two runs on the same input write byte-identical files; the total attempt budget below
// is sized from a measured attempts/second rate so the whole set finishes well inside
// the 60 second wall, table generation included.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { buildTables } from './coords.mjs';
import { createWork, seedWork, improveWork, concentrateWork } from './search.mjs';
import { verifySolution } from './facelet.mjs';
import { movesToString } from './cube.mjs';

// Total node attempts for the whole set, split 5% seed / 45% improvement / 50%
// concentration chunks (leftovers roll forward). The split follows a v3 profile
// of the v2 allocation: a flat improvement allotment is mostly spent proving
// impossible targets on cubes that are already good, while the hard cubes keep
// improving deep into concentration — one profiled cube fell from 19 to 15
// moves between 32M and 65M cumulative attempts, all of it in concentration
// chunks. So the improvement pass is kept short (it is the descent engine) and
// the bulk of the pool goes to concentration, longest-incumbent-first, with a
// per-cube cap high enough for one hard cube to soak a quarter of the pool.
// v5 experiment log (each variant graded on the practice set, official scorer;
// random-set figures are the seeded 200-cube harness, seed 987654321):
// - v5a (split 5/18/77, cap 40%, stronger lb0): 729,553 — REGRESSED. Cutting
//   the improvement pass starved i002 (17->19) and i003 (16->18); the slice
//   round-robin descent does real work that whole-job concentration does not
//   replace. Allocation restored to the v4 split from v5b on.
// - v5b (v4 split + stronger lb0 in search.mjs — the root lower bound also
//   takes the corner-permutation / placement total-length distances, which
//   only sharpens the concentration gap order): 754,830 — exact tie with
//   v3/v4; the lb0 change is kept (sound, free) but moves nothing alone.
// - v5c (v5b + ordered children: every frame's surviving children are stored
//   sorted by bound and explored best-first, endpoints ordered by phase-2
//   bound — see search.mjs): 760,524 practice (i008 19->18); random set
//   828,342 vs v3's 825,848 and v4's 825,333. The ordering gain is real.
// - v5d (v5c + budget 330M -> 360M): 786,778 practice (i004 19->15 on top of
//   v5c's i008 win); random set 830,232, mean length 17.05, worst batch
//   49.9 s. Without the ordering, 360M alone changed nothing in v4's tests;
//   with it, the extra attempts reach solutions the old walk order missed.
//   v5d is the shipped v5 configuration.
// Budget size: the search sustains ~9.2M attempts/second on the build machine
// (worst random batch ~8.2M/s) and table generation takes ~5.3 s, so 360M
// attempts is ~39-43 s of search; the worst of 20 random batches measured
// 49.9 s, inside the 60 s grader wall with margin.
const TOTAL_ATTEMPTS = 360_000_000;
const SEED_CAP = Math.floor(TOTAL_ATTEMPTS * 0.05 / 10);       // per cube
const IMPROVE_CAP = Math.floor(TOTAL_ATTEMPTS * 0.45 / 10);    // per cube
const EXTRA_CHUNK = Math.floor(TOTAL_ATTEMPTS * 0.50 / 40);    // per chunk
const EXTRA_CAP = Math.floor(TOTAL_ATTEMPTS * 0.25);           // per cube across chunks

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

const T = buildTables();
const ids = readdirSync(I).sort();
const pool = { count: 0 };
const works = ids.map((id) => {
  const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  return { id, work: createWork(T, facelets) };
});

// Seed pass, in input order. A seed that fails inside its cap is retried with a much
// larger one: an unanswered instance forfeits the whole entry, so the seed has first
// claim on the pool.
for (const { work } of works) {
  if (!seedWork(work, pool, SEED_CAP)) {
    if (!seedWork(work, pool, Math.floor(TOTAL_ATTEMPTS * 0.05))) {
      seedWork(work, pool, TOTAL_ATTEMPTS);
    }
  }
}

// Improvement pass: a fixed allotment per cube, in input order.
for (const { work } of works) {
  if (work.incumbent !== null) improveWork(work, pool, IMPROVE_CAP);
}

// Concentration phase: the leftover pool goes in chunks to the cubes with the
// longest incumbents (ties: fewest chunks used, then lowest input index), but each
// chunk is spent by concentrateWork — whole jobs run to completion in hot-first,
// smallest-gap order — instead of more round-robin slices.
let guard = 0;
while (pool.count < TOTAL_ATTEMPTS && guard++ < 100000) {
  let pick = -1;
  for (let i = 0; i < works.length; i++) {
    const w = works[i].work;
    if (w.incumbent === null || w.exhausted || w.extraChunks * EXTRA_CHUNK >= EXTRA_CAP) continue;
    if (pick < 0) { pick = i; continue; }
    const p = works[pick].work;
    // Gap-aware order (v4): the cube furthest from its proven lower bound has
    // the most score still on the table; ties fall back to the longest
    // incumbent, then to the cube that has soaked the fewest chunks.
    const gapW = w.incumbent.length - w.lb0;
    const gapP = p.incumbent.length - p.lb0;
    if (gapW > gapP ||
      (gapW === gapP && w.incumbent.length > p.incumbent.length) ||
      (gapW === gapP && w.incumbent.length === p.incumbent.length && w.extraChunks < p.extraChunks)) {
      pick = i;
    }
  }
  if (pick < 0) break;
  const w = works[pick].work;
  w.extraChunks++;
  concentrateWork(w, pool, Math.min(EXTRA_CHUNK, TOTAL_ATTEMPTS - pool.count));
}

// Write the answers. Every incumbent was replay-verified when accepted; verify once
// more here, and fall back to the seed solution if anything is off.
for (const { id, work } of works) {
  let moves = work.incumbent;
  if (moves === null || !verifySolution(work.facelets, moves)) moves = work.seedSolution;
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), (moves === null ? '' : movesToString(moves)) + '\n');
  console.error(`${id}: ${moves === null ? 'UNSOLVED' : moves.length + ' moves'} (pool used ${pool.count})`);
}
