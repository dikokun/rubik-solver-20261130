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

// Total node attempts for the whole set, split 5% seed / 70% improvement / 25%
// concentration chunks (leftovers roll forward). Set from the measured rate on the
// build machine: with the exact joint phase-1 table probed on near-bound children,
// the search sustains ~9.4M attempts/second and table generation takes ~3.9 s, so
// 285M attempts is ~30 s of search, ~34 s total on the practice set; the worst of
// 20 random 10-cube batches at this budget stays under ~40 s, keeping a wide
// margin under the 60 s grader wall even on a slower core.
const TOTAL_ATTEMPTS = 285_000_000;
const SEED_CAP = Math.floor(TOTAL_ATTEMPTS * 0.05 / 10);       // per cube
const IMPROVE_CAP = Math.floor(TOTAL_ATTEMPTS * 0.70 / 10);    // per cube
const EXTRA_CHUNK = Math.floor(TOTAL_ATTEMPTS * 0.25 / 40);    // per chunk
const EXTRA_CAP = Math.floor(TOTAL_ATTEMPTS * 0.05);           // per cube across chunks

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
    if (w.incumbent.length > p.incumbent.length ||
      (w.incumbent.length === p.incumbent.length && w.extraChunks < p.extraChunks)) {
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
