// The two-phase search: seed solve plus a budgeted improvement hunt.
//
// A job is one (view, phase-1 depth d) search for a solution of total length at most T:
// phase 1 walks exactly d moves into the subgroup G1 (twist = flip = 0, slice edges in
// the slice), then phase 2 finishes inside G1 within the remaining T - d moves. Jobs are
// resumable: the depth-first search keeps an explicit stack in a flat Int32Array, so a
// job can be suspended after a fixed slice of node attempts and resumed later with no
// loss. All budgets are attempt counts — one attempt is one child state examined, plus
// one charge per phase-2 root — never wall-clock time, so runs are deterministic.
//
// Six views: the three choices of which face pair is the phase axis (whole-cube
// rotations) times the cube and its inverse. A solution found in a view is mapped back
// to the original cube's notation and replay-verified before it is ever used.

import { coordsFromCubie, endpointCoords, jointBound, JOINT_BITS_MASK, JOINT_SMALL_MASK, JOINT_SMALL_SHIFT, SLICE_HOME, P2_MOVES } from './coords.mjs';
import { fromFacelets, toFacelets, inverse, invertSequence } from './cube.mjs';
import { ROTATIONS, rotateString, verifySolution } from './facelet.mjs';

/** Last-layer bitset membership test, mirroring coords.mjs's jointBitIndex
 *  (same splitmix finalizer) but allocation-free for the hot loop.
 *  No false negatives. */
function jointBitHasInline(bitset, idx, bitsMask) {
  let x = idx ^ 0x9E3779B9;
  x ^= x >>> 16; x = Math.imul(x, 2246822507); x ^= x >>> 13; x = Math.imul(x, 3266489909); x ^= x >>> 16;
  const b = (x >>> 0) & bitsMask;
  return ((bitset[b >> 5] >>> (b & 31)) & 1) === 1;
}

const FS = 16; // frame stride in the stack
const K_KIND = 0, K_TW = 1, K_FL = 2, K_SL = 3, K_CP = 4, K_UP = 5, K_DP = 6, K_SP = 7,
  K_EP = 8, K_SPM = 9, K_LF = 10, K_NEXT = 11, K_DEPTH = 12,
  K_OCNT = 13, K_OIDX = 14, K_CBASE = 15;

// Ordered-child candidate storage (v5): when a frame is first visited, every
// legal child is evaluated once — with exactly the bounds the old in-order
// scan applied — and the survivors are stored in the job's candidate buffer,
// ordered by bound ascending, ties by move index. The DFS then explores the
// most promising child first instead of the lexicographically first survivor.
// Ordering changes only the order in which a job's tree is walked, never its
// contents: the same children pass the same bounds, every accepted solution
// is still replay-verified, and the walk stays fully deterministic (fixed
// keys, fixed tie-breaks, attempt-count budgets). For a job whose tree holds
// a solution, the dive reaches endpoint-rich regions first; for an exhausted
// job the only cost is the one full child evaluation per frame, which the old
// scan also paid across its visits.
const CAND_STRIDE = 8;                    // ints per candidate entry
const CAND_SLOT = CAND_STRIDE * 18;       // ints per frame slot (<= 18 children)
const CAND_SLOTS = 64;                    // frame slots covered (depth <= 18 + ~30)
const _candKeys = new Int32Array(18);     // build scratch (builds never nest)
const _candTmp = new Int32Array(CAND_STRIDE);

function h1Of(T, tw, fl, sl) {
  const a = T.pruneTS[tw * 495 + sl];
  const b = T.pruneFS[fl * 495 + sl];
  const c = T.pruneTF[tw * 2048 + fl];
  const pair = a > b ? (a > c ? a : c) : (b > c ? b : c);
  const j = jointBound(T, tw, fl, sl);
  return j > pair ? j : pair;
}

function h2Of(T, cp, ep, sp) {
  const a = T.pruneCS[cp * 24 + sp];
  const b = T.pruneES[ep * 24 + sp];
  return a > b ? a : b;
}

function pushFrame(job, kind) {
  const base = job.sp * FS;
  job.stack.fill(0, base, base + FS);
  job.stack[base + K_KIND] = kind;
  job.stack[base + K_LF] = -1;
  job.stack[base + K_OCNT] = -1; // candidate list not built yet
  job.stack[base + K_CBASE] = job.sp * CAND_SLOT;
  job.sp++;
  return base;
}

/** Create a job. If the root bound already fails, or a depth-0 endpoint settles it,
 *  the job is born done (with a solution only in the trivial solved case). */
export function makeJob(T, root, view, d, target) {
  const job = {
    T, view, d, target, limit2: target - d,
    stack: new Int32Array(FS * 256), sp: 0,
    path1: new Int32Array(32), path2: new Int32Array(40),
    cand: null, // ordered-child buffer, allocated on first frame build
    done: false, solution: null, attempts: 0,
  };
  if (h1Of(T, root.tw, root.fl, root.sl) > d) {
    job.done = true;
    return job;
  }
  // Total-length bound at birth: the corner permutation and each ordered
  // placement need at least their BFS distance in moves before the cube is
  // solved at all, so if any of them exceeds the job's total target the job
  // can never produce a solution inside it.
  if (T.pruneCP[root.cp] > target || T.prunePL[root.uP] > target ||
    T.prunePL[root.dP] > target || T.prunePL[root.sP] > target) {
    job.done = true;
    return job;
  }
  if (d === 0) {
    if (root.tw !== 0 || root.fl !== 0 || root.sl !== SLICE_HOME) {
      job.done = true;
      return job;
    }
    const { ep, sp } = endpointCoords(T.placePos, root.uP, root.dP, root.sP);
    if (h2Of(T, root.cp, ep, sp) > target) {
      job.done = true;
      return job;
    }
    if (root.cp === 0 && ep === 0 && sp === 0) {
      job.solution = [];
      job.done = true;
      return job;
    }
    const base = pushFrame(job, 1);
    job.stack[base + K_CP] = root.cp;
    job.stack[base + K_EP] = ep;
    job.stack[base + K_SPM] = sp;
    return job;
  }
  const base = pushFrame(job, 0);
  job.stack[base + K_TW] = root.tw;
  job.stack[base + K_FL] = root.fl;
  job.stack[base + K_SL] = root.sl;
  job.stack[base + K_CP] = root.cp;
  job.stack[base + K_UP] = root.uP;
  job.stack[base + K_DP] = root.dP;
  job.stack[base + K_SP] = root.sP;
  return job;
}

/** Sort a frame's freshly built candidate list by (key asc, move asc). */
function sortCand(cand, cbase, n) {
  for (let i = 1; i < n; i++) {
    const ki = _candKeys[i];
    const oi = cbase + i * CAND_STRIDE;
    for (let k = 0; k < CAND_STRIDE; k++) _candTmp[k] = cand[oi + k];
    let j = i - 1;
    while (j >= 0 && (_candKeys[j] > ki ||
      (_candKeys[j] === ki && cand[cbase + j * CAND_STRIDE] > _candTmp[0]))) {
      _candKeys[j + 1] = _candKeys[j];
      const oj = cbase + j * CAND_STRIDE;
      for (let k = 0; k < CAND_STRIDE; k++) cand[oj + CAND_STRIDE + k] = cand[oj + k];
      j--;
    }
    _candKeys[j + 1] = ki;
    const oj = cbase + (j + 1) * CAND_STRIDE;
    for (let k = 0; k < CAND_STRIDE; k++) cand[oj + k] = _candTmp[k];
  }
}

/** Build the ordered candidate list of a phase-1 frame: every legal child is
 *  evaluated once with the same bounds (and the same attempt charges) the old
 *  in-order scan applied across its visits; survivors are stored ordered by
 *  bound. At rem == 0 the candidates are phase-1 endpoints, ordered by their
 *  phase-2 bound; a solved endpoint finishes the job on the spot. */
function buildCandP1(job, pool, base) {
  const T = job.T, ST = job.stack;
  const TW = T.twistMove, FL = T.flipMove, SL = T.sliceMove, CP = T.cpMove, PL = T.placeMove;
  const PTS = T.pruneTS, PFS = T.pruneFS, PTF = T.pruneTF;
  const PCP = T.pruneCP, PPL = T.prunePL;
  const JMISS = T.jointMiss, JLAY = T.jointLayers, JBL = T.jointBitsetLive;
  const JSK = T.jointSmallKeys, JSD = T.jointSmallDist, JBS = T.jointBitset;
  const JSSH = JOINT_SMALL_SHIFT, JSMSK = JOINT_SMALL_MASK, JBM = JOINT_BITS_MASK;
  const depth = ST[base + K_DEPTH];
  const lf = ST[base + K_LF];
  const tw0 = ST[base + K_TW], fl0 = ST[base + K_FL], sl0 = ST[base + K_SL];
  const cp0 = ST[base + K_CP], up0 = ST[base + K_UP], dp0 = ST[base + K_DP], sp0 = ST[base + K_SP];
  const rem = job.d - depth - 1;
  if (job.cand === null) job.cand = new Int32Array(CAND_SLOTS * CAND_SLOT);
  const cand = job.cand;
  const cbase = ST[base + K_CBASE];
  let n = 0;
  for (let mv = 0; mv < 18; mv++) {
    const face = (mv / 3) | 0;
    if (face === lf) continue;
    if (lf >= 0 && face === ((lf + 3) % 6) && lf < face) continue;
    pool.count++;
    job.attempts++;
    const tw = TW[tw0 * 18 + mv];
    const fl = FL[fl0 * 18 + mv];
    const sl = SL[sl0 * 18 + mv];
    // Pair bounds with early exit: on the profiled stuck cubes the first
    // table alone prunes a third of all children, so later lookups are only
    // paid for children still alive.
    let h = PTS[tw * 495 + sl];
    if (h > rem) continue;
    const hB = PFS[fl * 495 + sl];
    if (hB > h) { h = hB; if (h > rem) continue; }
    const hC = PTF[tw * 2048 + fl];
    if (hC > h) { h = hC; if (h > rem) continue; }
    // Exact joint (twist, flip, slice) bound, rem-aware (see coords.mjs):
    // probed only when the pair bounds left the child alive and the child
    // sits near the bound — the joint bound exceeds the pair max by at most
    // 3 on sampled states, so when the pair max is 4 or more below rem the
    // probe could essentially never prune, and skipping it costs nothing
    // measurable (the applied bound stays admissible: both tables are
    // admissible and a skipped probe falls back to the pair max). Skipped
    // too when rem >= miss bound, where no joint value can exceed rem, and
    // at rem = 0, where pair max 0 already means the goal state itself.
    // Storage is split by layer: the small hash (inner layers, exact
    // distances) answers most probes; at rem == last layer a small-hash
    // miss is settled by the last layer's hash bitset — one memory access,
    // no probe chain. A set bit means the state is in the last layer (or a
    // ~1% false positive, which just returns the layer number as the
    // bound: still admissible, a slightly weaker prune); a clear bit
    // proves the state lies beyond the last layer.
    if (rem > 0 && rem < JMISS && h >= rem - 3) {
      const idx = tw * 1013760 + fl * 495 + sl;
      let slot = (Math.imul(idx, 2654435761) >>> 0) >>> JSSH;
      let j = -1;
      while (true) {
        const k = JSK[slot];
        if (k === idx) { j = JSD[slot]; break; }
        if (k === 0xFFFFFFFF) break;
        slot = (slot + 1) & JSMSK;
      }
      if (j < 0) {
        if (rem < JLAY) {
          j = JLAY; // not in an inner layer: distance >= last layer > rem
        } else if (JBL && jointBitHasInline(JBS, idx, JBM)) {
          j = JLAY;
        } else {
          j = JMISS;
        }
      }
      if (j > rem) continue;
      if (j > h) h = j; // finer ordering key where the probe ran
    }
    const cp = CP[cp0 * 18 + mv];
    const up = PL[up0 * 18 + mv];
    const dp = PL[dp0 * 18 + mv];
    const spp = PL[sp0 * 18 + mv];
    if (rem === 0) {
      if (tw === 0 && fl === 0 && sl === SLICE_HOME) {
        const end = endpointCoords(T.placePos, up, dp, spp);
        const h2 = h2Of(T, cp, end.ep, end.sp);
        if (h2 <= job.limit2) {
          if (cp === 0 && end.ep === 0 && end.sp === 0) {
            job.path1[depth] = mv;
            job.solution = Array.from(job.path1.slice(0, job.d));
            job.done = true;
            ST[base + K_OCNT] = 0;
            return;
          }
          const o = cbase + n * CAND_STRIDE;
          cand[o] = mv; cand[o + 1] = cp; cand[o + 2] = end.ep; cand[o + 3] = end.sp;
          cand[o + 4] = 0; cand[o + 5] = 0; cand[o + 6] = 0; cand[o + 7] = 0;
          _candKeys[n] = h2;
          n++;
        }
      }
      continue;
    }
    // Total-length bound: from this child, any completion inside the job
    // still needs at least the corner-permutation / placement distances
    // in total moves; the job has rem + limit2 left. (At rem == 0 the
    // phase-2 pair tables already dominate these, so this is only here.)
    const tot = rem + job.limit2;
    if (PCP[cp] > tot || PPL[up] > tot || PPL[dp] > tot || PPL[spp] > tot) continue;
    const o = cbase + n * CAND_STRIDE;
    cand[o] = mv; cand[o + 1] = tw; cand[o + 2] = fl; cand[o + 3] = sl;
    cand[o + 4] = cp; cand[o + 5] = up; cand[o + 6] = dp; cand[o + 7] = spp;
    _candKeys[n] = h;
    n++;
  }
  sortCand(cand, cbase, n);
  ST[base + K_OCNT] = n;
}

/** Build the ordered candidate list of a phase-2 frame, same discipline as
 *  buildCandP1 with the phase-2 pair bounds; a child that solves the cube
 *  finishes the job on the spot. */
function buildCandP2(job, pool, base) {
  const T = job.T, ST = job.stack;
  const CP = T.cpMove, EP = T.epMove, SP = T.spMove;
  const PCS = T.pruneCS, PES = T.pruneES;
  const depth = ST[base + K_DEPTH];
  const lf = ST[base + K_LF];
  const cp0 = ST[base + K_CP], ep0 = ST[base + K_EP], spm0 = ST[base + K_SPM];
  const rem = job.limit2 - depth - 1;
  if (job.cand === null) job.cand = new Int32Array(CAND_SLOTS * CAND_SLOT);
  const cand = job.cand;
  const cbase = ST[base + K_CBASE];
  let n = 0;
  for (let ci = 0; ci < 10; ci++) {
    const mv = P2_MOVES[ci];
    const face = (mv / 3) | 0;
    if (face === lf) continue;
    if (lf >= 0 && face === ((lf + 3) % 6) && lf < face) continue;
    pool.count++;
    job.attempts++;
    const cp = CP[cp0 * 18 + mv];
    const ep = EP[ep0 * 18 + mv];
    const spm = SP[spm0 * 18 + mv];
    let h = PCS[cp * 24 + spm];
    if (h > rem) continue;
    const hB = PES[ep * 24 + spm];
    if (hB > h) { h = hB; if (h > rem) continue; }
    if (cp === 0 && ep === 0 && spm === 0) {
      job.path2[depth] = mv;
      job.solution = Array.from(job.path1.slice(0, job.d)).concat(Array.from(job.path2.slice(0, depth + 1)));
      job.done = true;
      ST[base + K_OCNT] = 0;
      return;
    }
    if (rem === 0) continue;
    const o = cbase + n * CAND_STRIDE;
    cand[o] = mv; cand[o + 1] = cp; cand[o + 2] = ep; cand[o + 3] = spm;
    cand[o + 4] = 0; cand[o + 5] = 0; cand[o + 6] = 0; cand[o + 7] = 0;
    _candKeys[n] = h;
    n++;
  }
  sortCand(cand, cbase, n);
  ST[base + K_OCNT] = n;
}

/** Run a job until it finishes or the shared pool reaches `limit` attempts. */
export function runJob(job, pool, limit) {
  const ST = job.stack;
  while (!job.done && job.sp > 0) {
    if (pool.count >= limit) return;
    const base = (job.sp - 1) * FS;
    if (ST[base + K_OCNT] < 0) {
      if (ST[base + K_KIND] === 0) buildCandP1(job, pool, base);
      else buildCandP2(job, pool, base);
      if (job.done) return;
    }
    const oidx = ST[base + K_OIDX];
    if (oidx >= ST[base + K_OCNT]) { job.sp--; continue; }
    ST[base + K_OIDX] = oidx + 1;
    const cand = job.cand;
    const o = ST[base + K_CBASE] + oidx * CAND_STRIDE;
    const mv = cand[o];
    const face = (mv / 3) | 0;
    const depth = ST[base + K_DEPTH];
    if (ST[base + K_KIND] === 0) {
      job.path1[depth] = mv;
      if (job.d - depth - 1 === 0) {
        // Endpoint candidate: entering its phase 2 costs one root charge,
        // exactly as the old scan charged when the endpoint passed.
        pool.count++;
        job.attempts++;
        const nb = pushFrame(job, 1);
        ST[nb + K_CP] = cand[o + 1];
        ST[nb + K_EP] = cand[o + 2];
        ST[nb + K_SPM] = cand[o + 3];
        ST[nb + K_LF] = face;
      } else {
        const nb = pushFrame(job, 0);
        ST[nb + K_TW] = cand[o + 1];
        ST[nb + K_FL] = cand[o + 2];
        ST[nb + K_SL] = cand[o + 3];
        ST[nb + K_CP] = cand[o + 4];
        ST[nb + K_UP] = cand[o + 5];
        ST[nb + K_DP] = cand[o + 6];
        ST[nb + K_SP] = cand[o + 7];
        ST[nb + K_LF] = face;
        ST[nb + K_DEPTH] = depth + 1;
      }
    } else {
      job.path2[depth] = mv;
      const nb = pushFrame(job, 1);
      ST[nb + K_CP] = cand[o + 1];
      ST[nb + K_EP] = cand[o + 2];
      ST[nb + K_SPM] = cand[o + 3];
      ST[nb + K_LF] = face;
      ST[nb + K_DEPTH] = depth + 1;
    }
  }
  if (job.sp === 0) job.done = true;
}

// ---- views ----

/** The six views of a cube: for each of the cube and its inverse, the three axis
 *  rotations. Each view carries its root coordinates and its move map back. */
export function buildViews(facelets, cubie) {
  const views = [];
  const invFacelets = toFacelets(inverse(cubie));
  for (const base of [{ fl: facelets, inv: false }, { fl: invFacelets, inv: true }]) {
    for (let r = 0; r < 3; r++) {
      const str = r === 0 ? base.fl : rotateString(base.fl, ROTATIONS[r].perm);
      const c = fromFacelets(str);
      views.push({
        root: coordsFromCubie(c),
        moveMapBack: ROTATIONS[r].moveMapBack,
        inverse: base.inv,
      });
    }
  }
  return views;
}

/** Map a solution found in a view back to the original cube's move notation. */
export function mapBack(view, moves) {
  const mapped = moves.map((m) => view.moveMapBack[m]);
  return view.inverse ? invertSequence(mapped) : mapped;
}

// ---- per-cube work: seed, then improvement ----

const ORD_DEPTHS = [10, 11, 9, 12, 8, 13, 7, 6, 5, 4, 3, 2, 1, 0];
const DEEP_DEPTHS = [14, 15, 16, 17, 18];

export function createWork(T, facelets) {
  const cubie = fromFacelets(facelets);
  const views = buildViews(facelets, cubie);
  // A valid lower bound on the optimal solution length: in every view's frame
  // a solution must first reach that view's G1 subgroup, which takes at least
  // the view root's phase-1 bound, and the total length is at least that
  // prefix. Used only to order the concentration phase by remaining gap.
  let lb0 = 0;
  for (const v of views) {
    const h = h1Of(T, v.root.tw, v.root.fl, v.root.sl);
    if (h > lb0) lb0 = h;
  }
  // Total-length lower bounds from the cube's own placement coordinates: any
  // solution must bring the corner permutation and each ordered placement
  // home, one move at a time, so the total length is at least each BFS
  // distance. (Frame-independent: whole-cube rotations conjugate the
  // permutation and inversion reverses paths, both preserve distance in the
  // full 18-move graph.) These can exceed the phase-1 bound when a cube's
  // placements are far from home even though its orientations are close.
  const own = coordsFromCubie(cubie);
  const tot = Math.max(T.pruneCP[own.cp], T.prunePL[own.uP], T.prunePL[own.dP], T.prunePL[own.sP]);
  if (tot > lb0) lb0 = tot;
  return {
    T, facelets, cubie,
    views,
    lb0,
    incumbent: null,      // move array in the original frame, verified
    seedSolution: null,   // the first verified solution, kept as the fallback
    imp: null,            // improvement state
    exhausted: false,     // improvement queues drained at the current target
    extraChunks: 0,
    hot: [],              // (view, phase-1 depth) jobs that produced a win, first-win order
    conc: null,           // concentration-phase job order at the current target
  };
}

function acceptCandidate(work, candidate) {
  if (candidate === null) return false;
  if (work.incumbent !== null && candidate.length >= work.incumbent.length) return false;
  if (!verifySolution(work.facelets, candidate)) return false;
  work.incumbent = candidate;
  if (work.seedSolution === null) work.seedSolution = candidate;
  work.imp = null;
  work.conc = null;
  work.exhausted = false;
  return true;
}

/** Accept a solution produced by job (view, d); on a genuine improvement, remember
 *  the job as hot — the concentration phase retries hot jobs first at the next
 *  target, because a split that won once tends to sit next to the next win. */
function acceptFromJob(work, view, d, moves) {
  if (!acceptCandidate(work, mapBack(work.views[view], moves))) return false;
  if (!work.hot.some((hj) => hj.view === view && hj.d === d)) work.hot.push({ view, d });
  return true;
}

/** Seed solve: identity view, phase-1 depths ascending from the root bound, target 26,
 *  then 30 if the first round somehow exhausts. Spends at most `cap` pool attempts. */
export function seedWork(work, pool, cap) {
  const limit = pool.count + cap;
  const view = work.views[0];
  const root = view.root;
  const h1 = h1Of(work.T, root.tw, root.fl, root.sl);
  for (const target of [26, 30]) {
    for (let d = h1; d <= 18; d++) {
      if (pool.count >= limit) return work.incumbent !== null;
      const job = makeJob(work.T, root, 0, d, target);
      runJob(job, pool, limit);
      if (job.solution !== null) {
        if (acceptCandidate(work, mapBack(view, job.solution))) return true;
      }
    }
  }
  return work.incumbent !== null;
}

const SLICE_ATTEMPTS = 8192;

function genJobs(work) {
  const target = work.incumbent.length - 1;
  const imp = { ord: [], deep: [], ordIdx: 0, deepIdx: 0, turn: 0, pendingSolution: null };
  const add = (list, v, d) => {
    if (d > target) return;
    const job = makeJob(work.T, work.views[v].root, v, d, target);
    if (job.solution !== null) {
      imp.pendingSolution = { view: v, d, moves: job.solution };
      return;
    }
    if (!job.done) list.push(job);
  };
  for (const d of ORD_DEPTHS) for (let v = 0; v < 6; v++) add(imp.ord, v, d);
  for (const d of DEEP_DEPTHS) for (let v = 0; v < 6; v++) add(imp.deep, v, d);
  work.imp = imp;
  work.exhausted = imp.ord.length === 0 && imp.deep.length === 0 && !imp.pendingSolution;
}

/** Spend up to `cap` pool attempts improving the incumbent. Jobs run round-robin in
 *  fixed slices of SLICE_ATTEMPTS attempts, three ordinary slices per deep slice.
 *  (Measured against two completion-order variants on the practice set: this schedule
 *  scored best — the descent from the seed length finds dense solutions anywhere in
 *  the queue, while completion order burns the allotment re-proving early splits at
 *  every target level.) Returns true when the queues are exhausted at the target. */
export function improveWork(work, pool, cap) {
  const limit = pool.count + cap;
  while (pool.count < limit) {
    if (work.imp === null) genJobs(work);
    const imp = work.imp;
    if (imp.pendingSolution) {
      const { view, d, moves } = imp.pendingSolution;
      imp.pendingSolution = null;
      acceptFromJob(work, view, d, moves);
      continue;
    }
    // Pick the queue for this slice: three ordinary slices per deep slice.
    let useDeep = imp.turn % 4 === 3;
    let list = useDeep ? imp.deep : imp.ord;
    let idx = useDeep ? imp.deepIdx : imp.ordIdx;
    if (idx >= list.length) {
      useDeep = !useDeep;
      list = useDeep ? imp.deep : imp.ord;
      idx = useDeep ? imp.deepIdx : imp.ordIdx;
      if (idx >= list.length) {
        work.exhausted = true;
        return true;
      }
    }
    imp.turn++;
    const job = list[idx];
    runJob(job, pool, Math.min(limit, pool.count + SLICE_ATTEMPTS));
    if (job.done) {
      if (useDeep) imp.deepIdx++; else imp.ordIdx++;
      if (job.solution !== null) {
        // Retarget around the new incumbent and keep spending the allotment.
        acceptFromJob(work, job.view, job.d, job.solution);
      }
    }
  }
  return work.exhausted;
}

/** Concentration phase: spend up to `cap` pool attempts running whole jobs to
 *  completion in a fixed priority order, instead of round-robin slices. The v1
 *  diagnosis was that a winning job can sit deep inside one job's tree (tens of
 *  millions of attempts into a single in-order sweep), which thin slices starve;
 *  here each picked job runs until it finishes or the allotment ends. Order:
 *  first the hot jobs — (view, depth) pairs that produced an improvement at an
 *  earlier target for this cube, in first-win order — then the remaining live
 *  jobs by ascending gap, where a job's gap is its phase-1 depth minus the phase-1
 *  lower bound of its view's root (the most constrained splits first), ties by
 *  queue position. On every improvement the order is rebuilt for the new target.
 *  Deterministic throughout: node counts and fixed orders only. Returns true
 *  when every job is exhausted at the current target. */
export function concentrateWork(work, pool, cap) {
  const limit = pool.count + cap;
  while (pool.count < limit) {
    if (work.incumbent === null) return true;
    if (work.imp === null) genJobs(work);
    const imp = work.imp;
    if (imp.pendingSolution) {
      const { view, d, moves } = imp.pendingSolution;
      imp.pendingSolution = null;
      acceptFromJob(work, view, d, moves);
      continue;
    }
    if (work.conc === null) {
      const live = [];
      for (const job of imp.ord) if (!job.done) live.push(job);
      for (const job of imp.deep) if (!job.done) live.push(job);
      const hotRank = (job) => {
        for (let i = 0; i < work.hot.length; i++) {
          if (work.hot[i].view === job.view && work.hot[i].d === job.d) return i;
        }
        return -1;
      };
      const gap = (job) => {
        const root = work.views[job.view].root;
        return job.d - h1Of(work.T, root.tw, root.fl, root.sl);
      };
      const decorated = live.map((job, i) => ({ job, i, hot: hotRank(job), gap: gap(job) }));
      decorated.sort((a, b) => {
        if ((a.hot >= 0) !== (b.hot >= 0)) return a.hot >= 0 ? -1 : 1;
        if (a.hot >= 0 && a.hot !== b.hot) return a.hot - b.hot;
        if (a.gap !== b.gap) return a.gap - b.gap;
        return a.i - b.i;
      });
      work.conc = { jobs: decorated.map((x) => x.job), idx: 0 };
    }
    const conc = work.conc;
    if (conc.idx >= conc.jobs.length) {
      work.exhausted = true;
      return true;
    }
    const job = conc.jobs[conc.idx];
    runJob(job, pool, limit);
    if (job.done) {
      conc.idx++;
      if (job.solution !== null) acceptFromJob(work, job.view, job.d, job.solution);
    }
  }
  return work.exhausted;
}
