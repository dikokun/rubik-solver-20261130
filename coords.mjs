// Coordinates, move tables and pruning tables for the two-phase search.
//
// Phase 1 works on (twist, flip, slice): corner twist 0..2186, edge flip 0..2047, and the
// position set of the four slice edges (FR, FL, BL, BR) among the 12 edge positions,
// ranked as 494 minus the combination rank of the set, so the solved set {8,9,10,11}
// has coordinate 0 like every other goal coordinate. Alongside, the search tracks
// cornerPerm (0..40319) and three "ordered placement" coordinates of 11880 each: the
// positions of the four U edges, the four D edges and the four slice edges, in edge order.
// At a phase-1 endpoint (a state in the subgroup G1) those give the phase-2 coordinates
// directly: cornerPerm, the permutation of the eight U/D edges (0..40319) and the
// permutation of the slice edges inside the slice (0..23).
//
// Every table is generated at startup from the cubie move definitions: decode a coordinate
// to a representative cubie state, apply each move, encode again. Pruning tables are
// breadth-first distances on pairs of coordinates; the search takes the max of the
// applicable tables as its bound.

import { MOVES } from './cube.mjs';

export const SLICE_HOME = 0; // the slice rank below is mirrored so the home set is 0
export const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 7, 13, 16]; // U U2 U' D D2 D' R2 F2 L2 B2
const ALL_MOVES = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];

const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const BINOM = [];
for (let n = 0; n <= 12; n++) {
  BINOM.push([]);
  for (let k = 0; k <= 4; k++) {
    BINOM[n].push(k === 0 ? 1 : n < k ? 0 : (BINOM[n - 1][k - 1] + BINOM[n - 1][k]));
  }
}

// ---- permutation ranks (Lehmer codes) ----

function rankPerm(a) {
  const n = a.length;
  let rank = 0;
  for (let i = 0; i < n; i++) {
    let s = 0;
    for (let j = i + 1; j < n; j++) if (a[j] < a[i]) s++;
    rank += s * FACT[n - 1 - i];
  }
  return rank;
}

function unrankPerm(coord, n) {
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  const a = new Array(n);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const d = (coord / f) | 0;
    coord -= d * f;
    a[i] = avail.splice(d, 1)[0];
  }
  return a;
}

// ---- slice position set (495) ----

function rankSliceSet(positions) {
  // positions: the four positions holding slice edges, ascending.
  return BINOM[positions[0]][1] + BINOM[positions[1]][2] + BINOM[positions[2]][3] + BINOM[positions[3]][4];
}

function unrankSliceSet(coord) {
  const pos = new Array(4);
  let n = 11;
  for (let k = 4; k >= 1; k--) {
    while (BINOM[n][k] > coord) n--;
    pos[k - 1] = n;
    coord -= BINOM[n][k];
    n--;
  }
  return pos;
}

// ---- ordered placement of four edges (11880) ----

function rankPlacement(p) {
  const q1 = p[1] - (p[1] > p[0] ? 1 : 0);
  const q2 = p[2] - (p[2] > p[0] ? 1 : 0) - (p[2] > p[1] ? 1 : 0);
  const q3 = p[3] - (p[3] > p[0] ? 1 : 0) - (p[3] > p[1] ? 1 : 0) - (p[3] > p[2] ? 1 : 0);
  return p[0] * 990 + q1 * 90 + q2 * 9 + q3;
}

function unrankPlacement(coord) {
  const p = new Array(4);
  p[0] = (coord / 990) | 0;
  let rem = coord - p[0] * 990;
  const q1 = (rem / 90) | 0;
  rem -= q1 * 90;
  const q2 = (rem / 9) | 0;
  const q3 = rem - q2 * 9;
  const lift = (q, taken) => {
    let v = q;
    const sorted = taken.slice().sort((x, y) => x - y);
    for (const e of sorted) if (e <= v) v++;
    return v;
  };
  p[1] = lift(q1, [p[0]]);
  p[2] = lift(q2, [p[0], p[1]]);
  p[3] = lift(q3, [p[0], p[1], p[2]]);
  return p;
}

// ---- orientation coordinates ----

function encodeTwist(co) {
  let t = 0;
  for (let i = 0; i < 7; i++) t = t * 3 + co[i];
  return t;
}

function decodeTwist(coord) {
  const co = new Array(8);
  let sum = 0;
  for (let i = 6; i >= 0; i--) {
    co[i] = coord % 3;
    sum += co[i];
    coord = (coord / 3) | 0;
  }
  co[7] = (3 - (sum % 3)) % 3;
  return co;
}

function encodeFlip(eo) {
  let f = 0;
  for (let i = 0; i < 11; i++) f = f * 2 + eo[i];
  return f;
}

function decodeFlip(coord) {
  const eo = new Array(12);
  let sum = 0;
  for (let i = 10; i >= 0; i--) {
    eo[i] = coord & 1;
    sum += eo[i];
    coord >>= 1;
  }
  eo[11] = sum & 1;
  return eo;
}

// ---- coordinates of a cubie state ----

export function coordsFromCubie(c) {
  const posOf = new Array(12);
  for (let i = 0; i < 12; i++) posOf[c.ep[i]] = i;
  const slicePos = [];
  for (let i = 0; i < 12; i++) if (c.ep[i] >= 8) slicePos.push(i);
  return {
    tw: encodeTwist(c.co),
    fl: encodeFlip(c.eo),
    sl: 494 - rankSliceSet(slicePos),
    cp: rankPerm(c.cp),
    uP: rankPlacement([posOf[0], posOf[1], posOf[2], posOf[3]]),
    dP: rankPlacement([posOf[4], posOf[5], posOf[6], posOf[7]]),
    sP: rankPlacement([posOf[8], posOf[9], posOf[10], posOf[11]]),
  };
}

/** Phase-2 coordinates (edge permutation of the 8 U/D edges, slice permutation) at a
 *  phase-1 endpoint, from the tracked placement coordinates. placePos packs each
 *  placement coordinate's four positions into one integer (4 bits each), so this
 *  derivation is a handful of array reads with no allocation. */
export function endpointCoords(placePos, uP, dP, sP) {
  const pu = placePos[uP];
  const pd = placePos[dP];
  const edgeAt = new Array(8);
  for (let k = 0; k < 4; k++) {
    edgeAt[(pu >> (4 * k)) & 15] = k;
    edgeAt[(pd >> (4 * k)) & 15] = 4 + k;
  }
  const ps = placePos[sP];
  const sliceAt = new Array(4);
  for (let k = 0; k < 4; k++) sliceAt[((ps >> (4 * k)) & 15) - 8] = k;
  return { ep: rankPerm(edgeAt), sp: rankPerm(sliceAt) };
}

// ---- move tables ----

function buildMoveTables() {
  const twistMove = new Uint16Array(2187 * 18);
  for (let coord = 0; coord < 2187; coord++) {
    const co = decodeTwist(coord);
    for (let mv = 0; mv < 18; mv++) {
      const m = MOVES[mv];
      const nc = new Array(7);
      for (let i = 0; i < 7; i++) nc[i] = (co[m.cp[i]] + m.co[i]) % 3;
      twistMove[coord * 18 + mv] = encodeTwist(nc);
    }
  }
  const flipMove = new Uint16Array(2048 * 18);
  for (let coord = 0; coord < 2048; coord++) {
    const eo = decodeFlip(coord);
    for (let mv = 0; mv < 18; mv++) {
      const m = MOVES[mv];
      const ne = new Array(11);
      for (let i = 0; i < 11; i++) ne[i] = eo[m.ep[i]] ^ m.eo[i];
      flipMove[coord * 18 + mv] = encodeFlip(ne);
    }
  }
  const sliceMove = new Uint16Array(495 * 18);
  for (let coord = 0; coord < 495; coord++) {
    const inSet = new Array(12).fill(false);
    for (const p of unrankSliceSet(494 - coord)) inSet[p] = true;
    for (let mv = 0; mv < 18; mv++) {
      const m = MOVES[mv];
      const pos = [];
      for (let i = 0; i < 12; i++) if (inSet[m.ep[i]]) pos.push(i);
      sliceMove[coord * 18 + mv] = 494 - rankSliceSet(pos);
    }
  }
  const cpMove = new Uint16Array(40320 * 18);
  for (let coord = 0; coord < 40320; coord++) {
    const cp = unrankPerm(coord, 8);
    for (let mv = 0; mv < 18; mv++) {
      const m = MOVES[mv];
      const nc = new Array(8);
      for (let i = 0; i < 8; i++) nc[i] = cp[m.cp[i]];
      cpMove[coord * 18 + mv] = rankPerm(nc);
    }
  }
  const placeMove = new Uint16Array(11880 * 18);
  for (let coord = 0; coord < 11880; coord++) {
    const pos = unrankPlacement(coord);
    for (let mv = 0; mv < 18; mv++) {
      const m = MOVES[mv];
      const invEp = new Array(12);
      for (let i = 0; i < 12; i++) invEp[m.ep[i]] = i;
      const np = [invEp[pos[0]], invEp[pos[1]], invEp[pos[2]], invEp[pos[3]]];
      placeMove[coord * 18 + mv] = rankPlacement(np);
    }
  }
  const epMove = new Uint16Array(40320 * 18);
  for (let coord = 0; coord < 40320; coord++) {
    const a = unrankPerm(coord, 8);
    const ep = new Array(12);
    for (let i = 0; i < 8; i++) ep[i] = a[i];
    for (let i = 8; i < 12; i++) ep[i] = i;
    for (let mv = 0; mv < 18; mv++) {
      const m = MOVES[mv];
      const ne = new Array(12);
      for (let i = 0; i < 12; i++) ne[i] = ep[m.ep[i]];
      let ok = true;
      for (let i = 0; i < 8; i++) if (ne[i] >= 8) { ok = false; break; }
      epMove[coord * 18 + mv] = ok ? rankPerm(ne.slice(0, 8)) : 0;
    }
  }
  const spMove = new Uint16Array(24 * 18);
  for (let coord = 0; coord < 24; coord++) {
    const s = unrankPerm(coord, 4);
    const ep = new Array(12);
    for (let i = 0; i < 8; i++) ep[i] = i;
    for (let k = 0; k < 4; k++) ep[8 + k] = 8 + s[k];
    for (let mv = 0; mv < 18; mv++) {
      const m = MOVES[mv];
      const ne = new Array(12);
      for (let i = 0; i < 12; i++) ne[i] = ep[m.ep[i]];
      let ok = true;
      for (let i = 8; i < 12; i++) if (ne[i] < 8) { ok = false; break; }
      spMove[coord * 18 + mv] = ok ? rankPerm(ne.slice(8).map((x) => x - 8)) : 0;
    }
  }
  return { twistMove, flipMove, sliceMove, cpMove, placeMove, epMove, spMove };
}

// ---- pruning tables (BFS distances on coordinate pairs) ----

function buildPrune(moveA, sizeA, moveB, sizeB, moves) {
  const dist = new Uint8Array(sizeA * sizeB).fill(255);
  dist[0] = 0;
  let frontier = [0];
  let depth = 0;
  while (frontier.length > 0) {
    depth++;
    const next = [];
    for (let fi = 0; fi < frontier.length; fi++) {
      const idx = frontier[fi];
      const a = (idx / sizeB) | 0;
      const b = idx - a * sizeB;
      const aBase = a * 18;
      const bBase = b * 18;
      for (let mi = 0; mi < moves.length; mi++) {
        const mv = moves[mi];
        const nIdx = moveA[aBase + mv] * sizeB + moveB[bBase + mv];
        if (dist[nIdx] === 255) {
          dist[nIdx] = depth;
          next.push(nIdx);
        }
      }
    }
    frontier = next;
  }
  return dist;
}

// ---- exact joint phase-1 pruning table (BFS in (twist, flip, slice) space) ----
//
// The pair tables above project the phase-1 state onto two coordinates at a time; the
// joint table stores the EXACT distance to the G1 set (twist = 0, flip = 0, slice home)
// in the full (twist, flip, slice) quotient space, for every state within a fully
// completed BFS layer. The quotient graph is well defined because each coordinate's
// transition depends only on that coordinate, and any real path to G1 projects to a
// quotient path of the same length, so the stored distance never exceeds the true
// phase-1 distance: the bound is admissible. States are stored sparsely in an
// open-addressed hash (2^25 slots, Uint32 keys, Uint8 distances). BFS completes full
// layers while the entry cap lasts; a layer the cap interrupts does not count, and a
// lookup miss then returns (completedLayers + 1), which is still a valid lower bound
// because every unstored state lies beyond the last fully stored layer. The cap is a
// pure count, never a clock, so the table is identical on every run.

export const JOINT_LOG = 25;
export const JOINT_SIZE = 1 << JOINT_LOG;
export const JOINT_MASK = JOINT_SIZE - 1;
export const JOINT_SHIFT = 32 - JOINT_LOG;
const JOINT_EMPTY = 0xFFFFFFFF;
const JOINT_MAX_ENTRIES = Math.floor(JOINT_SIZE * 0.7);
const IDX_STRIDE_FL = 495;          // slice coordinate range
const IDX_STRIDE_TW = 2048 * 495;   // flip coordinate range times slice range

export function jointIndex(tw, fl, sl) {
  return tw * IDX_STRIDE_TW + fl * IDX_STRIDE_FL + sl;
}

export function jointHash(idx) {
  return (Math.imul(idx, 2654435761) >>> 0) >>> JOINT_SHIFT;
}

/** Bound from the joint table: the exact stored distance on a hit, else T.jointMiss. */
export function jointBound(T, tw, fl, sl) {
  const idx = jointIndex(tw, fl, sl);
  const keys = T.jointKeys;
  let h = jointHash(idx);
  while (true) {
    const k = keys[h];
    if (k === idx) return T.jointDist[h];
    if (k === JOINT_EMPTY) return T.jointMiss;
    h = (h + 1) & JOINT_MASK;
  }
}

function buildJoint(mv) {
  const TW = mv.twistMove, FL = mv.flipMove, SL = mv.sliceMove;
  const keys = new Uint32Array(JOINT_SIZE).fill(JOINT_EMPTY);
  const dist = new Uint8Array(JOINT_SIZE);
  const insert = (idx, depth) => {
    let h = jointHash(idx);
    while (true) {
      const k = keys[h];
      if (k === JOINT_EMPTY) { keys[h] = idx; dist[h] = depth; return true; }
      if (k === idx) return false;
      h = (h + 1) & JOINT_MASK;
    }
  };
  insert(0, 0);
  let entries = 1;
  let frontier = new Uint32Array(1 << 16);
  frontier[0] = 0;
  let fLen = 1;
  let next = new Uint32Array(1 << 16);
  let completedLayers = 0;
  while (fLen > 0) {
    // Never start a layer that cannot possibly fit: each frontier state adds at
    // most 18 entries, so if that worst case exceeds the cap the layer could only
    // be interrupted — and an interrupted layer's entries would return exactly the
    // miss bound anyway, so generating them buys nothing.
    if (entries + fLen * 18 > JOINT_MAX_ENTRIES) break;
    let nLen = 0;
    let capped = false;
    for (let i = 0; i < fLen && !capped; i++) {
      const idx = frontier[i];
      const tw = (idx / IDX_STRIDE_TW) | 0;
      const rem = idx - tw * IDX_STRIDE_TW;
      const fl = (rem / IDX_STRIDE_FL) | 0;
      const sl = rem - fl * IDX_STRIDE_FL;
      const twB = tw * 18, flB = fl * 18, slB = sl * 18;
      for (let mvx = 0; mvx < 18; mvx++) {
        const nidx = TW[twB + mvx] * IDX_STRIDE_TW + FL[flB + mvx] * IDX_STRIDE_FL + SL[slB + mvx];
        if (insert(nidx, completedLayers + 1)) {
          entries++;
          if (entries > JOINT_MAX_ENTRIES) { capped = true; break; }
          if (nLen === next.length) {
            const bigger = new Uint32Array(next.length * 2);
            bigger.set(next);
            next = bigger;
          }
          next[nLen++] = nidx;
        }
      }
    }
    if (capped) break; // the interrupted layer does not count as completed
    completedLayers++;
    const swap = frontier;
    frontier = next;
    next = swap;
    fLen = nLen;
  }
  return { jointKeys: keys, jointDist: dist, jointMiss: completedLayers + 1, jointLayers: completedLayers, jointEntries: entries };
}

/** Generate every table the search needs. Returns the table set. */
export function buildTables() {
  const mv = buildMoveTables();
  const placePos = new Uint16Array(11880);
  for (let coord = 0; coord < 11880; coord++) {
    const p = unrankPlacement(coord);
    placePos[coord] = p[0] | (p[1] << 4) | (p[2] << 8) | (p[3] << 12);
  }
  mv.placePos = placePos;
  const pruneTS = buildPrune(mv.twistMove, 2187, mv.sliceMove, 495, ALL_MOVES);
  const pruneFS = buildPrune(mv.flipMove, 2048, mv.sliceMove, 495, ALL_MOVES);
  const pruneTF = buildPrune(mv.twistMove, 2187, mv.flipMove, 2048, ALL_MOVES);
  const pruneCS = buildPrune(mv.cpMove, 40320, mv.spMove, 24, P2_MOVES);
  const pruneES = buildPrune(mv.epMove, 40320, mv.spMove, 24, P2_MOVES);
  const joint = buildJoint(mv);
  return { ...mv, pruneTS, pruneFS, pruneTF, pruneCS, pruneES, ...joint };
}
