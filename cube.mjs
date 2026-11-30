// Cubie model of the 3x3x3 cube, in the conventions the competition's checker uses:
// facelet strings are 54 letters, faces in the order U, R, F, D, L, B, nine facelets each,
// row by row as the face is seen from outside (the net in the kit's subject file).
// Corners are numbered URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB (0..7) and edges
// UR, UF, UL, UB, DR, DF, DL, DB, FR, FL, BL, BR (0..11). A move is numbered
// face * 3 + power, face in URFDLB order, power 0 = clockwise quarter, 1 = half, 2 = counter-quarter.
//
// A cube state is { cp, co, ep, eo }: cp[i] is the corner cubie sitting at corner position i,
// co[i] its twist; ep/eo the same for edges. Multiplying state C by a move M gives the state
// after the move: cp'[i] = C.cp[M.cp[i]], co'[i] = (C.co[M.cp[i]] + M.co[i]) mod 3, edges alike.

export const FACES = 'URFDLB';

// The six clockwise quarter turns as cubie permutations and orientation changes.
export const BASIC = [
  // U
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  // R
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  // F
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  // D
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  // L
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  // B
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];

// All 18 moves as cubie states: MOVES[m] is the state of a solved cube after move m.
export const MOVES = (() => {
  const out = [];
  for (let f = 0; f < 6; f++) {
    let cur = identity();
    for (let p = 0; p < 3; p++) {
      cur = multiply(cur, BASIC[f]);
      out.push(cur);
    }
  }
  return out;
})();

export function identity() {
  return {
    cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
}

/** The state after applying move-state m to state c (c * m). */
export function multiply(c, m) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const from = m.cp[i];
    cp[i] = c.cp[from];
    co[i] = (c.co[from] + m.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    const from = m.ep[i];
    ep[i] = c.ep[from];
    eo[i] = (c.eo[from] + m.eo[i]) & 1;
  }
  return { cp, co, ep, eo };
}

/** Apply move number mv (0..17) to state c, in place; returns c. */
export function applyMove(c, mv) {
  const m = MOVES[mv];
  const cp = c.cp.slice(), co = c.co.slice(), ep = c.ep.slice(), eo = c.eo.slice();
  for (let i = 0; i < 8; i++) {
    const from = m.cp[i];
    c.cp[i] = cp[from];
    c.co[i] = (co[from] + m.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    const from = m.ep[i];
    c.ep[i] = ep[from];
    c.eo[i] = (eo[from] + m.eo[i]) & 1;
  }
  return c;
}

/** The inverse state: c * inverse(c) is the identity. */
export function inverse(c) {
  const out = identity();
  const invCp = new Array(8), invEp = new Array(12);
  for (let i = 0; i < 8; i++) invCp[c.cp[i]] = i;
  for (let i = 0; i < 12; i++) invEp[c.ep[i]] = i;
  for (let i = 0; i < 8; i++) {
    out.cp[i] = invCp[i];
    out.co[i] = (3 - c.co[invCp[i]]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    out.ep[i] = invEp[i];
    out.eo[i] = c.eo[invEp[i]];
  }
  return out;
}

export function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// Facelet tables: for each corner position, the three facelet indices (in the order the
// corner's colours are named) and likewise for edges. Facelet index = 9 * face + (n - 1),
// faces in URFDLB order.
const f = (face, n) => 9 * FACES.indexOf(face) + n - 1;
export const CORNER_FACELET = [
  [f('U', 9), f('R', 1), f('F', 3)], [f('U', 7), f('F', 1), f('L', 3)],
  [f('U', 1), f('L', 1), f('B', 3)], [f('U', 3), f('B', 1), f('R', 3)],
  [f('D', 3), f('F', 9), f('R', 7)], [f('D', 1), f('L', 9), f('F', 7)],
  [f('D', 7), f('B', 9), f('L', 7)], [f('D', 9), f('R', 9), f('B', 7)],
];
export const EDGE_FACELET = [
  [f('U', 6), f('R', 2)], [f('U', 8), f('F', 2)], [f('U', 4), f('L', 2)], [f('U', 2), f('B', 2)],
  [f('D', 6), f('R', 8)], [f('D', 2), f('F', 8)], [f('D', 4), f('L', 8)], [f('D', 8), f('B', 8)],
  [f('F', 6), f('R', 4)], [f('F', 4), f('L', 6)], [f('B', 6), f('L', 4)], [f('B', 4), f('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

/** The facelet string of a cubie state. */
export function toFacelets(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) {
    for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  }
  for (let i = 0; i < 12; i++) {
    for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  }
  return out.join('');
}

/** The cubie state a facelet string names, or null when it names none. */
export function fromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = identity();
  const seenC = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    c.cp[i] = j;
    c.co[i] = ori;
  }
  const seenE = new Set();
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]];
    const b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) {
      j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a);
      o = 1;
    }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    c.ep[i] = j;
    c.eo[i] = o;
  }
  if (toFacelets(c) !== s) return null;
  return c;
}

export const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

export function movesToString(moves) {
  return moves.map(moveName).join(' ');
}

/** Parse a whitespace-separated move string to move numbers, or null on a bad token. */
export function parseMoves(text) {
  const out = [];
  for (const tok of text.split(/\s+/)) {
    if (tok === '') continue;
    const m = /^([URFDLB])([2']?)$/.exec(tok);
    if (m === null) return null;
    out.push(FACES.indexOf(m[1]) * 3 + (m[2] === '' ? 0 : m[2] === '2' ? 1 : 2));
  }
  return out;
}

/** The inverse of a move sequence: solves the cube the sequence scrambles. */
export function invertSequence(moves) {
  const out = new Array(moves.length);
  for (let i = 0; i < moves.length; i++) {
    const m = moves[moves.length - 1 - i];
    const power = m % 3;
    out[i] = m - power + (power === 1 ? 1 : 2 - power);
  }
  return out;
}
