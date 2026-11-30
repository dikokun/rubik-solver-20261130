// Facelet-level geometry: every facelet gets a 3D position and an outward normal, from the
// net the competition defines (faces U, R, F, D, L, B; each face read row by row as seen from
// outside, U up, F at the bottom of U's picture and at the top of D's). With coordinates
// x = R direction, y = U direction, z = F direction, a face turn is a rotation of one layer
// and a whole-cube rotation is a rotation of everything. This module is deliberately built
// from geometry alone, independent of the cubie tables in cube.mjs: the entry replays every
// solution through it before writing the answer, and the search's extra views are whole-cube
// rotations computed with it.

// Per face: position of facelet (row r, col c), both 0-based, and the outward normal.
const FACE_DEF = [
  { n: [0, 1, 0], pos: (r, c) => [c - 1, 1, r - 1] },   // U: top row touches B, left col touches L
  { n: [1, 0, 0], pos: (r, c) => [1, 1 - r, 1 - c] },   // R: left col touches F, top row touches U
  { n: [0, 0, 1], pos: (r, c) => [c - 1, 1 - r, 1] },   // F: top row touches U, left col touches L
  { n: [0, -1, 0], pos: (r, c) => [c - 1, -1, 1 - r] }, // D: top row touches F, left col touches L
  { n: [-1, 0, 0], pos: (r, c) => [-1, 1 - r, c - 1] }, // L: left col touches B, top row touches U
  { n: [0, 0, -1], pos: (r, c) => [1 - c, 1 - r, -1] }, // B: left col touches R, top row touches U
];

export const FACELET_POS = new Array(54);
export const FACELET_NORM = new Array(54);
const INDEX_BY_POS_NORM = new Map();
for (let face = 0; face < 6; face++) {
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      const i = 9 * face + 3 * r + c;
      FACELET_POS[i] = FACE_DEF[face].pos(r, c);
      FACELET_NORM[i] = FACE_DEF[face].n;
      INDEX_BY_POS_NORM.set(FACELET_POS[i].join(',') + '|' + FACELET_NORM[i].join(','), i);
    }
  }
}

const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

// Rotate vector v by a quarter turn about a unit axis: sign +1 is +90 degrees by the
// right-hand rule, -1 is -90 degrees.
function rotQuarter(v, axis, sign) {
  const c = cross(axis, v);
  const d = dot(axis, v);
  return [
    sign * c[0] + d * axis[0],
    sign * c[1] + d * axis[1],
    sign * c[2] + d * axis[2],
  ];
}

const indexOf = (p, n) => INDEX_BY_POS_NORM.get(p.join(',') + '|' + n.join(','));

// A permutation in "destination" form: the sticker at index i moves to index dest[i].
function permFromTransform(transform) {
  const dest = new Array(54);
  for (let i = 0; i < 54; i++) {
    const [p, n] = transform(FACELET_POS[i], FACELET_NORM[i]);
    dest[i] = indexOf(p, n);
  }
  return dest;
}

export function applyPerm(s, dest) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[dest[i]] = s[i];
  return out.join('');
}

// The 18 move permutations. A clockwise quarter turn of a face, seen from outside, is a
// -90 degree rotation (right-hand rule) of the layer whose positions touch that face.
export const MOVE_PERM = (() => {
  const perms = [];
  for (let face = 0; face < 6; face++) {
    const axis = FACE_DEF[face].n;
    const quarter = permFromTransform((p, n) =>
      dot(p, axis) === 1 ? [rotQuarter(p, axis, -1), rotQuarter(n, axis, -1)] : [p, n]);
    let cur = null;
    for (let power = 0; power < 3; power++) {
      if (cur === null) {
        cur = quarter;
      } else {
        const next = new Array(54);
        for (let i = 0; i < 54; i++) next[i] = quarter[cur[i]];
        cur = next;
      }
      perms.push(cur);
    }
  }
  return perms;
})();

/** Replay move numbers on a facelet string; returns the resulting string. */
export function applyMovesToString(s, moves) {
  let cur = s;
  for (const m of moves) cur = applyPerm(cur, MOVE_PERM[m]);
  return cur;
}

/** True when every face of the string is a single colour. */
export function stringSolved(s) {
  for (let face = 0; face < 6; face++) {
    const ch = s[9 * face + 4];
    for (let k = 0; k < 9; k++) if (s[9 * face + k] !== ch) return false;
  }
  return true;
}

/** True when applying the moves to the facelet string solves it. */
export function verifySolution(facelets, moves) {
  return stringSolved(applyMovesToString(facelets, moves));
}

// Whole-cube rotations used as search views. Each entry: the facelet permutation of the
// rotated cube's string, and moveMapBack, which turns a move made in the rotated frame
// into the move that has the same physical effect on the original cube (the face the
// rotation carried to the move's face is the face to turn, with the same power).
function rotationFromMatrix(m) {
  const apply = (v) => [
    m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
    m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
    m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
  ];
  const perm = permFromTransform((p, n) => [apply(p), apply(n)]);
  // rhoFace[f] = the face position the original face f occupies after the rotation.
  const rhoFace = new Array(6);
  for (let face = 0; face < 6; face++) {
    const n2 = apply(FACE_DEF[face].n);
    for (let g = 0; g < 6; g++) {
      if (FACE_DEF[g].n[0] === n2[0] && FACE_DEF[g].n[1] === n2[1] && FACE_DEF[g].n[2] === n2[2]) rhoFace[face] = g;
    }
  }
  const moveMapBack = new Array(18);
  for (let g = 0; g < 6; g++) {
    const f = rhoFace.indexOf(g);
    for (let p = 0; p < 3; p++) moveMapBack[g * 3 + p] = f * 3 + p;
  }
  return { perm, moveMapBack };
}

export const ROTATIONS = [
  rotationFromMatrix([[1, 0, 0], [0, 1, 0], [0, 0, 1]]),   // identity: U/D stay the phase axis
  rotationFromMatrix([[0, -1, 0], [1, 0, 0], [0, 0, 1]]),  // +90 about F axis: R goes to U
  rotationFromMatrix([[1, 0, 0], [0, 0, -1], [0, 1, 0]]),  // +90 about R axis: F goes to D, B to U
];

// Rotate a facelet string into a new frame: move every sticker with the rotation, then
// relabel the colours so the centres are the standard ones again (the colour now sitting
// at a face's centre takes that face's letter). The result is the ordinary facelet string
// of the same physical cube held in the rotated orientation.
export function rotateString(s, perm) {
  const moved = applyPerm(s, perm);
  const FACE_LETTERS = 'URFDLB';
  const relabel = {};
  for (let face = 0; face < 6; face++) relabel[moved[9 * face + 4]] = FACE_LETTERS[face];
  let out = '';
  for (let i = 0; i < 54; i++) out += relabel[moved[i]];
  return out;
}
