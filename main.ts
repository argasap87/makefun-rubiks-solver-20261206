// Rubik's Cube solver — my own two-phase implementation, written from scratch.
//
// Approach: Herbert Kociemba's two-phase algorithm, implemented independently
// (own cubie model, own coordinate tables, own pruning tables computed at
// startup by BFS, own IDA* search). Phase 1 drives the cube into the subgroup
// G1 (all corners/edges oriented, middle-slice edges in place); phase 2 solves
// inside G1 with quarter turns of U/D and half turns of R/L/F/B. The search
// first finds any solution of at most 22 moves, then improves it with a fixed
// deterministic node budget, trying 21, 20, 19, ... in turn, so the answer is
// the shortest solution found within budget. Everything is budgeted by nodes
// counted, never by the wall clock, so two runs write identical bytes.
//
// Input:  /input/<id>/cube.txt (54-letter Kociemba facelet string)
// Output: /output/<id>/solution.txt (moves separated by spaces, half-turn metric)
// Env overrides MAKEFUN_INPUT_DIR / MAKEFUN_OUTPUT_DIR (as the kit starter).

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- cube model
// Faces U R F D L B = 0..5. A move is face*3 + power: 0 quarter turn
// clockwise, 1 half turn, 2 counter-clockwise quarter turn (18 moves).
const FACES = 'URFDLB';
const MOVE_NAMES = [
  'U', 'U2', "U'", 'R', 'R2', "R'", 'F', 'F2', "F'",
  'D', 'D2', "D'", 'L', 'L2', "L'", 'B', 'B2', "B'",
];
// The six basic face turns as cubie permutations / orientation deltas.
// cp[i] = which corner cubie moves to position i; co[i] = twist added there.
// ep[i] = which edge cubie moves to position i; eo[i] = flip added there.
// Corner order: URF UFL ULB UBR DFR DLF DBL DRB.
// Edge order:   UR UF UL UB DR DF DL DB FR FL BL BR.
const BASIC_CP = [
  [3, 0, 1, 2, 4, 5, 6, 7], // U
  [4, 1, 2, 0, 7, 5, 6, 3], // R
  [1, 5, 2, 3, 0, 4, 6, 7], // F
  [0, 1, 2, 3, 5, 6, 7, 4], // D
  [0, 2, 6, 3, 4, 1, 5, 7], // L
  [0, 1, 3, 7, 4, 5, 2, 6], // B
];
const BASIC_CO = [
  [0, 0, 0, 0, 0, 0, 0, 0], // U
  [2, 0, 0, 1, 1, 0, 0, 2], // R
  [1, 2, 0, 0, 2, 1, 0, 0], // F
  [0, 0, 0, 0, 0, 0, 0, 0], // D
  [0, 1, 2, 0, 0, 2, 1, 0], // L
  [0, 0, 1, 2, 0, 0, 2, 1], // B
];
const BASIC_EP = [
  [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], // U
  [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], // R
  [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], // F
  [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], // D
  [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], // L
  [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], // B
];
const BASIC_EO = [
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // U
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // R
  [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0], // F
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // D
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // L
  [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1], // B
];

// Facelet positions (Kociemba order: U,R,F,D,L,B faces, 9 facelets each).
// CORNER_FACELET[i] lists the 3 facelets of corner position i, U/D face first.
// EDGE_FACELET[i] lists the 2 facelets of edge position i, U/D (or F/B) first.
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// A cube: cp/co (8 corners), ep/eo (12 edges). Solved = identity + zeros.
function solvedCube() {
  return {
    cp: [0, 1, 2, 3, 4, 5, 6, 7],
    co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
    eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
}

// Apply one basic face turn (face 0..5) to the cube, in place.
function turnFace(c, face) {
  const cp = BASIC_CP[face], co = BASIC_CO[face], ep = BASIC_EP[face], eo = BASIC_EO[face];
  const ncp = new Array(8), nco = new Array(8), nep = new Array(12), neo = new Array(12);
  for (let i = 0; i < 8; i++) { ncp[i] = c.cp[cp[i]]; nco[i] = (c.co[cp[i]] + co[i]) % 3; }
  for (let i = 0; i < 12; i++) { nep[i] = c.ep[ep[i]]; neo[i] = (c.eo[ep[i]] + eo[i]) % 2; }
  c.cp = ncp; c.co = nco; c.ep = nep; c.eo = neo;
}

// Apply move m (0..17) to the cube, in place.
function turnMove(c, m) {
  const face = (m / 3) | 0;
  const times = (m % 3) + 1;
  for (let k = 0; k < times; k++) turnFace(c, face);
}

// Inverse of move m.
function invMove(m) {
  const face = (m / 3) | 0;
  return face * 3 + ((2 - (m % 3) + 3) % 3);
}

// Parse a 54-letter facelet string into a cube, or null if it names no cube.
function fromFacelets(s) {
  if (typeof s !== 'string' || s.length !== 54) return null;
  for (let i = 0; i < 54; i++) if (FACES.indexOf(s[i]) < 0) return null;
  const c = solvedCube();
  for (let i = 0; i < 8; i++) {
    const f0 = s[CORNER_FACELET[i][0]], f1 = s[CORNER_FACELET[i][1]], f2 = s[CORNER_FACELET[i][2]];
    let cubie = -1;
    for (let k = 0; k < 8; k++) {
      const col = CORNER_COLOR[k];
      if ((col[0] === f0 || col[0] === f1 || col[0] === f2) &&
          (col[1] === f0 || col[1] === f1 || col[1] === f2) &&
          (col[2] === f0 || col[2] === f1 || col[2] === f2)) { cubie = k; break; }
    }
    if (cubie < 0) return null;
    c.cp[i] = cubie;
    // Orientation: the cubie's U/D colour sits at facelet index co[i].
    const ud = CORNER_COLOR[cubie][0];
    if (f0 === ud) c.co[i] = 0;
    else if (f1 === ud) c.co[i] = 1;
    else if (f2 === ud) c.co[i] = 2;
    else return null;
  }
  for (let i = 0; i < 12; i++) {
    const f0 = s[EDGE_FACELET[i][0]], f1 = s[EDGE_FACELET[i][1]];
    let cubie = -1;
    for (let k = 0; k < 12; k++) {
      const col = EDGE_COLOR[k];
      if ((col[0] === f0 && col[1] === f1) || (col[0] === f1 && col[1] === f0)) { cubie = k; break; }
    }
    if (cubie < 0) return null;
    c.ep[i] = cubie;
    c.eo[i] = (f0 === EDGE_COLOR[cubie][0]) ? 0 : 1;
  }
  return c;
}

function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// ------------------------------------------------------- coordinate encoding
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const Cnk = (() => {
  const t = [];
  for (let n = 0; n <= 12; n++) {
    t[n] = [];
    for (let k = 0; k <= 12; k++) t[n][k] = 0;
  }
  for (let n = 0; n <= 12; n++) { t[n][0] = 1; t[n][n] = 1; }
  for (let n = 2; n <= 12; n++) for (let k = 1; k < n; k++) t[n][k] = t[n - 1][k - 1] + t[n - 1][k];
  return t;
})();

// Corner orientation -> 0..2186 (co[0..6] base 3; co[7] is determined).
function twistIndex(co) {
  let idx = 0;
  for (let i = 0; i < 7; i++) idx = idx * 3 + co[i];
  return idx;
}
function twistFromIndex(idx) {
  const co = new Array(8);
  let sum = 0;
  for (let i = 6; i >= 0; i--) { co[i] = idx % 3; sum += co[i]; idx = (idx / 3) | 0; }
  co[7] = (3 - (sum % 3)) % 3;
  return co;
}
// Edge orientation -> 0..2047 (eo[0..10] base 2; eo[11] is determined).
function flipIndex(eo) {
  let idx = 0;
  for (let i = 0; i < 11; i++) idx = idx * 2 + eo[i];
  return idx;
}
function flipFromIndex(idx) {
  const eo = new Array(12);
  let sum = 0;
  for (let i = 10; i >= 0; i--) { eo[i] = idx % 2; sum += eo[i]; idx = (idx / 2) | 0; }
  eo[11] = sum % 2;
  return eo;
}
// Positions of the 4 middle-slice edges (ep values 8..11) -> 0..494.
// Colex rank over REVERSED positions (q = 11 - pos), so the solved cube
// (slice edges at positions 8..11, q = 0..3) has index 0: the phase-1
// goal is twist = flip = slice = 0.
function sliceIndex(ep) {
  let idx = 0, k = 1;
  for (let pos = 11; pos >= 0; pos--) {
    if (ep[pos] >= 8) { idx += Cnk[11 - pos][k]; k++; }
  }
  return idx;
}
function sliceMaskFromIndex(idx) {
  let mask = 0, k = 4;
  for (let q = 11; q >= 0; q--) {
    if (idx >= Cnk[q][k]) { idx -= Cnk[q][k]; mask |= (1 << (11 - q)); k--; }
  }
  return mask;
}
function sliceIndexFromMask(mask) {
  let idx = 0, k = 1;
  for (let pos = 11; pos >= 0; pos--) {
    if (mask & (1 << pos)) { idx += Cnk[11 - pos][k]; k++; }
  }
  return idx;
}
// Permutation (array of 0..n-1) -> factorial index.
function permIndex(p) {
  const n = p.length;
  let idx = 0;
  for (let i = 0; i < n; i++) {
    let smaller = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) smaller++;
    idx += smaller * FACT[n - 1 - i];
  }
  return idx;
}
function permFromIndex(idx, n) {
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  const p = new Array(n);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const q = (idx / f) | 0;
    idx -= q * f;
    p[i] = avail.splice(q, 1)[0];
  }
  return p;
}
// Phase-2 coordinates of a cube: corner perm (0..40319), UD-edge perm
// (edges 0..7 in positions 0..7, 0..40319), slice-edge perm (edges 8..11
// in positions 8..11, 0..23).
function phase2Coords(c) {
  const cp = permIndex(c.cp);
  const ep8 = permIndex(c.ep.slice(0, 8));
  const sp = permIndex(c.ep.slice(8, 12).map((e) => e - 8));
  return [cp, ep8, sp];
}

// ------------------------------------------------------------- move tables
// Phase-1 move tables: how each of the 18 moves transforms the twist (2187),
// flip (2048) and slice (495) coordinates. Phase-2 move tables: how each of
// the 10 phase-2 moves (U U2 U' D D2 D' R2 L2 F2 B2) transforms the corner
// perm (40320), UD-edge perm (40320) and slice-edge perm (24) coordinates.
// All built once at startup by direct simulation; fully deterministic.
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16]; // 18-move numbers
const P2_FACE = [0, 0, 0, 3, 3, 3, 1, 4, 2, 5];

function buildTwistMove() {
  const t = new Int32Array(2187 * 18);
  for (let s = 0; s < 2187; s++) {
    const co0 = twistFromIndex(s);
    for (let m = 0; m < 18; m++) {
      const face = (m / 3) | 0, times = (m % 3) + 1;
      let co = co0.slice();
      for (let k = 0; k < times; k++) {
        const nc = new Array(8);
        for (let i = 0; i < 8; i++) nc[i] = (co[BASIC_CP[face][i]] + BASIC_CO[face][i]) % 3;
        co = nc;
      }
      t[s * 18 + m] = twistIndex(co);
    }
  }
  return t;
}
function buildFlipMove() {
  const t = new Int32Array(2048 * 18);
  for (let s = 0; s < 2048; s++) {
    const eo0 = flipFromIndex(s);
    for (let m = 0; m < 18; m++) {
      const face = (m / 3) | 0, times = (m % 3) + 1;
      let eo = eo0.slice();
      for (let k = 0; k < times; k++) {
        const ne = new Array(12);
        for (let i = 0; i < 12; i++) ne[i] = (eo[BASIC_EP[face][i]] + BASIC_EO[face][i]) % 2;
        eo = ne;
      }
      t[s * 18 + m] = flipIndex(eo);
    }
  }
  return t;
}
function buildSliceMove() {
  const t = new Int32Array(495 * 18);
  for (let s = 0; s < 495; s++) {
    const mask0 = sliceMaskFromIndex(s);
    for (let m = 0; m < 18; m++) {
      const face = (m / 3) | 0, times = (m % 3) + 1;
      let mask = mask0;
      for (let k = 0; k < times; k++) {
        let nm = 0;
        for (let i = 0; i < 12; i++) if (mask & (1 << BASIC_EP[face][i])) nm |= (1 << i);
        mask = nm;
      }
      t[s * 18 + m] = sliceIndexFromMask(mask);
    }
  }
  return t;
}
function buildCpMove() {
  const t = new Int32Array(40320 * 10);
  for (let s = 0; s < 40320; s++) {
    const cp0 = permFromIndex(s, 8);
    for (let pm = 0; pm < 10; pm++) {
      const m = P2_MOVES[pm];
      const face = (m / 3) | 0, times = (m % 3) + 1;
      let cp = cp0.slice();
      for (let k = 0; k < times; k++) {
        const nc = new Array(8);
        for (let i = 0; i < 8; i++) nc[i] = cp[BASIC_CP[face][i]];
        cp = nc;
      }
      t[s * 10 + pm] = permIndex(cp);
    }
  }
  return t;
}
function buildEpMove() {
  const t = new Int32Array(40320 * 10);
  for (let s = 0; s < 40320; s++) {
    const ep0 = permFromIndex(s, 8);
    for (let pm = 0; pm < 10; pm++) {
      const m = P2_MOVES[pm];
      const face = (m / 3) | 0, times = (m % 3) + 1;
      // Compose the move on the full 12-edge array first: a quarter turn
      // moves slice edges into UD positions, so the 8-edge array alone
      // cannot be updated in place. After a phase-2 move (half turns on
      // R/L/F/B), UD positions again hold only UD edges.
      let ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
      for (let k = 0; k < times; k++) {
        const ne = new Array(12);
        for (let i = 0; i < 12; i++) ne[i] = ep[BASIC_EP[face][i]];
        ep = ne;
      }
      const ne8 = new Array(8);
      for (let i = 0; i < 8; i++) ne8[i] = ep0[ep[i]];
      t[s * 10 + pm] = permIndex(ne8);
    }
  }
  return t;
}
function buildSpMove() {
  const t = new Int32Array(24 * 10);
  for (let s = 0; s < 24; s++) {
    const sp0 = permFromIndex(s, 4);
    for (let pm = 0; pm < 10; pm++) {
      const m = P2_MOVES[pm];
      const face = (m / 3) | 0, times = (m % 3) + 1;
      // Work on the full 12-edge array: slice edges sit at positions 8..11.
      let ep = [0, 1, 2, 3, 4, 5, 6, 7, sp0[0] + 8, sp0[1] + 8, sp0[2] + 8, sp0[3] + 8];
      for (let k = 0; k < times; k++) {
        const ne = new Array(12);
        for (let i = 0; i < 12; i++) ne[i] = ep[BASIC_EP[face][i]];
        ep = ne;
      }
      t[s * 10 + pm] = permIndex([ep[8] - 8, ep[9] - 8, ep[10] - 8, ep[11] - 8]);
    }
  }
  return t;
}

// ---------------------------------------------------------- pruning tables
// BFS depth tables: the exact distance (in moves of the phase) from the
// solved coordinate. Admissible heuristics for IDA*.
function bfsPruning(moveTable, states, moves) {
  const depth = new Int8Array(states).fill(-1);
  depth[0] = 0;
  const queue = new Int32Array(states);
  let head = 0, tail = 0;
  queue[tail++] = 0;
  while (head < tail) {
    const s = queue[head++];
    const d = depth[s];
    for (let m = 0; m < moves; m++) {
      const ns = moveTable[s * moves + m];
      if (depth[ns] < 0) { depth[ns] = d + 1; queue[tail++] = ns; }
    }
  }
  return depth;
}

// Combined phase-1 pruning tables (twist+flip, twist+slice, flip+slice):
// the exact distance of the coordinate pair, a much tighter heuristic than
// the max of the single tables, at a modest BFS cost.
function bfsPairPruning(moveA, sizeA, moveB, sizeB, moves) {
  const total = sizeA * sizeB;
  const depth = new Int8Array(total).fill(-1);
  depth[0] = 0;
  const queue = new Int32Array(total);
  let head = 0, tail = 0;
  queue[tail++] = 0;
  while (head < tail) {
    const s = queue[head++];
    const d = depth[s];
    const a = (s / sizeB) | 0, b = s % sizeB;
    for (let m = 0; m < moves; m++) {
      const ns = moveA[a * moves + m] * sizeB + moveB[b * moves + m];
      if (depth[ns] < 0) { depth[ns] = d + 1; queue[tail++] = ns; }
    }
  }
  return depth;
}

// ------------------------------------------------------------------ search
// Tables, built once at startup (deterministic BFS; no clock, no randomness).
const TWIST_MOVE = buildTwistMove();
const FLIP_MOVE = buildFlipMove();
const SLICE_MOVE = buildSliceMove();
const CP_MOVE = buildCpMove();
const EP_MOVE = buildEpMove();
const SP_MOVE = buildSpMove();
const TWIST_PRUN = bfsPruning(TWIST_MOVE, 2187, 18);
const FLIP_PRUN = bfsPruning(FLIP_MOVE, 2048, 18);
const SLICE_PRUN = bfsPruning(SLICE_MOVE, 495, 18);
const TF_PRUN = bfsPairPruning(TWIST_MOVE, 2187, FLIP_MOVE, 2048, 18);
const TS_PRUN = bfsPairPruning(TWIST_MOVE, 2187, SLICE_MOVE, 495, 18);
const FS_PRUN = bfsPairPruning(FLIP_MOVE, 2048, SLICE_MOVE, 495, 18);
// Combined phase-2 pruning tables: exact distance of the coordinate pair,
// a much tighter heuristic than either single table alone.
const CPSP_PRUN = bfsPairPruning(CP_MOVE, 40320, SP_MOVE, 24, 10);
const EPSP_PRUN = bfsPairPruning(EP_MOVE, 40320, SP_MOVE, 24, 10);

// Phase-1 heuristic: exact pair distances, the strongest admissible bound.
function h1(tw, fl, sl) {
  const a = TF_PRUN[tw * 2048 + fl];
  const b = TS_PRUN[tw * 495 + sl];
  const c = FS_PRUN[fl * 495 + sl];
  return a > b ? (a > c ? a : c) : (b > c ? b : c);
}

// Deterministic node budget: the search counts nodes, never the clock.
const ABORT = { aborted: true };
let nodes = 0;
let nodeLimit = 0;

const p1path = new Array(24);
const p2path = new Array(24);
let foundP2Len = 0;

// Phase-2 IDA*: solve (cp, ep, sp) within maxDepth moves. Returns the
// depth used, or -1 when nothing fits. p2path holds the 18-move numbers.
function phase2(cp, ep, sp, depth, maxDepth, lastFace) {
  if (++nodes > nodeLimit) throw ABORT;
  if (cp === 0 && ep === 0 && sp === 0) { foundP2Len = depth; return depth; }
  const h = Math.max(CPSP_PRUN[cp * 24 + sp], EPSP_PRUN[ep * 24 + sp]);
  if (depth + h > maxDepth) return -1;
  for (let pm = 0; pm < 10; pm++) {
    const f = P2_FACE[pm];
    if (f === lastFace) continue;
    if (lastFace >= 0 && f === lastFace - 3) continue; // opposite faces, one order
    p2path[depth] = P2_MOVES[pm];
    const r = phase2(CP_MOVE[cp * 10 + pm], EP_MOVE[ep * 10 + pm], SP_MOVE[sp * 10 + pm], depth + 1, maxDepth, f);
    if (r >= 0) return r;
  }
  return -1;
}

// Phase-1 IDA*: drive (tw, fl, sl) to G1 in exactly maxDepth moves, trying
// phase 2 only at G1 nodes at that depth (trying it at shallower G1 nodes
// as well would repeat the same phase-2 work many times over: a solution
// whose phase-1 part is shorter is found when maxDepth equals its length).
// The search state is the corner/edge permutation alone (orientation is
// carried by the tw/fl/sl coordinates); it lives in module-level arrays
// mutated in place, so the hot loop allocates nothing.
const SCP = new Array(8);
const SEP = new Array(12);
const TMP8 = new Array(8);
const TMP12 = new Array(12);

function applyMoveInPlace(m) {
  const face = (m / 3) | 0, times = (m % 3) + 1;
  const cp = BASIC_CP[face], ep = BASIC_EP[face];
  for (let k = 0; k < times; k++) {
    for (let i = 0; i < 8; i++) TMP8[i] = SCP[cp[i]];
    for (let i = 0; i < 8; i++) SCP[i] = TMP8[i];
    for (let i = 0; i < 12; i++) TMP12[i] = SEP[ep[i]];
    for (let i = 0; i < 12; i++) SEP[i] = TMP12[i];
  }
}

// Factorial index of arr[off..off+n-1] (a permutation of 0..n-1).
function permIndexAt(arr, off, n) {
  let idx = 0;
  for (let i = 0; i < n; i++) {
    let smaller = 0;
    for (let j = i + 1; j < n; j++) if (arr[off + j] < arr[off + i]) smaller++;
    idx += smaller * FACT[n - 1 - i];
  }
  return idx;
}

// Phase-2 coordinates of the search state: corner perm, UD-edge perm,
// slice-edge perm (edges 8..11 in positions 8..11).
function phase2CoordsOfState() {
  const cp = permIndexAt(SCP, 0, 8);
  const ep8 = permIndexAt(SEP, 0, 8);
  let sp = 0;
  for (let i = 0; i < 4; i++) {
    let smaller = 0;
    for (let j = i + 1; j < 4; j++) if (SEP[8 + j] - 8 < SEP[8 + i] - 8) smaller++;
    sp += smaller * FACT[3 - i];
  }
  return [cp, ep8, sp];
}

function phase1(tw, fl, sl, depth, maxDepth, maxTotal, lastFace) {
  if (++nodes > nodeLimit) throw ABORT;
  if (depth === maxDepth) {
    if (tw === 0 && fl === 0 && sl === 0) {
      const coords = phase2CoordsOfState();
      const r = phase2(coords[0], coords[1], coords[2], 0, maxTotal - depth, -1);
      if (r >= 0) return depth;
    }
    return -1;
  }
  if (depth + h1(tw, fl, sl) > maxDepth) return -1;
  for (let m = 0; m < 18; m++) {
    const f = (m / 3) | 0;
    if (f === lastFace) continue;
    if (lastFace >= 0 && f === lastFace - 3) continue; // opposite faces, one order
    applyMoveInPlace(m);
    p1path[depth] = m;
    const r = phase1(TWIST_MOVE[tw * 18 + m], FLIP_MOVE[fl * 18 + m], SLICE_MOVE[sl * 18 + m], depth + 1, maxDepth, maxTotal, f);
    applyMoveInPlace(invMove(m));
    if (r >= 0) return r;
  }
  return -1;
}

// First solution of total length at most maxTotal, or null. Phase-1 depth
// rises from its lower bound to 12; phase 2 fills the rest.
function searchMax(cube, maxTotal) {
  for (let i = 0; i < 8; i++) SCP[i] = cube.cp[i];
  for (let i = 0; i < 12; i++) SEP[i] = cube.ep[i];
  const tw = twistIndex(cube.co), fl = flipIndex(cube.eo), sl = sliceIndex(cube.ep);
  const h = h1(tw, fl, sl);
  for (let d1 = h; d1 <= 12; d1++) {
    const r = phase1(tw, fl, sl, 0, d1, maxTotal, -1);
    if (r >= 0) {
      return p1path.slice(0, r).concat(p2path.slice(0, foundP2Len));
    }
  }
  return null;
}

// Per-cube node budget (deterministic; calibrated by measurement below).
const NODE_BUDGET = 6000000;

function solveCube(cube) {
  nodes = 0;
  nodeLimit = NODE_BUDGET;
  let best = null;
  try {
    best = searchMax(cube, 22);
    if (!best) best = searchMax(cube, 24);
    if (best) {
      for (const target of [21, 20, 19, 18, 17, 16, 15, 14]) {
        if (target >= best.length) continue;
        const s = searchMax(cube, target);
        if (s) best = s;
        else break;
      }
    }
  } catch (e) {
    if (e !== ABORT) throw e;
  }
  return best;
}

// -------------------------------------------------------------------- main
const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

for (const id of readdirSync(I).sort()) {
  let sol = '';
  try {
    const cube = fromFacelets(readFileSync(join(I, id, 'cube.txt'), 'utf8').trim());
    if (cube) {
      const moves = solveCube(cube);
      if (moves) sol = moves.map((m) => MOVE_NAMES[m]).join(' ');
    }
  } catch {
    sol = '';
  }
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), sol + '\n');
}
