// Rubik's Cube solver: six-axis two-phase, selective phase-1 depth 13,
// optimal phase-2 via an exact depth-7 table. Node 22, stdlib only.
// Deterministic: fixed node budgets only, no clock, no randomness.
'use strict';
const fs = require('fs');
const path = require('path');

// ---------- faces ----------
// 0=U 1=R 2=F 3=D 4=L 5=B ; facelet index = face*9 + row*3 + col
// (row/col as the face is seen from outside, top row first)
const FACE_LETTER = ['U', 'R', 'F', 'D', 'L', 'B'];
const FACE_OF_LETTER = { U: 0, R: 1, F: 2, D: 3, L: 4, B: 5 };
const FACE_NORMAL = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
const FACE_AXIS = [1, 0, 2, 1, 0, 2]; // 0=x 1=y 2=z
const FACE_LAYER = [1, 1, 1, -1, -1, -1];
const OPP_FACE = [3, 4, 5, 0, 1, 2];

// ---------- facelet geometry ----------
// F_POS[i] = 3D position (x,y,z) of facelet i; F_NOR[i] = its outward normal.
const F_POS = new Int8Array(54 * 3);
const F_NOR = new Int8Array(54 * 3);
for (let f = 0; f < 6; f++) {
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      const i = f * 9 + r * 3 + c;
      let x, y, z;
      if (f === 0) { x = c - 1; y = 1; z = r - 1; }       // U: back row first
      else if (f === 1) { x = 1; y = 1 - r; z = 1 - c; } // R: front col first
      else if (f === 2) { x = c - 1; y = 1 - r; z = 1; } // F
      else if (f === 3) { x = c - 1; y = -1; z = 1 - r; } // D: front row first
      else if (f === 4) { x = -1; y = 1 - r; z = c - 1; } // L: back col first
      else { x = 1 - c; y = 1 - r; z = -1; }              // B: right col first
      F_POS[i * 3] = x; F_POS[i * 3 + 1] = y; F_POS[i * 3 + 2] = z;
      F_NOR[i * 3] = FACE_NORMAL[f][0];
      F_NOR[i * 3 + 1] = FACE_NORMAL[f][1];
      F_NOR[i * 3 + 2] = FACE_NORMAL[f][2];
    }
  }
}
const F_INDEX = new Map();
for (let i = 0; i < 54; i++) {
  F_INDEX.set(
    F_POS[i * 3] + ',' + F_POS[i * 3 + 1] + ',' + F_POS[i * 3 + 2] + '|' +
    F_NOR[i * 3] + ',' + F_NOR[i * 3 + 1] + ',' + F_NOR[i * 3 + 2], i);
}

// Rotate vector v by one +90 degree step about +axis (right-hand rule).
function rotVec90(x, y, z, axis) {
  const v = [x, y, z];
  const b = (axis + 1) % 3, c = (axis + 2) % 3;
  const t = v[b]; v[b] = -v[c]; v[c] = t;
  return v;
}
// Rotate by `steps` (+90 degree steps about +axis).
function rotVec(x, y, z, axis, steps) {
  let v = [x, y, z];
  steps = ((steps % 4) + 4) % 4;
  for (let s = 0; s < steps; s++) v = rotVec90(v[0], v[1], v[2], axis);
  return v;
}

// Facelet permutation of a move: FPERM[m][i] = destination index of facelet i.
// Move index m = face*3 + (power-1); power 1 = clockwise as seen from outside
// the face, 2 = half turn, 3 = counter-clockwise.
const FPERM = [];
for (let face = 0; face < 6; face++) {
  for (let power = 1; power <= 3; power++) {
    const axis = FACE_AXIS[face];
    const layer = FACE_LAYER[face];
    // clockwise from outside = -90 deg about the face normal;
    // normal is +axis for faces 0,1,2 and -axis for 3,4,5.
    const sgn = face <= 2 ? -1 : 1;
    const steps = sgn * power;
    const perm = new Uint8Array(54);
    for (let i = 0; i < 54; i++) {
      if (F_POS[i * 3 + axis] === layer) {
        const p = rotVec(F_POS[i * 3], F_POS[i * 3 + 1], F_POS[i * 3 + 2], axis, steps);
        const n = rotVec(F_NOR[i * 3], F_NOR[i * 3 + 1], F_NOR[i * 3 + 2], axis, steps);
        perm[i] = F_INDEX.get(p[0] + ',' + p[1] + ',' + p[2] + '|' + n[0] + ',' + n[1] + ',' + n[2]);
      } else {
        perm[i] = i;
      }
    }
    FPERM.push(perm);
  }
}
function moveName(m) {
  const f = (m / 3) | 0, p = m % 3;
  return FACE_LETTER[f] + (p === 0 ? '' : p === 1 ? '2' : "'");
}
function moveFace(m) { return (m / 3) | 0; }

// ---------- cubie model ----------
// Corners 0..7: URF UFL ULB UBR DFR DLF DBL DRB
// Edges   0..11: UR UF UL UB DR DF DL DB FR FL BL BR
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46], [32, 16], [28, 25],
  [30, 43], [34, 52], [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_KEY = new Map();
for (let c = 0; c < 8; c++) {
  const cols = CORNER_FACELET[c].map((i) => (i / 9) | 0).sort((a, b) => a - b);
  CORNER_KEY.set(cols[0] * 36 + cols[1] * 6 + cols[2], c);
}
const EDGE_KEY = new Map();
for (let e = 0; e < 12; e++) {
  const cols = EDGE_FACELET[e].map((i) => (i / 9) | 0).sort((a, b) => a - b);
  EDGE_KEY.set(cols[0] * 6 + cols[1], e);
}

// Facelet colours (as face numbers) -> cubie state.
// Corner orientation: index (0..2) of the facelet carrying the cubie's U/D
// colour within CORNER_FACELET[i]; 0 means the U/D colour sits on the U/D face.
// Edge orientation: 0 when the cubie's primary colour (U/D for the 8 UD edges,
// F/B for the 4 slice edges) sits on its primary facelet, else 1.
function faceletToCubie(f) {
  const cp = new Uint8Array(8), co = new Uint8Array(8);
  const ep = new Uint8Array(12), eo = new Uint8Array(12);
  for (let i = 0; i < 8; i++) {
    const fl = CORNER_FACELET[i];
    let a = f[fl[0]], b = f[fl[1]], c = f[fl[2]];
    if (a > b) { const t = a; a = b; b = t; }
    if (b > c) { const t = b; b = c; c = t; }
    if (a > b) { const t = a; a = b; b = t; }
    const cubie = CORNER_KEY.get(a * 36 + b * 6 + c);
    cp[i] = cubie;
    const ud = cubie < 4 ? 0 : 3;
    co[i] = f[fl[0]] === ud ? 0 : f[fl[1]] === ud ? 1 : 2;
  }
  for (let i = 0; i < 12; i++) {
    const fl = EDGE_FACELET[i];
    const c0 = f[fl[0]], c1 = f[fl[1]];
    const a = c0 < c1 ? c0 : c1, b = c0 < c1 ? c1 : c0;
    const e = EDGE_KEY.get(a * 6 + b);
    ep[i] = e;
    const prim = e < 4 ? 0 : e < 8 ? 3 : (e === 8 || e === 9) ? 2 : 5;
    eo[i] = c0 === prim ? 0 : 1;
  }
  return [cp, co, ep, eo];
}

// Cubie state -> facelet colours.
function cubieToFacelet(cp, co, ep, eo) {
  const f = new Uint8Array(54);
  for (let i = 0; i < 8; i++) {
    const c = cp[i], o = co[i];
    for (let j = 0; j < 3; j++) {
      f[CORNER_FACELET[i][j]] = (CORNER_FACELET[c][(j - o + 3) % 3] / 9) | 0;
    }
  }
  for (let i = 0; i < 12; i++) {
    const e = ep[i], o = eo[i];
    f[EDGE_FACELET[i][0]] = (EDGE_FACELET[e][o] / 9) | 0;
    f[EDGE_FACELET[i][1]] = (EDGE_FACELET[e][1 - o] / 9) | 0;
  }
  return f;
}

// ---------- cubie move tables, derived from the facelet permutations ----------
// CPM[m][i] = source corner position; applying move m: newCp[i] = oldCp[CPM[m][i]],
// newCo[i] = (oldCo[CPM[m][i]] + COM[m][i]) % 3 (same pattern for edges).
const CPM = [], COM = [], EPM = [], EOM = [];
(function buildCubieMoveTables() {
  const solved = new Uint8Array(54);
  for (let i = 0; i < 54; i++) solved[i] = (i / 9) | 0;
  for (let m = 0; m < 18; m++) {
    const perm = FPERM[m];
    const moved = new Uint8Array(54);
    for (let i = 0; i < 54; i++) moved[perm[i]] = solved[i];
    const st = faceletToCubie(moved);
    CPM.push(st[0]); COM.push(st[1]); EPM.push(st[2]); EOM.push(st[3]);
  }
})();

const TCP = new Uint8Array(8), TCO = new Uint8Array(8);
const TEP = new Uint8Array(12), TEO = new Uint8Array(12);
function applyMove(cp, co, ep, eo, m) {
  for (let i = 0; i < 8; i++) { TCP[i] = cp[i]; TCO[i] = co[i]; }
  for (let i = 0; i < 12; i++) { TEP[i] = ep[i]; TEO[i] = eo[i]; }
  const pm = CPM[m], om = COM[m], qm = EPM[m], rm = EOM[m];
  for (let i = 0; i < 8; i++) { cp[i] = TCP[pm[i]]; co[i] = (TCO[pm[i]] + om[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[i] = TEP[qm[i]]; eo[i] = (TEO[qm[i]] + rm[i]) % 2; }
}
function applyFaceletPerm(f, perm) {
  const out = new Uint8Array(54);
  for (let i = 0; i < 54; i++) out[perm[i]] = f[i];
  return out;
}
function isSolvedFacelet(f) {
  for (let i = 0; i < 54; i++) if (f[i] !== ((i / 9) | 0)) return false;
  return true;
}

// ---------- binomials ----------
const CNK = [];
for (let n = 0; n <= 12; n++) {
  CNK.push([1]);
  for (let k = 1; k <= 4; k++) {
    CNK[n].push(n < k ? 0 : (CNK[n - 1][k - 1] || 0) + (CNK[n - 1][k] || 0));
  }
}
function cnk(n, k) { return n < 0 || k < 0 || k > n ? 0 : CNK[n][k]; }

// ---------- coordinates ----------
// twist: co[0..6] base 3 (co[7] fixed by the orientation sum rule)
// flip:  eo[0..10] base 2 (eo[11] fixed by parity)
// slice: combination index of the 4 UD-slice edges' positions; 0 = all in place
function twistEncode(co) {
  let t = 0;
  for (let i = 6; i >= 0; i--) t = t * 3 + co[i];
  return t;
}
function twistDecode(t, co) {
  let s = 0;
  for (let i = 0; i < 7; i++) { co[i] = t % 3; t = (t / 3) | 0; s += co[i]; }
  co[7] = (3 - (s % 3)) % 3;
}
function flipEncode(eo) {
  let f = 0;
  for (let i = 10; i >= 0; i--) f = f * 2 + eo[i];
  return f;
}
function flipDecode(f, eo) {
  let s = 0;
  for (let i = 0; i < 11; i++) { eo[i] = f & 1; f >>= 1; s += eo[i]; }
  eo[11] = s % 2;
}
function sliceEncode(ep) {
  const p = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) p.push(i);
  // p sorted ascending; q sorted ascending counts from the far end
  const q0 = 11 - p[3], q1 = 11 - p[2], q2 = 11 - p[1], q3 = 11 - p[0];
  return cnk(q0, 1) + cnk(q1, 2) + cnk(q2, 3) + cnk(q3, 4);
}
function sliceDecode(s, pos) {
  let q3 = 0; while (cnk(q3 + 1, 4) <= s) q3++;
  s -= cnk(q3, 4);
  let q2 = 0; while (cnk(q2 + 1, 3) <= s) q2++;
  s -= cnk(q2, 3);
  let q1 = 0; while (cnk(q1 + 1, 2) <= s) q1++;
  s -= cnk(q1, 2);
  const q0 = s; // cnk(q0,1) = q0
  pos[0] = 11 - q3; pos[1] = 11 - q2; pos[2] = 11 - q1; pos[3] = 11 - q0;
}
const FACT8 = [5040, 720, 120, 24, 6, 2, 1, 1];
function perm8Encode(a) {
  let idx = 0;
  for (let i = 0; i < 8; i++) {
    let c = 0;
    for (let j = i + 1; j < 8; j++) if (a[j] < a[i]) c++;
    idx += c * FACT8[i];
  }
  return idx;
}
function perm8Decode(idx, a) {
  const used = [false, false, false, false, false, false, false, false];
  for (let i = 0; i < 8; i++) {
    const c = (idx / FACT8[i]) | 0;
    idx -= c * FACT8[i];
    let k = -1, n = -1;
    do { k++; if (!used[k]) n++; } while (n < c);
    a[i] = k; used[k] = true;
  }
}
const FACT4 = [6, 2, 1, 1];
function perm4Encode(a) {
  let idx = 0;
  for (let i = 0; i < 4; i++) {
    let c = 0;
    for (let j = i + 1; j < 4; j++) if (a[j] < a[i]) c++;
    idx += c * FACT4[i];
  }
  return idx;
}
function perm4Decode(idx, a) {
  const used = [false, false, false, false];
  for (let i = 0; i < 4; i++) {
    const c = (idx / FACT4[i]) | 0;
    idx -= c * FACT4[i];
    let k = -1, n = -1;
    do { k++; if (!used[k]) n++; } while (n < c);
    a[i] = k; used[k] = true;
  }
}

// ---------- coordinate move tables ----------
// twistMove[m*2187 + t], flipMove[m*2048 + f], sliceMove[m*495 + s]
const TWIST_MOVE = new Int16Array(18 * 2187);
const FLIP_MOVE = new Int16Array(18 * 2048);
const SLICE_MOVE = new Int16Array(18 * 495);
const CP_MOVE1 = new Int32Array(18 * 40320);
(function buildCoordMoveTables() {
  const co = new Uint8Array(8), eo = new Uint8Array(12), pos = new Int8Array(4);
  const cp = new Uint8Array(8), ep = new Uint8Array(12);
  for (let m = 0; m < 18; m++) {
    const pm = CPM[m], om = COM[m], qm = EPM[m], rm = EOM[m];
    for (let t = 0; t < 2187; t++) {
      twistDecode(t, co);
      const nc = new Uint8Array(8);
      for (let i = 0; i < 8; i++) nc[i] = (co[pm[i]] + om[i]) % 3;
      TWIST_MOVE[m * 2187 + t] = twistEncode(nc);
    }
    for (let f = 0; f < 2048; f++) {
      flipDecode(f, eo);
      const ne = new Uint8Array(12);
      for (let i = 0; i < 12; i++) ne[i] = (eo[qm[i]] + rm[i]) % 2;
      FLIP_MOVE[m * 2048 + f] = flipEncode(ne);
    }
    for (let s = 0; s < 495; s++) {
      sliceDecode(s, pos);
      let mask = 0;
      for (let i = 0; i < 4; i++) mask |= 1 << pos[i];
      const np = [];
      for (let i = 0; i < 12; i++) if (mask & (1 << qm[i])) np.push(i);
      const ne = new Uint8Array(12); // 0 everywhere, 8 exactly on slice positions
      for (let i = 0; i < 4; i++) ne[np[i]] = 8;
      SLICE_MOVE[m * 495 + s] = sliceEncode(ne);
    }
    for (let c = 0; c < 40320; c++) {
      perm8Decode(c, cp);
      const nc = new Uint8Array(8);
      for (let i = 0; i < 8; i++) nc[i] = cp[pm[i]];
      CP_MOVE1[m * 40320 + c] = perm8Encode(nc);
    }
  }
})();

// ---------- pruning tables (BFS from solved) ----------
function bfsTable(size, moveTable, nMoves) {
  const dist = new Int8Array(size).fill(-1);
  const q = new Int32Array(size);
  let head = 0, tail = 0;
  dist[0] = 0; q[tail++] = 0;
  while (head < tail) {
    const s = q[head++];
    const d = dist[s] + 1;
    for (let m = 0; m < nMoves; m++) {
      const ns = moveTable[m * size + s];
      if (dist[ns] < 0) { dist[ns] = d; q[tail++] = ns; }
    }
  }
  return dist;
}
const TWIST_DIST = bfsTable(2187, TWIST_MOVE, 18);
const FLIP_DIST = bfsTable(2048, FLIP_MOVE, 18);
const SLICE_DIST = bfsTable(495, SLICE_MOVE, 18);

// (twist, flip) pair table: exact joint distance, 2187 x 2048.
const PAIR_TABLE = (function buildPairTable() {
  const N = 2187 * 2048;
  const dist = new Int8Array(N).fill(-1);
  const q = new Int32Array(N);
  let head = 0, tail = 0;
  dist[0] = 0; q[tail++] = 0;
  while (head < tail) {
    const s = q[head++];
    const d = dist[s] + 1;
    const t = (s / 2048) | 0, f = s & 2047;
    for (let m = 0; m < 18; m++) {
      const ns = TWIST_MOVE[m * 2187 + t] * 2048 + FLIP_MOVE[m * 2048 + f];
      if (dist[ns] < 0) { dist[ns] = d; q[tail++] = ns; }
    }
  }
  return dist;
})();
function hPhase1(tw, fl, sl) {
  const a = PAIR_TABLE[tw * 2048 + fl];
  const b = SLICE_DIST[sl];
  return a > b ? a : b;
}

// ---------- phase 2 ----------
// Phase-2 moves: U U2 U' D D2 D' R2 L2 F2 B2 (quarter turns on U/D only).
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];
// Coordinate move tables under phase-2 moves:
//   CP_MOVE2: corner permutation index (40320)
//   EP_MOVE2: UD-edge permutation index (40320)
//   SLICE_MOVE2: slice-edge permutation index (24)
const CP_MOVE2 = new Int32Array(10 * 40320);
const EP_MOVE2 = new Int32Array(10 * 40320);
const SLICE_MOVE2 = new Int16Array(10 * 24);
(function buildP2MoveTables() {
  const cp = new Uint8Array(8), ep = new Uint8Array(8), sl = new Uint8Array(4);
  for (let m2 = 0; m2 < 10; m2++) {
    const m = P2_MOVES[m2];
    const pm = CPM[m], qm = EPM[m];
    for (let c = 0; c < 40320; c++) {
      perm8Decode(c, cp);
      const nc = new Uint8Array(8);
      for (let i = 0; i < 8; i++) nc[i] = cp[pm[i]];
      CP_MOVE2[m2 * 40320 + c] = perm8Encode(nc);
      const ne = new Uint8Array(8);
      for (let i = 0; i < 8; i++) ne[i] = cp[qm[i]];
      EP_MOVE2[m2 * 40320 + c] = perm8Encode(ne);
    }
    for (let s = 0; s < 24; s++) {
      perm4Decode(s, sl);
      const ns = new Uint8Array(4);
      for (let j = 0; j < 4; j++) ns[j] = sl[qm[8 + j] - 8];
      SLICE_MOVE2[m2 * 24 + s] = perm4Encode(ns);
    }
  }
})();
function p2Key(cp, ep, sl) { return (cp * 40320 + ep) * 24 + sl; }

// Exact optimal phase-2 distances for every G1 state within 7 moves (Map),
// plus the SET of states at exactly 8 moves as a compact sorted Float64Array
// (a Map for 5M entries would blow the 512 MB limit; the sorted array is
// ~40 MB). p2Dist returns 9 for anything further out.
const P2_TABLE = (function buildP2Table() {
  const map = new Map();
  const q = [0];
  map.set(0, 0);
  let head = 0;
  while (head < q.length) {
    const key = q[head++];
    const d = map.get(key);
    if (d >= 7) continue;
    const sl = key % 24;
    const r = (key / 24) | 0;
    const ep = r % 40320;
    const cp = (r / 40320) | 0;
    for (let m2 = 0; m2 < 10; m2++) {
      const nk = p2Key(
        CP_MOVE2[m2 * 40320 + cp],
        EP_MOVE2[m2 * 40320 + ep],
        SLICE_MOVE2[m2 * 24 + sl]);
      if (!map.has(nk)) { map.set(nk, d + 1); q.push(nk); }
    }
  }
  return map;
})();
const P2_D8 = (function buildP2Depth8() {
  // All neighbours of depth-7 states that are not already in the table are
  // exactly the states at distance 8.
  const arr = [];
  for (const key of P2_TABLE.keys()) {
    const d = P2_TABLE.get(key);
    if (d !== 7) continue;
    const sl = key % 24;
    const r = (key / 24) | 0;
    const ep = r % 40320;
    const cp = (r / 40320) | 0;
    for (let m2 = 0; m2 < 10; m2++) {
      const nk = p2Key(
        CP_MOVE2[m2 * 40320 + cp],
        EP_MOVE2[m2 * 40320 + ep],
        SLICE_MOVE2[m2 * 24 + sl]);
      if (!P2_TABLE.has(nk)) arr.push(nk);
    }
  }
  arr.sort((a, b) => a - b);
  const out = new Float64Array(arr.length);
  let n = 0;
  for (let i = 0; i < arr.length; i++) {
    if (i === 0 || arr[i] !== arr[i - 1]) out[n++] = arr[i];
  }
  return out.subarray(0, n);
})();
function p2Dist8(key) {
  let lo = 0, hi = P2_D8.length - 1;
  while (lo <= hi) {
    const mid = (lo + hi) >> 1;
    const v = P2_D8[mid];
    if (v === key) return true;
    if (v < key) lo = mid + 1; else hi = mid - 1;
  }
  return false;
}
function p2Dist(cp, ep, sl) {
  const key = p2Key(cp, ep, sl);
  const d = P2_TABLE.get(key);
  if (d !== undefined) return d;
  return p2Dist8(key) ? 8 : 9; // 9 = unknown, at least 9
}

// Greedy descent on the exact table: the optimal phase-2 move list, or null.
function p2Greedy(cp, ep, sl) {
  let d = p2Dist(cp, ep, sl);
  if (d >= 9) return null;
  const out = [];
  let c = cp, e = ep, s = sl;
  while (d > 0) {
    let found = false;
    for (let m2 = 0; m2 < 10; m2++) {
      const nc = CP_MOVE2[m2 * 40320 + c];
      const ne = EP_MOVE2[m2 * 40320 + e];
      const ns = SLICE_MOVE2[m2 * 24 + s];
      if (p2Dist(nc, ne, ns) === d - 1) {
        out.push(P2_MOVES[m2]);
        c = nc; e = ne; s = ns; d--; found = true; break;
      }
    }
    if (!found) return null;
  }
  return out;
}

// Bounded phase-2 search for states outside the exact table: iterative
// deepening from the heuristic, so the first solution found is optimal.
// Returns the move list, or null when none exists within maxDepth/nodeCap.
// (Only used when it could still beat the current best.)
let p2Nodes = 0;
function p2Search(cp, ep, sl, maxDepth, nodeCap) {
  const h0 = p2Dist(cp, ep, sl);
  if (h0 === 0) return [];
  const pathArr = [];
  p2Nodes = 0;
  function rec(c, e, s, depth, bound, lastFace) {
    if (++p2Nodes > nodeCap) return false;
    const h = p2Dist(c, e, s);
    if (depth + h > bound) return false;
    if (h === 0) return true;
    for (let m2 = 0; m2 < 10; m2++) {
      const m = P2_MOVES[m2];
      const f = moveFace(m);
      if (f === lastFace) continue;
      if (lastFace === OPP_FACE[f] && f <= 2) continue; // D->U, B->F, L->R pruned
      pathArr.push(m);
      if (rec(CP_MOVE2[m2 * 40320 + c], EP_MOVE2[m2 * 40320 + e],
        SLICE_MOVE2[m2 * 24 + s], depth + 1, bound, f)) return true;
      pathArr.pop();
    }
    return false;
  }
  for (let bound = h0; bound <= maxDepth; bound++) {
    pathArr.length = 0;
    if (rec(cp, ep, sl, 0, bound, -1)) return pathArr.slice();
    if (p2Nodes > nodeCap) return null;
  }
  return null;
}

// ---------- reorientation (6 axes) ----------
function cross3(a, b) {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}
// [up face, front face] for each axis; the UD axis is the pair's first face.
const AXIS_DEFS = [[0, 2], [3, 2], [2, 0], [5, 0], [1, 2], [4, 2]];
const AXIS_PERM = [];    // facelet perm of the rotation
const AXIS_OLDFACE = []; // AXIS_OLDFACE[a][new face] = old face
for (const def of AXIS_DEFS) {
  const up = FACE_NORMAL[def[0]], fr = FACE_NORMAL[def[1]];
  const rt = cross3(up, fr);
  const key = (v) => v[0] + ',' + v[1] + ',' + v[2];
  const img = new Map();
  img.set(key(rt), [1, 0, 0]); img.set(key(up), [0, 1, 0]); img.set(key(fr), [0, 0, 1]);
  img.set(key([-rt[0], -rt[1], -rt[2]]), [-1, 0, 0]);
  img.set(key([-up[0], -up[1], -up[2]]), [0, -1, 0]);
  img.set(key([-fr[0], -fr[1], -fr[2]]), [0, 0, -1]);
  // Images of the three basis vectors, then rotate any vector component-wise.
  const ix = img.get('1,0,0'), iy = img.get('0,1,0'), iz = img.get('0,0,1');
  const rot = (v) => [
    v[0] * ix[0] + v[1] * iy[0] + v[2] * iz[0],
    v[0] * ix[1] + v[1] * iy[1] + v[2] * iz[1],
    v[0] * ix[2] + v[1] * iy[2] + v[2] * iz[2],
  ];
  const perm = new Uint8Array(54);
  for (let i = 0; i < 54; i++) {
    const p = rot([F_POS[i * 3], F_POS[i * 3 + 1], F_POS[i * 3 + 2]]);
    const n = rot([F_NOR[i * 3], F_NOR[i * 3 + 1], F_NOR[i * 3 + 2]]);
    perm[i] = F_INDEX.get(p[0] + ',' + p[1] + ',' + p[2] + '|' + n[0] + ',' + n[1] + ',' + n[2]);
  }
  AXIS_PERM.push(perm);
  const oldFace = new Int8Array(6);
  for (let a = 0; a < 6; a++) {
    const n = img.get(key(FACE_NORMAL[a]));
    for (let g = 0; g < 6; g++) {
      const v = FACE_NORMAL[g];
      if (v[0] === n[0] && v[1] === n[1] && v[2] === n[2]) { oldFace[g] = a; break; }
    }
  }
  AXIS_OLDFACE.push(oldFace);
}

// ---------- post-processing / verification ----------
// Merge adjacent moves on the same face (U U -> U2, U U' -> cancel).
function simplify(moves) {
  const out = [];
  for (const m of moves) {
    const f = moveFace(m), p = (m % 3) + 1;
    if (out.length > 0 && moveFace(out[out.length - 1]) === f) {
      const lp = (out[out.length - 1] % 3) + 1;
      const np = (lp + p) % 4;
      out.pop();
      if (np !== 0) out.push(f * 3 + (np - 1));
    } else {
      out.push(m);
    }
  }
  return out;
}
function verifySolution(facelets, moves) {
  let f = facelets;
  for (const m of moves) f = applyFaceletPerm(f, FPERM[m]);
  return isSolvedFacelet(f);
}

// ---------- phase-1 DFS ----------
// Enumerates all phase-1 solutions up to maxDepth (stopping at `jobCap`
// solutions), evaluating the optimal phase-2 for each and keeping the best.
let nodesUsed = 0;
let nodeBudget = 0;
let budgetHit = false;
let bestTotal = 100;
let bestMoves = null;
let p2Calls = 0;
let cubeFacelets = null;
let jobInitCp, jobInitCo, jobInitEp, jobInitEo;
let jobAxis = 0, jobPre = -1, jobCap = 0, jobSolutions = 0;
let jobNodeCap = 0, jobNodeStart = 0, jobAbort = false;

const DFS_PATH = new Int8Array(20);
// Fixed move order for the enumeration.
const DFS_MOVE_ORDER = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];

function considerCandidate(d1, p2moves) {
  const total = d1 + p2moves.length;
  if (total >= bestTotal + 2) return; // cannot beat best even after simplification
  const raw = [];
  if (jobPre >= 0) raw.push(jobPre);
  for (let i = 0; i < d1; i++) raw.push(DFS_PATH[i]);
  for (const m of p2moves) raw.push(m);
  const oldFace = AXIS_OLDFACE[jobAxis];
  const mapped = raw.map((m) => oldFace[moveFace(m)] * 3 + (m % 3));
  const simp = simplify(mapped);
  if (simp.length >= bestTotal) return;
  if (!verifySolution(cubeFacelets, simp)) return; // safety net
  bestTotal = simp.length;
  bestMoves = simp;
}

function evaluateSolution(d1) {
  jobSolutions++;
  if (d1 >= bestTotal + 2) return;
  const cp = jobInitCp.slice(), co = jobInitCo.slice();
  const ep = jobInitEp.slice(), eo = jobInitEo.slice();
  for (let i = 0; i < d1; i++) applyMove(cp, co, ep, eo, DFS_PATH[i]);
  const cpIdx = perm8Encode(cp);
  const epIdx = perm8Encode(ep.subarray(0, 8));
  const slArr = new Uint8Array(4);
  for (let j = 0; j < 4; j++) slArr[j] = ep[8 + j] - 8;
  const slIdx = perm4Encode(slArr);
  const h2 = p2Dist(cpIdx, epIdx, slIdx);
  if (h2 <= 8) {
    if (d1 + h2 >= bestTotal + 2) return;
    const p2 = p2Greedy(cpIdx, epIdx, slIdx);
    if (p2 !== null) considerCandidate(d1, p2);
  } else {
    // Distance unknown (at least 8): a bounded optimal search is worth it
    // whenever an 8-move phase 2 still beats the current best, at any phase-1
    // depth. Throttled per cube; its nodes count toward the global budget.
    if (bestMoves === null) {
      const p2 = p2Search(cpIdx, epIdx, slIdx, 30, 100000);
      nodesUsed += p2Nodes;
      if (p2 !== null) considerCandidate(d1, p2);
    } else if (d1 + 8 < bestTotal && p2Calls < 300) {
      p2Calls++;
      const p2 = p2Search(cpIdx, epIdx, slIdx, bestTotal - d1 - 1, 20000);
      nodesUsed += p2Nodes;
      if (p2 !== null) considerCandidate(d1, p2);
    }
  }
}

function dfs(tw, fl, sl, cpIdx, depth, maxDepth, lastFace) {
  nodesUsed++;
  if (budgetHit || jobAbort || jobSolutions >= jobCap) return;
  if ((nodesUsed & 1023) === 0) {
    if (nodesUsed >= nodeBudget) { budgetHit = true; return; }
    if (nodesUsed - jobNodeStart >= jobNodeCap) { jobAbort = true; return; }
    if (nodesUsed >= cubeNodeLimit) { jobAbort = true; return; }
  }
  if (tw === 0 && fl === 0 && sl === 0) { evaluateSolution(depth); return; }
  if (depth >= maxDepth) return;
  const h = hPhase1(tw, fl, sl);
  if (depth + h > maxDepth) return;
  if (depth + h >= bestTotal + 2) return; // cannot beat the incumbent even simplified
  // h-guided move ordering: try the moves that get closest to G1 first
  // (lowest resulting slice distance, then lowest h). A good solution found
  // early drops bestTotal, and the bestTotal prune then cuts the rest of the
  // tree — measured 12-13x fewer nodes for the same best on hard cubes.
  // Scratch is per recursion depth (a shared global would be clobbered by
  // the recursive call); insertion sort is fastest for <=18 candidates.
  const HB = depth * 126;
  let nc = 0;
  for (let k = 0; k < 18; k++) {
    const m = DFS_MOVE_ORDER[k];
    const f = moveFace(m);
    if (f === lastFace) continue;
    if (lastFace === OPP_FACE[f] && f <= 2) continue; // D->U, B->F, L->R pruned
    const ntw = TWIST_MOVE[m * 2187 + tw], nfl = FLIP_MOVE[m * 2048 + fl], nsl = SLICE_MOVE[m * 495 + sl];
    const nh = hPhase1(ntw, nfl, nsl);
    if (depth + 1 + nh > maxDepth) continue;
    const o = HB + nc * 7;
    HG[o] = SLICE_DIST[nsl]; HG[o + 1] = nh; HG[o + 2] = m;
    HG[o + 3] = ntw; HG[o + 4] = nfl; HG[o + 5] = nsl; HG[o + 6] = f;
    nc++;
  }
  for (let i = 1; i < nc; i++) {
    const o = HB + i * 7;
    const k0 = HG[o], k1 = HG[o + 1];
    const v2 = HG[o + 2], v3 = HG[o + 3], v4 = HG[o + 4], v5 = HG[o + 5], v6 = HG[o + 6];
    let j = i - 1;
    while (j >= 0) {
      const q = HB + j * 7;
      if (HG[q] < k0 || (HG[q] === k0 && HG[q + 1] <= k1)) break;
      HG[q + 7] = HG[q]; HG[q + 8] = HG[q + 1]; HG[q + 9] = HG[q + 2];
      HG[q + 10] = HG[q + 3]; HG[q + 11] = HG[q + 4]; HG[q + 12] = HG[q + 5]; HG[q + 13] = HG[q + 6];
      j--;
    }
    const r = HB + (j + 1) * 7;
    HG[r] = k0; HG[r + 1] = k1; HG[r + 2] = v2; HG[r + 3] = v3; HG[r + 4] = v4; HG[r + 5] = v5; HG[r + 6] = v6;
  }
  for (let i = 0; i < nc; i++) {
    const o = HB + i * 7;
    DFS_PATH[depth] = HG[o + 2];
    dfs(HG[o + 3], HG[o + 4], HG[o + 5], CP_MOVE1[HG[o + 2] * 40320 + cpIdx], depth + 1, maxDepth, HG[o + 6]);
    if (budgetHit || jobAbort || jobSolutions >= jobCap) return;
  }
}
const HG = new Int32Array(19 * 18 * 7); // per-depth scratch, depth <= 18

// One search job: a single (axis, pre-move) view at the given depth and cap.
// Returns 'budget' | 'cap' | 'nodelimit' | 'done'.
function runJob(axis, pre, maxDepth, cap, nodeCap, startDepth) {
  if (budgetHit) return 'budget';
  p2Calls = 0; // per-job throttle: Phase A must not exhaust the h2=8 budget
  jobNodeCap = nodeCap || 1000000000;
  jobNodeStart = nodesUsed;
  jobAbort = false;
  let f = applyFaceletPerm(cubeFacelets, AXIS_PERM[axis]);
  if (pre >= 0) f = applyFaceletPerm(f, FPERM[pre]);
  const st = faceletToCubie(f);
  jobInitCp = st[0]; jobInitCo = st[1]; jobInitEp = st[2]; jobInitEo = st[3];
  jobAxis = axis; jobPre = pre;
  const tw = twistEncode(jobInitCo), fl = flipEncode(jobInitEo);
  const sl = sliceEncode(jobInitEp);
  const cpIdx = perm8Encode(jobInitCp);
  // Iterative deepening: enumerate shallow phase-1 solutions first so a good
  // bestTotal is found early and prunes the deep passes (a single deep-first
  // DFS fills its solution cap with deep, bad solutions before ever reaching
  // the shallow ones). Cap is per depth level.
  let hitCap = false;
  const startD = startDepth || Math.min(maxDepth, 11);
  for (let d = startD; d <= maxDepth; d++) {
    jobCap = cap; jobSolutions = 0;
    dfs(tw, fl, sl, cpIdx, 0, d, -1);
    hitCap = jobSolutions >= cap;
    if (budgetHit || jobAbort) break;
  }
  if (budgetHit) return 'budget';
  if (jobAbort) return 'nodelimit';
  return hitCap ? 'cap' : 'done';
}

// ---------- driver ----------
// Axes 0,2,4 = the UD, FB, RL pairs (one direction each; the flipped direction
// of a pair gives the same best, verified by the d1<=11 sweep and by the
// 3-axes vs 6-axes runs scoring identically).
const AXES = [0, 2, 4];
const TOTAL_NODE_BUDGET = 120000000;
const CAP_STD = 30000;
const CAP_BIG = 150000;
const PRE_MOVES = [3, 4, 5, 12, 13, 14, 6, 7, 8, 15, 16, 17]; // R L F B, all powers

let cubeNodeLimit = 0;
function solveCube(st, axis, pre, maxDepth, cap, nodeCap, startDepth) {
  if (budgetHit) return false;
  if (nodesUsed >= cubeNodeLimit) return false;
  const before = nodesUsed;
  cubeFacelets = st.facelets;
  bestTotal = st.bestTotal;
  bestMoves = st.bestMoves;
  p2Calls = st.p2calls || 0;
  const status = runJob(axis, pre, maxDepth, cap, nodeCap, startDepth);
  st.nodes = (st.nodes || 0) + (nodesUsed - before);
  st.bestTotal = bestTotal;
  st.bestMoves = bestMoves;
  st.p2calls = p2Calls;
  if (status === 'cap') {
    if (!st.capHits) st.capHits = [];
    st.capHits.push([axis, pre, maxDepth]);
  }
  return !budgetHit && nodesUsed < cubeNodeLimit;
}

function main() {
  nodeBudget = TOTAL_NODE_BUDGET;
  const state = [];
  for (let i = 1; i <= 10; i++) {
    const id = 'i' + String(i).padStart(3, '0');
    const txt = fs.readFileSync(path.join('/input', id, 'cube.txt'), 'utf8').trim();
    const f = new Uint8Array(54);
    for (let j = 0; j < 54; j++) f[j] = FACE_OF_LETTER[txt[j]];
    state.push({ id, facelets: f, bestTotal: 100, bestMoves: null, nodes: 0, capHits: [], p2calls: 0 });
  }

  // Phase A: level 11 only, 3 axes, cap 30k. Cheap full enumeration; every
  // cube gets a solid baseline (the d1<=11 sweep averaged 21.8 moves).
  // Per-cube budget 30M so every cube is covered.
  for (const st of state) {
    if (budgetHit) break;
    cubeNodeLimit = Math.min(nodesUsed + 30000000, TOTAL_NODE_BUDGET);
    for (const a of AXES) if (!solveCube(st, a, -1, 11, CAP_STD, 20000000, 11)) break;
    console.error(st.id + ' phaseA best=' + st.bestTotal + ' nodes=' + st.nodes);
  }
  const hardest = state.slice().sort((a, b) => b.bestTotal - a.bestTotal);
  // Phases B-F round-robin across cubes: one view per cube per round, so no
  // single hard cube can hog the whole budget before the others get a turn.
  cubeNodeLimit = TOTAL_NODE_BUDGET;
  // Phase B: 12 pre-moves on axis 0, level 12, round-robin.
  for (const pre of PRE_MOVES) {
    for (const st of hardest) if (!solveCube(st, 0, pre, 12, CAP_STD, 8000000, 12)) break;
    if (budgetHit) break;
  }
  // Phase C: level 12, axes 0/2/4, round-robin.
  for (const a of AXES) {
    for (const st of hardest) if (!solveCube(st, a, -1, 12, CAP_STD, 8000000, 12)) break;
    if (budgetHit) break;
  }
  // Phase D: level 13, axes 0/2/4, round-robin.
  for (const a of AXES) {
    for (const st of hardest) if (!solveCube(st, a, -1, 13, CAP_STD, 8000000, 13)) break;
    if (budgetHit) break;
  }
  // Phase E: pre-moves on axes 2 and 4, level 12, round-robin.
  for (const a of [2, 4]) {
    for (const pre of PRE_MOVES) {
      for (const st of hardest) if (!solveCube(st, a, pre, 12, CAP_STD, 8000000, 12)) break;
      if (budgetHit) break;
    }
    if (budgetHit) break;
  }
  // Phase F: pre-moves on axis 0, level 13, round-robin.
  for (const pre of PRE_MOVES) {
    for (const st of hardest) if (!solveCube(st, 0, pre, 13, CAP_STD, 8000000, 13)) break;
    if (budgetHit) break;
  }
  // Phase G: big-cap re-runs of cap-hit views at level 13.
  for (const st of hardest) {
    const hits = st.capHits || [];
    for (const h of hits) {
      if (h[2] < 13) continue;
      if (!solveCube(st, h[0], h[1], 13, CAP_BIG, 50000000, 13)) break;
    }
    if (budgetHit) break;
  }
  // Phase H: level 14 on the single hardest cube, identity pre-move only.
  if (!budgetHit) {
    const st = hardest[0];
    for (const a of AXES) if (!solveCube(st, a, -1, 14, CAP_STD, 50000000, 14)) break;
  }

  // Emergency fallback: any cube still unsolved gets a deep search.
  for (const st of state) {
    if (st.bestMoves === null && !budgetHit) {
      for (const a of AXES) if (!solveCube(st, a, -1, 18, 1000, 50000000, 11)) break;
    }
  }

  // Write outputs.
  let totalMoves = 0;
  for (const st of state) {
    const moves = st.bestMoves || [];
    const outDir = path.join('/output', st.id);
    fs.mkdirSync(outDir, { recursive: true });
    const text = moves.map(moveName).join(' ');
    fs.writeFileSync(path.join(outDir, 'solution.txt'), text);
    totalMoves += moves.length;
    console.error(st.id + ' moves=' + moves.length + ' nodes=' + st.nodes);
  }
  console.error('total moves=' + totalMoves + ' avg=' + (totalMoves / 10).toFixed(2) +
    ' nodes=' + nodesUsed + ' budgetHit=' + budgetHit);
}

main();
