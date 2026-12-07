// Rubik's Cube solver v2: anytime two-phase (Kociemba) search tuned for short
// half-turn-metric solutions on shallow scrambles.
//
// Method: enumerate phase-1 endpoints (twist/flip/slice -> G1) at increasing
// depth, prioritise them by their phase-2 lower bound, and solve phase 2
// optimally (IDA* with combined-coordinate pruning tables and a transposition
// table). The search repeats over all 24 cube rotations x {normal, inverse}
// and over 18 pre-moves, keeping a global incumbent. All budgets are counted
// work (generated transitions), never the wall clock, so two runs on the same
// input write byte-identical outputs. Every table is generated at runtime
// from the cubie model, so the repository stays a single small file.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ============================== cubie model ==============================
// Corners URF,UFL,ULB,UBR,DFR,DLF,DBL,DRB; edges UR,UF,UL,UB,DR,DF,DL,DB,FR,FL,BL,BR.
// Face turns U,R,F,D,L,B as cubie permutations (the standard Kociemba model
// the kit's cube.mjs publishes).
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];
const FACES = 'URFDLB';
function solvedCube() {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}
function cloneCube(c) { return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() }; }
function multiply(a, b) { // a then b
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { const f = b.cp[i]; cp[i] = a.cp[f]; co[i] = (a.co[f] + b.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { const f = b.ep[i]; ep[i] = a.ep[f]; eo[i] = (a.eo[f] + b.eo[i]) % 2; }
  return { cp, co, ep, eo };
}
function invertCube(c) {
  const r = solvedCube();
  for (let i = 0; i < 8; i++) { r.cp[c.cp[i]] = i; r.co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { r.ep[c.ep[i]] = i; r.eo[c.ep[i]] = c.eo[i]; }
  return r;
}
function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}
// Move m = face*3 + (power-1), power 1,2,3 (3 = counter-clockwise).
const MOVES = [];
for (let f = 0; f < 6; f++) {
  let cur = solvedCube();
  for (let p = 1; p <= 3; p++) { cur = multiply(cur, BASIC[f]); MOVES.push(cur); }
}
const _TCP = new Array(8), _TCO = new Array(8), _TEP = new Array(12), _TEO = new Array(12);
function applyMove(c, m) {
  const mv = MOVES[m];
  for (let i = 0; i < 8; i++) { const f = mv.cp[i]; _TCP[i] = c.cp[f]; _TCO[i] = (c.co[f] + mv.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { const f = mv.ep[i]; _TEP[i] = c.ep[f]; _TEO[i] = (c.eo[f] + mv.eo[i]) % 2; }
  for (let i = 0; i < 8; i++) { c.cp[i] = _TCP[i]; c.co[i] = _TCO[i]; }
  for (let i = 0; i < 12; i++) { c.ep[i] = _TEP[i]; c.eo[i] = _TEO[i]; }
}
function faceOf(m) { return (m / 3) | 0; }
function powerOf(m) { return (m % 3) + 1; }
function invertMove(m) { return faceOf(m) * 3 + ((4 - powerOf(m)) % 4) - 1; }
function moveString(moves) {
  return moves.map((m) => FACES[faceOf(m)] + (powerOf(m) === 2 ? '2' : powerOf(m) === 3 ? "'" : '')).join(' ');
}
// Merge same-face neighbours and commute opposite faces to expose merges.
function reduceMoves(moves) {
  let a = moves.slice();
  let changed = true;
  while (changed) {
    changed = false;
    const out = [];
    for (let i = 0; i < a.length; i++) {
      const m = a[i];
      if (out.length && faceOf(out[out.length - 1]) === faceOf(m)) {
        const p = (powerOf(out[out.length - 1]) + powerOf(m)) % 4;
        out.pop();
        if (p) out.push(faceOf(m) * 3 + p - 1);
        changed = true;
      } else out.push(m);
    }
    a = out;
    for (let i = 0; i + 2 < a.length; i++) {
      const f0 = faceOf(a[i]), f1 = faceOf(a[i + 1]), f2 = faceOf(a[i + 2]);
      if (f2 === f0 && (f1 + 3) % 6 === f0) {
        const t = a[i + 1]; a[i + 1] = a[i + 2]; a[i + 2] = t;
        changed = true;
      }
    }
  }
  return a;
}

// ============================ facelet <-> cubie ============================
const CORNER_FACELET = [[8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11], [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51]];
const EDGE_FACELET = [[5, 10], [7, 19], [3, 37], [1, 46], [32, 16], [28, 25], [30, 43], [34, 52], [23, 12], [21, 41], [50, 39], [48, 14]];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];
function cubeFromFacelets(s) {
  if (!s || s.length !== 54) return null;
  const c = solvedCube();
  for (let i = 0; i < 8; i++) {
    const cols = [s[CORNER_FACELET[i][0]], s[CORNER_FACELET[i][1]], s[CORNER_FACELET[i][2]]];
    let ori = -1;
    for (let k = 0; k < 3; k++) if (cols[k] === 'U' || cols[k] === 'D') ori = k;
    if (ori < 0) return null;
    const c1 = cols[(ori + 1) % 3], c2 = cols[(ori + 2) % 3];
    let found = -1;
    for (let j = 0; j < 8; j++) {
      const cc = CORNER_COLOR[j];
      if (cc[1] === c1 && cc[2] === c2) { found = j; break; }
    }
    if (found < 0) return null;
    c.cp[i] = found; c.co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const cols = [s[EDGE_FACELET[i][0]], s[EDGE_FACELET[i][1]]];
    let found = -1, ori = 0;
    for (let j = 0; j < 12; j++) {
      const cc = EDGE_COLOR[j];
      if (cc[0] === cols[0] && cc[1] === cols[1]) { found = j; ori = 0; break; }
      if (cc[0] === cols[1] && cc[1] === cols[0]) { found = j; ori = 1; break; }
    }
    if (found < 0) return null;
    c.ep[i] = found; c.eo[i] = ori;
  }
  return c;
}
function cubeToFacelets(c) {
  const s = new Array(54);
  for (let f = 0; f < 6; f++) s[f * 9 + 4] = FACES[f];
  for (let i = 0; i < 8; i++) {
    const cols = CORNER_COLOR[c.cp[i]];
    for (let k = 0; k < 3; k++) s[CORNER_FACELET[i][(k + c.co[i]) % 3]] = cols[k];
  }
  for (let i = 0; i < 12; i++) {
    const cols = EDGE_COLOR[c.ep[i]];
    for (let k = 0; k < 2; k++) s[EDGE_FACELET[i][(k + c.eo[i]) % 2]] = cols[k];
  }
  return s.join('');
}

// ================================ rotations ================================
// Facelet geometry: each facelet has a 3D cubie position and an outward normal.
const FACE_NORMAL = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
function faceletGeom(idx) {
  const face = (idx / 9) | 0, n = idx % 9, r = (n / 3) | 0, col = n % 3;
  const a = col - 1, b = 1 - r; // a: right, b: up in the face picture
  let pos;
  if (face === 0) pos = [a, 1, -b];        // U: F at bottom of picture
  else if (face === 1) pos = [1, b, -a];   // R: F at left
  else if (face === 2) pos = [a, b, 1];    // F
  else if (face === 3) pos = [a, -1, b];   // D: F at top
  else if (face === 4) pos = [-1, b, a];   // L: F at right
  else pos = [-a, b, -1];                  // B: R at left
  return { pos, nrm: FACE_NORMAL[face] };
}
const GEOM_KEY = new Map();
for (let i = 0; i < 54; i++) { const g = faceletGeom(i); GEOM_KEY.set(g.pos.join(',') + '|' + g.nrm.join(','), i); }
function buildRotations() {
  const perms = [[0, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0]];
  const rots = [];
  for (const p of perms) {
    for (let mask = 0; mask < 8; mask++) {
      const s = [(mask & 1) ? -1 : 1, (mask & 2) ? -1 : 1, (mask & 4) ? -1 : 1];
      // determinant of the signed permutation matrix
      const inv = (p[0] > p[1] ? 1 : 0) + (p[0] > p[2] ? 1 : 0) + (p[1] > p[2] ? 1 : 0);
      const det = (inv % 2 ? -1 : 1) * s[0] * s[1] * s[2];
      if (det !== 1) continue;
      const apply = (v) => [s[0] * v[p[0]], s[1] * v[p[1]], s[2] * v[p[2]]];
      const applyInv = (v) => { const o = [0, 0, 0]; for (let i = 0; i < 3; i++) o[p[i]] = s[i] * v[i]; return o; };
      const perm = new Array(54);
      for (let i = 0; i < 54; i++) {
        const g = faceletGeom(i);
        perm[GEOM_KEY.get(apply(g.pos).join(',') + '|' + apply(g.nrm).join(','))] = i;
      }
      // faceMap[rotatedFace] = original face whose turn it corresponds to
      const faceMap = [];
      for (let f = 0; f < 6; f++) {
        const n = applyInv(FACE_NORMAL[f]);
        faceMap.push(FACE_NORMAL.findIndex((x) => x[0] === n[0] && x[1] === n[1] && x[2] === n[2]));
      }
      const upImg = apply(FACE_NORMAL[0]);
      const group = upImg[1] !== 0 ? 0 : upImg[0] !== 0 ? 1 : 2;
      const identity = p[0] === 0 && p[1] === 1 && p[2] === 2 && mask === 0;
      rots.push({ perm, faceMap, group, identity, key: p.join('') + ':' + mask });
    }
  }
  rots.sort((x, y) => x.group - y.group || (x.identity ? 0 : 1) - (y.identity ? 0 : 1) || (x.key < y.key ? -1 : 1));
  return rots;
}
const ROTATIONS = buildRotations();
function rotateFacelets(s, rot) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[i] = s[rot.perm[i]];
  return out.join('');
}

// ============================ coordinates/tables ============================
const BINOM = [];
for (let n = 0; n <= 12; n++) { BINOM.push(new Array(13).fill(0)); BINOM[n][0] = 1; for (let k = 1; k <= n; k++) BINOM[n][k] = BINOM[n - 1][k - 1] + BINOM[n - 1][k]; }
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
function twistIndex(c) { let t = 0; for (let i = 6; i >= 0; i--) t = t * 3 + c.co[i]; return t; }
function twistToCube(t) {
  const c = solvedCube(); let sum = 0;
  for (let i = 0; i < 7; i++) { c.co[i] = t % 3; sum += c.co[i]; t = (t / 3) | 0; }
  c.co[7] = (3 - (sum % 3)) % 3; return c;
}
function flipIndex(c) { let f = 0; for (let i = 10; i >= 0; i--) f = f * 2 + c.eo[i]; return f; }
function flipToCube(f) {
  const c = solvedCube(); let sum = 0;
  for (let i = 0; i < 11; i++) { c.eo[i] = f % 2; sum += c.eo[i]; f = (f / 2) | 0; }
  c.eo[11] = sum % 2; return c;
}
function sliceIndex(c) {
  const pos = [];
  for (let i = 0; i < 12; i++) if (c.ep[i] >= 8) pos.push(i);
  let idx = 0;
  for (let j = 0; j < 4; j++) idx += BINOM[11 - pos[3 - j]][j + 1];
  return idx;
}
function sliceToCube(s) {
  const c = solvedCube();
  const r = new Array(4); let rest = s;
  for (let j = 3; j >= 0; j--) { let v = j; while (BINOM[v + 1][j + 1] <= rest) v++; r[j] = v; rest -= BINOM[v][j + 1]; }
  const pos = [11 - r[3], 11 - r[2], 11 - r[1], 11 - r[0]];
  let mi = 0, ui = 0;
  for (let i = 0; i < 12; i++) c.ep[i] = pos.includes(i) ? 8 + mi++ : ui++;
  return c;
}
function permIndex(arr, n) {
  let idx = 0;
  for (let i = 0; i < n; i++) { let smaller = 0; for (let j = i + 1; j < n; j++) if (arr[j] < arr[i]) smaller++; idx += smaller * FACT[n - 1 - i]; }
  return idx;
}
function permIndexOff(arr, off, n) {
  let idx = 0;
  for (let i = 0; i < n; i++) { let smaller = 0; const v = arr[off + i]; for (let j = i + 1; j < n; j++) if (arr[off + j] < v) smaller++; idx += smaller * FACT[n - 1 - i]; }
  return idx;
}
function permToArr(p, base, n) {
  const avail = []; for (let i = 0; i < n; i++) avail.push(base + i);
  const out = [];
  for (let i = 0; i < n; i++) { const f = FACT[n - 1 - i]; const k = (p / f) | 0; p %= f; out.push(avail.splice(k, 1)[0]); }
  return out;
}
function cornerPermIndex(c) { return permIndex(c.cp, 8); }
function cornerPermToCube(p) { const c = solvedCube(); c.cp = permToArr(p, 0, 8); return c; }
function edgePermIndex(c) { return permIndexOff(c.ep, 0, 8); }
function edgePermToCube(p) { const c = solvedCube(); const a = permToArr(p, 0, 8); for (let i = 0; i < 8; i++) c.ep[i] = a[i]; return c; }
function slicePermIndex(c) { return permIndexOff(c.ep, 8, 4); }
// Relative-order coordinates, well-defined for any state: udRel = Lehmer rank
// of the UD edges (0..7) in position order; slRel = same for slice edges.
function udRelIndex(c) {
  const seq = [];
  for (let i = 0; i < 12; i++) if (c.ep[i] < 8) seq.push(c.ep[i]);
  return permIndex(seq, 8);
}
function udRelToCube(p) { const c = solvedCube(); const a = permToArr(p, 0, 8); for (let i = 0; i < 8; i++) c.ep[i] = a[i]; return c; }
function slRelIndex(c) {
  const seq = [];
  for (let i = 0; i < 12; i++) if (c.ep[i] >= 8) seq.push(c.ep[i] - 8);
  return permIndex(seq, 4);
}
function slRelToCube(p) { const c = solvedCube(); const a = permToArr(p, 0, 4); for (let i = 0; i < 4; i++) c.ep[8 + i] = a[i] + 8; return c; }
function slicePermToCube(p) { const c = solvedCube(); const a = permToArr(p, 8, 4); for (let i = 0; i < 4; i++) c.ep[8 + i] = a[i]; return c; }

const ALL18 = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];
const G1_MOVES = [0, 1, 2, 9, 10, 11, 4, 7, 13, 16]; // U,U2,U',D,D2,D',R2,F2,L2,B2
const G1_INDEX = new Array(18).fill(-1);
G1_MOVES.forEach((m, i) => { G1_INDEX[m] = i; });
function legalMoves(prev, moves) {
  if (prev < 0) return moves;
  const pf = faceOf(prev);
  return moves.filter((m) => { const f = faceOf(m); return f !== pf && !((f + 3) % 6 === pf && f < pf); });
}
const LEGAL1 = [], LEGAL2 = [];
for (let prev = -1; prev < 18; prev++) { LEGAL1.push(legalMoves(prev, ALL18)); LEGAL2.push(legalMoves(prev, G1_MOVES)); }

function buildMoveTable(size, toCube, fromCube, moves) {
  const table = new Uint16Array(size * moves.length);
  const scratch = { cp: new Int8Array(8), co: new Int8Array(8), ep: new Int8Array(12), eo: new Int8Array(12) };
  const tCp = new Int8Array(8), tCo = new Int8Array(8), tEp = new Int8Array(12), tEo = new Int8Array(12);
  for (let i = 0; i < size; i++) {
    const rep = toCube(i);
    for (let mi = 0; mi < moves.length; mi++) {
      for (let k = 0; k < 8; k++) { scratch.cp[k] = rep.cp[k]; scratch.co[k] = rep.co[k]; }
      for (let k = 0; k < 12; k++) { scratch.ep[k] = rep.ep[k]; scratch.eo[k] = rep.eo[k]; }
      const mv = MOVES[moves[mi]];
      for (let k = 0; k < 8; k++) { const f = mv.cp[k]; tCp[k] = scratch.cp[f]; tCo[k] = (scratch.co[f] + mv.co[k]) % 3; }
      for (let k = 0; k < 12; k++) { const f = mv.ep[k]; tEp[k] = scratch.ep[f]; tEo[k] = (scratch.eo[f] + mv.eo[k]) % 2; }
      for (let k = 0; k < 8; k++) { scratch.cp[k] = tCp[k]; scratch.co[k] = tCo[k]; }
      for (let k = 0; k < 12; k++) { scratch.ep[k] = tEp[k]; scratch.eo[k] = tEo[k]; }
      table[i * moves.length + mi] = fromCube(scratch);
    }
  }
  return table;
}
function buildPruningDB1(size, move, moves) {
  const nMoves = moves.length;
  const dist = new Uint8Array(size).fill(255);
  const queue = new Int32Array(size);
  let head = 0, tail = 0;
  dist[0] = 0; queue[tail++] = 0;
  while (head < tail) {
    const cur = queue[head++], d = dist[cur] + 1, base = cur * nMoves;
    for (let mi = 0; mi < nMoves; mi++) {
      const nxt = move[base + mi];
      if (dist[nxt] === 255) { dist[nxt] = d; queue[tail++] = nxt; }
    }
  }
  return dist;
}
function buildPruningDB(sizeA, sizeB, moveA, moveB, moves) {  const n = sizeA * sizeB, nMoves = moves.length;
  const dist = new Uint8Array(n).fill(255);
  const queue = new Int32Array(n);
  let head = 0, tail = 0;
  dist[0] = 0; queue[tail++] = 0;
  while (head < tail) {
    const cur = queue[head++], d = dist[cur] + 1;
    const a = (cur / sizeB) | 0, b = cur - a * sizeB;
    const baseA = a * nMoves, baseB = b * nMoves;
    for (let mi = 0; mi < nMoves; mi++) {
      const nxt = moveA[baseA + mi] * sizeB + moveB[baseB + mi];
      if (dist[nxt] === 255) { dist[nxt] = d; queue[tail++] = nxt; }
    }
  }
  return dist;
}

// ============================ pattern databases ============================
// Corner PDB: BFS distance of (cornerPerm, twist) over all 18 moves, capped
// at maxDepth (deeper states get maxDepth+1, still admissible). The frontier
// is bucket-sorted by perm each level so dist accesses stay cache-local.
function buildCornerPDB(cpMove18, twistMove, maxDepth, buf1, buf2) {
  const SIZE = 40320 * 2187;
  const dist = new Uint8Array(SIZE).fill(255);
  const counts = new Int32Array(40320);
  const pos = new Int32Array(40320);
  dist[0] = 0;
  buf1[0] = 0;
  let fsize = 1;
  for (let d = 0; d < maxDepth && fsize > 0; d++) {
    counts.fill(0);
    for (let i = 0; i < fsize; i++) counts[(buf1[i] / 2187) | 0]++;
    pos[0] = 0;
    for (let p = 1; p < 40320; p++) pos[p] = pos[p - 1] + counts[p - 1];
    for (let i = 0; i < fsize; i++) { const idx = buf1[i]; buf2[pos[(idx / 2187) | 0]++] = idx; }
    let nsize = 0;
    const nd = d + 1;
    for (let i = 0; i < fsize; i++) {
      const idx = buf2[i];
      const perm = (idx / 2187) | 0, tw = idx - perm * 2187;
      const bp = perm * 18, bt = tw * 18;
      for (let m = 0; m < 18; m++) {
        const nxt = cpMove18[bp + m] * 2187 + twistMove[bt + m];
        if (dist[nxt] === 255) { dist[nxt] = nd; buf1[nsize++] = nxt; }
      }
    }
    fsize = nsize;
  }
  const cap = maxDepth + 1;
  for (let i = 0; i < SIZE; i++) if (dist[i] === 255) dist[i] = cap;
  return dist;
}
// 6-edge PDB tables: state = (combination of the 6 distinguished edges'
// positions, their relative perm, their flips). Transitions factor through
// per-(combination, move) perm/flip maps, shared by both edge groups.
function combRank6(pos) { let r = 0; for (let i = 0; i < 6; i++) r += BINOM[pos[i]][i + 1]; return r; }
function combDecode6(r) {
  const pos = new Array(6); let rest = r;
  for (let i = 5; i >= 0; i--) { let v = i; while (BINOM[v + 1][i + 1] <= rest) v++; pos[i] = v; rest -= BINOM[v][i + 1]; }
  return pos;
}
function buildEdgeTables() {
  const combMove = new Uint16Array(924 * 18);
  const mapIdT = new Uint16Array(924 * 18);
  const mapList = [];
  const mapSeen = new Map();
  for (let c = 0; c < 924; c++) {
    const pos = combDecode6(c);
    const slotOf = new Array(12).fill(-1);
    pos.forEach((p, s) => { slotOf[p] = s; });
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      const npos = [];
      for (let i = 0; i < 12; i++) if (slotOf[mv.ep[i]] >= 0) npos.push(i);
      combMove[c * 18 + m] = combRank6(npos);
      const permMap = npos.map((p) => slotOf[mv.ep[p]]);
      const flipMask = npos.map((p) => mv.eo[p]);
      const key = permMap.join(',') + '|' + flipMask.join(',');
      let id = mapSeen.get(key);
      if (id === undefined) { id = mapList.length; mapSeen.set(key, id); mapList.push({ permMap, flipMask }); }
      mapIdT[c * 18 + m] = id;
    }
  }
  const MC = mapList.length;
  const permTrans = new Uint16Array(720 * MC);
  const flipTrans = new Uint8Array(64 * MC);
  for (let p = 0; p < 720; p++) {
    const perm = permToArr(p, 0, 6);
    for (let id = 0; id < MC; id++) {
      const pm = mapList[id].permMap;
      permTrans[p * MC + id] = permIndex(pm.map((s) => perm[s]), 6);
    }
  }
  for (let f = 0; f < 64; f++) {
    for (let id = 0; id < MC; id++) {
      const { permMap, flipMask } = mapList[id];
      let nf = 0;
      for (let s = 0; s < 6; s++) nf |= (((f >> permMap[s]) & 1) ^ flipMask[s]) << s;
      flipTrans[f * MC + id] = nf;
    }
  }
  return { combMove, mapIdT, permTrans, flipTrans, MC };
}
function buildEdgePDB(et, homePos, maxDepth, buf1, buf2) {
  const SIZE = 924 * 720 * 64;
  const dist = new Uint8Array(SIZE).fill(255);
  const counts = new Int32Array(924);
  const pos = new Int32Array(924);
  const start = combRank6(homePos) * 720 * 64;
  dist[start] = 0;
  buf1[0] = start;
  let fsize = 1;
  const { combMove, mapIdT, permTrans, flipTrans, MC } = et;
  for (let d = 0; d < maxDepth && fsize > 0; d++) {
    counts.fill(0);
    for (let i = 0; i < fsize; i++) counts[(buf1[i] / 46080) | 0]++;
    pos[0] = 0;
    for (let p = 1; p < 924; p++) pos[p] = pos[p - 1] + counts[p - 1];
    for (let i = 0; i < fsize; i++) { const idx = buf1[i]; buf2[pos[(idx / 46080) | 0]++] = idx; }
    let nsize = 0;
    const nd = d + 1;
    for (let i = 0; i < fsize; i++) {
      const idx = buf2[i];
      const flip = idx % 64, tmp = (idx / 64) | 0, perm = tmp % 720, comb = (tmp / 720) | 0;
      const bc = comb * 18, bp = perm * MC, bf = flip * MC;
      for (let m = 0; m < 18; m++) {
        const mid = mapIdT[bc + m];
        const nxt = (combMove[bc + m] * 720 + permTrans[bp + mid]) * 64 + flipTrans[bf + mid];
        if (dist[nxt] === 255) { dist[nxt] = nd; buf1[nsize++] = nxt; }
      }
    }
    fsize = nsize;
  }
  const cap = maxDepth + 1;
  for (let i = 0; i < SIZE; i++) if (dist[i] === 255) dist[i] = cap;
  return dist;
}
function edgeCoords6(c, D) {
  const pos = [], perm = [];
  let flip = 0;
  for (let i = 0; i < 12; i++) {
    const slot = D.indexOf(c.ep[i]);
    if (slot >= 0) { flip |= c.eo[i] << pos.length; perm.push(slot); pos.push(i); }
  }
  return [combRank6(pos), permIndex(perm, 6), flip];
}

// ================================= search =================================
const BUDGET = Symbol('budget');
class Solver {
  constructor() {
    this.twistMove = buildMoveTable(2187, twistToCube, twistIndex, ALL18);
    this.flipMove = buildMoveTable(2048, flipToCube, flipIndex, ALL18);
    this.sliceMove = buildMoveTable(495, sliceToCube, sliceIndex, ALL18);
    this.cpMove = buildMoveTable(40320, cornerPermToCube, cornerPermIndex, G1_MOVES);
    this.epMove = buildMoveTable(40320, edgePermToCube, edgePermIndex, G1_MOVES);
    this.spMove = buildMoveTable(24, slicePermToCube, slicePermIndex, G1_MOVES);
    this.tsDB = buildPruningDB(2187, 495, this.twistMove, this.sliceMove, ALL18);
    this.fsDB = buildPruningDB(2048, 495, this.flipMove, this.sliceMove, ALL18);
    this.tfDB = buildPruningDB(2187, 2048, this.twistMove, this.flipMove, ALL18);
    // Cached 6-combination positions and 6-permutation arrays, used to
    // reconstruct phase-2 coordinates at phase-1 endpoints.
    this.combPos6 = new Int8Array(924 * 6);
    for (let c = 0; c < 924; c++) { const pos = combDecode6(c); for (let s = 0; s < 6; s++) this.combPos6[c * 6 + s] = pos[s]; }
    this.permArr6 = new Int8Array(720 * 6);
    for (let p = 0; p < 720; p++) { const pa = permToArr(p, 0, 6); for (let s = 0; s < 6; s++) this.permArr6[p * 6 + s] = pa[s]; }
    this.cpSpDB = buildPruningDB(40320, 24, this.cpMove, this.spMove, G1_MOVES);
    this.epSpDB = buildPruningDB(40320, 24, this.epMove, this.spMove, G1_MOVES);
    // Single-phase IDA* move table: corner perm over all 18 moves.
    this.cpMove18 = buildMoveTable(40320, cornerPermToCube, cornerPermIndex, ALL18);
    this.ttKey = new Int32Array(1048576);
    this.ttDepth = new Int16Array(1048576);
    this.ttGen = new Int32Array(1048576);
    this.ttGenCur = 0;
    this.kidH = new Int32Array(240); this.kidM = new Int32Array(240);
    this.kidCP = new Int32Array(240); this.kidEP = new Int32Array(240); this.kidSP = new Int32Array(240);
    // Pattern databases for IDA* (depth-capped BFS; caps stay admissible).
    const buf1 = new Int32Array(26000000), buf2 = new Int32Array(26000000);
    this.cornerPDB = buildCornerPDB(this.cpMove18, this.twistMove, 8, buf1, buf2);
    this.edgeTables = buildEdgeTables();
    this.edgePDBA = buildEdgePDB(this.edgeTables, [0, 1, 2, 3, 4, 5], 7, buf1, buf2);
    this.edgePDBB = buildEdgePDB(this.edgeTables, [6, 7, 8, 9, 10, 11], 7, buf1, buf2);
    this.homeA = combRank6([0, 1, 2, 3, 4, 5]);
    this.homeB = combRank6([6, 7, 8, 9, 10, 11]);
    // IDA* transposition table (open addressing, generation-stamped).
    this.waCoords = new Int32Array(4000000 * 10);
    this.waParent = new Int32Array(4000000);
    this.waMove = new Int8Array(4000000);
    this.waG = new Int16Array(4000000);
    this.waHeapF = new Int32Array(4000000);
    this.waHeapN = new Int32Array(4000000);
    this.waSlot = new Int32Array(4000000);
    this.waTT = new Int32Array(8388608);
    this.waTTG = new Int16Array(8388608);
  }
  h1(tw, fl, sl) {
    const a = this.tsDB[tw * 495 + sl], b = this.fsDB[fl * 495 + sl], c = this.tfDB[tw * 2048 + fl];
    const m = a > b ? a : b;
    return c > m ? c : m;
  }
  h2(cp, ep, sp) { return Math.max(this.cpSpDB[cp * 24 + sp], this.epSpDB[ep * 24 + sp]); }

  // Phase 2: optimal G1 solution up to maxLen, or null. cap = node cap for this call.
  // Transposition table: flat arrays with a generation stamp (no Map, no allocs).
  phase2(cp, ep, sp, maxLen, ctx, cap) {
    const startH = this.h2(cp, ep, sp);
    if (startH > maxLen) return null;
    const counter = ctx.counter;
    const capAt = Math.min(counter.limit, counter.n + cap);
    for (let limit = startH; limit <= maxLen; limit++) {
      const path = [];
      this.ttGenCur++;
      const found = this.dfs2(cp, ep, sp, 0, limit, -1, path, counter, capAt);
      if (found) return path.slice();
      if (counter.n >= capAt) return null;
    }
    return null;
  }
  dfs2(cp, ep, sp, depth, limit, prev, path, counter, capAt) {
    if (cp === 0 && ep === 0 && sp === 0) return true;
    const h = this.h2(cp, ep, sp);
    if (depth + h > limit) return false;
    const key = (cp * 40320 + ep) * 24 + sp;
    const tti = ((key * 2654435761) >>> 12) & 1048575;
    if (this.ttGen[tti] === this.ttGenCur && this.ttKey[tti] === key && this.ttDepth[tti] <= depth) return false;
    this.ttGen[tti] = this.ttGenCur; this.ttKey[tti] = key; this.ttDepth[tti] = depth;
    for (const m of LEGAL2[prev + 1]) {
      counter.n++;
      if (counter.n >= counter.limit) throw BUDGET;
      if (counter.n >= capAt) return false;
      const gi = G1_INDEX[m];
      const ncp = this.cpMove[cp * 10 + gi], nep = this.epMove[ep * 10 + gi], nsp = this.spMove[sp * 10 + gi];
      if (depth + 1 + this.h2(ncp, nep, nsp) > limit) continue;
      path.push(m);
      if (this.dfs2(ncp, nep, nsp, depth + 1, limit, m, path, counter, capAt)) return true;
      path.pop();
    }
    return false;
  }

  // Single-phase IDA* with pattern-database heuristics and a transposition
  // table. weight2 = 2*w: w=1 (weight2=2) is optimal IDA*; w>1 focuses the
  // search (finds short solutions fast, may miss some). Returns a solution of
  // length <= maxDepth, or null (proven none when w=1 and the cap was not
  // hit; the caller distinguishes via counter delta). Each generated child
  // charges 3 budget units (heavier node than a two-phase transition).
  hIda(tw, fl, sl, cp, cA, pA, fA, cB, pB, fB) {
    let h = this.cornerPDB[cp * 2187 + tw];
    const a = this.edgePDBA[(cA * 720 + pA) * 64 + fA]; if (a > h) h = a;
    const b = this.edgePDBB[(cB * 720 + pB) * 64 + fB]; if (b > h) h = b;
    const d = this.tsDB[tw * 495 + sl]; if (d > h) h = d;
    const e = this.fsDB[fl * 495 + sl]; if (e > h) h = e;
    return h;
  }
  // Weighted A* with a global transposition table. Ordering f2 = 2g +
  // weight2*h (weight2=2 is plain A*, optimal); pruning uses the admissible
  // bound g + h <= maxDepth, so any solution returned has length <=
  // maxDepth. Expansions charge 8 budget units. Returns moves or null.
  waSolve(cube, maxDepth, capExpansions, ctx, weight2, guide) {
    const counter = ctx.counter;
    const et = this.edgeTables, MC = et.MC;
    const tw0 = twistIndex(cube), fl0 = flipIndex(cube), sl0 = sliceIndex(cube), cp0 = cornerPermIndex(cube);
    const [cA0, pA0, fA0] = edgeCoords6(cube, [0, 1, 2, 3, 4, 5]);
    const [cB0, pB0, fB0] = edgeCoords6(cube, [6, 7, 8, 9, 10, 11]);
    const h0 = this.hIda(tw0, fl0, sl0, cp0, cA0, pA0, fA0, cB0, pB0, fB0);
    if (h0 > maxDepth) return null;
    const coords = this.waCoords, parent = this.waParent, moveOf = this.waMove, gOf = this.waG;
    const heapF = this.waHeapF, heapN = this.waHeapN;
    const tt = this.waTT, ttG = this.waTTG, slotOf = this.waSlot;
    tt.fill(0);
    let nNodes = 0, heapSize = 0, expansions = 0;
    // Open-addressing transposition table over the full coordinate tuple:
    // returns the slot for this state, or -1 when an equal-or-cheaper node
    // is already known. Collisions probe linearly; the stored node's
    // coordinates are compared exactly, so duplicates never reach the heap.
    const ttSlot = (tw, fl, sl, cp, cA, pA, fA, cB, pB, fB, g) => {
      let s = (Math.imul(cp * 2187 + tw, 2654435761) ^ Math.imul((cA * 720 + pA) * 64 + fA, 40503) ^ Math.imul((cB * 720 + pB) * 64 + fB, 97) ^ Math.imul(fl * 495 + sl, 131)) >>> 9 & 8388607;
      for (let probe = 0; probe < 128; probe++) {
        const v = tt[s];
        if (v === 0) return s;
        const o = (v - 1) * 10;
        if (coords[o] === tw && coords[o + 1] === fl && coords[o + 2] === sl && coords[o + 3] === cp && coords[o + 4] === cA && coords[o + 5] === pA && coords[o + 6] === fA && coords[o + 7] === cB && coords[o + 8] === pB && coords[o + 9] === fB) {
          return ttG[s] <= g ? -1 : s;
        }
        s = (s + 1) & 8388607;
      }
      return -1;
    };
    const pushNode = (tw, fl, sl, cp, cA, pA, fA, cB, pB, fB, g, par, mv, h, slot) => {
      const idx = nNodes++;
      const o = idx * 10;
      coords[o] = tw; coords[o + 1] = fl; coords[o + 2] = sl; coords[o + 3] = cp; coords[o + 4] = cA;
      coords[o + 5] = pA; coords[o + 6] = fA; coords[o + 7] = cB; coords[o + 8] = pB; coords[o + 9] = fB;
      parent[idx] = par; moveOf[idx] = mv; gOf[idx] = g; slotOf[idx] = slot;
      tt[slot] = idx + 1; ttG[slot] = g;
      const f2 = 2 * g + weight2 * h - (guide && mv >= 0 && guide[g - 1] === mv ? 2 : 0);
      let i = heapSize++;
      heapF[i] = f2; heapN[i] = idx;
      while (i > 0) {
        const p = (i - 1) >> 1;
        if (heapF[p] < heapF[i] || (heapF[p] === heapF[i] && gOf[heapN[p]] >= gOf[heapN[i]])) break;
        const tf = heapF[p]; heapF[p] = heapF[i]; heapF[i] = tf;
        const tn = heapN[p]; heapN[p] = heapN[i]; heapN[i] = tn;
        i = p;
      }
    };
    pushNode(tw0, fl0, sl0, cp0, cA0, pA0, fA0, cB0, pB0, fB0, 0, -1, -1, h0, ttSlot(tw0, fl0, sl0, cp0, cA0, pA0, fA0, cB0, pB0, fB0, 0));
    while (heapSize > 0) {
      if (expansions >= capExpansions || nNodes >= 3900000) return null;
      // pop min
      const top = heapN[0];
      heapSize--;
      if (heapSize > 0) {
        heapF[0] = heapF[heapSize]; heapN[0] = heapN[heapSize];
        let i = 0;
        for (;;) {
          let l = 2 * i + 1, r = l + 1, s = i;
          if (l < heapSize && (heapF[l] < heapF[s] || (heapF[l] === heapF[s] && gOf[heapN[l]] > gOf[heapN[s]]))) s = l;
          if (r < heapSize && (heapF[r] < heapF[s] || (heapF[r] === heapF[s] && gOf[heapN[r]] > gOf[heapN[s]]))) s = r;
          if (s === i) break;
          const tf = heapF[s]; heapF[s] = heapF[i]; heapF[i] = tf;
          const tn = heapN[s]; heapN[s] = heapN[i]; heapN[i] = tn;
          i = s;
        }
      }
      const o = top * 10;
      const tw = coords[o], fl = coords[o + 1], sl = coords[o + 2], cp = coords[o + 3];
      const cA = coords[o + 4], pA = coords[o + 5], fA = coords[o + 6], cB = coords[o + 7], pB = coords[o + 8], fB = coords[o + 9];
      const g = gOf[top];
      if (ttG[slotOf[top]] < g) continue; // stale heap entry, a cheaper node superseded it
      if (tw === 0 && fl === 0 && sl === 0 && cp === 0 && cA === this.homeA && pA === 0 && fA === 0 && cB === this.homeB && pB === 0 && fB === 0) {
        const path = [];
        for (let n = top; parent[n] >= 0; n = parent[n]) path.push(moveOf[n]);
        return path.reverse();
      }
      expansions++;
      counter.n += 40;
      if (counter.n >= counter.limit) throw BUDGET;
      const prev = moveOf[top];
      for (const m of LEGAL1[prev + 1]) {
        const ntw = this.twistMove[tw * 18 + m], nfl = this.flipMove[fl * 18 + m], nsl = this.sliceMove[sl * 18 + m];
        const ncp = this.cpMove18[cp * 18 + m];
        const midA = et.mapIdT[cA * 18 + m], midB = et.mapIdT[cB * 18 + m];
        const ncA = et.combMove[cA * 18 + m], npA = et.permTrans[pA * MC + midA], nfA = et.flipTrans[fA * MC + midA];
        const ncB = et.combMove[cB * 18 + m], npB = et.permTrans[pB * MC + midB], nfB = et.flipTrans[fB * MC + midB];
        const ng = g + 1;
        const nh = this.hIda(ntw, nfl, nsl, ncp, ncA, npA, nfA, ncB, npB, nfB);
        if (ng + nh > maxDepth) continue;
        const slot = ttSlot(ntw, nfl, nsl, ncp, ncA, npA, nfA, ncB, npB, nfB, ng);
        if (slot < 0) continue;
        pushNode(ntw, nfl, nsl, ncp, ncA, npA, nfA, ncB, npB, nfB, ng, top, m, nh, slot);
        if (nNodes >= 3900000) return null;
      }
    }
    return null;
  }

  // Enumerate phase-1 endpoints of exactly length d1 in DFS order, handing
  // them to onChunk in h2-sorted chunks of 200 (diversity of DFS order with
  // local prioritisation). The DFS maintains coordinates incrementally
  // (twist, flip, slice, corner perm, and the two 6-edge pattern
  // coordinates), so an endpoint's phase-2 coordinates are reconstructed
  // from the pattern positions in ~150 operations instead of applying the
  // whole path to a scratch cubie.
  enumerateEndpoints(tcube, tw, fl, sl, d1, visitCap, nodeCap, maxH2, ctx, onChunk) {
    const counter = ctx.counter;
    const et = this.edgeTables, MC = et.MC;
    const chunk = [];
    const path = [];
    const epArr = new Int8Array(12);
    let visits = 0, nodes = 0, stop = false;
    const flush = () => {
      if (!chunk.length) return;
      chunk.sort((x, y) => x.h2 - y.h2 || x.key - y.key);
      onChunk(chunk.slice());
      chunk.length = 0;
    };
    const rec = (tw2, fl2, sl2, cp2, cA, pA, cB, pB, depth, prev) => {
      if (stop) return;
      if (depth === d1) {
        if (tw2 === 0 && fl2 === 0 && sl2 === 0) {
          visits++;
          counter.n += 12;
          if (counter.n >= counter.limit) throw BUDGET;
          for (let s = 0; s < 6; s++) epArr[this.combPos6[cA * 6 + s]] = this.permArr6[pA * 6 + s];
          for (let s = 0; s < 6; s++) epArr[this.combPos6[cB * 6 + s]] = 6 + this.permArr6[pB * 6 + s];
          const ep = permIndexOff(epArr, 0, 8), sp = permIndexOff(epArr, 8, 4);
          const h2e = this.epSpDB[ep * 24 + sp];
          if (h2e <= maxH2) {
            const h2 = Math.max(h2e, this.cpSpDB[cp2 * 24 + sp]);
            if (h2 <= maxH2) chunk.push({ path: path.slice(), cp: cp2, ep, sp, h2, key: (cp2 * 40320 + ep) * 24 + sp });
          }
          if (chunk.length >= 200) flush();
          if (visits >= visitCap) stop = true;
        }
        return;
      }
      if (depth + this.h1(tw2, fl2, sl2) > d1) return;
      for (const m of LEGAL1[prev + 1]) {
        counter.n++;
        nodes++;
        if (counter.n >= counter.limit) throw BUDGET;
        if (nodes >= nodeCap) { stop = true; return; }
        const ntw = this.twistMove[tw2 * 18 + m], nfl = this.flipMove[fl2 * 18 + m], nsl = this.sliceMove[sl2 * 18 + m];
        if (depth + 1 + this.h1(ntw, nfl, nsl) > d1) continue;
        const midA = et.mapIdT[cA * 18 + m], midB = et.mapIdT[cB * 18 + m];
        path.push(m);
        rec(ntw, nfl, nsl, this.cpMove18[cp2 * 18 + m],
          et.combMove[cA * 18 + m], et.permTrans[pA * MC + midA],
          et.combMove[cB * 18 + m], et.permTrans[pB * MC + midB], depth + 1, m);
        path.pop();
        if (stop) return;
      }
    };
    const [cA0, pA0] = edgeCoords6(tcube, [0, 1, 2, 3, 4, 5]);
    const [cB0, pB0] = edgeCoords6(tcube, [6, 7, 8, 9, 10, 11]);
    rec(tw, fl, sl, cornerPermIndex(tcube), cA0, pA0, cB0, pB0, 0, -1);
    flush();
  }

  // One perspective (rotation + optional inverse) on `cube`, with baseLen
  // moves already spent (pre-move). d1 range: max(d1From,h0) .. min(d1ToAbs,
  // h0+d1Extra). mapBack turns frame moves into original moves; wrap adds the
  // pre-move. Phase 2 runs in two tiers: a cheap cap for every endpoint,
  // then a deep cap for the endpoints the cheap cap could not settle.
  runPerspective(cube, rot, inv, baseLen, d1From, d1ToAbs, d1Extra, visitCap, nodeCap, p2cap1, p2cap2, ctx, wrap) {
    const counter = ctx.counter;
    const pid = (rot ? ROTATIONS.indexOf(rot) : 0) * 2 + (inv ? 1 : 0);
    let facelets = cubeToFacelets(cube);
    if (rot) facelets = rotateFacelets(facelets, rot);
    let tcube = cubeFromFacelets(facelets);
    if (!tcube) return;
    if (inv) tcube = invertCube(tcube);
    const tw = twistIndex(tcube), fl = flipIndex(tcube), sl = sliceIndex(tcube);
    const h0 = this.h1(tw, fl, sl);
    const mapBack = (moves) => {
      let out = moves;
      if (inv) out = out.slice().reverse().map(invertMove);
      if (rot) out = out.map((m) => rot.faceMap[faceOf(m)] * 3 + (m % 3));
      return out;
    };
    const tryP2 = (e, d1, cap) => {
      const cost = baseLen + d1;
      const maxLen = ctx.incumbent === Infinity ? 18 : ctx.incumbent - cost;
      if (maxLen < e.h2) return;
      // Phase-2 coordinates live in this perspective's frame; the same
      // numeric key in another perspective is a different physical state,
      // so cache keys are namespaced by perspective id.
      const k2 = e.key + pid * 39000000000;
      const cached = ctx.p2cache.get(k2);
      let p2 = null;
      if (cached && cached.moves) p2 = cached.moves;
      else if (cached && cached.failUpTo >= maxLen) return;
      else {
        const before = counter.n;
        p2 = this.phase2(e.cp, e.ep, e.sp, maxLen, ctx, cap);
        if (p2) ctx.p2cache.set(k2, { moves: p2 });
        else if (counter.n - before < cap) ctx.p2cache.set(k2, { failUpTo: maxLen });
        else return 'capped';
      }
      if (!p2) return;
      const combined = reduceMoves(wrap(mapBack(e.path.concat(p2))));
      if (combined.length < ctx.incumbent) {
        const check = cloneCube(ctx.orig);
        for (const m of combined) applyMove(check, m);
        if (isSolved(check)) { ctx.incumbent = combined.length; ctx.bestMoves = combined; }
      }
    };
    const d1To = Math.min(d1ToAbs, h0 + d1Extra);
    for (let d1 = Math.max(d1From, h0); d1 <= d1To; d1++) {
      if (counter.n >= counter.limit || ctx.incumbent <= 14) return;
      if (baseLen + d1 >= ctx.incumbent) return;
      const deferred = [];
      const maxH2 = ctx.incumbent === Infinity ? 99 : ctx.incumbent - (baseLen + d1);
      this.enumerateEndpoints(tcube, tw, fl, sl, d1, visitCap, nodeCap, maxH2, ctx, (chunk) => {
        for (const e of chunk) {
          if (counter.n >= counter.limit || ctx.incumbent <= 14) return;
          const cost = baseLen + d1;
          const prevTried = ctx.tried.get(e.key + pid * 39000000000);
          if (prevTried !== undefined && prevTried <= cost) continue;
          ctx.tried.set(e.key + pid * 39000000000, cost);
          if (cost + e.h2 > ctx.incumbent) continue;
          if (tryP2(e, d1, p2cap1) === 'capped') deferred.push(e);
        }
      });
      if (p2cap2 > 0) {
        deferred.sort((x, y) => x.h2 - y.h2 || x.key - y.key);
        for (const e of deferred) {
          if (counter.n >= counter.limit || ctx.incumbent <= 14) return;
          if (baseLen + d1 + e.h2 > ctx.incumbent) continue;
          tryP2(e, d1, p2cap2);
        }
      }
    }
  }

  solveOne(orig, totalBudget) {
    if (isSolved(orig)) return { moves: [], length: 0 };
    const ctx = {
      orig,
      counter: { n: 0, limit: totalBudget },
      incumbent: Infinity,
      bestMoves: null,
      tried: new Map(),
      p2cache: new Map(),
    };
    const identity = (m) => m;
    const all = [];
    for (const inv of [false, true]) for (const rot of ROTATIONS) all.push({ rot, inv });
    const core = [];
    for (const inv of [false, true]) for (let g = 0; g < 3; g++) core.push({ rot: ROTATIONS.find((r) => r.group === g), inv });
    const done = () => ctx.counter.n >= ctx.counter.limit || ctx.incumbent <= 14;
    const accept = (moves) => {
      const combined = reduceMoves(moves);
      if (combined.length >= ctx.incumbent) return false;
      const check = cloneCube(orig);
      for (const m of combined) applyMove(check, m);
      if (!isSolved(check)) return false;
      ctx.incumbent = combined.length; ctx.bestMoves = combined;
      return true;
    };
    // Stage 1 (two-phase rounds) gets 40% of the budget. Core perspectives
    // (one rotation per axis x inverse) are dug deep first; pre-moves and
    // the remaining rotations follow.
    try {
      ctx.counter.limit = Math.floor(totalBudget * 0.7);
      for (const p of core) { if (done()) break; this.runPerspective(orig, p.rot, p.inv, 0, 0, 12, 2, 3000, 1500000, 4000, 0, ctx, identity); }
      for (const p of core) { if (done()) break; this.runPerspective(orig, p.rot, p.inv, 0, 0, 12, 99, 60000, 60000000, 20000, 400000, ctx, identity); }
      for (let pre = 0; pre < 18 && !done(); pre++) {
        const c2 = cloneCube(orig); applyMove(c2, pre);
        const wrap = (ms) => [pre].concat(ms);
        for (const p of core) { if (done()) break; this.runPerspective(c2, p.rot, p.inv, 1, 0, 12, 99, 20000, 12000000, 20000, 200000, ctx, wrap); }
      }
      for (const p of all) { if (done()) break; this.runPerspective(orig, p.rot, p.inv, 0, 0, 12, 99, 20000, 8000000, 20000, 200000, ctx, identity); }
    } catch (e) {
      if (e !== BUDGET) throw e;
    }
    // Stage 2: pre-move pairs. Two fixed moves, then two-phase: escapes the
    // two-phase decomposition gap that single pre-moves cannot. Pairs are
    // ranked by the PDB heuristic of the resulting cube; the best 48 run.
    if (ctx.bestMoves) {
      try {
        ctx.counter.limit = Math.floor(totalBudget * 0.82);
        const pairs = [];
        for (let a = 0; a < 18; a++) {
          const ca = cloneCube(orig); applyMove(ca, a);
          for (const b of LEGAL1[a + 1]) {
            const cb = cloneCube(ca); applyMove(cb, b);
            const [cA, pA, fA] = edgeCoords6(cb, [0, 1, 2, 3, 4, 5]);
            const [cB, pB, fB] = edgeCoords6(cb, [6, 7, 8, 9, 10, 11]);
            const h = this.hIda(twistIndex(cb), flipIndex(cb), sliceIndex(cb), cornerPermIndex(cb), cA, pA, fA, cB, pB, fB);
            pairs.push([h, a, b]);
          }
        }
        pairs.sort((x, y) => x[0] - y[0] || x[1] - y[1] || x[2] - y[2]);
        for (const [, a, b] of pairs.slice(0, 160)) {
          if (done()) break;
          const c2 = cloneCube(orig); applyMove(c2, a); applyMove(c2, b);
          const wrap = (ms) => [a, b].concat(ms);
          for (const p of all) { if (done()) break; this.runPerspective(c2, p.rot, p.inv, 2, 0, 12, 99, 4000, 300000, 20000, 150000, ctx, wrap); }
        }
      } catch (e) {
        if (e !== BUDGET) throw e;
      }
    }
    ctx.counter.limit = Math.floor(totalBudget * 0.95);
    // Stage 3: polishing — re-solve windows of the incumbent optimally
    // (IDA* with PDBs); when IDA* hits its cap on a small window, fall back
    // to a focused two-phase search on the window's relative cube.
    const polish = () => {
      let improved = true;
      while (improved && !done()) {
        improved = false;
        for (const w of [15, 14, 13, 12, 11, 10, 9, 16, 8, 17]) {
          if (done()) break;
          const S = ctx.bestMoves;
          if (S.length <= w) continue;
          for (let i = 0; i + w <= S.length; i++) {
            if (done()) break;
            const stateA = cloneCube(orig);
            for (let k = 0; k < i; k++) applyMove(stateA, S[k]);
            const stateB = cloneCube(stateA);
            for (let k = i; k < i + w; k++) applyMove(stateB, S[k]);
            const rel = multiply(invertCube(stateB), stateA);
            if (isSolved(rel)) continue;
            const before = ctx.counter.n;
            let sol = this.waSolve(rel, w - 1, 600000, ctx, 2, S.slice(i, i + w));
            if (!sol && ctx.counter.n - before >= 4000000) {
              const sub = { orig: rel, counter: ctx.counter, incumbent: w, bestMoves: null, tried: new Map(), p2cache: ctx.p2cache };
              for (const p of core) {
                if (done() || sub.bestMoves) break;
                this.runPerspective(rel, p.rot, p.inv, 0, 0, 12, 99, 20000, 3000000, 20000, 200000, sub, identity);
              }
              sol = sub.bestMoves;
            }
            if (sol && sol.length < w) {
              if (accept(S.slice(0, i).concat(sol, S.slice(i + w)))) { improved = true; break; }
            }
          }
          if (improved) break;
        }
      }
    };
    // Stage 3a: pre-move triples for cubes still stuck at 20+ moves. Three
    // fixed moves (ranked by the PDB heuristic of the resulting cube), then
    // two-phase — a depth-3 prefix escapes more of the decomposition gap.
    if (ctx.bestMoves && ctx.incumbent >= 20) {
      try {
        ctx.counter.limit = Math.floor(totalBudget * 0.88);
        const triples = [];
        for (let a = 0; a < 18; a++) {
          const ca = cloneCube(orig); applyMove(ca, a);
          for (const b of LEGAL1[a + 1]) {
            const cb = cloneCube(ca); applyMove(cb, b);
            for (const c of LEGAL1[b + 1]) {
              const cc = cloneCube(cb); applyMove(cc, c);
              const [cA, pA, fA] = edgeCoords6(cc, [0, 1, 2, 3, 4, 5]);
              const [cB, pB, fB] = edgeCoords6(cc, [6, 7, 8, 9, 10, 11]);
              const h = this.hIda(twistIndex(cc), flipIndex(cc), sliceIndex(cc), cornerPermIndex(cc), cA, pA, fA, cB, pB, fB);
              triples.push([h, a, b, c]);
            }
          }
        }
        triples.sort((x, y) => x[0] - y[0] || x[1] - y[1] || x[2] - y[2] || x[3] - y[3]);
        for (const [, a, b, c] of triples.slice(0, 48)) {
          if (done() || ctx.incumbent < 20) break;
          const c3 = cloneCube(orig); applyMove(c3, a); applyMove(c3, b); applyMove(c3, c);
          const wrap = (ms) => [a, b, c].concat(ms);
          for (const p of core) { if (done()) break; this.runPerspective(c3, p.rot, p.inv, 3, 0, 12, 99, 6000, 250000, 20000, 150000, ctx, wrap); }
        }
      } catch (e) {
        if (e !== BUDGET) throw e;
      }
    }
    if (ctx.bestMoves) {
      try { polish(); } catch (e) { if (e !== BUDGET) throw e; }
    }
    // Stage 3b: weighted A* on the full cube, descending targets.
    ctx.counter.limit = totalBudget;
    if (ctx.bestMoves) {
      try {
        for (let T = ctx.incumbent - 1; T >= 15 && !done(); T--) {
          let sol = this.waSolve(orig, T, 600000, ctx, 3, ctx.bestMoves);
          if (!sol) sol = this.waSolve(orig, T, 700000, ctx, 4, ctx.bestMoves);
          if (sol) { accept(sol); continue; }
          break;
        }
      } catch (e) {
        if (e !== BUDGET) throw e;
      }
    }
    // Stage 4: leftover budget — pre-moves x every perspective, polish again.
    if (ctx.bestMoves && !done()) {
      try {
        for (let pre = 0; pre < 18 && !done(); pre++) {
          const c2 = cloneCube(orig); applyMove(c2, pre);
          const wrap = (ms) => [pre].concat(ms);
          for (const p of all) { if (done()) break; this.runPerspective(c2, p.rot, p.inv, 1, 0, 12, 99, 4000, 3000000, 4000, 100000, ctx, wrap); }
        }
        polish();
      } catch (e) {
        if (e !== BUDGET) throw e;
      }
    }
    if (!ctx.bestMoves) {
      ctx.counter.limit = ctx.counter.n + 20000000;
      try {
        this.runPerspective(orig, null, false, 0, 0, 12, 99, 20000, 5000000, 5000000, 0, ctx, identity);
      } catch (e) { if (e !== BUDGET) throw e; }
    }
    if (!ctx.bestMoves) return null;
    return { moves: ctx.bestMoves, length: ctx.bestMoves.length };
  }
}

// ================================== main ==================================
// Counted-work budget per cube (generated transitions). Deterministic: the
// same input always gets the same search, whatever the machine speed.
const PER_CUBE_BUDGET = 42000000;

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
const solver = new Solver();
for (const id of readdirSync(I).sort()) {
  const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  const cube = cubeFromFacelets(facelets);
  let moves = [];
  if (cube) {
    const res = solver.solveOne(cube, PER_CUBE_BUDGET);
    if (res) moves = res.moves;
  }
  if (cube) {
    const check = cloneCube(cube);
    for (const m of moves) applyMove(check, m);
    if (!isSolved(check)) moves = [];
  }
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), moves.length ? moveString(moves) + '\n' : '\n');
}
