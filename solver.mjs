// Rubik's Cube solver for rubiks-cube-solver-01-run-20261206.
//
// Kociemba's two-phase algorithm, implemented from scratch:
//   phase 1 drives the cube into the subgroup <U, D, R2, F2, L2, B2>
//   (edges oriented, corners oriented, the four middle-slice edges
//   inside the slice), phase 2 finishes inside that subgroup.
// Iterative deepening with pruning tables; the search is budgeted
// purely by counted search nodes -- never by the wall clock -- so two
// executions on the same set write byte-identical answers.
//
// Engineering choices (measured on the practice set, 2026-12-06):
//   - Phase 1 tracks only flip/twist/slice (3 table lookups a node).
//     The phase-2 coordinates are replayed from the path only when a
//     phase-1 solution is reached, once per solution, not per node.
//     The previous build tracked 7 coordinates through phase 1 and
//     ran ~7x slower per node, which is what timed it out.
//   - The search is run in several orientations of the cube (as drawn,
//     its inverse, and whole-cube rotations of both): the same position
//     decomposes differently against a different U/D axis, and the
//     shortest of the answers wins. Every later orientation hunts only
//     for solutions strictly shorter than the best so far.
//   - Table build uses a BFS queue for the pruning tables.
//
// Node 22, no dependencies, no I/O, no clock reads.

const FACES = 'URFDLB';

// ---------------------------------------------------------------- cube model
// Corner slots URF UFL ULB UBR DFR DLF DBL DRB; edge slots
// UR UF UL UB DR DF DL DB FR FL BL BR. A cube is cp/co (corners) and
// ep/eo (edges): cp[i] is the cubie in slot i, co[i] its twist.

const CORNER_FACELETS = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELETS = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLORS = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLORS = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// The six clockwise quarter turns as cubie permutations + orientation
// deltas. cp[to] is the slot the cubie now in `to` came from;
// co[to]/eo[to] the twist added at that slot.
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2],
    ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0],
    ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0],
    ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1],
    ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];

class Cube {
  constructor() {
    this.cp = [0, 1, 2, 3, 4, 5, 6, 7];
    this.co = [0, 0, 0, 0, 0, 0, 0, 0];
    this.ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
    this.eo = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  }
  // Apply one clockwise quarter turn of face 0..5, in place, using a
  // scratch object so no arrays are allocated per turn.
  quarter(face, s) {
    const m = BASIC[face];
    const cp = this.cp;
    const co = this.co;
    const ep = this.ep;
    const eo = this.eo;
    for (let to = 0; to < 8; to++) {
      s.cp[to] = cp[m.cp[to]];
      s.co[to] = (co[m.cp[to]] + m.co[to]) % 3;
    }
    for (let to = 0; to < 12; to++) {
      s.ep[to] = ep[m.ep[to]];
      s.eo[to] = (eo[m.ep[to]] + m.eo[to]) % 2;
    }
    for (let i = 0; i < 8; i++) { cp[i] = s.cp[i]; co[i] = s.co[i]; }
    for (let i = 0; i < 12; i++) { ep[i] = s.ep[i]; eo[i] = s.eo[i]; }
    return this;
  }
}

export const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// The cube a 54-letter facelet string (U R F D L B faces, 9 each) names,
// or null when it names no reachable cube.
export function cubeFromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = new Cube();
  const seenC = new Set();
  for (let i = 0; i < 8; i++) {
    const fl = CORNER_FACELETS[i];
    let ori = 0;
    while (ori < 3 && s[fl[ori]] !== 'U' && s[fl[ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const a = s[fl[ori]];
    const b = s[fl[(ori + 1) % 3]];
    const d = s[fl[(ori + 2) % 3]];
    const j = CORNER_COLORS.findIndex((cc) => cc[0] === a && cc[1] === b && cc[2] === d);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    c.cp[i] = j;
    c.co[i] = ori;
  }
  const seenE = new Set();
  for (let i = 0; i < 12; i++) {
    const fl = EDGE_FACELETS[i];
    const a = s[fl[0]];
    const b = s[fl[1]];
    let j = EDGE_COLORS.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) {
      j = EDGE_COLORS.findIndex((ec) => ec[0] === b && ec[1] === a);
      o = 1;
    }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    c.ep[i] = j;
    c.eo[i] = o;
  }
  return c;
}

// ---------------------------------------------------------------- combinatorics
const Cnk = (n, k) => {
  if (n < k || k < 0) return 0;
  if (k > n - k) k = n - k;
  let s = 1;
  for (let i = n, j = 1; i > n - k; i--, j++) {
    s *= i;
    s /= j;
  }
  return s;
};
const fact = (n) => {
  let r = 1;
  for (let i = 2; i <= n; i++) r *= i;
  return r;
};
const rotateLeft = (a, l, r) => {
  const t = a[l];
  for (let i = l; i < r; i++) a[i] = a[i + 1];
  a[r] = t;
};
const rotateRight = (a, l, r) => {
  const t = a[r];
  for (let i = r; i > l; i--) a[i] = a[i - 1];
  a[l] = t;
};

// A coordinate tracking one contiguous run of pieces (lo..hi) among
// `total` slots: value = combination-index * fact(count) +
// permutation-index (Lehmer code of the tracked pieces in slot order).
// fromEnd counts slots from the end (used for the slice edges FR..BR).
function permCoord(lo, hi, total, fromEnd, arr) {
  const count = hi - lo + 1;
  const maxB = fact(count);
  return {
    size: Cnk(total, count) * maxB,
    get(cube) {
      const c = cube[arr];
      const our = new Array(count).fill(-1);
      let a = 0;
      let x = 0;
      if (fromEnd) {
        for (let j = total - 1; j >= 0; j--) {
          const p = c[j];
          if (p >= lo && p <= hi) {
            a += Cnk(total - 1 - j, x + 1);
            our[count - 1 - x] = p;
            x++;
          }
        }
      } else {
        for (let j = 0; j < total; j++) {
          const p = c[j];
          if (p >= lo && p <= hi) {
            a += Cnk(j, x + 1);
            our[x] = p;
            x++;
          }
        }
      }
      let b = 0;
      for (let j = count - 1; j >= 0; j--) {
        let k = 0;
        while (our[j] !== lo + j) {
          rotateLeft(our, 0, j);
          k++;
        }
        b = (j + 1) * b + k;
      }
      return a * maxB + b;
    },
    set(cube, index) {
      const c = cube[arr];
      const our = [];
      for (let i = 0; i < count; i++) our[i] = lo + i;
      let b = index % maxB;
      let a = (index / maxB) | 0;
      for (let j = 1; j < count; j++) {
        let k = b % (j + 1);
        b = (b / (j + 1)) | 0;
        while (k > 0) {
          rotateRight(our, 0, j);
          k--;
        }
      }
      for (let j = 0; j < total; j++) c[j] = -1;
      let x = count - 1;
      if (fromEnd) {
        for (let j = 0; j < total; j++) {
          if (x < 0) break;
          const cc = Cnk(total - 1 - j, x + 1);
          if (a >= cc) {
            c[j] = our[count - 1 - x];
            a -= cc;
            x--;
          }
        }
      } else {
        for (let j = total - 1; j >= 0; j--) {
          if (x < 0) break;
          const cc = Cnk(j, x + 1);
          if (a >= cc) {
            c[j] = our[x];
            a -= cc;
            x--;
          }
        }
      }
    },
  };
}

const twistCoord = {
  size: 2187,
  get(cube) {
    let v = 0;
    for (let i = 0; i < 7; i++) v = 3 * v + cube.co[i];
    return v;
  },
  set(cube, v) {
    let parity = 0;
    for (let i = 6; i >= 0; i--) {
      const o = v % 3;
      v = (v / 3) | 0;
      cube.co[i] = o;
      parity += o;
    }
    cube.co[7] = (3 - (parity % 3)) % 3;
  },
};
const flipCoord = {
  size: 2048,
  get(cube) {
    let v = 0;
    for (let i = 0; i < 11; i++) v = 2 * v + cube.eo[i];
    return v;
  },
  set(cube, v) {
    let parity = 0;
    for (let i = 10; i >= 0; i--) {
      const o = v % 2;
      v = (v / 2) | 0;
      cube.eo[i] = o;
      parity += o;
    }
    cube.eo[11] = parity % 2;
  },
};

const COORD = {
  twist: twistCoord,
  flip: flipCoord,
  FRtoBR: permCoord(8, 11, 12, true, 'ep'), // slice edges, 11880 = C(12,4)*4!
  URFtoDLF: permCoord(0, 5, 8, false, 'cp'), // 20160
  URtoDF: permCoord(0, 5, 12, false, 'ep'), // 20160
  URtoUL: permCoord(0, 2, 12, false, 'ep'), // 1320
  UBtoDF: permCoord(3, 5, 12, false, 'ep'), // 1320
};

const cornerParity = (cube) => {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (cube.cp[j] > cube.cp[i]) s++;
  return s % 2;
};

// ---------------------------------------------------------------- tables
const N_TWIST = 2187;
const N_FLIP = 2048;
const N_FRtoBR = 11880;
const N_SLICE = 495; // C(12,4): which slots hold the slice edges
const N_URFtoDLF = 20160;
const N_URtoDF = 20160;

const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16]; // U U2 U' R2 F2 D D2 D' L2 B2
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;

// Moves allowed after a move of face `last` (6 = none yet): never the same
// face twice running, and opposite faces only in the order U D, R L, F B,
// which keeps each distinct sequence reachable exactly once.
function buildNext(moves) {
  return Array.from({ length: 7 }, (_, last) =>
    Int8Array.from(
      moves.filter((m) => {
        const f = (m / 3) | 0;
        return last === 6 || (f !== last && f !== last - 3);
      }),
    ),
  );
}
const NEXT1 = buildNext(Array.from({ length: 18 }, (_, m) => m));
const NEXT2 = buildNext(MOVES2);

// A quarter turn is an odd permutation of the corners, a half turn even:
// corner parity flips exactly on quarter-turn moves (power 0 or 2).
const flipParity = (parity, m) => parity ^ (m % 3 === 1 ? 0 : 1);

const T = {};
// One scratch cube for table building, so quarter turns allocate nothing.
const SCRATCH = { cp: new Array(8), co: new Array(8), ep: new Array(12), eo: new Array(12) };

function buildMoveTable(coord, size) {
  const table = new Int32Array(size * 18);
  const cube = new Cube();
  for (let i = 0; i < size; i++) {
    coord.set(cube, i);
    for (let face = 0; face < 6; face++) {
      for (let p = 0; p < 3; p++) {
        cube.quarter(face, SCRATCH);
        table[i * 18 + face * 3 + p] = coord.get(cube);
      }
      cube.quarter(face, SCRATCH); // fourth turn restores the coordinate's cube
    }
  }
  return table;
}

function buildPruning(size, moves, next) {
  const table = new Uint8Array(size).fill(255);
  table[0] = 0;
  const queue = new Int32Array(size);
  let head = 0;
  let tail = 0;
  queue[tail++] = 0;
  while (head < tail) {
    const i = queue[head++];
    const d = table[i] + 1;
    for (let k = 0; k < moves.length; k++) {
      const j = next(i, moves[k]);
      if (table[j] === 255) {
        table[j] = d;
        queue[tail++] = j;
      }
    }
  }
  return table;
}

export function initTables() {
  if (T.ready) return;
  T.twist = buildMoveTable(COORD.twist, N_TWIST);
  T.flip = buildMoveTable(COORD.flip, N_FLIP);
  T.FRtoBR = buildMoveTable(COORD.FRtoBR, N_FRtoBR);
  T.URFtoDLF = buildMoveTable(COORD.URFtoDLF, N_URFtoDLF);
  T.URtoDF = buildMoveTable(COORD.URtoDF, N_URtoDF);
  T.URtoUL = buildMoveTable(COORD.URtoUL, 1320);
  T.UBtoDF = buildMoveTable(COORD.UBtoDF, 1320);
  // Merge table: in the subgroup H the six UD edges sit in the eight UD
  // slots, so URtoUL and UBtoDF are then both below 336, and their pair
  // names the URtoDF coordinate (or -1 when the two disagree, which no
  // real cube does).
  T.merge = new Int32Array(336 * 336);
  const ma = new Cube();
  const mb = new Cube();
  for (let x = 0; x < 336; x++) {
    for (let y = 0; y < 336; y++) {
      COORD.URtoUL.set(ma, x);
      COORD.UBtoDF.set(mb, y);
      let bad = false;
      for (let i = 0; i < 8; i++) {
        if (ma.ep[i] !== -1) {
          if (mb.ep[i] !== -1) {
            bad = true;
            break;
          }
          mb.ep[i] = ma.ep[i];
        }
      }
      T.merge[x * 336 + y] = bad ? -1 : COORD.URtoDF.get(mb);
    }
  }
  const all18 = Array.from({ length: 18 }, (_, m) => m);
  // Phase 1: (flip, slice) and (twist, slice). Slice is the combination
  // part of FRtoBR: FRtoBR value with permutation 0, divided by 24.
  const sliceOf = (frtobr, m) => (T.FRtoBR[(frtobr / 24 | 0) * 24 * 18 + m] / 24) | 0;
  T.sliceFlip = buildPruning(N_FLIP * N_SLICE, all18, (i, m) => {
    const slice = i % N_SLICE;
    const flip = (i / N_SLICE) | 0;
    return T.flip[flip * 18 + m] * N_SLICE + sliceOf(slice * 24, m);
  });
  T.sliceTwist = buildPruning(N_TWIST * N_SLICE, all18, (i, m) => {
    const slice = i % N_SLICE;
    const twist = (i / N_SLICE) | 0;
    return T.twist[twist * 18 + m] * N_SLICE + sliceOf(slice * 24, m);
  });
  // Phase 2: (URtoDF, slice-perm, parity) and (URFtoDLF, slice-perm, parity).
  T.sliceURtoDFParity = buildPruning(N_URtoDF * 24 * 2, MOVES2, (i, m) => {
    const parity = i % 2;
    const frtobr = ((i / 2) | 0) % 24;
    const c = ((i / 2 / 24) | 0);
    return (T.URtoDF[c * 18 + m] * 24 + T.FRtoBR[frtobr * 18 + m]) * 2 + flipParity(parity, m);
  });
  T.sliceURFtoDLFParity = buildPruning(N_URFtoDLF * 24 * 2, MOVES2, (i, m) => {
    const parity = i % 2;
    const frtobr = ((i / 2) | 0) % 24;
    const c = ((i / 2 / 24) | 0);
    return (T.URFtoDLF[c * 18 + m] * 24 + T.FRtoBR[frtobr * 18 + m]) * 2 + flipParity(parity, m);
  });
  T.ready = true;
}

// ---------------------------------------------------------------- the search
// search(cube, {maxLength, nodes, first}): the shortest solution found
// within maxLength moves and `nodes` search nodes; with `first` it stops
// at the first solution. {moves, nodes}; moves null when none fits.
// Phase 1 tracks only flip/twist/slice; the phase-2 coordinates are
// replayed from the path when a phase-1 solution is reached.
export function search(cube, { maxLength = 22, nodes = Infinity, first = false } = {}) {
  initTables();
  const flip0 = COORD.flip.get(cube);
  const twist0 = COORD.twist.get(cube);
  const frtobr0 = COORD.FRtoBR.get(cube);
  const slice0 = (frtobr0 / 24) | 0;
  const parity0 = cornerParity(cube);
  const urftodlf0 = COORD.URFtoDLF.get(cube);
  const urtoul0 = COORD.URtoUL.get(cube);
  const ubtodf0 = COORD.UBtoDF.get(cube);

  const path = new Int8Array(64);
  let best = null;
  let bestLen = maxLength + 1;
  let spent = 0;
  let stop = false;

  const dist1 = (flip, twist, slice) =>
    Math.max(T.sliceFlip[flip * N_SLICE + slice], T.sliceTwist[twist * N_SLICE + slice]);
  const dist2 = (urtodf, urftodlf, frtobr, parity) =>
    Math.max(
      T.sliceURtoDFParity[(urtodf * 24 + frtobr) * 2 + parity],
      T.sliceURFtoDLFParity[(urftodlf * 24 + frtobr) * 2 + parity],
    );

  function phase2(depth, togo, urtodf, urftodlf, frtobr, parity, last) {
    if (++spent > nodes) {
      stop = true;
      return false;
    }
    if (togo === 0) return dist2(urtodf, urftodlf, frtobr, parity) === 0;
    if (dist2(urtodf, urftodlf, frtobr, parity) > togo) return false;
    const next = NEXT2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (
        phase2(
          depth + 1,
          togo - 1,
          T.URtoDF[urtodf * 18 + m],
          T.URFtoDLF[urftodlf * 18 + m],
          T.FRtoBR[frtobr * 18 + m],
          flipParity(parity, m),
          (m / 3) | 0,
        )
      ) {
        return true;
      }
      if (stop) return false;
    }
    return false;
  }

  function startPhase2(d1) {
    let urftodlf = urftodlf0;
    let frtobr = frtobr0;
    let parity = parity0;
    let urtoul = urtoul0;
    let ubtodf = ubtodf0;
    for (let i = 0; i < d1; i++) {
      const m = path[i];
      urftodlf = T.URFtoDLF[urftodlf * 18 + m];
      frtobr = T.FRtoBR[frtobr * 18 + m];
      parity = flipParity(parity, m);
      urtoul = T.URtoUL[urtoul * 18 + m];
      ubtodf = T.UBtoDF[ubtodf * 18 + m];
    }
    const urtodf = T.merge[urtoul * 336 + ubtodf];
    if (urtodf < 0) return; // not a real subgroup cube; cannot happen here
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const d2min = dist2(urtodf, urftodlf, frtobr, parity);
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, urtodf, urftodlf, frtobr, parity, last)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        if (first) stop = true;
        return;
      }
      if (stop) return;
    }
  }

  function phase1(depth, togo, flip, twist, slice, last) {
    if (++spent > nodes) {
      stop = true;
      return;
    }
    if (togo === 0) {
      // In the subgroup, and the last phase-1 move is not already a
      // phase-2 move (that sequence is reached with a shorter phase 1).
      if (dist1(flip, twist, slice) === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) {
        startPhase2(depth);
      }
      return;
    }
    if (dist1(flip, twist, slice) > togo) return;
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(
        depth + 1,
        togo - 1,
        T.flip[flip * 18 + m],
        T.twist[twist * 18 + m],
        (T.FRtoBR[slice * 24 * 18 + m] / 24) | 0,
        (m / 3) | 0,
      );
      if (stop) return;
    }
  }

  for (let d1 = 0; d1 < bestLen && !stop; d1++) {
    phase1(0, d1, flip0, twist0, slice0, 6);
  }
  return { moves: best, nodes: Math.min(spent, nodes) };
}

// The inverse cube: solving it and inverting the solution (reverse
// order, quarter turns flipped) solves the original, and its two-phase
// decomposition differs, so the better of the two searches is shorter
// than either alone on a good share of cubes.
function invertCube(cube) {
  const inv = new Cube();
  for (let i = 0; i < 8; i++) {
    inv.cp[cube.cp[i]] = i;
    inv.co[cube.cp[i]] = (3 - cube.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    inv.ep[cube.ep[i]] = i;
    inv.eo[cube.ep[i]] = cube.eo[i];
  }
  return inv;
}
const invertMove = (m) => m - (m % 3) + (m % 3 === 1 ? 1 : 2 - (m % 3));

// Solve one orientation of a cube: a quick first solution (the
// guaranteed answer), then keep improving with the rest of the node
// budget. With capLen set, the improvement hunt only looks for
// solutions strictly shorter than capLen, so every node works in the
// region that can still win. Deterministic: the budget is counted in
// search nodes, never in wall time. With `fallback` false (later
// orientations, where an answer already exists) a first search that
// does not fit the orientation's share is skipped instead of retried,
// so no orientation can blow the per-cube budget.
function solveOne(cube, nodeBudget, capLen = Infinity, fallback = false) {
  // Pass 1: a quick first solution (the guaranteed answer). Measured
  // first-solution cost on 16-18-move scrambles peaks near 0.7M nodes.
  let first = search(cube, { maxLength: 22, nodes: Math.min(nodeBudget, 5000000), first: true });
  if (!first.moves && fallback) {
    // Essentially unreachable for this competition's scrambles; a wider
    // retry is still cheaper than leaving the cube unanswered.
    first = search(cube, { maxLength: 22, nodes: 15000000, first: true });
  }
  if (!first.moves) return null;
  let best = first.moves;
  const rest = nodeBudget - first.nodes;
  const target = Math.min(best.length, capLen) - 1;
  if (rest > 0 && target > 0) {
    const improved = search(cube, { maxLength: target, nodes: rest, first: false });
    if (improved.moves) best = improved.moves;
  }
  return best;
}

// ------------------------------------------------------------ orientations
// The two-phase subgroup is tied to the U/D axis. Solving the same cube
// with a different axis as U/D (a whole-cube rotation) gives a different
// decomposition and often a shorter total. Rotations are applied to the
// facelet string: positions permute by the rotation's 3D action and the
// colours are renamed so the centres again name their faces; a solution
// of the rotated cube maps back by renaming its move faces.
const FACE_FRAME = [
  { n: [0, 1, 0], u: [1, 0, 0], v: [0, 0, 1] }, // U
  { n: [1, 0, 0], u: [0, 0, -1], v: [0, -1, 0] }, // R
  { n: [0, 0, 1], u: [1, 0, 0], v: [0, -1, 0] }, // F
  { n: [0, -1, 0], u: [1, 0, 0], v: [0, 0, -1] }, // D
  { n: [-1, 0, 0], u: [0, 0, 1], v: [0, -1, 0] }, // L
  { n: [0, 0, -1], u: [-1, 0, 0], v: [0, -1, 0] }, // B
];
const faceWithNormal = (n) =>
  FACE_FRAME.findIndex((f) => f.n[0] === n[0] && f.n[1] === n[1] && f.n[2] === n[2]);

function buildRotation(R, Rinv) {
  const perm = new Int8Array(54);
  const renameFace = new Int8Array(6);
  const faceBack = new Int8Array(6);
  for (let f = 0; f < 6; f++) {
    renameFace[f] = faceWithNormal(R(FACE_FRAME[f].n));
    faceBack[f] = faceWithNormal(Rinv(FACE_FRAME[f].n));
  }
  for (let f = 0; f < 6; f++) {
    const { n, u, v } = FACE_FRAME[f];
    for (let r = 0; r < 3; r++) {
      for (let c = 0; c < 3; c++) {
        const p = [0, 1, 2].map((k) => n[k] + (c - 1) * u[k] + (r - 1) * v[k]);
        const np = R(n);
        const pp = R(p);
        const tf = faceWithNormal(np);
        const { n: tn, u: tu, v: tv } = FACE_FRAME[tf];
        const o = [0, 1, 2].map((k) => pp[k] - tn[k]);
        const tc = o[0] * tu[0] + o[1] * tu[1] + o[2] * tu[2] + 1;
        const tr = o[0] * tv[0] + o[1] * tv[1] + o[2] * tv[2] + 1;
        perm[f * 9 + r * 3 + c] = tf * 9 + tr * 3 + tc;
      }
    }
  }
  return { perm, renameFace, faceBack };
}
const ROTATIONS = [
  buildRotation(([x, y, z]) => [x, -z, y], ([x, y, z]) => [x, z, -y]), // U/D axis <- F/B
  buildRotation(([x, y, z]) => [-y, x, z], ([x, y, z]) => [y, -x, z]), // U/D axis <- R/L
];

function faceletsFromCube(cube) {
  const out = new Array(54);
  for (let f = 0; f < 6; f++) out[9 * f + 4] = FACES[f];
  for (let i = 0; i < 8; i++) {
    const j = cube.cp[i];
    const co = cube.co[i];
    for (let k = 0; k < 3; k++) out[CORNER_FACELETS[i][k]] = CORNER_COLORS[j][(k - co + 3) % 3];
  }
  for (let i = 0; i < 12; i++) {
    const j = cube.ep[i];
    const eo = cube.eo[i];
    for (let k = 0; k < 2; k++) out[EDGE_FACELETS[i][k]] = EDGE_COLORS[j][(k - eo + 2) % 2];
  }
  return out.join('');
}
function rotateFacelets(s, rot) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[rot.perm[i]] = FACES[rot.renameFace[FACES.indexOf(s[i])]];
  return out.join('');
}

// Solve in six orientations: the cube as given (the largest share; it
// sets the bar), its inverse, the two other axis rotations, and the
// rotations of the inverse. Every later orientation hunts only for
// solutions strictly shorter than the best so far, so its whole budget
// works in the region that can still win. Shares of the per-cube node
// budget, in that order; they sum to 1.
const SHARES = [0.34, 0.16, 0.125, 0.125, 0.125, 0.125];

export function solveCube(cube, nodeBudget) {
  const budgets = SHARES.map((s) => Math.round(nodeBudget * s));
  let best = solveOne(cube, budgets[0], Infinity, true);
  if (!best) return null;
  const consider = (sol) => {
    if (sol && sol.length < best.length) best = sol;
  };
  const invCube = invertCube(cube);
  const invSol = solveOne(invCube, budgets[1], best.length);
  if (invSol) {
    const b = new Array(invSol.length);
    for (let i = 0; i < invSol.length; i++) b[i] = invertMove(invSol[invSol.length - 1 - i]);
    consider(b);
  }
  const facelets = faceletsFromCube(cube);
  const invFacelets = faceletsFromCube(invCube);
  for (let r = 0; r < ROTATIONS.length; r++) {
    const rot = ROTATIONS[r];
    const rc = cubeFromFacelets(rotateFacelets(facelets, rot));
    if (rc) {
      const sol = solveOne(rc, budgets[2 + r], best.length);
      if (sol) consider(sol.map((m) => rot.faceBack[(m / 3) | 0] * 3 + (m % 3)));
    }
    const ric = cubeFromFacelets(rotateFacelets(invFacelets, rot));
    if (ric) {
      const sol = solveOne(ric, budgets[4 + r], best.length);
      if (sol) {
        const unrot = sol.map((m) => rot.faceBack[(m / 3) | 0] * 3 + (m % 3));
        const b = new Array(unrot.length);
        for (let i = 0; i < unrot.length; i++) b[i] = invertMove(unrot[unrot.length - 1 - i]);
        consider(b);
      }
    }
  }
  return best;
}
