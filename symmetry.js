// ===================================================================================
// symmetry.js — octahedral rotation group O (order 24, chiral -- no reflections,
// per user direction 2026-08-17) and the 26 clickable symmetry-axis pole positions
// (6 four-fold + 8 three-fold + 12 two-fold), plus orbit-replicated placement of a
// single n-gon onto every pole equivalent to a clicked one under the group.
//
// Poly convention (shared with geometry.js/builder.js): faces CCW as viewed from
// OUTSIDE the eventual solid.
// ===================================================================================
(function (global) {
  'use strict';

  // Generate O by BFS closure from two generators: 90deg about +Z and 120deg
  // about (1,1,1). Returns 24 THREE.Matrix3-equivalent plain 3x3 arrays
  // (row-major [[..],[..],[..]]) -- plain arrays, not THREE.Matrix3, so this
  // file has no THREE dependency of its own beyond what callers already have.
  function matMul(a, b) {
    const out = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
    for (let i = 0; i < 3; i++)
      for (let j = 0; j < 3; j++)
        out[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
    return out;
  }
  function matEq(a, b, eps) {
    eps = eps || 1e-6;
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) if (Math.abs(a[i][j] - b[i][j]) > eps) return false;
    return true;
  }
  function matApply(m, v) {
    return [
      m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
      m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
      m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ];
  }

  function groupO() {
    const I = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
    const Rz90 = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]; // 90deg about +Z
    const R111_120 = [[0, 0, 1], [1, 0, 0], [0, 1, 0]]; // 120deg about (1,1,1), cyclic x->y->z->x
    const gens = [Rz90, R111_120];
    const elements = [I];
    for (let guard = 0; guard < 500 && elements.length < 24; guard++) {
      let added = false;
      const snapshot = elements.slice();
      for (const e of snapshot) {
        for (const g of gens) {
          const cand = matMul(g, e);
          if (!elements.some(x => matEq(x, cand))) { elements.push(cand); added = true; }
        }
      }
      if (!added) break;
    }
    if (elements.length !== 24) throw new Error('groupO: closure did not reach order 24, got ' + elements.length);
    return elements;
  }

  // Pyritohedral group Th (order 24, ACHIRAL -- includes inversion, S6
  // improper rotations, and mirror planes, not just proper rotations).
  // Th = T x {I, -I} where T is the tetrahedral rotation group (order 12:
  // identity, 8 threefold rotations about the 4 body-diagonal axes, 3
  // twofold rotations about the coordinate axes) -- generated here the same
  // BFS-closure way as O, just with inversion added as a third generator.
  // At least two of the user's own best near-miss finds have this symmetry
  // (2026-08-17), prioritized above icosahedral for that reason.
  function groupTh() {
    const R111_120 = [[0, 0, 1], [1, 0, 0], [0, 1, 0]]; // 120deg about (1,1,1), same as groupO's generator
    const Rz180 = [[-1, 0, 0], [0, -1, 0], [0, 0, 1]];
    const Inv = [[-1, 0, 0], [0, -1, 0], [0, 0, -1]];
    const gens = [R111_120, Rz180, Inv];
    const elements = [[[1, 0, 0], [0, 1, 0], [0, 0, 1]]];
    for (let guard = 0; guard < 500 && elements.length < 24; guard++) {
      let added = false;
      const snapshot = elements.slice();
      for (const e of snapshot) {
        for (const g of gens) {
          const cand = matMul(g, e);
          if (!elements.some(x => matEq(x, cand))) { elements.push(cand); added = true; }
        }
      }
      if (!added) break;
    }
    if (elements.length !== 24) throw new Error('groupTh: closure did not reach order 24, got ' + elements.length);
    return elements;
  }

  function det3(m) {
    return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
      - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
      + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  }

  // Tetrahedral rotation group T (order 12, CHIRAL -- pure rotations, no
  // reflections, same pattern as O). Generated from the SAME two rotation
  // generators as O minus the 90deg-about-z one (which isn't a symmetry of
  // a tetrahedron -- it would swap the tetrahedron with its mirror-image
  // partner) -- 120deg about (1,1,1) and 180deg about z are both genuine
  // tetrahedral symmetries. A subgroup of O: T's 8 threefold rotations are
  // O's own, its 3 twofold rotations (about the coordinate axes) are also
  // O's own 2-fold rotations restricted to just those 3 axes (not O's
  // other 6 face-diagonal 2-folds, which aren't tetrahedral symmetries).
  function groupT() {
    const R111_120 = [[0, 0, 1], [1, 0, 0], [0, 1, 0]];
    const Rz180 = [[-1, 0, 0], [0, -1, 0], [0, 0, 1]];
    const gens = [R111_120, Rz180];
    const elements = [[[1, 0, 0], [0, 1, 0], [0, 0, 1]]];
    for (let guard = 0; guard < 500 && elements.length < 12; guard++) {
      let added = false;
      const snapshot = elements.slice();
      for (const e of snapshot) {
        for (const g of gens) {
          const cand = matMul(g, e);
          if (!elements.some(x => matEq(x, cand))) { elements.push(cand); added = true; }
        }
      }
      if (!added) break;
    }
    if (elements.length !== 12) throw new Error('groupT: closure did not reach order 12, got ' + elements.length);
    return elements;
  }

  // n-fold dihedral rotation group D_n (order 2n, CHIRAL): one principal
  // n-fold axis (here: +-z) plus n twofold axes perpendicular to it,
  // evenly spaced. Generated from a 2*pi/n rotation about z and a 180deg
  // rotation about x (one of the n perpendicular 2-folds).
  function groupD(n) {
    if (!Number.isInteger(n) || n < 2) throw new Error('groupD: n must be an integer >= 2');
    const ang = 2 * Math.PI / n;
    const c = Math.cos(ang), s = Math.sin(ang);
    const RzN = [[c, -s, 0], [s, c, 0], [0, 0, 1]];
    const Rx180 = [[1, 0, 0], [0, -1, 0], [0, 0, -1]];
    const gens = [RzN, Rx180];
    const elements = [[[1, 0, 0], [0, 1, 0], [0, 0, 1]]];
    const target = 2 * n;
    for (let guard = 0; guard < 2000 && elements.length < target; guard++) {
      let added = false;
      const snapshot = elements.slice();
      for (const e of snapshot) {
        for (const g of gens) {
          const cand = matMul(g, e);
          if (!elements.some(x => matEq(x, cand))) { elements.push(cand); added = true; }
        }
      }
      if (!added) break;
    }
    if (elements.length !== target) throw new Error('groupD: closure did not reach order ' + target + ', got ' + elements.length);
    return elements;
  }

  // n-fold PYRAMIDAL group C_nv (order 2n, ACHIRAL but no inversion): one
  // principal n-fold axis (+z) plus n VERTICAL mirror planes containing
  // that axis, evenly spaced -- unlike D_n, there are no perpendicular
  // 2-fold axes at all (a true pyramid has a distinct "up" from "down",
  // D_n's own 2-folds would swap them). Generated from a 2*pi/n rotation
  // about z and a single vertical mirror (reflect y -> -y, the x-z plane).
  // Added 2026-08-19 per user's own hand-built "lower 3-fold pyramidal"
  // example (a genuinely distinct symmetry from anything previously
  // supported here -- O/T/Th are all either full-orbit polyhedral or
  // achiral-with-inversion, D_n is achiral-free but has extra 2-folds a
  // pyramid doesn't have).
  function groupCnv(n) {
    if (!Number.isInteger(n) || n < 2) throw new Error('groupCnv: n must be an integer >= 2');
    const ang = 2 * Math.PI / n;
    const c = Math.cos(ang), s = Math.sin(ang);
    const RzN = [[c, -s, 0], [s, c, 0], [0, 0, 1]];
    const MirrorXZ = [[1, 0, 0], [0, -1, 0], [0, 0, 1]]; // reflect y -> -y
    const gens = [RzN, MirrorXZ];
    const elements = [[[1, 0, 0], [0, 1, 0], [0, 0, 1]]];
    const target = 2 * n;
    for (let guard = 0; guard < 2000 && elements.length < target; guard++) {
      let added = false;
      const snapshot = elements.slice();
      for (const e of snapshot) {
        for (const g of gens) {
          const cand = matMul(g, e);
          if (!elements.some(x => matEq(x, cand))) { elements.push(cand); added = true; }
        }
      }
      if (!added) break;
    }
    if (elements.length !== target) throw new Error('groupCnv: closure did not reach order ' + target + ', got ' + elements.length);
    return elements;
  }

  // n-fold CHIRAL pyramidal group C_n (order n, no mirrors at all): just
  // the principal axis rotation, no vertical mirror generator -- the pure
  // rotation subgroup of C_nv, half its order. Chiral in the same sense as
  // O/T (no improper operations), but with only one axis instead of a full
  // polyhedral orbit -- gives real extra freedom over C_nv precisely
  // because dropping the mirror constraint lets left- and right-handed
  // placements at a given axis position differ, doubling the number of
  // combinatorially distinct ways to fill each orbit.
  function groupCn(n) {
    if (!Number.isInteger(n) || n < 2) throw new Error('groupCn: n must be an integer >= 2');
    const ang = 2 * Math.PI / n;
    const c = Math.cos(ang), s = Math.sin(ang);
    const RzN = [[c, -s, 0], [s, c, 0], [0, 0, 1]];
    const elements = [[[1, 0, 0], [0, 1, 0], [0, 0, 1]]];
    for (let i = 1; i < n; i++) elements.push(matMul(RzN, elements[i - 1]));
    if (elements.length !== n) throw new Error('groupCn: closure did not reach order ' + n + ', got ' + elements.length);
    return elements;
  }

  // Candidate directions for C_nv/C_n: ONLY the +z pole (the single
  // principal axis, NOT +-z both -- unlike D_n, a pyramid's top and bottom
  // are NOT equivalent under either group, so -z is a genuinely different,
  // generally non-symmetric position, not a second pole of the same axis).
  function cnvCandidateDirections() {
    return [[0, 0, 1]];
  }

  // Candidate axis directions worth checking for a cube-related group (O,
  // T, Th, and any of their subgroups): the same 26 standard positions
  // (face centers, vertices, edge midpoints of a cube) regardless of which
  // group is active -- what varies per group is only the STABILIZER size
  // at each one (computed fresh via rotationalStabilizerSize below), not
  // the candidate list itself. Direction-only (no k -- see
  // axisPolesForGroup).
  function cubeCandidateDirections() {
    const dirs = [];
    const norm = v => { const l = Math.hypot(v[0], v[1], v[2]); return [v[0] / l, v[1] / l, v[2] / l]; };
    for (const s of [1, -1]) { dirs.push([s, 0, 0]); dirs.push([0, s, 0]); dirs.push([0, 0, s]); }
    for (const sx of [1, -1]) for (const sy of [1, -1]) for (const sz of [1, -1]) dirs.push(norm([sx, sy, sz]));
    for (const pair of [[0, 1], [0, 2], [1, 2]]) {
      for (const s1 of [1, -1]) for (const s2 of [1, -1]) {
        const v = [0, 0, 0]; v[pair[0]] = s1; v[pair[1]] = s2; dirs.push(norm(v));
      }
    }
    return dirs;
  }

  // Candidate directions for a dihedral group D_n: the 2 principal-axis
  // poles (+-z) and the 2n perpendicular-axis poles, evenly spaced (the
  // SAME directions used to generate groupD(n) itself, so they're
  // guaranteed to actually be axes of it, not just plausible guesses).
  function dihedralCandidateDirections(n) {
    const dirs = [[0, 0, 1], [0, 0, -1]];
    for (let i = 0; i < n; i++) {
      const ang = Math.PI * i / n; // n distinct LINES around the equator, pi/n apart
      dirs.push([Math.cos(ang), Math.sin(ang), 0]);
      dirs.push([-Math.cos(ang), -Math.sin(ang), 0]);
    }
    return dirs;
  }

  // Size of the ROTATIONAL (det=+1) part of direction d's stabilizer under
  // `elements` -- the quantity an n-gon placed there actually needs n to
  // be a multiple of (proven/validated 2026-08-17: this is the rotational
  // suborder, NOT the stabilizer's full size when it also contains mirrors
  // -- e.g. pyritohedral Th's coordinate axes have stabilizer order 4 but
  // only need n%2==0, confirmed by direct invariance testing).
  function rotationalStabilizerSize(elements, d, eps) {
    return stabilizerIndices(elements, d, eps).filter(i => det3(elements[i]) > 0).length;
  }

  // Generic pole list for ANY group: for each candidate direction, k = its
  // rotational stabilizer size; directions with k<2 (no real symmetry
  // there under this group) are dropped. Replaces the old hardcoded
  // per-group pole lists (axisPoles/pyritohedralAxisPoles) with one
  // function that works for O, T, Th, D_n, or any other group given its
  // own matching candidate-direction list.
  function axisPolesForGroup(elements, candidateDirs) {
    const poles = [];
    for (const dir of candidateDirs) {
      const k = rotationalStabilizerSize(elements, dir);
      if (k >= 2) poles.push({ dir, k });
    }
    return poles;
  }

  // Pyritohedral's own clickable poles: 4 three-fold axes (8 poles, same
  // body-diagonal directions as octahedral's 3-fold axes, but now a SINGLE
  // orbit of 8 under Th rather than two separate orbits of 4 under the
  // smaller pure-rotation group T) and 3 two-fold axes (6 poles, the
  // coordinate axes -- NOT four-fold under Th, unlike under O). No
  // edge-midpoint axes: those were only 2-fold under O's larger rotation
  // set, not preserved by T/Th at all.
  function pyritohedralAxisPoles() {
    const poles = [];
    for (const s of [1, -1]) {
      poles.push({ dir: [s, 0, 0], k: 2 });
      poles.push({ dir: [0, s, 0], k: 2 });
      poles.push({ dir: [0, 0, s], k: 2 });
    }
    const norm = v => { const l = Math.hypot(v[0], v[1], v[2]); return [v[0] / l, v[1] / l, v[2] / l]; };
    for (const sx of [1, -1]) for (const sy of [1, -1]) for (const sz of [1, -1]) {
      poles.push({ dir: norm([sx, sy, sz]), k: 3 });
    }
    return poles;
  }

  // The 26 clickable pole directions: 6 four-fold (cube face centers / octahedron
  // vertices), 8 three-fold (cube vertices / octahedron face centers), 12
  // two-fold (cube/octahedron edge midpoints). Each entry: {dir: [x,y,z] unit
  // vector, k: axis degree}.
  function axisPoles() {
    const poles = [];
    const norm = v => { const l = Math.hypot(v[0], v[1], v[2]); return [v[0] / l, v[1] / l, v[2] / l]; };
    for (const s of [1, -1]) {
      poles.push({ dir: [s, 0, 0], k: 4 });
      poles.push({ dir: [0, s, 0], k: 4 });
      poles.push({ dir: [0, 0, s], k: 4 });
    }
    for (const sx of [1, -1]) for (const sy of [1, -1]) for (const sz of [1, -1]) {
      poles.push({ dir: norm([sx, sy, sz]), k: 3 });
    }
    for (const pair of [[0, 1], [0, 2], [1, 2]]) {
      for (const s1 of [1, -1]) for (const s2 of [1, -1]) {
        const v = [0, 0, 0];
        v[pair[0]] = s1; v[pair[1]] = s2;
        poles.push({ dir: norm(v), k: 2 });
      }
    }
    return poles;
  }

  // Stabilizer (as INDICES into a fixed groupO() array) of a pole direction d:
  // every group element g with g*d approx= d.
  function stabilizerIndices(elements, d, eps) {
    eps = eps || 1e-6;
    const out = [];
    elements.forEach((m, i) => {
      const gd = matApply(m, d);
      if (Math.hypot(gd[0] - d[0], gd[1] - d[1], gd[2] - d[2]) < eps) out.push(i);
    });
    return out;
  }

  // Coset representatives of O / Stab(d) -- one group-element index per
  // DISTINCT image of d, i.e. exactly one per pole in d's orbit (24/k of
  // them). Picks the first element index encountered for each new image.
  function cosetReps(elements, d, eps) {
    eps = eps || 1e-6;
    const seen = []; // list of {pos, idx}
    elements.forEach((m, i) => {
      const gd = matApply(m, d);
      if (!seen.some(s => Math.hypot(s.pos[0] - gd[0], s.pos[1] - gd[1], s.pos[2] - gd[2]) < eps)) {
        seen.push({ pos: gd, idx: i });
      }
    });
    return seen; // [{pos:[x,y,z], idx}], length 24/k
  }

  // For a pole direction with an IMPROPER element in its stabilizer (e.g.
  // pyritohedral Th's coordinate axes, which have a rotation AND two
  // mirror planes containing the axis -- unlike a chiral group's axes,
  // which are pure-rotation stabilizers with no orientation constraint at
  // all): find a vector spanning that mirror's fixed line, restricted to
  // the plane perpendicular to `dir`. Standard trick: for a reflection h
  // and a generic test vector v (not already on the fixed line), v + h(v)
  // lies exactly on the fixed line (averaging a point with its own mirror
  // image can only land ON the mirror). Returns null if the stabilizer
  // (elements at the given indices) is purely proper (det=+1 throughout,
  // e.g. any pole under a chiral group like O) -- meaning no alignment is
  // needed, any reference orientation works.
  function mirrorAxisInPlane(elements, stabIdx, dir, e1, e2) {
    function det3(m) {
      return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    }
    for (const idx of stabIdx) {
      const h = elements[idx];
      if (Math.abs(det3(h) + 1) > 1e-6) continue; // proper -- skip, want an improper (mirror-like) one
      for (const v of [e1, e2]) {
        const hv = matApply(h, v);
        const sum = [v[0] + hv[0], v[1] + hv[1], v[2] + hv[2]];
        const len = Math.hypot(sum[0], sum[1], sum[2]);
        if (len > 1e-6) {
          // project out any `dir` component (should be ~0 already since h
          // fixes dir and v is in-plane, but stay safe) and normalize
          const d = sum[0] * dir[0] + sum[1] * dir[1] + sum[2] * dir[2];
          const proj = [sum[0] - d * dir[0], sum[1] - d * dir[1], sum[2] - d * dir[2]];
          const plen = Math.hypot(proj[0], proj[1], proj[2]);
          if (plen > 1e-6) return [proj[0] / plen, proj[1] / plen, proj[2] / plen];
        }
      }
    }
    return null;
  }

  global.Symmetry = {
    groupO, axisPoles, groupTh, pyritohedralAxisPoles, groupT, groupD, groupCnv, groupCn,
    cubeCandidateDirections, dihedralCandidateDirections, cnvCandidateDirections, rotationalStabilizerSize, axisPolesForGroup,
    matApply, matMul, matEq, det3, stabilizerIndices, cosetReps, mirrorAxisInPlane,
  };
})(window);
