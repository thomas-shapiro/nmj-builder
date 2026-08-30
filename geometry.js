// ===================================================================================
// geometry.js — numerical core, ported from the fullerene-viewer sister project
// (github.com/thomas-shapiro/catalan-like-solid-viewer). Trimmed to just the
// generic relaxation/canonicalization machinery that operates on any {verts,faces}
// Poly — the fullerene/Catalan-specific pole-contraction and symmetry-detection code
// isn't needed here.
//
// A "Poly" is {verts: THREE.Vector3[], faces: number[][]} where each face is a CCW
// (outward-facing, as seen from outside the solid) list of vertex indices.
// ===================================================================================
(function (global) {
  'use strict';

  // Newell's-method face normal (unnormalized), shared by planarizeStep,
  // convexViolation, and elsewhere -- these each used to inline this;
  // factored out once a second real use needed the same computation
  // outside planarizeStep's own loop.
  function faceNormalNewell(verts, face) {
    const normal = new THREE.Vector3();
    for (let i = 0; i < face.length; i++) {
      const p1 = verts[face[i]], p2 = verts[face[(i + 1) % face.length]];
      normal.x += (p1.y - p2.y) * (p1.z + p2.z);
      normal.y += (p1.z - p2.z) * (p1.x + p2.x);
      normal.z += (p1.x - p2.x) * (p1.y + p2.y);
    }
    return normal;
  }

  // Regular k-gon template, edge length edgeLen, centered at origin, in
  // its own local XY plane (z=0). Used by rigidFaceTarget below.
  function regularPolygonTemplate(k, edgeLen) {
    const R = edgeLen / (2 * Math.sin(Math.PI / k));
    const pts = [];
    for (let i = 0; i < k; i++) {
      const ang = 2 * Math.PI * i / k;
      pts.push(new THREE.Vector2(R * Math.cos(ang), R * Math.sin(ang)));
    }
    return pts;
  }

  // Best-fit RIGID regular polygon (fixed edge length, no internal
  // distortion) matching a face's current (possibly non-planar/distorted)
  // vertex positions -- shape-matching (Muller et al.), used by
  // rigidWeight below. No SVD available in this THREE version, so this
  // uses an equivalent two-step construction instead of full 3D Kabsch:
  // (1) the face's own best-fit plane via Newell's method (same
  // computation planarizeStep already does), (2) within that plane, the
  // closed-form optimal 2D rotation (a standard result: for centered point
  // sets, theta = atan2(sum(Tx*Py - Ty*Px), sum(Tx*Px + Ty*Py)), no SVD
  // needed in 2D). Confirmed by direct test (Python prototype) this tracks
  // full 3D Kabsch closely (~0.4% of edge length, on a noisy 7-gon test)
  // -- close enough for an iterative soft force, not a one-shot exact
  // solve.
  function rigidFaceTarget(verts, face, edgeLen) {
    const k = face.length;
    const pts = face.map(vi => verts[vi]);
    const centroid = new THREE.Vector3();
    for (const p of pts) centroid.add(p);
    centroid.multiplyScalar(1 / k);
    const normal = faceNormalNewell(verts, face);
    const nlen = normal.length();
    if (nlen < 1e-14) return null;
    normal.multiplyScalar(1 / nlen);
    const tmp = Math.abs(normal.x) < 0.9 ? new THREE.Vector3(1, 0, 0) : new THREE.Vector3(0, 1, 0);
    const e1 = new THREE.Vector3().crossVectors(normal, tmp).normalize();
    const e2 = new THREE.Vector3().crossVectors(normal, e1);
    const P2 = pts.map(p => {
      const d = new THREE.Vector3().subVectors(p, centroid);
      return new THREE.Vector2(d.dot(e1), d.dot(e2));
    });
    const T2 = regularPolygonTemplate(k, edgeLen);
    let num = 0, den = 0;
    for (let i = 0; i < k; i++) {
      num += T2[i].x * P2[i].y - T2[i].y * P2[i].x;
      den += T2[i].x * P2[i].x + T2[i].y * P2[i].y;
    }
    const theta = Math.atan2(num, den);
    const c = Math.cos(theta), s = Math.sin(theta);
    return T2.map(t => {
      const rx = t.x * c - t.y * s, ry = t.x * s + t.y * c;
      return centroid.clone().addScaledVector(e1, rx).addScaledVector(e2, ry);
    });
  }

  // Signed enclosed volume via the divergence theorem (fan-triangulate each
  // face from its own first vertex, sum signed tetrahedra from the
  // origin). Assumes consistent CCW-outward winding, same convention as
  // everywhere else in this module. Used as pressureWeight's energy
  // (E = -pressureWeight * volume): pushing every face outward along its
  // own normal increases volume, so this is a real, consistent potential
  // for that force, not just a plausible-looking metric -- see
  // pressureWeight's own comment in relax() for why that consistency
  // matters (an earlier force was rejected 100% of the time by this exact
  // gate because its displacement direction turned out not to be a real
  // descent direction of ANY energy, consistent or not).
  function enclosedVolume(poly) {
    const verts = poly.verts;
    let vol = 0;
    for (const f of poly.faces) {
      const v0 = verts[f[0]];
      for (let i = 1; i < f.length - 1; i++) {
        const vi = verts[f[i]], vj = verts[f[i + 1]];
        vol += v0.dot(new THREE.Vector3().crossVectors(vi, vj));
      }
    }
    return vol / 6;
  }

  // Project every vertex onto its own best-fit face plane (Newell's-method normal),
  // averaged across all faces sharing that vertex.
  function planarizeStep(poly) {
    const verts = poly.verts, faces = poly.faces;
    const nv = verts.length;
    const accum = new Array(nv), cnt = new Array(nv).fill(0);
    for (let i = 0; i < nv; i++) accum[i] = new THREE.Vector3();
    for (const f of faces) {
      const centroid = new THREE.Vector3();
      for (const vi of f) centroid.add(verts[vi]);
      centroid.multiplyScalar(1 / f.length);
      const normal = faceNormalNewell(verts, f);
      if (normal.length() < 1e-14) continue;
      normal.normalize();
      for (const vi of f) {
        const p = verts[vi];
        const dist = new THREE.Vector3().subVectors(p, centroid).dot(normal);
        const proj = new THREE.Vector3().subVectors(p, normal.clone().multiplyScalar(dist));
        accum[vi].add(proj); cnt[vi]++;
      }
    }
    const out = new Array(nv);
    for (let i = 0; i < nv; i++) out[i] = cnt[i] > 0 ? accum[i].multiplyScalar(1 / cnt[i]) : verts[i].clone();
    return out;
  }

  // Hart's canonical-form iteration: planarize faces, then nudge edges so their
  // closest-point-to-origin lands on the unit sphere (midsphere), then recenter.
  // Only meaningful/called on a CLOSED polyhedron.
  function canonicalize(poly, maxIter, tol) {
    const verts = poly.verts, faces = poly.faces;
    const nv = verts.length;
    let residual = Infinity;
    for (let iter = 0; iter < maxIter; iter++) {
      const stepA = planarizeStep(poly);

      const accumB = new Array(nv), cntB = new Array(nv).fill(0);
      for (let i = 0; i < nv; i++) accumB[i] = new THREE.Vector3();
      const edgeSeen = new Set();
      for (const f of faces) {
        const n = f.length;
        for (let i = 0; i < n; i++) {
          const u = f[i], w = f[(i + 1) % n];
          const ek = Math.min(u, w) + '_' + Math.max(u, w);
          if (edgeSeen.has(ek)) continue;
          edgeSeen.add(ek);
          const pu = stepA[u], pv = stepA[w];
          const d = new THREE.Vector3().subVectors(pv, pu);
          const dl2 = d.dot(d);
          let t = dl2 > 1e-18 ? -pu.dot(d) / dl2 : 0.5;
          t = Math.max(0, Math.min(1, t));
          const closest = new THREE.Vector3().addVectors(pu, d.clone().multiplyScalar(t));
          const cl = closest.length();
          const delta = cl > 1e-14 ? closest.clone().multiplyScalar(1 / cl - 1) : new THREE.Vector3();
          accumB[u].add(delta); cntB[u]++;
          accumB[w].add(delta); cntB[w]++;
        }
      }
      const stepB = new Array(nv);
      for (let i = 0; i < nv; i++) stepB[i] = cntB[i] > 0 ? stepA[i].clone().add(accumB[i].multiplyScalar(1 / cntB[i])) : stepA[i];

      let tangSum = new THREE.Vector3(); let tangCnt = 0; let maxResidual = 0;
      const seen2 = new Set();
      for (const f of faces) {
        const n = f.length;
        for (let i = 0; i < n; i++) {
          const u = f[i], w = f[(i + 1) % n];
          const ek = Math.min(u, w) + '_' + Math.max(u, w);
          if (seen2.has(ek)) continue;
          seen2.add(ek);
          const pu = stepB[u], pv = stepB[w];
          const d = new THREE.Vector3().subVectors(pv, pu);
          const dl2 = d.dot(d);
          let t = dl2 > 1e-18 ? -pu.dot(d) / dl2 : 0.5;
          t = Math.max(0, Math.min(1, t));
          const closest = new THREE.Vector3().addVectors(pu, d.clone().multiplyScalar(t));
          tangSum.add(closest); tangCnt++;
          maxResidual = Math.max(maxResidual, Math.abs(closest.length() - 1));
        }
      }
      const center = tangCnt > 0 ? tangSum.multiplyScalar(1 / tangCnt) : new THREE.Vector3();
      for (let i = 0; i < nv; i++) verts[i] = new THREE.Vector3().subVectors(stepB[i], center);
      residual = maxResidual;
      if (maxResidual < tol) break;
    }
    return residual;
  }

  // Every undirected edge's length, deduped by Math.min/max vertex-pair key.
  function edgeStats(poly) {
    const verts = poly.verts, faces = poly.faces;
    const seen = new Set();
    const edges = [];
    let minLen = Infinity, maxLen = -Infinity, sum = 0;
    for (const f of faces) {
      const n = f.length;
      for (let i = 0; i < n; i++) {
        const a = f[i], b = f[(i + 1) % n];
        const key = Math.min(a, b) + '_' + Math.max(a, b);
        if (seen.has(key)) continue;
        seen.add(key);
        const len = verts[a].distanceTo(verts[b]);
        edges.push([a, b, len]);
        minLen = Math.min(minLen, len); maxLen = Math.max(maxLen, len); sum += len;
      }
    }
    return { edges, minLen, maxLen, meanLen: edges.length ? sum / edges.length : 0 };
  }

  // Per-face area (shoelace-via-cross-product), plus the mean across all faces.
  function faceAreaStats(poly) {
    const verts = poly.verts, faces = poly.faces;
    const areas = faces.map(f => {
      const normal = new THREE.Vector3();
      for (let i = 0; i < f.length; i++) {
        normal.add(new THREE.Vector3().crossVectors(verts[f[i]], verts[f[(i + 1) % f.length]]));
      }
      return normal.length() * 0.5;
    });
    const mean = areas.length ? areas.reduce((a, b) => a + b, 0) / areas.length : 0;
    return { areas, mean };
  }

  // Unsigned interior angle at each vertex of a face, in the same order as `face`.
  function faceInteriorAngles(poly, face) {
    const verts = poly.verts;
    const n = face.length;
    const angles = new Array(n);
    for (let i = 0; i < n; i++) {
      const prev = verts[face[(i - 1 + n) % n]];
      const cur = verts[face[i]];
      const next = verts[face[(i + 1) % n]];
      const u = new THREE.Vector3().subVectors(prev, cur);
      const v = new THREE.Vector3().subVectors(next, cur);
      const cosA = Math.max(-1, Math.min(1, u.dot(v) / (u.length() * v.length())));
      angles[i] = Math.acos(cosA);
    }
    return angles;
  }

  // Local convexity test: for each edge shared by two faces, neither face's centroid
  // may poke through the other's plane. Boundary edges (only 1 owning face, mid-build)
  // are skipped -- convexity is only checked where it's actually determined.
  function checkConvex(poly, eps) {
    eps = eps || 1e-7;
    const verts = poly.verts, faces = poly.faces;
    const centroids = faces.map(f => {
      const c = new THREE.Vector3();
      for (const vi of f) c.add(verts[vi]);
      return c.multiplyScalar(1 / f.length);
    });
    const normals = faces.map((f, fi) => {
      const normal = new THREE.Vector3();
      for (let i = 0; i < f.length; i++) {
        normal.add(new THREE.Vector3().crossVectors(verts[f[i]], verts[f[(i + 1) % f.length]]));
      }
      normal.normalize();
      if (centroids[fi].dot(normal) < 0) normal.multiplyScalar(-1);
      return normal;
    });
    const edgeToFace = new Map();
    for (let fi = 0; fi < faces.length; fi++) {
      const f = faces[fi];
      const n = f.length;
      for (let i = 0; i < n; i++) {
        const a = f[i], b = f[(i + 1) % n];
        const key = Math.min(a, b) + '_' + Math.max(a, b);
        if (!edgeToFace.has(key)) { edgeToFace.set(key, fi); continue; }
        const fj = edgeToFace.get(key);
        const d1 = new THREE.Vector3().subVectors(centroids[fj], centroids[fi]);
        if (d1.dot(normals[fi]) > eps) return false;
        const d2 = new THREE.Vector3().subVectors(centroids[fi], centroids[fj]);
        if (d2.dot(normals[fj]) > eps) return false;
      }
    }
    return true;
  }

  // GLOBAL convexity test: every vertex not on face f must lie on the interior
  // side of f's own plane (the defining property of a convex polytope -- each
  // face is a supporting hyperplane of the WHOLE vertex set, not just its
  // immediate neighbors). checkConvex() above only checks pairs of faces that
  // already share an edge, which misses a real failure mode: two faces that
  // DON'T share an edge (e.g. opposite-ish flaps of a still-open, mid-build
  // shape) can swing through each other with every adjacent-pair check still
  // individually satisfied. This is O(faces x verts) but that's trivial at
  // the vertex counts this app deals with interactively.
  // NOTE: does not assume the poly's declared winding is already correctly
  // CCW-outward -- checked and confirmed by direct test that this can't be
  // taken for granted (a uniformly-inverted-but-still-genuinely-convex shape,
  // e.g. every face's Newell normal pointing into the solid instead of out of
  // it, satisfies checkConvex()'s LOCAL adjacent-pairs check just fine, since
  // that only compares neighbors to each other, not to an absolute outward
  // direction -- so this global check tries BOTH overall orientations and
  // accepts if either is fully consistent, rather than trusting the sign of
  // the raw per-face Newell normal).
  // Which connected component (via shared vertices across faces) each
  // vertex belongs to -- union-find over poly.faces, O(total face-corners).
  // Added 2026-08-18 alongside convexViolation's own fix below: a
  // still-early construction can have several completely SEPARATE pieces
  // (e.g. multiple freshly-placed, not-yet-attached-to-anything faces)
  // that share no vertex or edge at all -- their relative position in
  // space is arbitrary and about to change anyway once something connects
  // them, so checking one against another's plane isn't a meaningful
  // convexity constraint, only a source of false rejections.
  function vertexComponents(poly) {
    const nv = poly.verts.length;
    const parent = Array.from({ length: nv }, (_, i) => i);
    function find(x) { while (parent[x] !== x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; }
    function union(a, b) { const ra = find(a), rb = find(b); if (ra !== rb) parent[ra] = rb; }
    for (const f of poly.faces) for (let i = 1; i < f.length; i++) union(f[0], f[i]);
    return Array.from({ length: nv }, (_, i) => find(i));
  }

  // Worst (largest) signed penetration of any vertex through any face's own
  // plane, for one assumed global winding sign -- 0 or negative means fully
  // convex under that orientation, positive is how far the worst offender
  // pokes through. The continuous counterpart of checkConvexGlobal's
  // pass/fail test, used to compare "did this get better or worse" rather
  // than just "is it perfect yet" (see canonicalizeStep below).
  //
  // FIX (2026-08-18): only checks a vertex against a face's plane when
  // they're in the SAME connected component. Confirmed by direct test this
  // was a real bug: splitting a face along a long diagonal (a legitimate,
  // combinatorially valid action) left the two pieces as their own tiny
  // islands, completely disconnected from the rest of a still-early,
  // multi-piece construction -- regularizing that piece's own shape (a
  // harmless, purely LOCAL change) happened to nudge a vertex through some
  // UNRELATED, disconnected face's plane merely by coincidence of where
  // that other piece happened to be sitting in space, permanently freezing
  // the regularization forever under the old whole-poly check (confirmed:
  // 300 extra relax iterations produced zero change with the gate active,
  // vs. converging to a near-perfect regular polygon in the same number of
  // iterations with the gate correctly scoped down to the relevant piece
  // alone). Convexity between two components that share no geometry yet
  // isn't a meaningful constraint -- it says nothing about whether the
  // EVENTUAL, connected structure will be convex once they're joined.
  function convexViolation(poly, sign) {
    const verts = poly.verts, faces = poly.faces;
    const comp = vertexComponents(poly);
    let worst = -Infinity;
    for (const f of faces) {
      const normal = faceNormalNewell(verts, f);
      if (normal.lengthSq() < 1e-20) continue;
      normal.multiplyScalar(sign / normal.length());
      const p0 = verts[f[0]];
      const faceSet = new Set(f);
      const faceComp = comp[f[0]];
      for (let vi = 0; vi < verts.length; vi++) {
        if (faceSet.has(vi)) continue;
        if (comp[vi] !== faceComp) continue;
        const d = new THREE.Vector3().subVectors(verts[vi], p0).dot(normal);
        if (d > worst) worst = d;
      }
    }
    return worst === -Infinity ? 0 : worst;
  }

  // Best-of-both-orientations violation score (see checkConvexGlobal for why
  // both signs have to be tried) -- <= eps means fully convex.
  function convexViolationScore(poly) {
    return Math.min(convexViolation(poly, 1), convexViolation(poly, -1));
  }

  function checkConvexGlobal(poly, eps) {
    eps = eps || 1e-6;
    return convexViolationScore(poly) <= eps;
  }

  // Safety-gated midsphere canonicalization: forcing every edge tangent to a
  // common sphere is a much stronger global constraint than local edge/angle
  // relaxation, and for a genuinely CLOSED shape (Koebe-Andreev-Thurston) it's
  // guaranteed convex -- but that guarantee does not extend to a still-OPEN,
  // mid-build shape (no theorem backs it, and canonicalize() itself has no
  // accept/reject logic of its own, unlike relax()). Confirmed by direct test
  // that running it unconditionally on an open shape can make things WORSE
  // (higher edge-ratio, still non-convex) rather than better. So: snapshot,
  // run it, keep the result only if it actually reduced the worst convexity
  // violation (or the shape was already convex and stayed that way) --
  // otherwise revert to the pre-canonicalize state. This is what lets the
  // builder get canonicalize's much stronger global pull toward convexity
  // without risking a regression the way calling it unconditionally would.
  // Vertices touching at least one currently-open (single-owning-face) edge
  // -- the rim of a still-growing shape. Purely combinatorial (derived from
  // poly.faces alone), so this needs no dependency on builder.js's own
  // directed-boundary bookkeeping (computeBoundary) -- geometry.js stays
  // self-contained.
  // Real closed-2-manifold-sphere check -- NOT the same thing as
  // Builder.computeBoundary().length===0. That directed-edge-parity check
  // only confirms every directed edge (a,b) has some reverse (b,a)
  // somewhere in the face list; it does NOT rule out an undirected edge
  // being shared by more than 2 faces, or a vertex with fewer than 3
  // incident faces (a "hinge" with only 2 faces meeting at a point, not a
  // real 3D corner). Both defects satisfy the directed-edge-parity check
  // while producing V-E+F != 2 (discovered 2026-08-18 investigating
  // heuristic_symmetric_search.js's recurring "attractor" closures -- 56/58
  // of that session's real exported closures turned out to be exactly this:
  // topologically invalid non-manifolds that Builder's own `state.closed`
  // had accepted as real, only 2/58 -- the cuboctahedron and icosahedron --
  // were genuine). Checks: (1) every undirected edge used by EXACTLY 2
  // directed half-edges total (1 forward + 1 reverse -- catches both
  // over-shared and under-shared edges), (2) every vertex touches >=3
  // distinct faces, (3) Euler V-E+F===2 (genus-0 sphere, follows from 1+2
  // for a connected complex but checked directly as a final cross-check).
  function isClosedManifold(poly) {
    const edgeCount = new Map();
    const vertFaces = new Map();
    for (const f of poly.faces) {
      const n = f.length;
      for (let i = 0; i < n; i++) {
        const a = f[i], b = f[(i + 1) % n];
        const key = a < b ? a + '_' + b : b + '_' + a;
        edgeCount.set(key, (edgeCount.get(key) || 0) + 1);
        if (!vertFaces.has(a)) vertFaces.set(a, new Set());
        vertFaces.get(a).add(f);
      }
    }
    for (const count of edgeCount.values()) if (count !== 2) return false;
    for (let v = 0; v < poly.verts.length; v++) {
      const s = vertFaces.get(v);
      if (!s || s.size < 3) return false;
    }
    const V = poly.verts.length, E = edgeCount.size, F = poly.faces.length;
    return V - E + F === 2;
  }

  function boundaryVertexSet(poly) {
    const count = new Map();
    for (const f of poly.faces) {
      const n = f.length;
      for (let i = 0; i < n; i++) {
        const a = f[i], b = f[(i + 1) % n];
        const key = Math.min(a, b) + '_' + Math.max(a, b);
        count.set(key, (count.get(key) || 0) + 1);
      }
    }
    const boundary = new Set();
    for (const f of poly.faces) {
      const n = f.length;
      for (let i = 0; i < n; i++) {
        const a = f[i], b = f[(i + 1) % n];
        const key = Math.min(a, b) + '_' + Math.max(a, b);
        if (count.get(key) === 1) { boundary.add(a); boundary.add(b); }
      }
    }
    return boundary;
  }

  // {vertex id -> Set(directly edge-adjacent vertex ids)}, from the face
  // list alone (an edge exists between consecutive vertices of any face).
  function vertexAdjacency(faces) {
    const adj = new Map();
    for (const f of faces) {
      const n = f.length;
      for (let i = 0; i < n; i++) {
        const a = f[i], b = f[(i + 1) % n];
        if (!adj.has(a)) adj.set(a, new Set());
        if (!adj.has(b)) adj.set(b, new Set());
        adj.get(a).add(b); adj.get(b).add(a);
      }
    }
    return adj;
  }

  // {vertex id -> Set(vertex ids within `hops` edges, INCLUDING itself)},
  // via plain BFS from each vertex. Topology-only (doesn't depend on
  // positions), same "compute once per relax() call, not per iteration"
  // pattern as dihedralCache below.
  function kHopNeighborhoods(adj, hops) {
    const out = new Map();
    for (const start of adj.keys()) {
      const seen = new Set([start]);
      let frontier = [start];
      for (let h = 0; h < hops; h++) {
        const next = [];
        for (const v of frontier) {
          for (const u of adj.get(v)) {
            if (!seen.has(u)) { seen.add(u); next.push(u); }
          }
        }
        frontier = next;
      }
      out.set(start, seen);
    }
    return out;
  }

  // Approximate "true center" via least-squares intersection of each
  // face's own normal-through-its-own-centroid LINE (2026-08-30, from the
  // user's own idea). For a near-regular, near-canonical polyhedron this
  // converges to the exact midsphere center -- each face's own
  // perpendicular passes through it by definition of tangency -- and
  // unlike a raw vertex-position average, it stays meaningful even when
  // the built-so-far region is lopsided, since each face's normal is a
  // purely LOCAL directional signal, not something that depends on how
  // much of the shape happens to exist yet. Real motivating case: a
  // heavily asymmetric partial belt (V=45, F=24, one side built out much
  // further than the other) produced a visibly twisted, self-crossing
  // result under the existing pressureWeight force below, which orients
  // each face "outward" relative to the plain vertex-position centroid --
  // on a lopsided partial shape that centroid can sit far enough off that
  // the outward/inward orientation check flips wrong for faces on the far
  // side, pushing them the wrong way.
  //
  // "Closest point to N lines in 3D": for each line (point p, unit
  // direction n), minimize sum |(I - n n^T)(X - p)|^2, giving the
  // symmetric 3x3 normal-equations system (sum (I-nn^T)) X = sum (I-nn^T)p.
  // Solved directly via Cramer's rule -- no matrix-solver library
  // available in this THREE build (same constraint noted at
  // rigidFaceTarget above).
  //
  // Gated on >=1 fully-closed (non-boundary) vertex existing, per explicit
  // direction ("only begins making sense when at least one complete
  // closed vertex is there") -- before that there's no finished local
  // neighborhood yet for the normals to have converged around, so the
  // caller should fall back to the plain vertex centroid. Also returns
  // null (same fallback) if there are fewer than 3 usable face normals, or
  // the system is ill-conditioned (near-parallel normals, e.g. a freshly
  // placed floor where every face still points the same way).
  function estimateCenterFromFaceNormals(poly) {
    // Diagnostic bypass (mirrors NMJ_DISABLE_WELD's own pattern in
    // builder.js) -- lets an A/B comparison force the old plain-centroid
    // fallback everywhere pressureWeight uses this, without needing a
    // second checkout of the file. No effect unless the flag is set.
    if (typeof process !== 'undefined' && process.env && process.env.NMJ_DISABLE_CENTER_ESTIMATE === '1') return null;
    const verts = poly.verts, faces = poly.faces;
    if (boundaryVertexSet(poly).size >= verts.length) return null;
    let a00 = 0, a01 = 0, a02 = 0, a11 = 0, a12 = 0, a22 = 0;
    let b0 = 0, b1 = 0, b2 = 0, used = 0;
    for (const f of faces) {
      if (f.length < 3) continue;
      const n = faceNormalNewell(verts, f);
      const nlen = n.length();
      if (nlen < 1e-12) continue;
      n.multiplyScalar(1 / nlen);
      const c = new THREE.Vector3();
      for (const vi of f) c.add(verts[vi]);
      c.multiplyScalar(1 / f.length);
      const m00 = 1 - n.x * n.x, m01 = -n.x * n.y, m02 = -n.x * n.z;
      const m11 = 1 - n.y * n.y, m12 = -n.y * n.z;
      const m22 = 1 - n.z * n.z;
      a00 += m00; a01 += m01; a02 += m02; a11 += m11; a12 += m12; a22 += m22;
      b0 += m00 * c.x + m01 * c.y + m02 * c.z;
      b1 += m01 * c.x + m11 * c.y + m12 * c.z;
      b2 += m02 * c.x + m12 * c.y + m22 * c.z;
      used++;
    }
    if (used < 3) return null;
    const det = a00 * (a11 * a22 - a12 * a12) - a01 * (a01 * a22 - a12 * a02) + a02 * (a01 * a12 - a11 * a02);
    if (Math.abs(det) < 1e-9) return null;
    const dx = b0 * (a11 * a22 - a12 * a12) - a01 * (b1 * a22 - a12 * b2) + a02 * (b1 * a12 - a11 * b2);
    const dy = a00 * (b1 * a22 - a12 * b2) - b0 * (a01 * a22 - a12 * a02) + a02 * (a01 * b2 - b1 * a02);
    const dz = a00 * (a11 * b2 - b1 * a12) - a01 * (a01 * b2 - b1 * a02) + b0 * (a01 * a12 - a11 * a02);
    return new THREE.Vector3(dx / det, dy / det, dz / det);
  }

  // `freeze`, if given (a Set of vertex indices), is restored to its
  // PRE-canonicalize position before the accept/reject convexity check --
  // added (2026-08-17) after confirmed-by-test regressions from calling
  // this unconditionally on a still-open mid-build shape: canonicalize()'s
  // midsphere-tangent pull doesn't know a vertex is only "temporarily" on
  // the open rim (not yet combinatorially complete), so it could (a) pull
  // two still-DISTINCT open boundary vertices close enough together to
  // trip the separate proximity-based auto-weld pass that runs right after
  // relaxBuild, merging things the user hadn't asked to merge yet, and (b)
  // push a rim vertex slightly through a neighboring face's plane since
  // the rim isn't yet fully surrounded the way canonicalize's edge-tangent
  // math assumes -- both confirmed as real regressions via this project's
  // own test suite (an auto-weld that shouldn't have fired yet, and a
  // convexity check failing partway through a multi-attach chain), not
  // hypothetical. Freezing the rim during this specific pull leaves
  // relaxBuild's existing rigid/dihedral forces as the sole authority over
  // open-boundary vertex positions (unchanged from before this feature),
  // while still pulling the shape's already-settled interior toward
  // genuine canonical form.
  function canonicalizeStep(poly, iterations, tol, freeze) {
    const before = poly.verts.map(v => v.clone());
    const beforeViolation = convexViolationScore(poly);
    canonicalize(poly, iterations || 1000, tol || 1e-9);
    if (freeze) {
      for (const vi of freeze) poly.verts[vi].copy(before[vi]);
    }
    const afterViolation = convexViolationScore(poly);
    if (afterViolation <= beforeViolation + 1e-9) {
      return { accepted: true, beforeViolation, afterViolation };
    }
    for (let i = 0; i < poly.verts.length; i++) poly.verts[i].copy(before[i]);
    return { accepted: false, beforeViolation, afterViolation };
  }

  // Root-mean-square distance of every vertex from the centroid.
  function rmsRadius(verts) {
    let sumSq = 0;
    for (const v of verts) sumSq += v.lengthSq();
    return Math.sqrt(sumSq / verts.length);
  }

  // How many times to re-apply planarizeStep per accepted step. A single pass
  // (the old default) only partially flattens a face that's drifted -- fine
  // for gentle single-face attaches, but not "hard" enough once other forces
  // (like the circumsphere pull below) are actively working faces harder,
  // which is what let faces go visibly "cloth-like" (confirmed by direct
  // test: an explicit weighted planarity FORCE, added alongside sphereWeight
  // instead of this, structurally fights it on any non-triangular face and
  // gets the whole shape stuck non-convex -- even at very small weight. This
  // sub-iterates the already-safe, already-validated projection instead.)
  const PLANARIZE_ITERS = 3;

  function applyDisplacements(baseVerts, faces, disp, damping, targetScale) {
    const nv = baseVerts.length;
    const candidate = new Array(nv);
    for (let i = 0; i < nv; i++) {
      candidate[i] = disp[i] ? baseVerts[i].clone().addScaledVector(disp[i], damping) : baseVerts[i].clone();
    }
    let out = candidate;
    for (let i = 0; i < PLANARIZE_ITERS; i++) out = planarizeStep({ verts: out, faces });
    const centroid = new THREE.Vector3();
    for (const v of out) centroid.add(v);
    centroid.multiplyScalar(1 / out.length);
    for (const v of out) v.sub(centroid);
    if (targetScale) {
      const scale = rmsRadius(out);
      if (scale > 1e-9) { const s = targetScale / scale; for (const v of out) v.multiplyScalar(s); }
    }
    return out;
  }

  // Ideal (regular-polygon) interior angle of an n-gon.
  function idealCorner(n) {
    return (n - 2) / n * Math.PI;
  }

  // For each vertex whose incident faces form a CLOSED cycle (a "complete"
  // vertex -- boundary/still-open vertices mid-construction are simply
  // omitted, not an error, since most vertices are incomplete during live
  // interactive building), the cyclic list of {pIn, faceIndex, pOut} as it
  // appears going around that vertex, derived purely from face corner
  // order. Ported from nearmiss/scripts/sesquitruncate.py's
  // build_rotation_system (validated there byte-exact against a real
  // reference shape) / geo_relax.py's _vertex_rotation.
  function vertexRotation(faces) {
    const around = new Map();
    faces.forEach((f, fi) => {
      const k = f.length;
      for (let i = 0; i < k; i++) {
        const prevV = f[(i - 1 + k) % k], v = f[i], nextV = f[(i + 1) % k];
        if (!around.has(v)) around.set(v, []);
        around.get(v).push({ pIn: prevV, faceIndex: fi, pOut: nextV });
      }
    });
    const rotation = new Map();
    for (const [v, items] of around) {
      const byIn = new Map();
      for (const it of items) byIn.set(it.pIn, it);
      const seq = [items[0]];
      let curOut = items[0].pOut;
      let ok = true;
      for (let i = 0; i < items.length - 1; i++) {
        const nxt = byIn.get(curOut);
        if (!nxt) { ok = false; break; }
        seq.push(nxt);
        curOut = nxt.pOut;
      }
      if (!ok || seq[seq.length - 1].pOut !== seq[0].pIn) continue;
      rotation.set(v, seq);
    }
    return rotation;
  }

  // General degree-k target-dihedral solver (user's own idea, 2026-08-16:
  // compute the REAL ideal dihedral angle from combinatorics alone via
  // spherical trigonometry, generalizing the degree-3-only closed form).
  // The vertex figure is a spherical k-gon whose SIDES are the faces' own
  // ideal corner angles (phis, true cyclic order) -- for k=3 this triangle
  // is always rigid (matches the old closed-form exactly). For k>=4 the
  // side lengths alone don't rigidly determine the polygon (like a planar
  // 4+-bar linkage) -- the "as regular as possible" completion used here
  // is the CONCYCLIC one (every spoke equidistant from a common pole),
  // found by a 1D monotone root-find on the pole's angular radius rho.
  // Always has a solution exactly when sum(phis) < 2*pi -- i.e. exactly
  // this project's own baseline non-flat vertex check -- and automatically
  // inherits any reflective symmetry in the phis necklace (e.g. this
  // project's own (4,3,n,3) QuadCorner type comes out mirror-symmetric
  // with no special-casing). Validated (Python prototype) against a real
  // cuboctahedron's actual (3,4,3,4) dihedral angle: exact match to 3
  // decimal places (125.264deg), not just internal self-consistency; and
  // against sesq8.off's real (3,3,4,9) vertices (targets 163.17/138.35deg,
  // both close to and symmetric like the real measured shape). Returns
  // array of dihedral targets, target[i] = dihedral along the edge to
  // spoke i (the edge between face phis[i-1] and face phis[i]).
  function concyclicVertexFigure(phis) {
    const k = phis.length;
    const total = phis.reduce((a, b) => a + b, 0);
    if (total >= 2 * Math.PI - 1e-9) return null;

    function azSum(rho) {
      const c2 = Math.cos(rho) * Math.cos(rho), s2 = Math.sin(rho) * Math.sin(rho);
      let sum = 0;
      for (const phi of phis) {
        let cosaz = (Math.cos(phi) - c2) / s2;
        cosaz = Math.max(-1, Math.min(1, cosaz));
        sum += Math.acos(cosaz);
      }
      return sum;
    }

    let lo = 1e-9, hi = Math.PI / 2 - 1e-9;
    if (azSum(hi) >= 2 * Math.PI) return null;
    let rho = 0.5 * (lo + hi);
    for (let iter = 0; iter < 100; iter++) {
      rho = 0.5 * (lo + hi);
      const fMid = azSum(rho) - 2 * Math.PI;
      if (Math.abs(fMid) < 1e-12) break;
      if (fMid > 0) lo = rho; else hi = rho;
    }

    const c2 = Math.cos(rho) * Math.cos(rho), s2 = Math.sin(rho) * Math.sin(rho);
    const az = phis.map(phi => {
      let cosaz = (Math.cos(phi) - c2) / s2;
      cosaz = Math.max(-1, Math.min(1, cosaz));
      return Math.acos(cosaz);
    });
    const Az = [0];
    for (let i = 0; i < k - 1; i++) Az.push(Az[i] + az[i]);
    const pts = Az.map(a => new THREE.Vector3(
      Math.sin(rho) * Math.cos(a), Math.sin(rho) * Math.sin(a), Math.cos(rho)
    ));

    const targets = new Array(k);
    for (let i = 0; i < k; i++) {
      const prev = pts[(i - 1 + k) % k], next = pts[(i + 1) % k];
      const p1 = phis[(i - 1 + k) % k], p2 = phis[i];
      let dotpn = Math.max(-1, Math.min(1, prev.dot(next)));
      const p3 = Math.acos(dotpn);
      let cosA = (Math.cos(p3) - Math.cos(p1) * Math.cos(p2)) / (Math.sin(p1) * Math.sin(p2));
      cosA = Math.max(-1, Math.min(1, cosA));
      targets[i] = Math.acos(cosA);
    }
    return targets;
  }

  // Precompute, once per topology (doesn't change during relax), a target
  // dihedral angle for every edge -- averaged across both endpoints (their
  // implied targets can genuinely differ on a near-miss shape, which isn't
  // exactly any single ideal polyhedron). Covers EVERY vertex degree via
  // concyclicVertexFigure, not just degree-3 -- an edge whose BOTH
  // endpoints are degree>=4 (e.g. every edge of a QuadCorner's own central
  // quad face in the sesquitruncation family) previously got no target
  // from either side. Returns { targets: Map(edgeKey -> radians),
  // edgeFaces: Map(edgeKey -> [faceIndex, faceIndex]) }.
  function edgeDihedralTargets(faces) {
    const edgeFaces = new Map();
    faces.forEach((f, fi) => {
      const k = f.length;
      for (let i = 0; i < k; i++) {
        const a = f[i], b = f[(i + 1) % k];
        const key = Math.min(a, b) + '_' + Math.max(a, b);
        if (!edgeFaces.has(key)) edgeFaces.set(key, []);
        edgeFaces.get(key).push(fi);
      }
    });

    const rotation = vertexRotation(faces);
    const faceSizes = faces.map(f => f.length);
    const vals = new Map();
    for (const [v, seq] of rotation) {
      const phis = seq.map(({ faceIndex }) => idealCorner(faceSizes[faceIndex]));
      const cornerTargets = concyclicVertexFigure(phis);
      if (!cornerTargets) continue;
      const k = seq.length;
      for (let i = 0; i < k; i++) {
        const pIn = seq[i].pIn;
        const key = Math.min(v, pIn) + '_' + Math.max(v, pIn);
        if (!vals.has(key)) vals.set(key, []);
        vals.get(key).push(cornerTargets[i]);
      }
    }

    const targets = new Map();
    for (const [key, arr] of vals) {
      targets.set(key, arr.reduce((a, b) => a + b, 0) / arr.length);
    }
    return { targets, edgeFaces };
  }

  function currentDihedral(verts, f1, f2) {
    const n1 = faceNormalNewell(verts, f1), n2 = faceNormalNewell(verts, f2);
    const n1l = n1.length(), n2l = n2.length();
    if (n1l < 1e-14 || n2l < 1e-14) return Math.PI;
    const cosA = Math.max(-1, Math.min(1, n1.dot(n2) / (n1l * n2l)));
    return Math.PI - Math.acos(cosA);
  }

  function rotateAroundAxis(p, a, axis, theta) {
    const rel = new THREE.Vector3().subVectors(p, a);
    const axComp = axis.clone().multiplyScalar(rel.dot(axis));
    const perp = new THREE.Vector3().subVectors(rel, axComp);
    const rotPerp = perp.clone().multiplyScalar(Math.cos(theta))
      .addScaledVector(new THREE.Vector3().crossVectors(axis, perp), Math.sin(theta));
    return a.clone().add(axComp).add(rotPerp);
  }

  // The actual force. RIGID PER-FACE, not per-vertex: a face can have
  // several edges each wanting a different dihedral correction (e.g. every
  // edge of a 10-gon QuadCorner-adjacent face), and rotating each edge's
  // "other" vertices independently, then averaging per-vertex across
  // edges, does NOT compose into a rigid motion of that face -- confirmed
  // live (2026-08-17, watching the user rebuild the sesquitruncated RD by
  // hand over the Chrome extension): faces were visibly bowing, measured
  // directly at up to 15% of edge length out-of-plane on a 10-gon. User's
  // own explicit requirement: faces must stay exactly planar (only
  // near-regular deformation allowed), dihedral folding is what should be
  // free -- so this is a hard bug, not a tuning knob.
  //
  // Fix: for each face, sum ALL of its edges' desired corrections as ONE
  // infinitesimal rigid-body motion, then apply that single motion to
  // every vertex of the face together. This composes validly because an
  // infinitesimal rotation by theta about an axis through point A moves
  // point p by theta*axis x (p-A) = theta*(axis x p) - theta*(axis x A),
  // which is linear in p with the general form omega x p + v0 -- summing
  // any number of such terms (one per edge, different axis/point/theta
  // each) still has that exact form, i.e. is still a single valid
  // infinitesimal rigid motion, never a shape-distorting one. Per-edge
  // sign-probing (unchanged) still determines each edge's own theta sign;
  // only how the results get COMBINED changed. The unconditional
  // planarizeStep already run every step in applyDisplacements cleans up
  // the (tiny, second-order) linearization error the rest of the way.
  function dihedralTargetsDisplacements(poly, targets, edgeFaces, weight) {
    const verts = poly.verts, faces = poly.faces;
    const nv = verts.length, nf = faces.length;
    const omega = new Array(nf), v0 = new Array(nf);
    const faceTouched = new Array(nf).fill(false);
    for (let i = 0; i < nf; i++) { omega[i] = new THREE.Vector3(); v0[i] = new THREE.Vector3(); }

    for (const [key, target] of targets) {
      const fis = edgeFaces.get(key);
      if (!fis || fis.length !== 2) continue;
      const parts = key.split('_');
      const aIdx = parseInt(parts[0], 10), bIdx = parseInt(parts[1], 10);
      const [f1i, f2i] = fis;
      const f1 = faces[f1i], f2 = faces[f2i];
      const cur = currentDihedral(verts, f1, f2);
      const delta = target - cur;
      if (Math.abs(delta) < 1e-9) continue;
      let theta = delta * weight;
      const a = verts[aIdx], b = verts[bIdx];
      const axisVec = new THREE.Vector3().subVectors(b, a);
      const alen = axisVec.length();
      if (alen < 1e-12) continue;
      axisVec.multiplyScalar(1 / alen);
      const others2 = f2.filter(v => v !== aIdx && v !== bIdx);
      const others1 = f1.filter(v => v !== aIdx && v !== bIdx);
      if (others2.length === 0) continue;

      // Sign test: probe ALL of f2's non-shared vertices together (the
      // same rigid rotation about to be applied for real), not just one.
      // FIX (2026-08-18): this used to test only others2[0] -- for a
      // non-triangular f2 (2+ non-shared vertices), WHICH of them happens
      // to be "first" depends purely on that face's own vertex-array
      // order, an artifact of construction history (splice/reindex order
      // etc.), not a geometric property. Confirmed by direct test this is
      // a real, serious symmetry-breaking bug, not just imprecision: on a
      // real octahedral-symmetric construction, single-vertex probing gave
      // the WRONG sign for roughly half of a 24-element orbit's copies of
      // an otherwise-identical square face (traced exactly: 3 of a
      // square's 4 edges got theta>0 for their shared face while the 4th
      // got theta<0, despite all 4 edges having the identical target angle
      // -- probing the whole non-shared vertex SET instead of an arbitrary
      // single corner made all 4 agree, and fixed a live, reported bug
      // where a symmetric construction visibly came out doubled/broken
      // after a merge that should have kept it exactly symmetric).
      let sign = 1;
      const testVerts = verts.slice();
      for (const pv of others2) testVerts[pv] = rotateAroundAxis(verts[pv], a, axisVec, theta * 0.05);
      const testCur = currentDihedral(testVerts, f1, f2);
      if (Math.abs(testCur - target) > Math.abs(cur - target)) sign = -1;
      theta *= sign;

      // face f2 rotates by +theta*0.5 about (a, axisVec); face f1 by
      // -theta*0.5 -- same split as before, now accumulated per-FACE
      // instead of applied per-vertex directly.
      if (others2.length > 0) {
        const th2 = theta * 0.5;
        omega[f2i].addScaledVector(axisVec, th2);
        v0[f2i].addScaledVector(new THREE.Vector3().crossVectors(axisVec, a), -th2);
        faceTouched[f2i] = true;
      }
      if (others1.length > 0) {
        const th1 = -theta * 0.5;
        omega[f1i].addScaledVector(axisVec, th1);
        v0[f1i].addScaledVector(new THREE.Vector3().crossVectors(axisVec, a), -th1);
        faceTouched[f1i] = true;
      }
    }

    const accum = new Array(nv), cnt = new Array(nv).fill(0);
    for (let i = 0; i < nv; i++) accum[i] = new THREE.Vector3();
    for (let fi = 0; fi < nf; fi++) {
      if (!faceTouched[fi]) continue;
      for (const vi of faces[fi]) {
        const disp = new THREE.Vector3().crossVectors(omega[fi], verts[vi]).add(v0[fi]);
        accum[vi].add(disp);
        cnt[vi]++;
      }
    }
    return { accum, cnt };
  }

  function computeEnergy(poly, edgeWeight, areaWeight, angleWeightFn, sphereWeight, pressureWeight, rigidWeight, dihedralWeight, dihedralCache) {
    pressureWeight = pressureWeight || 0;
    rigidWeight = rigidWeight || 0;
    dihedralWeight = dihedralWeight || 0;
    let E = 0;
    if (edgeWeight > 0) {
      const { edges, meanLen } = edgeStats(poly);
      if (meanLen > 1e-12) {
        for (const [, , len] of edges) { const r = (len - meanLen) / meanLen; E += edgeWeight * r * r; }
      }
    }
    if (areaWeight > 0) {
      const { areas, mean } = faceAreaStats(poly);
      if (mean > 1e-12) {
        for (const a of areas) { const r = (a - mean) / mean; E += areaWeight * r * r; }
      }
    }
    for (const f of poly.faces) {
      const k = f.length;
      const w = angleWeightFn(k);
      if (w <= 0) continue;
      const target = (k - 2) * Math.PI / k;
      for (const a of faceInteriorAngles(poly, f)) { const d = a - target; E += w * d * d; }
    }
    if (sphereWeight > 0) {
      // GLOBAL circumsphere, reverted from a LOCAL-neighborhood attempt
      // (2026-08-30, same day): the local version was conceptually
      // motivated -- a global "pull toward one center/radius" fights a
      // genuinely elongated tube/barrel (confirmed: violation crept up
      // with test-tube length under the global version, matching the
      // user's own "feels like hyperbolic tilings" read) -- but a direct
      // test proved it INERT, not just weaker: with enforceConvexity on,
      // the local force's candidate steps were rejected on effectively
      // every iteration (confirmed: enforceConvexity=false let it move
      // vertices freely, =true gave exactly zero net movement), because
      // being a valid descent direction of ITS OWN local energy does NOT
      // make it one for convexViolationScore -- the gate's real, separate
      // metric that pressure/rigid/dihedral each empirically satisfy but
      // this local pull apparently doesn't. The global version, confirmed
      // directly on the user's own real reported shape (convexViolation
      // 1.19 -> -0.32, ratio 3.47 -> 2.42, visually verified), reliably
      // clears that same gate. Kept the global version's known elongation
      // downside (real, but plateaus rather than exploding per direct
      // test) over a "fix" that measurably does nothing.
      const verts = poly.verts;
      const naiveCentroid = new THREE.Vector3();
      for (const v of verts) naiveCentroid.add(v);
      naiveCentroid.multiplyScalar(1 / verts.length);
      const center = estimateCenterFromFaceNormals(poly) || naiveCentroid;
      const radii = verts.map(v => v.distanceTo(center));
      const meanR = radii.reduce((a, b) => a + b, 0) / radii.length;
      if (meanR > 1e-12) {
        for (const r of radii) { const d = (r - meanR) / meanR; E += sphereWeight * d * d; }
      }
    }
    if (pressureWeight > 0) {
      // E = -pressureWeight * enclosedVolume: pushing every face outward
      // along its own normal increases volume, so this is a real,
      // consistent potential for the pressure force below, not just a
      // plausible-looking metric.
      E += -pressureWeight * enclosedVolume(poly);
    }
    if (rigidWeight > 0) {
      const verts = poly.verts;
      const { meanLen } = edgeStats(poly);
      if (meanLen > 1e-12) {
        for (const f of poly.faces) {
          const fitted = rigidFaceTarget(verts, f, meanLen);
          if (!fitted) continue;
          for (let i = 0; i < f.length; i++) {
            E += rigidWeight * verts[f[i]].distanceToSquared(fitted[i]);
          }
        }
      }
    }
    if (dihedralWeight > 0) {
      const { targets, edgeFaces } = dihedralCache || edgeDihedralTargets(poly.faces);
      for (const [key, target] of targets) {
        const fis = edgeFaces.get(key);
        if (!fis || fis.length !== 2) continue;
        const [f1i, f2i] = fis;
        const d = currentDihedral(poly.verts, poly.faces[f1i], poly.faces[f2i]) - target;
        E += dihedralWeight * d * d;
      }
    }
    return E;
  }

  // General-purpose vertex relaxation (see fullerene-viewer/geometry.js for the full
  // rationale comment on the energy-gated backtracking scheme -- unchanged here).
  function relax(poly, opts) {
    opts = opts || {};
    const edgeWeight = opts.edgeWeight || 0;
    const areaWeight = opts.areaWeight || 0;
    const angleWeightFn = typeof opts.angleWeight === 'function'
      ? opts.angleWeight
      : (opts.angleWeight ? () => opts.angleWeight : () => 0);
    const sphereWeight = opts.sphereWeight || 0;
    const pressureWeight = opts.pressureWeight || 0;
    const rigidWeight = opts.rigidWeight || 0;
    const dihedralWeight = opts.dihedralWeight || 0;
    const enforceConvexity = !!opts.enforceConvexity;
    const maxIter = opts.maxIter || 400;
    const tol = opts.tol || 1e-6;
    const damping = opts.damping || 0.3;

    const verts = poly.verts, faces = poly.faces;
    const nv = verts.length;
    const targetScale = rmsRadius(verts) || 1;
    // topology-only, doesn't change during relax -- compute once, not per iteration
    const dihedralCache = dihedralWeight > 0 ? edgeDihedralTargets(faces) : null;
    let residual = Infinity;
    let energy = computeEnergy(poly, edgeWeight, areaWeight, angleWeightFn, sphereWeight, pressureWeight, rigidWeight, dihedralWeight, dihedralCache);
    // MONOTONIC convexity gate, not pass/fail -- see the per-step check
    // below for why: the original pass/fail version is a one-way ratchet.
    // Confirmed by direct test (Python port, same algorithm) that a real
    // construction sequence drifts slightly non-convex after just the
    // first non-floor attach (violation ~0.11), and from that point NO
    // relax step could ever be accepted again under the old pass/fail
    // gate (impossible to jump from 0.11 to fully convex in one small
    // step) -- so the WHOLE relax mechanism went silently inert for the
    // rest of construction, with violation climbing unchecked to 0.71
    // over a few more attaches while every force did nothing. This is
    // very likely the actual root cause of builder.js staying near-flat
    // even when the combinatorics justify real curvature -- not a
    // missing force, a stuck gate.
    let currentViolation = enforceConvexity ? convexViolationScore(poly) : 0;

    for (let iter = 0; iter < maxIter; iter++) {
      const accum = new Array(nv), cnt = new Array(nv).fill(0);
      for (let i = 0; i < nv; i++) accum[i] = new THREE.Vector3();

      if (edgeWeight > 0) {
        const { edges, meanLen } = edgeStats(poly);
        for (const [a, b, len] of edges) {
          if (len < 1e-12) continue;
          const dir = new THREE.Vector3().subVectors(verts[b], verts[a]).multiplyScalar(1 / len);
          const delta = (meanLen - len) * 0.5 * edgeWeight;
          accum[a].addScaledVector(dir, -delta); cnt[a]++;
          accum[b].addScaledVector(dir, delta); cnt[b]++;
        }
      }

      if (areaWeight > 0) {
        const { areas, mean } = faceAreaStats(poly);
        faces.forEach((f, fi) => {
          const a = areas[fi];
          if (a < 1e-12 || mean < 1e-12) return;
          const s = Math.sqrt(mean / a);
          const centroid = new THREE.Vector3();
          for (const vi of f) centroid.add(verts[vi]);
          centroid.multiplyScalar(1 / f.length);
          for (const vi of f) {
            const target = centroid.clone().addScaledVector(new THREE.Vector3().subVectors(verts[vi], centroid), s);
            accum[vi].addScaledVector(new THREE.Vector3().subVectors(target, verts[vi]), areaWeight);
            cnt[vi]++;
          }
        });
      }

      for (const f of faces) {
        const k = f.length;
        const w = angleWeightFn(k);
        if (w <= 0) continue;
        const target = (k - 2) * Math.PI / k;
        const angles = faceInteriorAngles(poly, f);
        for (let i = 0; i < k; i++) {
          const prev = verts[f[(i - 1 + k) % k]], cur = verts[f[i]], next = verts[f[(i + 1) % k]];
          const mid = new THREE.Vector3().addVectors(prev, next).multiplyScalar(0.5);
          const outward = new THREE.Vector3().subVectors(cur, mid);
          const outLen = outward.length();
          if (outLen < 1e-12) continue;
          outward.multiplyScalar(1 / outLen);
          const avgAdj = (prev.distanceTo(cur) + next.distanceTo(cur)) * 0.5;
          const diff = target - angles[i];
          // 10% wiggle room: a face's interior angle is left alone as long as
          // it's within 10% of the regular-polygon ideal -- only the excess
          // beyond that deadband gets pulled back, so there's no force at all
          // on already-close-enough angles (this is what makes face-regularity
          // a soft priority instead of a hard pull toward exact values).
          const tolBand = 0.10 * target;
          if (Math.abs(diff) <= tolBand) continue;
          const excess = diff - Math.sign(diff) * tolBand;
          accum[f[i]].addScaledVector(outward, excess * avgAdj * 0.5 * w);
          cnt[f[i]]++;
        }
      }

      // Approximate circumsphere: pull every vertex's distance from the overall
      // centroid toward the current mean radius. Unlike the angle-regularity
      // term above, this is a genuinely EXTRINSIC force (it depends on the
      // actual 3D embedding, not just each face's own intrinsic corner angles)
      // -- confirmed by direct test that an intrinsic per-vertex angle-defect
      // force can't tell a flat fan from a folded cone (Gauss's theorema
      // egregium: intrinsic angle sum is isometry-invariant), so this replaces
      // that failed approach with something that actually distinguishes
      // flat-and-wrong from folded-and-round.
      if (sphereWeight > 0) {
        // Reverted to global -- see matching note in computeEnergy above.
        const naiveCentroid = new THREE.Vector3();
        for (let i = 0; i < nv; i++) naiveCentroid.add(verts[i]);
        naiveCentroid.multiplyScalar(1 / nv);
        const center = estimateCenterFromFaceNormals({ verts, faces }) || naiveCentroid;
        const radial = new Array(nv);
        let meanR = 0;
        for (let i = 0; i < nv; i++) {
          radial[i] = new THREE.Vector3().subVectors(verts[i], center);
          meanR += radial[i].length();
        }
        meanR /= nv;
        for (let i = 0; i < nv; i++) {
          const r = radial[i].length();
          if (r < 1e-9) continue;
          const dir = radial[i].multiplyScalar(1 / r);
          accum[i].addScaledVector(dir, (meanR - r) * sphereWeight);
          cnt[i]++;
        }
      }

      // Pressure/inflation force (standard in cloth/soft-body sim; matches
      // E=-pressureWeight*volume above): push every face along its OWN
      // CURRENT normal, oriented away from the shape's center. Replaces
      // an earlier "align face normal with radial direction" force
      // (radialWeight) that turned out fatally degenerate on a near-flat
      // shape -- confirmed by direct test: when the shape is already flat,
      // the radial direction to a face's centroid is ALSO nearly in-plane,
      // so that force only pulled vertices sideways within the flat plane
      // (measured directly: ~0.5 units lateral vs ~0.006 units of actual
      // fold, on a deliberately-flattened octahedron -- and it never
      // recovered real 3D structure at ANY weight, because the direction
      // itself was wrong, not just weak). This one doesn't have that
      // degeneracy: a perfectly flat face still has a perfectly
      // well-defined normal (Newell's method needs no out-of-plane
      // information at all), so the push direction stays correct even
      // from a dead-flat start. Confirmed by direct test: recovers a
      // deliberately-flattened real octahedron's exact true dihedral angle
      // (70.5288deg, matching the analytic value to 5 decimals) starting
      // from under 1 degree of residual fold.
      //
      // "Oriented away from the shape's center" reference point, 2026-08-30:
      // was the plain vertex-position centroid, which CAN sit badly off for
      // a heavily lopsided partial shape (belt built out much further on
      // one side than the other -- confirmed directly, a 12-vertex test
      // case showed centroid vs. the face-normal estimate below disagreeing
      // by >4 units). Prefer the face-normal-intersection center estimate
      // (see its own comment above -- meaningful once >=1 vertex is fully
      // closed, null before that), falling back to the plain centroid
      // exactly as before when it isn't available yet.
      // HONEST CAVEAT, same day: a live A/B (NMJ_DISABLE_CENTER_ESTIMATE=1
      // vs not, same construction sequence) on a 31-vertex asymmetric test
      // shape found this flips the orientation sign on only ~2 face-checks
      // out of hundreds across the whole build, and made NO measurable
      // difference to the final convexViolation or edge ratio. So this is a
      // real, mathematically-justified improvement for the rare case where
      // it DOES disagree, but it is NOT confirmed to be the cause of the
      // severe (ratio>2, self-crossing) distortion reported the same day on
      // a much larger (V=45) shape -- that root cause is still open. Don't
      // treat this as "the belt-twisting bug is fixed" without further
      // investigation.
      // NOTE: this only changes which way a near-parallel/ambiguous face
      // gets FLIPPED -- the actual pushed direction is always that face's
      // own real Newell normal, so this can't introduce a force
      // inconsistent with the E=-pressureWeight*volume energy above (that
      // energy has no centroid term at all; pushing any face along its own
      // true outward normal increases volume regardless of which reference
      // point picked that normal's sign).
      if (pressureWeight > 0) {
        const centroid = new THREE.Vector3();
        for (let i = 0; i < nv; i++) centroid.add(verts[i]);
        centroid.multiplyScalar(1 / nv);
        const centerRef = estimateCenterFromFaceNormals({ verts, faces }) || centroid;
        for (const f of faces) {
          const n = faceNormalNewell(verts, f);
          const nlen = n.length();
          if (nlen < 1e-12) continue;
          n.multiplyScalar(1 / nlen);
          const fc = new THREE.Vector3();
          for (const vi of f) fc.add(verts[vi]);
          fc.multiplyScalar(1 / f.length);
          if (new THREE.Vector3().subVectors(fc, centerRef).dot(n) < 0) n.multiplyScalar(-1);
          for (const vi of f) {
            accum[vi].addScaledVector(n, pressureWeight);
            cnt[vi]++;
          }
        }
      }

      // Faces as near-rigid bodies (shape-matching): best-fit REGULAR
      // polygon at the shape's current mean edge length onto each face's
      // actual vertices (rigidFaceTarget), then pull every vertex toward
      // its face's fitted target. A face can only rotate/translate as a
      // whole via this force -- it structurally cannot bend internally the
      // way independent per-vertex edge/angle forces could. User's own
      // explicit requirement (2026-08-16): face planarity/regularity
      // should barely deform; dihedral folding between faces (the
      // shared-vertex connections) should be the only thing that's
      // actually free. Supersedes edgeWeight/angleWeight when active -- an
      // exact regular-polygon fit already implies both.
      if (rigidWeight > 0) {
        const { meanLen } = edgeStats(poly);
        if (meanLen > 1e-12) {
          for (const f of faces) {
            const fitted = rigidFaceTarget(verts, f, meanLen);
            if (!fitted) continue;
            for (let i = 0; i < f.length; i++) {
              const vi = f[i];
              accum[vi].addScaledVector(new THREE.Vector3().subVectors(fitted[i], verts[vi]), rigidWeight);
              cnt[vi]++;
            }
          }
        }
      }

      // Exact-ideal-dihedral targeting (user's own idea, 2026-08-16/17):
      // rotate each edge's two faces toward the target dihedral computed
      // from combinatorics alone via spherical trigonometry (see
      // concyclicVertexFigure above), rather than a generic outward push.
      // Consistent with the dihedralWeight energy term above (see
      // feedback_force_energy_consistency memory -- a force not derived
      // from/consistent with the gate's own energy gets rejected near-
      // 100% of the time, learned the hard way three times in one prior
      // session). This is a separate, simpler per-edge mechanism than an
      // earlier abandoned joint per-face Kabsch solve (which oscillated,
      // never shipped) -- validated (Python prototype) to converge
      // smoothly with no oscillation from both a generic and a
      // deliberately pancake-flattened start, landing within ~0.01-0.02 of
      // the real known canonical ratio on the sesquitruncated octahedron.
      if (dihedralWeight > 0 && dihedralCache) {
        const { accum: dAccum, cnt: dCnt } = dihedralTargetsDisplacements(poly, dihedralCache.targets, dihedralCache.edgeFaces, dihedralWeight);
        for (let i = 0; i < nv; i++) {
          if (dCnt[i] > 0) { accum[i].add(dAccum[i]); cnt[i] += dCnt[i]; }
        }
      }

      const disp = new Array(nv);
      let maxMag = 0;
      for (let i = 0; i < nv; i++) {
        if (cnt[i] > 0) {
          disp[i] = accum[i].multiplyScalar(1 / cnt[i]);
          maxMag = Math.max(maxMag, disp[i].length());
        } else disp[i] = null;
      }
      residual = maxMag;
      if (maxMag < tol) break;

      let d = damping, accepted = null, acceptedEnergy = null;
      for (let attempt = 0; attempt < 8; attempt++) {
        const candidate = applyDisplacements(verts, faces, disp, d, targetScale);
        const candPoly = { verts: candidate, faces };
        // GLOBAL check here (every vertex behind every face's own supporting
        // plane), not just adjacent-face-pairs -- the local-only check let
        // faces that don't share an edge drift through each other over
        // several build steps while every individual step still looked fine
        // (confirmed by direct test: a 6-step attach sequence converged to
        // PERFECT edge-length uniformity, ratio exactly 1.0, while still
        // being globally self-intersecting). Using the global check here was
        // tried once before and rejected for stalling immediately -- but that
        // was starting from an already-bad, crudely-averaged post-merge
        // point; for genuinely incremental single-face attaches (a gentle
        // perturbation of an already-good shape, not a wild starting guess)
        // it does not have the same problem, confirmed by direct test below.
        // MONOTONIC, not pass/fail: accept if this candidate's violation is
        // no worse than the CURRENT violation, not only if it achieves full
        // convexity outright -- see relax()'s own top-of-function comment
        // for why the old absolute version is a one-way ratchet that goes
        // permanently inert the moment a shape drifts even slightly
        // non-convex (confirmed happening after an ordinary single-face
        // attach, not just after a crude post-merge average the way the
        // comment above originally worried about).
        const candViolation = enforceConvexity ? convexViolationScore(candPoly) : 0;
        const convexOk = !enforceConvexity || candViolation <= currentViolation + 1e-9;
        const candEnergy = computeEnergy(candPoly, edgeWeight, areaWeight, angleWeightFn, sphereWeight, pressureWeight, rigidWeight, dihedralWeight, dihedralCache);
        if (convexOk && candEnergy < energy - 1e-12) {
          accepted = candidate; acceptedEnergy = candEnergy;
          if (enforceConvexity) currentViolation = candViolation;
          break;
        }
        d *= 0.5;
      }
      if (!accepted) break;
      for (let i = 0; i < nv; i++) verts[i].copy(accepted[i]);
      energy = acceptedEnergy;
    }
    return { residual, energy };
  }

  const NO_ANGLE = () => 0;
  // Weighted well above edgeWeight (1) -- interior angles staying close to
  // their regular-polygon value is what actually drives a coplanar-started
  // attach to fold into a genuinely convex shape (see attachOne's own
  // comment for why a flat join needs SOME angle/edge force to fold at all).
  // Triangles get none: any triangle with equalized edges is automatically
  // equilateral, so there's nothing for an angle term to correct there.
  const NONTRI_ANGLE = k => (k <= 3 ? 0 : 1.5);

  // The relax preset used throughout the builder: edges want to equalize,
  // faces (other than triangles) want their interior angles at the regular-
  // polygon value (weighted more heavily -- see NONTRI_ANGLE), and every
  // vertex wants to sit at roughly the shape's own mean radius (sphereWeight
  // -- see its comment above), all gated by convexity. sphereWeight=1 was
  // chosen deliberately low: pushed much higher (tried up to 15) it folds
  // faster, but confirmed by direct test it also starts overshooting the
  // per-step convexity check on asymmetric mid-build shapes (e.g. a merge on
  // a pentagonal-pyramid net) and gets permanently stuck there, since escaping
  // a bad step would require a bigger coordinated move than gated gradient
  // descent can find. This is what makes the live "auto-fold" during
  // construction converge to something reasonable to look at, not just
  // anything combinatorially valid.
  function relaxBuild(poly) {
    // v3 (2026-08-16): supersedes the earlier edge/angle/sphere +
    // radialWeight/canonicalizeStep chains entirely -- both were
    // thoroughly tested and found too weak (confirmed: real dihedral angle
    // barely moved, 2.0deg -> 2.3deg, on an actual construction sequence,
    // despite "improving" the convexity-violation metric used to justify
    // it -- that metric didn't track what it was supposed to proxy for).
    // Two forces, chosen to match the user's own explicit requirements:
    // faces should stay rigid (not distort), only dihedral folding between
    // them should be free, and folding itself should be strong. See
    // pressureWeight's and rigidWeight's own comments above in relax() for
    // the full rationale and validation (recovers a deliberately-flattened
    // real octahedron's exact true dihedral angle to 5 decimals; real
    // partial construction: dihedral 0.76deg -> 23.1deg with ratio
    // actually IMPROVING 1.96 -> 1.07 in the same run).
    // v4 (2026-08-17): added dihedralWeight -- exact-ideal-dihedral
    // targeting (concyclicVertexFigure above), previously validated-but-
    // never-shipped because the joint per-face solve that computed it
    // oscillated. This is a different, simpler per-edge mechanism.
    //
    // v5 (2026-08-17, same day): does NOT combine rigidWeight and
    // dihedralWeight in one relax() call -- confirmed by direct test
    // (the force/energy-consistency diagnostic: check candidate energies
    // across shrinking damping) that at some points during folding, the
    // naive per-vertex average of rigid's target-pull and dihedral's
    // per-face rotation is NOT a descent direction of their summed energy
    // at all (energies got WORSE at every damping level, the exact
    // signature from a documented prior incident of the same failure
    // class) -- even though each force alone IS a valid, verified descent
    // direction of its own energy. Real symptom this caused live: got
    // stuck at ratio ~11.9 with faces bowing up to 15% of edge length,
    // watching it happen over the Chrome extension. Fix: alternate full
    // passes (Gauss-Seidel, not Jacobi) instead of averaging -- each pass
    // uses only forces already proven individually consistent
    // (pressure+rigid together were already validated pre-dihedral;
    // dihedral alone is separately validated). Confirmed by direct test:
    // this alternation converges cleanly (ratio ~1.12 on the sesq-
    // octahedron from a badly flattened start) with planarity essentially
    // exact (worst face deviation 0.0001 of its own edge length, down from
    // 0.03-0.15 when combined naively).
    // v6 (2026-08-17, same day): rigidWeight raised 1 -> 2 (pulls harder
    // toward the regular-polygon template within the same fixed iteration
    // budget) and an extra rigid-only pass appended after the alternation
    // -- user wants faces visibly steadier DURING construction, not just
    // at the end. Ending every relaxBuild call on a rigid (not dihedral)
    // pass means the very last thing applied before the user looks at the
    // result is always "clean the faces up," never "just folded, faces
    // maybe still catching up."
    // v7 (2026-08-17, later session): appended a canonicalizeStep call --
    // user wants the mid-build (still-open) shape to visibly look as close
    // to its own eventual canonical form as possible, not just "convex and
    // roughly regular." rigidWeight/dihedralWeight above only pull each
    // face toward a regular polygon and each dihedral toward its
    // COMBINATORIALLY ideal value -- neither one enforces the stronger,
    // genuinely global "every edge tangent to one common sphere" property
    // that real canonical form has, so a mid-build shape can satisfy both
    // of those forces reasonably well and still look visibly lopsided.
    // canonicalizeStep is the right tool for this specifically because it's
    // ALREADY safety-gated (own comment above): it only keeps the result if
    // it didn't make the shape's convexity violation worse, so calling it
    // unconditionally here on a still-open, possibly-irregular mid-build
    // shape can't make relaxBuild's own convexity guarantee regress -- worst
    // case on any given call it's a no-op. Placed last (after the final
    // rigid-only pass), so it also gets the final say over vertex positions.
    // v8 (2026-08-30): revived sphereWeight as its own alternating pass --
    // "pull every vertex's distance from center toward the current mean
    // radius" (this file's own words above), the one genuinely GLOBAL,
    // ALL-vertices force in the whole preset. This existed before v3 but
    // was dropped along with the rest of that era's (weaker) preset, not
    // because it was individually wrong. Brought back now, alongside the
    // v3-v7 forces rather than instead of them, specifically because
    // canonicalizeStep just above has a real, documented blind spot for
    // this exact case: it FREEZES every open-boundary vertex (see its own
    // comment -- needed to avoid a real prior regression, auto-weld/
    // convexity issues from canonicalizing an incomplete rim), so on a
    // mid-build shape where most vertices are still open boundary (a belt
    // with both rims unclosed, tested live: 24 of 42 vertices), its global
    // sphere-tangency correction can only ever touch the small interior
    // fraction -- confirmed as the live, reported symptom: an elongated,
    // visibly zigzagging open belt, convexViolation 1.19 on a real
    // reported case, despite canonicalizeStep already running every call.
    // sphereWeight's own force block has no such freeze -- it just adds a
    // displacement for every vertex it touches (which is all of them) and,
    // like every other force here, gets the SAME per-step convexity-
    // monotonic gate as pressure/rigid/dihedral, so it can't bypass the
    // safety net that already protects this function.
    // Uses the improved center estimate (see estimateCenterFromFaceNormals,
    // 2026-08-30) instead of the plain vertex centroid this force used
    // before it was dropped -- same reasoning as pressureWeight's own
    // upgrade: the plain centroid can sit badly off on a lopsided partial
    // shape.
    // Weight and placement chosen by direct empirical test (see
    // scratchpad belt-harness comparison, not just asserted): alternated
    // as its own pass (never summed into the same relax() call as
    // pressure+rigid or dihedral -- this file's own hard-won v5 lesson
    // about non-consistent combined descent directions), and kept
    // moderate (this preset's own prior note: sphereWeight pushed too high
    // overshoots the convexity gate and gets permanently stuck -- that
    // finding predates the current rigid+dihedral system but there's no
    // reason to assume it stopped being true).
    // REVISION (same day): interleaving sphereWeight INTO the P+R/D
    // alternation (once per round) regressed a real existing test --
    // confirmed directly, a 6-step mixed-size attach chain that stayed
    // globally convex at every step with sphereWeight off no longer did
    // with it interleaved. Moved to run ONCE, after the P+R/D alternation
    // has already fully established local face/dihedral correctness,
    // instead of fighting it round-by-round -- same reasoning as
    // canonicalizeStep's own placement just below (global corrections go
    // LAST, local ones get to finish their job first), plus a rigid-only
    // cleanup pass afterward to re-tighten any face regularity the sphere
    // pass disturbed. Re-placement alone did NOT fully fix the regression
    // though (still failed the same 6-step test) -- traced the real cause
    // instead: at small V, a 2-hop "local" neighborhood isn't local at all
    // (confirmed directly: at V=8, some vertices' 2-hop neighborhood was
    // literally the ENTIRE shape), so sphereWeight was behaving like the
    // old, already-proven-problematic GLOBAL version specifically in this
    // small-shape regime -- exactly where the existing P+R/D+canonicalize
    // system already works fine on its own (every pre-existing test here
    // passed before this feature existed). Gated on a minimum vertex count
    // so it only activates once neighborhoods are genuinely local, i.e.
    // once it's actually solving the elongated/mostly-open-belt problem it
    // was built for, and leaves small shapes' already-correct behavior
    // alone. Confirmed with this gate: the 6-step test passes again AND
    // the belt-harness improvement is unchanged.
    const SPHERE_WEIGHT = typeof process !== 'undefined' && process.env && process.env.NMJ_SPHERE_WEIGHT
      ? parseFloat(process.env.NMJ_SPHERE_WEIGHT) : 1;
    const SPHERE_MIN_V = typeof process !== 'undefined' && process.env && process.env.NMJ_SPHERE_MIN_V
      ? parseInt(process.env.NMJ_SPHERE_MIN_V, 10) : 20;
    let result = { residual: Infinity, energy: 0 };
    for (let round = 0; round < 3; round++) {
      result = relax(poly, {
        pressureWeight: 0.05, rigidWeight: 2,
        enforceConvexity: true, maxIter: 100, damping: 0.35,
      });
      result = relax(poly, {
        dihedralWeight: 0.6,
        enforceConvexity: true, maxIter: 100, damping: 0.35,
      });
    }
    if (SPHERE_WEIGHT > 0 && poly.verts.length >= SPHERE_MIN_V) {
      result = relax(poly, {
        sphereWeight: SPHERE_WEIGHT,
        enforceConvexity: true, maxIter: 100, damping: 0.35,
      });
    }
    result = relax(poly, {
      rigidWeight: 2, enforceConvexity: true, maxIter: 100, damping: 0.35,
    });
    canonicalizeStep(poly, 150, 1e-9, boundaryVertexSet(poly));
    return result;
  }

  global.Geo = {
    planarizeStep, canonicalize, canonicalizeStep, boundaryVertexSet, estimateCenterFromFaceNormals,
    vertexAdjacency, kHopNeighborhoods,
    isClosedManifold, edgeStats, faceAreaStats,
    faceInteriorAngles, checkConvex, checkConvexGlobal, convexViolationScore, vertexComponents,
    rmsRadius, relax, relaxBuild, computeEnergy, enclosedVolume, rigidFaceTarget,
    idealCorner, vertexRotation, concyclicVertexFigure, edgeDihedralTargets,
    dihedralTargetsDisplacements,
  };
})(window);
