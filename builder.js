// ===================================================================================
// builder.js — incremental polyhedron construction: place a floor polygon, then
// attach n-gons to open boundary edges one at a time (or several at once via
// "surround"), with a hard combinatorial gate (never let a vertex's idealized
// angle sum reach 360deg -- flat/hyperbolic) checked BEFORE any geometry is
// created, live relaxation after every change (Geo.relaxBuild, convexity-
// enforced), and automatic welding of boundary vertices that land on top of each
// other once folded -- closing the structure. On closure: full canonicalize()
// and a final edge-ratio report, exactly mirroring the near-miss project's own
// "canonical realization only" admissibility rule.
//
// Poly convention (shared with geometry.js): faces are CCW as viewed from
// OUTSIDE the eventual solid. This is maintained as an invariant by construction
// here (never loaded from elsewhere), so face normals from Newell's method on a
// face's own vertex order are trustworthy without an origin-based sign check.
// ===================================================================================
(function (global) {
  'use strict';

  const IDEAL_DEG_EPS = 1e-6; // tolerance around the 360deg flat/hyperbolic gate
  const WELD_TOL_FRAC = 0.14; // weld candidates within this fraction of mean edge length
  const FOLD_ANGLE = Math.PI * 100 / 180; // initial-guess dihedral fold (see attachOne)

  function idealCornerDeg(n) { return (n - 2) / n * 180; }

  function edgeKey(a, b) { return Math.min(a, b) + '_' + Math.max(a, b); }

  // Newell's-method face normal from the face's OWN vertex order (trustworthy
  // outward direction under this module's own winding invariant -- see header).
  function faceNormal(verts, face) {
    const normal = new THREE.Vector3();
    for (let i = 0; i < face.length; i++) {
      const p1 = verts[face[i]], p2 = verts[face[(i + 1) % face.length]];
      normal.x += (p1.y - p2.y) * (p1.z + p2.z);
      normal.y += (p1.z - p2.z) * (p1.x + p2.x);
      normal.z += (p1.x - p2.x) * (p1.y + p2.y);
    }
    return normal.normalize();
  }

  function faceCentroid(verts, face) {
    const c = new THREE.Vector3();
    for (const vi of face) c.add(verts[vi]);
    return c.multiplyScalar(1 / face.length);
  }

  // -------------------------------------------------------------------------------
  // Builder state
  // -------------------------------------------------------------------------------
  function createState() {
    return {
      poly: { verts: [], faces: [] },
      closed: false,
      closedRatio: null,
      history: [], // stack of {verts:[...], faces:[...]} snapshots for undo
    };
  }

  // Directed boundary edges [a,b]: face is on the (a->b) side, the (b->a) side is
  // open. Recomputed from scratch every time -- cheap at interactive scale.
  function computeBoundary(poly) {
    const dirSeen = new Set();
    for (const f of poly.faces) {
      for (let i = 0; i < f.length; i++) {
        dirSeen.add(f[i] + '_' + f[(i + 1) % f.length]);
      }
    }
    const boundary = [];
    const pushed = new Set();
    for (const f of poly.faces) {
      for (let i = 0; i < f.length; i++) {
        const a = f[i], b = f[(i + 1) % f.length];
        const revKey = b + '_' + a;
        if (!dirSeen.has(revKey) && !pushed.has(a + '_' + b)) {
          pushed.add(a + '_' + b);
          boundary.push([a, b]);
        }
      }
    }
    return boundary;
  }

  // Sum of idealized (regular-polygon) corner angles, in degrees, of every face
  // currently touching vertex v.
  function idealAngleSumAt(poly, v) {
    let sum = 0;
    for (const f of poly.faces) {
      if (f.indexOf(v) !== -1) sum += idealCornerDeg(f.length);
    }
    return sum;
  }

  function snapshot(state) {
    state.history.push({
      verts: state.poly.verts.map(v => v.clone()),
      faces: state.poly.faces.map(f => f.slice()),
    });
    if (state.history.length > 50) state.history.shift();
  }

  function undo(state) {
    if (state.closed || state.history.length === 0) return false;
    const prev = state.history.pop();
    state.poly.verts = prev.verts;
    state.poly.faces = prev.faces;
    return true;
  }

  // -------------------------------------------------------------------------------
  // Floor: the first polygon, placed flat (outward = +Z).
  // -------------------------------------------------------------------------------
  function createFloor(state, n) {
    if (state.poly.faces.length > 0) return { ok: false, reason: 'floor already placed' };
    const verts = [];
    const R = 1 / (2 * Math.sin(Math.PI / n)); // unit edge length
    for (let k = 0; k < n; k++) {
      const ang = -Math.PI / 2 - k * 2 * Math.PI / n; // CW in XY so the loop reads CCW from +Z
      verts.push(new THREE.Vector3(R * Math.cos(ang), R * Math.sin(ang), 0));
    }
    state.poly.verts = verts;
    state.poly.faces = [Array.from({ length: n }, (_, i) => i)];
    return { ok: true };
  }

  // -------------------------------------------------------------------------------
  // Build a regular n-gon's remaining n-2 vertices given its first two (shared
  // edge P0,P1, already in the winding order the new face needs) and the face's
  // own outward normal. Returns the full ordered vertex-position list [P0,P1,...].
  // -------------------------------------------------------------------------------
  function regularNgonFrom2Points(P0, P1, normal, n) {
    const L = P0.distanceTo(P1);
    const R = L / (2 * Math.sin(Math.PI / n));
    const apothem = R * Math.cos(Math.PI / n);
    const mid = P0.clone().add(P1).multiplyScalar(0.5);
    const edgeDir = P1.clone().sub(P0).normalize();
    const perp = new THREE.Vector3().crossVectors(normal, edgeDir).normalize(); // points into the polygon
    const center = mid.clone().addScaledVector(perp, apothem);

    const v0 = P0.clone().sub(center);
    const pts = [P0, P1];
    const step = 2 * Math.PI / n;
    for (let k = 2; k < n; k++) {
      const ang = k * step;
      // Rodrigues rotation of v0 around `normal` by `ang`.
      const cosA = Math.cos(ang), sinA = Math.sin(ang);
      const rot = v0.clone().multiplyScalar(cosA)
        .addScaledVector(new THREE.Vector3().crossVectors(normal, v0), sinA)
        .addScaledVector(normal, normal.dot(v0) * (1 - cosA));
      pts.push(center.clone().add(rot));
    }
    return pts;
  }

  // Fold direction for a brand-new face hinging off an existing one: rotate the
  // existing face's own outward normal around the shared-edge axis by FOLD_ANGLE,
  // biased so the fold opens AWAY from the existing face's centroid (outward,
  // not back into the structure). This is only an initial guess -- relaxBuild()
  // (energy-descent + convexity backtracking) does the real work of settling it
  // into a genuinely convex position afterward.
  function foldedNormalAndPerp(P0, P1, adjNormal, adjCentroid) {
    const edgeDir = P1.clone().sub(P0).normalize();
    const mid = P0.clone().add(P1).multiplyScalar(0.5);
    let perp = new THREE.Vector3().crossVectors(adjNormal, edgeDir).normalize();
    if (perp.dot(mid.clone().sub(adjCentroid)) < 0) perp.negate(); // point away from the adjacent face

    // Rotate `perp` (in-plane direction, continuing flat) toward -adjNormal by
    // FOLD_ANGLE around edgeDir -- i.e. fold the new face "up and over" the
    // shared edge rather than leaving it flat (flat starts are convexity-fragile
    // for relaxBuild's small-step backtracking once more than 2 faces exist).
    const axis = edgeDir;
    const cosA = Math.cos(Math.PI - FOLD_ANGLE), sinA = Math.sin(Math.PI - FOLD_ANGLE);
    function rotAround(v) {
      return v.clone().multiplyScalar(cosA)
        .addScaledVector(new THREE.Vector3().crossVectors(axis, v), sinA)
        .addScaledVector(axis, axis.dot(v) * (1 - cosA));
    }
    const newPerp = rotAround(perp);
    const newNormal = rotAround(adjNormal);
    return { normal: newNormal.normalize(), perp: newPerp.normalize() };
  }

  function findOwningFace(poly, a, b) {
    for (const f of poly.faces) {
      for (let i = 0; i < f.length; i++) {
        if (f[i] === a && f[(i + 1) % f.length] === b) return f;
      }
    }
    return null;
  }

  // -------------------------------------------------------------------------------
  // Attach ONE new n-gon along boundary edge [a,b] (open on the b->a side).
  // Pure topology/geometry construction + the hard idealized-angle gate; does
  // NOT relax or weld (callers batch those after one or more attaches).
  // -------------------------------------------------------------------------------
  function attachOne(state, a, b, n) {
    const poly = state.poly;
    if (state.closed) return { ok: false, reason: 'already closed' };

    const sumA = idealAngleSumAt(poly, a) + idealCornerDeg(n);
    const sumB = idealAngleSumAt(poly, b) + idealCornerDeg(n);
    if (sumA >= 360 - IDEAL_DEG_EPS || sumB >= 360 - IDEAL_DEG_EPS) {
      return { ok: false, reason: 'would make a flat or hyperbolic vertex at the shared edge (idealized corner sum >= 360deg)' };
    }

    const owning = findOwningFace(poly, a, b);
    if (!owning) return { ok: false, reason: 'edge is not open' };
    const adjNormal = faceNormal(poly.verts, owning);
    const adjCentroid = faceCentroid(poly.verts, owning);

    const P0 = poly.verts[b], P1 = poly.verts[a]; // new face traverses b->a first
    const { normal, perp } = foldedNormalAndPerp(P0, P1, adjNormal, adjCentroid);
    void perp; // regularNgonFrom2Points recomputes its own in-plane perp from (normal, edgeDir)
    const pts = regularNgonFrom2Points(P0, P1, normal, n);

    const newFace = [b, a];
    for (let k = 2; k < n; k++) {
      newFace.push(poly.verts.length + (k - 2));
    }
    for (let k = 2; k < n; k++) poly.verts.push(pts[k]);
    poly.faces.push(newFace);
    return { ok: true, face: newFace };
  }

  // -------------------------------------------------------------------------------
  // Weld pass: merge boundary-vertex pairs that have landed close together after
  // relaxation, IF doing so keeps every affected vertex's idealized angle sum
  // under 360deg and doesn't collapse a face. Loops until stable (a merge can
  // bring another pair into range) or a small iteration cap is hit.
  // -------------------------------------------------------------------------------
  // True if relabeling every reference to q as p would leave two DIFFERENT
  // faces with the exact same vertex set -- a real corruption mode found by
  // direct test (an aggressive-enough reposition can pull a fresh vertex
  // close to some unrelated, already-fully-used vertex instead of its true
  // combinatorial partner; welding that pair silently duplicates a face,
  // e.g. the floor face and a side face both ending up as {0,1,2}).
  function wouldCreateDuplicateFace(poly, p, q) {
    const seen = new Set();
    for (const f of poly.faces) {
      const key = Array.from(new Set(f.map(v => (v === q ? p : v)))).sort((a, b) => a - b).join(',');
      if (seen.has(key)) return true;
      seen.add(key);
    }
    return false;
  }

  function tryWeldPass(state) {
    const poly = state.poly;
    let anyWeld = false;
    const rejected = new Set(); // pair keys already tried and refused this call
    for (let guard = 0; guard < 20; guard++) {
      const boundary = computeBoundary(poly);
      if (boundary.length === 0) break;
      const bverts = Array.from(new Set(boundary.flat()));
      const { meanLen } = Geo.edgeStats(poly);
      const tol = Math.max(meanLen * WELD_TOL_FRAC, 1e-6);

      let best = null, bestDist = Infinity;
      for (let i = 0; i < bverts.length; i++) {
        for (let j = i + 1; j < bverts.length; j++) {
          const p = bverts[i], q = bverts[j];
          if (rejected.has(edgeKey(p, q))) continue;
          const dist = poly.verts[p].distanceTo(poly.verts[q]);
          if (dist < tol && dist < bestDist) { bestDist = dist; best = [p, q]; }
        }
      }
      if (!best) break;
      const [p, q] = best; // merge q into p
      const facesOfP = poly.faces.filter(f => f.indexOf(p) !== -1);
      const facesOfQ = poly.faces.filter(f => f.indexOf(q) !== -1);
      // Reject if p and q are corners of the SAME face (merging would collapse it).
      if (facesOfP.some(f => f.indexOf(q) !== -1)) { rejected.add(edgeKey(p, q)); continue; }
      const combinedIdeal = facesOfP.reduce((s, f) => s + idealCornerDeg(f.length), 0)
        + facesOfQ.reduce((s, f) => s + idealCornerDeg(f.length), 0);
      if (combinedIdeal >= 360 - IDEAL_DEG_EPS) { rejected.add(edgeKey(p, q)); continue; } // would go flat/hyperbolic
      if (wouldCreateDuplicateFace(poly, p, q)) { rejected.add(edgeKey(p, q)); continue; }

      // Merge: relabel every reference to q as p, average position, drop q,
      // compact indices.
      const mid = poly.verts[p].clone().add(poly.verts[q]).multiplyScalar(0.5);
      poly.verts[p].copy(mid);
      for (const f of poly.faces) {
        for (let i = 0; i < f.length; i++) if (f[i] === q) f[i] = p;
      }
      poly.verts.splice(q, 1);
      for (const f of poly.faces) {
        for (let i = 0; i < f.length; i++) if (f[i] > q) f[i]--;
      }
      // Pair keys in `rejected` may reference the now-removed index q or
      // anything shifted down by the splice -- simplest safe fix is to just
      // clear it, since a fresh boundary/candidate search happens next
      // iteration anyway and the cost of re-checking a couple of pairs once
      // more is negligible at this scale.
      rejected.clear();
      anyWeld = true;
    }
    return anyWeld;
  }

  // Relax, then a SAFETY-NET weld pass only -- merges boundary vertex pairs
  // that already happen to be extremely close after folding (WELD_TOL_FRAC).
  // Deliberately NOT trying to guess and pull together far-apart pairs that
  // are "probably" meant to meet: tried that (a heuristic based on boundary-
  // loop cyclic distance), and it broke down on symmetric shapes like a cube,
  // where a single vertex had two combinatorially-plausible partners and the
  // pull fought itself into a permanent stuck state -- a genuine
  // disambiguation problem, not a tuning issue (confirmed: identical stuck
  // configuration across many different iteration/weight/tolerance settings).
  // Deciding WHICH two open edges should become one is now the user's job
  // (see mergeEdges below); this pass only ever closes gaps that are already
  // unambiguous.
  function settle(state) {
    Geo.relaxBuild(state.poly);
    if (tryWeldPass(state)) Geo.relaxBuild(state.poly);
    // Midsphere-tangency is a much stronger global pull toward convexity than
    // local edge/angle relaxation alone -- this is what actually fixes the
    // "faces phase through each other" failure mode over a multi-step build
    // (confirmed by direct test). Safety-gated (see canonicalizeStep) since
    // it has no accept/reject logic of its own; the weld pass afterward is
    // now ALSO guarded against the corruption mode this exposed (see
    // wouldCreateDuplicateFace) -- confirmed by direct test this combination
    // no longer corrupts topology the way an earlier attempt did.
    Geo.canonicalizeStep(state.poly, 600);
    Geo.relaxBuild(state.poly);
    if (tryWeldPass(state)) Geo.relaxBuild(state.poly);
  }

  // Merge two OPEN boundary edges directly into one shared (now-internal)
  // edge, instead of attaching a new face -- the user identifies which two
  // edges are meant to become the same one; no proximity/geometry guessing.
  // Orientation: edgeA=[a1,a2] is open on its a2->a1 side, edgeB=[b1,b2] on
  // its b2->b1 side -- for the two faces owning these edges to end up
  // correctly, consistently wound on either side of the newly-shared edge,
  // the identification must be REVERSED: a1<->b2 and a2<->b1 (same rule as
  // every other shared edge in this module's winding convention).
  function mergeVertexPair(poly, p, q) {
    if (p === q) return { ok: true, removedIndex: null };
    const facesOfP = poly.faces.filter(f => f.indexOf(p) !== -1);
    const facesOfQ = poly.faces.filter(f => f.indexOf(q) !== -1);
    if (facesOfP.some(f => f.indexOf(q) !== -1)) {
      return { ok: false, reason: 'would collapse a face' };
    }
    const combinedIdeal = facesOfP.reduce((s, f) => s + idealCornerDeg(f.length), 0)
      + facesOfQ.reduce((s, f) => s + idealCornerDeg(f.length), 0);
    if (combinedIdeal >= 360 - IDEAL_DEG_EPS) {
      return { ok: false, reason: 'would make a flat or hyperbolic vertex' };
    }
    const mid = poly.verts[p].clone().add(poly.verts[q]).multiplyScalar(0.5);
    poly.verts[p].copy(mid);
    for (const f of poly.faces) {
      for (let i = 0; i < f.length; i++) if (f[i] === q) f[i] = p;
    }
    poly.verts.splice(q, 1);
    for (const f of poly.faces) {
      for (let i = 0; i < f.length; i++) if (f[i] > q) f[i]--;
    }
    return { ok: true, removedIndex: q };
  }

  function mergeEdges(state, edgeA, edgeB) {
    if (state.closed) return { ok: false, reason: 'already closed' };
    const poly = state.poly;
    const [a1, a2] = edgeA;
    const [b1, b2] = edgeB;
    if (a1 === a2 || b1 === b2) return { ok: false, reason: 'invalid edge' };
    const boundary = computeBoundary(poly);
    const isOpen = (x, y) => boundary.some(([p, q]) => p === x && q === y);
    if (!isOpen(a1, a2)) return { ok: false, reason: 'first edge is not open' };
    if (!isOpen(b1, b2)) return { ok: false, reason: 'second edge is not open' };
    if (a1 === b1 && a2 === b2) return { ok: false, reason: 'cannot merge an edge with itself' };

    snapshot(state);
    const r1 = mergeVertexPair(poly, a1, b2);
    if (!r1.ok) { state.history.pop(); return r1; }
    const remap = v => (r1.removedIndex !== null && v > r1.removedIndex) ? v - 1 : v;
    const r2 = mergeVertexPair(poly, remap(a2), remap(b1));
    if (!r2.ok) { state.history.pop(); return r2; }

    Geo.relaxBuild(poly);
    const closed = checkClosedAndFinalize(state);
    return { ok: true, closed };
  }

  // EXPLICIT user action: seal the entire remaining open boundary as one
  // final face using the EXISTING boundary vertices, no new ones created --
  // the counterpart to "attach a new n-gon" for when enough merging has
  // already happened that the remaining gap is exactly the shape's last face.
  // Deliberately NOT automatic: the open boundary of any still-growing shape
  // is always a single clean loop (a basic topological fact, true right after
  // the very first attach same as anywhere else), so auto-triggering this
  // whenever that's true would seal the shape almost immediately, before the
  // user ever gets to add more geometry -- confirmed as a real bug when tried
  // that way. The user decides when the remaining gap is actually done.
  // Winding: the new face is the boundary walk REVERSED -- each boundary edge
  // [a,b] means an existing face has directed edge a->b, so the sealing face
  // needs b->a for every one of them (same rule as every other shared edge in
  // this module).
  function sealRemainingFace(state) {
    if (state.closed) return { ok: false, reason: 'already closed' };
    const poly = state.poly;
    const boundary = computeBoundary(poly);
    if (boundary.length < 3) return { ok: false, reason: 'no open boundary to seal' };
    const next = new Map();
    for (const [a, b] of boundary) {
      if (next.has(a)) return { ok: false, reason: 'boundary is not a single clean loop' };
      next.set(a, b);
    }
    const start = boundary[0][0];
    const cyc = [start];
    let v = next.get(start);
    while (v !== undefined && v !== start) { cyc.push(v); v = next.get(v); }
    if (v !== start || cyc.length !== boundary.length) {
      return { ok: false, reason: 'boundary is not a single clean loop' };
    }
    const n = cyc.length;
    for (const vtx of cyc) {
      if (idealAngleSumAt(poly, vtx) + idealCornerDeg(n) >= 360 - IDEAL_DEG_EPS) {
        return { ok: false, reason: 'sealing this gap would make a flat or hyperbolic vertex' };
      }
    }
    snapshot(state);
    poly.faces.push(cyc.slice().reverse());
    Geo.relaxBuild(poly);
    const closed = checkClosedAndFinalize(state);
    return { ok: true, closed };
  }

  function checkClosedAndFinalize(state) {
    const poly = state.poly;
    if (computeBoundary(poly).length > 0) return false;
    // Paranoia re-check: every vertex must still be strictly under 360deg ideal.
    const nv = poly.verts.length;
    for (let v = 0; v < nv; v++) {
      if (idealAngleSumAt(poly, v) >= 360 - IDEAL_DEG_EPS) return false;
    }
    // Hart's canonicalize() below has multiple valid Moebius-transformed fixed
    // points for a given combinatorial type (not just the symmetric one) --
    // starting it from whatever messy shape the weld process left behind can
    // converge to a wildly skewed-but-technically-valid one (confirmed: a K4
    // tetrahedron landing on ratio 6.18 instead of the unique regular one).
    // Relaxing toward regular edges/angles FIRST (same edge+angle regularization
    // used throughout construction, still convexity-gated) gets it into the
    // right basin before the more fragile canonicalize() polish step -- mirrors
    // the near-miss research pipeline's own spectral-embed-then-canonicalize-
    // then-polish ordering.
    for (let i = 0; i < 5; i++) Geo.relaxBuild(poly);
    Geo.canonicalize(poly, 4000, 1e-10);
    if (!Geo.checkConvexGlobal(poly)) return false;
    const { minLen, maxLen } = Geo.edgeStats(poly);
    state.closed = true;
    state.closedRatio = maxLen / minLen;
    return true;
  }

  // -------------------------------------------------------------------------------
  // Public operations
  // -------------------------------------------------------------------------------

  // Attach one n-gon to boundary edge [a,b], then relax + weld + check closure.
  function attachAndSettle(state, a, b, n) {
    if (state.closed) return { ok: false, reason: 'already closed' };
    snapshot(state);
    const r = attachOne(state, a, b, n);
    if (!r.ok) { state.history.pop(); return r; }
    settle(state);
    const closed = checkClosedAndFinalize(state);
    return { ok: true, closed };
  }

  // Surround an existing face with copies of an n-gon on every `stride`-th open
  // edge (stride=1 -> every open edge; stride=2 -> every other; etc.) -- the
  // "symmetric build" operation. All-or-nothing: if ANY selected edge fails the
  // idealized-angle gate, the whole batch is rejected (a partial application
  // would defeat the point of "symmetric").
  function surroundFace(state, faceIndex, n, stride) {
    if (state.closed) return { ok: false, reason: 'already closed' };
    const poly = state.poly;
    const face = poly.faces[faceIndex];
    if (!face) return { ok: false, reason: 'no such face' };
    const boundarySet = new Set(computeBoundary(poly).map(([a, b]) => a + '_' + b));
    const candidateEdges = [];
    for (let i = 0; i < face.length; i++) {
      const a = face[i], b = face[(i + 1) % face.length];
      if (boundarySet.has(a + '_' + b)) candidateEdges.push([a, b, i]);
    }
    const selected = candidateEdges.filter((_, idx) => idx % stride === 0);
    if (selected.length === 0) return { ok: false, reason: 'no open edges match that stride' };

    // Pre-check every selected edge's gate using a scratch copy of the ideal-sum
    // accounting (successive attaches on the SAME face share corner vertices, so
    // each one's contribution must be accounted for before checking the next).
    const pending = new Map(); // vertex -> extra ideal degrees pending from this batch
    for (const [a, b] of selected) {
      const extra = idealCornerDeg(n);
      const curA = idealAngleSumAt(poly, a) + (pending.get(a) || 0) + extra;
      const curB = idealAngleSumAt(poly, b) + (pending.get(b) || 0) + extra;
      if (curA >= 360 - IDEAL_DEG_EPS || curB >= 360 - IDEAL_DEG_EPS) {
        return { ok: false, reason: `surrounding with ${n}-gons at this stride would make a flat or hyperbolic vertex` };
      }
      pending.set(a, (pending.get(a) || 0) + extra);
      pending.set(b, (pending.get(b) || 0) + extra);
    }

    snapshot(state);
    for (const [a, b] of selected) {
      const r = attachOne(state, a, b, n);
      if (!r.ok) { state.history.pop(); return r; } // shouldn't happen after the pre-check, but stay safe
    }
    settle(state);
    const closed = checkClosedAndFinalize(state);
    return { ok: true, closed, count: selected.length };
  }

  function reset(state) {
    state.poly = { verts: [], faces: [] };
    state.closed = false;
    state.closedRatio = null;
    state.history = [];
  }

  // Live (non-final) edge-ratio reading, for display while still open.
  function liveRatio(poly) {
    if (poly.faces.length === 0) return null;
    const { minLen, maxLen } = Geo.edgeStats(poly);
    if (!isFinite(minLen) || minLen <= 0) return null;
    return maxLen / minLen;
  }

  global.Builder = {
    createState, createFloor, computeBoundary, attachAndSettle, surroundFace,
    mergeEdges, sealRemainingFace, undo, reset, liveRatio, idealAngleSumAt, idealCornerDeg,
  };
})(window);
