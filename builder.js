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
  const MERGE_SEED_FOLD = 0.12; // fraction of mean edge length -- merge's own symmetry-breaking nudge (see mergeVertexPair)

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

  // -------------------------------------------------------------------------------
  // Builder state
  // -------------------------------------------------------------------------------
  function createState() {
    return {
      poly: { verts: [], faces: [] },
      closed: false,
      closedRatio: null,
      history: [], // stack of {verts:[...], faces:[...]} snapshots for undo
      symmetry: null, // set by enableSymmetry -- {elements, vertexFamily, nextFamily}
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
  // Symmetry mode (2026-08-17): octahedral rotation group O (Symmetry.groupO,
  // order 24, chiral -- per user direction, no reflections). Placing an n-gon
  // on one axis pole auto-replicates it, correctly rotated, to every group-
  // equivalent pole (its full orbit, 24/k copies for a degree-k axis). Every
  // vertex created this way is tagged {family, g}: family identifies the
  // ABSTRACT vertex position (shared across all orbit copies), g identifies
  // WHICH of the 24 rotations this specific copy is -- later symmetric
  // attach/merge (not yet built) can use this to find "the same abstract
  // vertex in every other copy" without floating-point position matching.
  // -------------------------------------------------------------------------------
  function enableSymmetry(state, elements) {
    state.symmetry = {
      elements: elements || Symmetry.groupO(),
      vertexFamily: new Map(), // vertexIndex -> [{family, g}, ...] (>1 entry after a merge unifies families)
      byFamily: new Map(), // family -> Map(g -> vertexIndex)
      nextFamily: 0,
    };
  }

  function disableSymmetry(state) {
    state.symmetry = null;
  }

  // Register that vertex `vi` IS the (family, g) copy -- called once per new
  // vertex at creation time, and again (with the SURVIVING vertex index)
  // whenever a merge unifies two vertices that used to be tracked
  // separately. A vertex can carry multiple tags (e.g. after a merge lands
  // two abstract families on the same physical point, or when a vertex sits
  // exactly on another axis and is its own image under some non-identity
  // g) -- vertexFamily stores all of them, byFamily always points at
  // whichever vertex index is currently live for that (family, g) pair.
  function tagVertex(state, vi, family, g) {
    const sym = state.symmetry;
    if (!sym.vertexFamily.has(vi)) sym.vertexFamily.set(vi, []);
    sym.vertexFamily.get(vi).push({ family, g });
    if (!sym.byFamily.has(family)) sym.byFamily.set(family, new Map());
    sym.byFamily.get(family).set(g, vi);
  }

  // After mergeVertexPair(poly, p, q) removes vertex index `removed` (=q)
  // and shifts every higher index down by one, keep the symmetry tables
  // consistent: entries pointing at `removed` now point at wherever the
  // survivor (p, given here as its PRE-shift value) ends up post-shift,
  // and every stored index above `removed` shifts down by 1 to match the
  // splice.
  function remapSymmetryAfterMerge(state, removed, survivorPreShift) {
    const sym = state.symmetry;
    if (!sym) return;
    const survivorPostShift = survivorPreShift > removed ? survivorPreShift - 1 : survivorPreShift;
    const target = vi => (vi === removed ? survivorPostShift : (vi > removed ? vi - 1 : vi));
    const newVertexFamily = new Map();
    for (const [vi, tags] of sym.vertexFamily) {
      const tvi = target(vi);
      if (!newVertexFamily.has(tvi)) newVertexFamily.set(tvi, []);
      newVertexFamily.get(tvi).push(...tags);
    }
    sym.vertexFamily = newVertexFamily;
    for (const gmap of sym.byFamily.values()) {
      for (const [g, vi] of gmap) gmap.set(g, target(vi));
    }
  }

  // Find the EXISTING vertex at the position g(p) (p a THREE.Vector3, g a
  // 3x3 matrix from state.symmetry.elements), or -1 if none is within
  // tolerance. This, not the coset-reduced family/g tags, is what
  // symmetricAttach/symmetricMerge use to find "the same abstract vertex
  // in another orbit copy" -- reason for the switch (2026-08-17): the
  // family/g tags placeOnAxis writes are only for the pole's OWN coset
  // representatives (24/stabilizerOrder of them, e.g. only 6 of 24 for a
  // square on a 4-fold axis) -- fine for THAT pole alone, but two
  // different poles (e.g. a square's 4-fold axis, stabilizer 4, vs a
  // triangle's 3-fold axis, stabilizer 3) reduce along DIFFERENT subsets
  // of the 24 elements, so trying to look up "family @ g" for the same raw
  // g across both very often finds nothing, even though a real geometric
  // correspondence exists at some OTHER g. Position matching sidesteps
  // this entirely -- confirmed by direct test that it's exact (not
  // approximate) since the whole construction is provably exactly
  // symmetric at every step already.
  function findVertexAtImage(poly, m, p, tol) {
    tol = tol || 1e-4;
    const r = Symmetry.matApply(m, [p.x, p.y, p.z]);
    const rv = new THREE.Vector3(r[0], r[1], r[2]);
    for (let vi = 0; vi < poly.verts.length; vi++) {
      if (poly.verts[vi].distanceTo(rv) < tol) return vi;
    }
    return -1;
  }

  // Literal full-group vertex-image check: applying every element of the
  // group to every current vertex must land within tol of some existing
  // vertex, or the shape isn't exactly symmetric. Promoted (2026-08-17)
  // from a pattern that lived only in one-off headless scripts
  // (checkFullSymmetry in build_rd_sesq.js etc.) into the shipped module,
  // for use as a real post-hoc safety net on constructions that are too
  // geometrically nontrivial to prove correct by inspection alone (e.g.
  // placeOnAxis's mixed seal-vs-create batches below) -- this exact
  // technique is what caught every real symmetry bug found in this
  // project so far (see feedback_exact_symmetry_validation memory);
  // weaker checks (vertex/face counts, visual inspection) missed several
  // of them. Returns a fail COUNT, not just pass/fail, so callers can log
  // "how wrong" during debugging.
  function checkFullSymmetry(poly, elements, tol) {
    tol = tol || 1e-4;
    const verts = poly.verts;
    let fails = 0;
    for (const m of elements) {
      for (const v of verts) {
        const img = Symmetry.matApply(m, [v.x, v.y, v.z]);
        let found = false;
        for (const w of verts) {
          if (Math.hypot(img[0] - w.x, img[1] - w.y, img[2] - w.z) < tol) { found = true; break; }
        }
        if (!found) { fails++; break; }
      }
    }
    return fails;
  }

  // Attach an n-gon to the boundary edge (a,b), replicated to every other
  // orbit copy of that SAME physical edge (found via exact position
  // matching under every group element) -- "the whole construction stays
  // symmetric," not just the initial pole placement. ALL-OR-NOTHING: every
  // applicable copy's attach must pass the idealized-angle gate (checked
  // against the untouched poly first) or the whole batch is rejected,
  // matching surroundFace's own established pattern. Each copy's new
  // vertices are tagged with a matching new family, one per new abstract
  // vertex position, shared across all copies -- so a LATER symmetric
  // attach/merge touching one of THESE new vertices has its own tags to
  // start from (used only for bookkeeping/debugging now, not for finding
  // correspondences -- see findVertexAtImage above).
  // Dry-run plan for attaching an n-gon to edge (a,b), replicated across
  // the whole orbit -- factored out of symmetricAttach so symmetricSurround
  // can build ONE combined plan across several edges of the same face,
  // sharing a single `pending` map of not-yet-committed ideal-degree
  // contributions per vertex (same reason the original, non-symmetric
  // surroundFace tracks its own `pending`: two selected edges on the same
  // face can share a corner vertex, and each one's gate check needs to see
  // the OTHER's not-yet-applied contribution too, or a batch that's
  // actually invalid could slip past checked one edge at a time), AND a
  // single shared `doneEdges` set across the whole batch. The doneEdges
  // sharing matters more than it looks: confirmed by direct test that a
  // face whose edges have NO special stabilizer of their own (the common
  // case) can have its single edge's orbit already be the FULL group (all
  // of that edge's copies span every symmetric copy of the whole
  // structure, e.g. all 24 edges across 8 triangles under octahedral O) --
  // planning the face's other 2 edges independently would then just
  // REDISCOVER much of the SAME orbit a second and third time, silently
  // triple-counting each affected vertex's pending contribution and
  // rejecting an otherwise perfectly valid batch. Returns {ok:true,
  // plan:[{g,aa,bb}], newCount} or {ok:false, reason}; does NOT mutate
  // poly or commit anything to `pending`/`doneEdges` on failure. The gate
  // below always uses n's true ideal corner angle (see attachOne's own
  // fix note, 2026-08-17, for why a former discounted "deformTol" version
  // of this check was a real bug, not a tuning choice).
  function planSymmetricAttach(state, a, b, n, pending, doneEdges) {
    const poly = state.poly;
    const elements = state.symmetry.elements;
    const Pa = poly.verts[a].clone(), Pb = poly.verts[b].clone();
    const boundary0 = computeBoundary(poly);

    // Pass 1: collect every still-open orbit copy of edge (a,b) as a
    // directed (aa,bb) pair (face-side direction, matching boundary0) --
    // no gate-checking or grouping yet.
    const rawItems = [];
    for (let g = 0; g < elements.length; g++) {
      const m = elements[g];
      const ag = findVertexAtImage(poly, m, Pa);
      const bg = findVertexAtImage(poly, m, Pb);
      if (ag === -1 || bg === -1 || ag === bg) continue;
      const ek = edgeKey(ag, bg);
      if (doneEdges.has(ek)) continue;
      doneEdges.add(ek);

      let aa, bb;
      if (boundary0.some(([x, y]) => x === ag && y === bg)) { aa = ag; bb = bg; }
      else if (boundary0.some(([x, y]) => x === bg && y === ag)) { aa = bg; bb = ag; }
      else return { ok: false, reason: 'internal: an orbit copy of this edge is not open -- symmetry bookkeeping is inconsistent' };
      rawItems.push({ g, aa, bb, fromPa: ag, fromPb: bg });
    }

    // Pass 2: decide, PER SHARED VERTEX, whether treating every touching
    // item as its own fully independent attach (this function's own
    // behavior since long before today, and still correct in the
    // overwhelming majority of cases) still fits the idealized-angle gate
    // there. It almost always does -- a vertex being mirror-fixed (shared
    // by two of this orbit's own edges) does NOT by itself mean those two
    // edges must share one face; two separate new corners is completely
    // normal and legal as long as there's angle budget for both (confirmed
    // by direct regression test: symmetrically surrounding a plain square
    // with 4 heptagons, under BOTH Dihedral and Pyramidal, was wrongly
    // forced into fewer combined faces by an earlier version of this pass
    // that merged on ANY shared vertex unconditionally -- even a square's
    // own ordinary corners, where 2 independent heptagon corners fit the
    // gate just fine, got merged, corrupting an entirely ordinary
    // construction). Only where independent placement genuinely CAN'T fit
    // (this function's own originally-reported bug: a mirror-fixed vertex
    // with too little budget left for 2 separate corners, but enough for
    // just 1) do that vertex's own orbit-copy edges get merged into ONE
    // combined face spanning them -- costing that vertex only one corner's
    // worth instead of two. Fixed 2026-08-30 (mirror case), regressed and
    // re-fixed the same day (this budget-gated version).
    const touchCount = new Map();
    rawItems.forEach(it => {
      touchCount.set(it.aa, (touchCount.get(it.aa) || 0) + 1);
      touchCount.set(it.bb, (touchCount.get(it.bb) || 0) + 1);
    });
    const extraSingle = idealCornerDeg(n);
    const overloaded = new Set();
    for (const [v, count] of touchCount) {
      if (count >= 2 && idealAngleSumAt(poly, v) + (pending.get(v) || 0) + count * extraSingle >= 360 - IDEAL_DEG_EPS) {
        overloaded.add(v);
      }
    }
    // Chain-link items only through OVERLOADED vertices, and only via a
    // genuine fromPa/fromPb fixed-point match (the same reference point,
    // Pa or Pb, landing on the same actual vertex under two different
    // group elements -- see this function's own long-standing mirror-case
    // note above); an item touching no overloaded vertex is left as an
    // ordinary independent single below, exactly like always.
    const byFromPa = new Map(), byFromPb = new Map();
    rawItems.forEach((it, idx) => {
      if (!byFromPa.has(it.fromPa)) byFromPa.set(it.fromPa, []);
      byFromPa.get(it.fromPa).push(idx);
      if (!byFromPb.has(it.fromPb)) byFromPb.set(it.fromPb, []);
      byFromPb.get(it.fromPb).push(idx);
    });
    const assigned = new Array(rawItems.length).fill(false);
    const groups = [];
    for (let i = 0; i < rawItems.length; i++) {
      if (assigned[i]) continue;
      const it0 = rawItems[i];
      if (!overloaded.has(it0.aa) && !overloaded.has(it0.bb)) continue; // stays an independent single, added below
      const comp = [i];
      assigned[i] = true;
      const stack = [i];
      while (stack.length) {
        const cur = stack.pop();
        const curIt = rawItems[cur];
        const linked = [];
        if (overloaded.has(curIt.fromPa)) linked.push(...byFromPa.get(curIt.fromPa));
        if (overloaded.has(curIt.fromPb)) linked.push(...byFromPb.get(curIt.fromPb));
        for (const other of linked) {
          if (!assigned[other]) { assigned[other] = true; comp.push(other); stack.push(other); }
        }
      }
      groups.push(comp);
    }
    for (let i = 0; i < rawItems.length; i++) {
      if (!assigned[i]) { assigned[i] = true; groups.push([i]); }
    }

    const plan = [];
    for (const comp of groups) {
      if (comp.length === 1) {
        const it = rawItems[comp[0]];
        const extra = idealCornerDeg(n);
        const sumA = idealAngleSumAt(poly, it.aa) + (pending.get(it.aa) || 0) + extra;
        const sumB = idealAngleSumAt(poly, it.bb) + (pending.get(it.bb) || 0) + extra;
        if (sumA >= 360 - IDEAL_DEG_EPS || sumB >= 360 - IDEAL_DEG_EPS) {
          return { ok: false, reason: 'would make a flat or hyperbolic vertex, for at least one orbit copy (rejected before changing anything)' };
        }
        pending.set(it.aa, (pending.get(it.aa) || 0) + extra);
        pending.set(it.bb, (pending.get(it.bb) || 0) + extra);
        plan.push({ type: 'single', g: it.g, aa: it.aa, bb: it.bb, newCount: n - 2 });
        continue;
      }

      // Multi-item component: must be a simple path (edges meeting end-to-
      // end at shared vertices, no branching, no cycle) -- the only shape
      // this project's constructions actually produce (a vertex on a
      // single mirror plane has stabilizer order 2, so at most 2 of this
      // orbit's edges ever meet there). Anything else is a genuinely new
      // situation this hasn't been validated for, so fail cleanly rather
      // than guess.
      const items = comp.map(idx => rawItems[idx]);
      const degree = new Map();
      for (const it of items) {
        degree.set(it.aa, (degree.get(it.aa) || 0) + 1);
        degree.set(it.bb, (degree.get(it.bb) || 0) + 1);
      }
      const ends = Array.from(degree.entries()).filter(([, d]) => d === 1).map(([v]) => v);
      if (ends.length !== 2 || Array.from(degree.values()).some(d => d > 2)) {
        return { ok: false, reason: 'internal: more than two orbit copies of this edge meet at one shared vertex -- not yet supported' };
      }
      const byStart = new Map(); // aa -> item, walking forward in face-side direction
      for (const it of items) byStart.set(it.aa, it);
      const startCandidates = ends.filter(v => byStart.has(v));
      if (startCandidates.length !== 1) {
        return { ok: false, reason: 'internal: mirror-adjacent edges do not form a single consistently-directed chain -- symmetry bookkeeping is inconsistent' };
      }
      const chain = [startCandidates[0]];
      let cur = startCandidates[0];
      const usedItems = new Set();
      while (chain.length <= items.length) {
        const it = byStart.get(cur);
        if (!it || usedItems.has(it)) break;
        usedItems.add(it);
        chain.push(it.bb);
        cur = it.bb;
      }
      if (chain.length !== items.length + 1 || usedItems.size !== items.length) {
        return { ok: false, reason: 'internal: mirror-adjacent edges do not form a single consistent chain -- symmetry bookkeeping is inconsistent' };
      }
      const k = items.length;
      const newCount = n - (k + 1);
      if (newCount < 0) {
        return { ok: false, reason: `a ${n}-gon is too small to span ${k} mirror-adjacent edges at once` };
      }
      const extra = idealCornerDeg(n);
      for (const v of chain) {
        const sum = idealAngleSumAt(poly, v) + (pending.get(v) || 0) + extra;
        if (sum >= 360 - IDEAL_DEG_EPS) {
          return { ok: false, reason: 'would make a flat or hyperbolic vertex, for at least one orbit copy (rejected before changing anything)' };
        }
      }
      for (const v of chain) pending.set(v, (pending.get(v) || 0) + extra);
      plan.push({ type: 'chain', gs: items.map(it => it.g), chain, newCount });
    }

    // NOTE: an empty plan here is NOT necessarily a failure -- with a
    // shared doneEdges set (symmetricSurroundFace's case), it just means
    // this edge's whole orbit was already covered by an earlier edge in
    // the same batch (a real, harmless case -- see this function's own
    // doc comment). Callers decide what "empty" means for them; this
    // function only ever fails on a genuine gate violation.
    return { ok: true, plan, newCount: n - 2 };
  }

  // After a batch of independent symmetric attaches, some of the BRAND NEW
  // vertices they each created can be exact (or near-exact) duplicates of
  // each other -- this happens whenever the abstract new vertex position
  // has a nontrivial stabilizer (the same class of issue placeOnAxis
  // handles explicitly via coset reduction, but attachOne has no such
  // awareness: it's purely local, and independently creates a fresh vertex
  // every single time regardless of whether some OTHER orbit copy's new
  // vertex should be the identical point). Confirmed by direct test this
  // is a REAL, not theoretical, failure mode: a single symmetricAttach
  // call landed 24 new triangles but only 4 genuinely distinct new
  // vertices, leaving 20 near-duplicate pairs unmerged -- relying on the
  // old proximity-based tryWeldPass (via settle(), called right after) to
  // clean this up does NOT work reliably, since it's not symmetry-aware
  // and processes pairs in whatever order it finds them, not all
  // qualifying pairs consistently. Fixed by merging EXACT (very tight
  // tolerance, well before any relaxation-induced drift) duplicates
  // immediately after creation, before settle() ever runs.
  function mergeExactDuplicates(state, fromIndex, tol) {
    tol = tol || 1e-4;
    const poly = state.poly;
    let merged = true;
    while (merged) {
      merged = false;
      for (let i = fromIndex; i < poly.verts.length && !merged; i++) {
        for (let j = i + 1; j < poly.verts.length; j++) {
          if (poly.verts[i].distanceTo(poly.verts[j]) < tol) {
            const r = mergeVertexPair(poly, i, j);
            if (r.ok) {
              remapSymmetryAfterMerge(state, j, i);
              merged = true;
              break;
            }
          }
        }
      }
    }
  }

  // Each plan entry carries its own newCount now -- single-edge attaches vs.
  // chain-spanning attaches (see planSymmetricAttach's 2026-08-30 fix)
  // create different numbers of brand-new vertices -- but entries of the
  // SAME shape (type + newCount) still share one pool of positional
  // families, exactly like the original all-single-edge case, so a later
  // symmetric action touching one of these new vertices can still find its
  // correspondences across every orbit copy of that shape.
  function applyAttachPlan(state, plan, n) {
    const familyPools = new Map(); // "type:newCount" -> [family,...]
    function familiesFor(key, count) {
      if (!familyPools.has(key)) {
        const fams = [];
        for (let i = 0; i < count; i++) fams.push(state.symmetry.nextFamily++);
        familyPools.set(key, fams);
      }
      return familyPools.get(key);
    }

    let attachedCount = 0;
    for (const item of plan) {
      if (item.type === 'chain') {
        const r = attachChain(state, item.chain, n);
        if (!r.ok) continue; // shouldn't happen after the dry run, but stay safe
        const fams = familiesFor('chain:' + item.newCount, item.newCount);
        const base = item.chain.length; // new vertices start right after the chain's own known vertices
        for (let i = 0; i < item.newCount; i++) {
          for (const g of item.gs) tagVertex(state, r.face[base + i], fams[i], g);
        }
        attachedCount++;
      } else {
        const r = attachOne(state, item.aa, item.bb, n);
        if (!r.ok) continue; // shouldn't happen after the dry run, but stay safe
        const fams = familiesFor('single:' + item.newCount, item.newCount);
        for (let i = 0; i < item.newCount; i++) tagVertex(state, r.face[2 + i], fams[i], item.g);
        attachedCount++;
      }
    }
    return attachedCount;
  }

  function symmetricAttach(state, a, b, n) {
    if (!state.symmetry) return { ok: false, reason: 'symmetry mode not enabled' };
    const pending = new Map();
    const p = planSymmetricAttach(state, a, b, n, pending, new Set());
    if (!p.ok) return p;
    if (p.plan.length === 0) return { ok: false, reason: 'no open orbit copies of this edge found' };

    snapshot(state);
    const firstNewIndex = state.poly.verts.length;
    const attachedCount = applyAttachPlan(state, p.plan, n);
    if (attachedCount === 0) { state.history.pop(); return { ok: false, reason: 'no open orbit copies of this edge found' }; }
    mergeExactDuplicates(state, firstNewIndex);
    Geo.relaxBuild(state.poly);
    const closed = checkClosedAndFinalize(state);
    return { ok: true, closed, count: attachedCount };
  }

  // Surround an existing face with n-gons on every `stride`-th open edge,
  // replicated across the WHOLE symmetry orbit -- the symmetric analog of
  // surroundFace. ALL-OR-NOTHING across the ENTIRE combined batch (every
  // selected edge's own full orbit, together): builds one shared `pending`
  // map across all of them (see planSymmetricAttach) so a face whose own
  // selected edges interact (share a corner) is checked correctly as one
  // unit, matching the original surroundFace's own established behavior.
  function symmetricSurroundFace(state, faceIndex, n, stride) {
    if (!state.symmetry) return { ok: false, reason: 'symmetry mode not enabled' };
    const poly = state.poly;
    const face = poly.faces[faceIndex];
    if (!face) return { ok: false, reason: 'no such face' };
    const boundarySet = new Set(computeBoundary(poly).map(([a, b]) => a + '_' + b));
    const candidateEdges = [];
    for (let i = 0; i < face.length; i++) {
      const a = face[i], b = face[(i + 1) % face.length];
      if (boundarySet.has(a + '_' + b)) candidateEdges.push([a, b]);
    }
    const selected = candidateEdges.filter((_, idx) => idx % stride === 0);
    if (selected.length === 0) return { ok: false, reason: 'no open edges match that stride' };

    const pending = new Map();
    const doneEdges = new Set(); // SHARED across all selected edges -- see planSymmetricAttach's own comment for why
    const plans = [];
    for (const [a, b] of selected) {
      const p = planSymmetricAttach(state, a, b, n, pending, doneEdges);
      if (!p.ok) return p; // whole batch rejected, nothing mutated yet
      plans.push(p);
    }

    snapshot(state);
    const firstNewIndex = poly.verts.length;
    let attachedCount = 0;
    for (const p of plans) attachedCount += applyAttachPlan(state, p.plan, n);
    if (attachedCount === 0) { state.history.pop(); return { ok: false, reason: 'no open orbit copies found' }; }
    mergeExactDuplicates(state, firstNewIndex);
    Geo.relaxBuild(poly);
    const closed = checkClosedAndFinalize(state);
    return { ok: true, closed, count: attachedCount };
  }

  // Pure validity check, no mutation -- true if merging vertices p and q
  // (as they stand in `poly` RIGHT NOW) is legal (mergeVertexPair's own
  // two rules: doesn't collapse a face, doesn't push the combined ideal
  // angle sum to flat/hyperbolic). p===q (already the same vertex) counts
  // as trivially ok, a legitimate no-op.
  function canMergeVertices(poly, p, q) {
    if (p === q) return true;
    const facesOfP = poly.faces.filter(f => f.indexOf(p) !== -1);
    const facesOfQ = poly.faces.filter(f => f.indexOf(q) !== -1);
    if (facesOfP.some(f => f.indexOf(q) !== -1)) return false;
    const combinedIdeal = facesOfP.reduce((s, f) => s + idealCornerDeg(f.length), 0)
      + facesOfQ.reduce((s, f) => s + idealCornerDeg(f.length), 0);
    return combinedIdeal < 360 - IDEAL_DEG_EPS;
  }

  // Merge two open edges, replicated to every orbit copy of BOTH (found via
  // exact position matching, same reasoning as symmetricAttach above) --
  // same a1<->b2, a2<->b1 identification convention as mergeEdges, applied
  // once per group element. ALL-OR-NOTHING (matches surroundFace's own
  // pattern): every applicable copy's identification must be independently
  // legal, checked against the untouched poly before touching anything, or
  // the whole batch is rejected -- confirmed by direct test that picking a
  // geometrically-wrong edge pair (not a real orbit-consistent
  // identification) makes most copies fail their own legality check;
  // accepting the few that happen to pass anyway would silently produce an
  // asymmetric result, which defeats the entire point of this mode. The
  // plan is applied by INDEX with explicit shift-tracking (mergeVertexPair
  // splices the vertex array, so every later index in the same batch needs
  // updating as earlier merges land), not by re-resolving positions
  // mid-batch -- a merged vertex's position is the blended midpoint of the
  // two originals, not an exact symmetric position anymore, so position
  // matching would no longer find it correctly once one merge has already
  // happened this batch.
  function symmetricMerge(state, edgeA, edgeB) {
    if (!state.symmetry) return { ok: false, reason: 'symmetry mode not enabled' };
    const poly = state.poly;
    const elements = state.symmetry.elements;
    const [a1, a2] = edgeA, [b1, b2] = edgeB;
    if (a1 === a2 || b1 === b2) return { ok: false, reason: 'invalid edge' };
    const boundary = computeBoundary(poly);
    const isOpen = (x, y) => boundary.some(([p, q]) => p === x && q === y);
    if (!isOpen(a1, a2)) return { ok: false, reason: 'first edge is not open' };
    if (!isOpen(b1, b2)) return { ok: false, reason: 'second edge is not open' };
    if (a1 === b1 && a2 === b2) return { ok: false, reason: 'cannot merge an edge with itself' };

    const Pa1 = poly.verts[a1].clone(), Pa2 = poly.verts[a2].clone();
    const Pb1 = poly.verts[b1].clone(), Pb2 = poly.verts[b2].clone();

    const plan = []; // [{p, q}] -- p (a1-side) survives, q (b-side) removed, per orbit copy
    const doneKeys = new Set();
    for (let g = 0; g < elements.length; g++) {
      const m = elements[g];
      const p1 = findVertexAtImage(poly, m, Pa1), q2 = findVertexAtImage(poly, m, Pb2); // a1 <-> b2
      const p2 = findVertexAtImage(poly, m, Pa2), q1 = findVertexAtImage(poly, m, Pb1); // a2 <-> b1
      if (p1 === -1 || q2 === -1 || p2 === -1 || q1 === -1) continue;
      const key = p1 + '_' + q2 + '_' + p2 + '_' + q1;
      if (doneKeys.has(key)) continue;
      doneKeys.add(key);
      if (!canMergeVertices(poly, p1, q2) || !canMergeVertices(poly, p2, q1)) {
        return { ok: false, reason: 'this identification is not valid across the whole symmetry orbit (rejected before changing anything) -- likely not a real corresponding edge pair' };
      }
      if (p1 !== q2) plan.push({ p: p1, q: q2 });
      if (p2 !== q1) plan.push({ p: p2, q: q1 });
    }
    if (plan.length === 0) return { ok: false, reason: 'no orbit copies of this merge were applicable (already fully merged?)' };

    // Precompute every orbit copy's merged (mid + seed-nudge) position from
    // the SAME untouched pre-batch poly, keyed by each plan entry's own p0
    // (still a valid, unsplotched index here) -- see mergeVertexPair's own
    // comment for why this must happen before any splicing starts.
    const meanLen = Geo.edgeStats(poly).meanLen || 1;
    const precomputedMids = new Map();
    for (const { p: p0, q: q0 } of plan) {
      const facesOfP = poly.faces.filter(f => f.indexOf(p0) !== -1);
      const facesOfQ = poly.faces.filter(f => f.indexOf(q0) !== -1);
      const mid = poly.verts[p0].clone().add(poly.verts[q0]).multiplyScalar(0.5);
      const normal = new THREE.Vector3();
      for (const f of facesOfP) normal.add(faceNormal(poly.verts, f));
      for (const f of facesOfQ) normal.add(faceNormal(poly.verts, f));
      if (normal.lengthSq() > 1e-12) {
        normal.normalize();
        mid.addScaledVector(normal, meanLen * MERGE_SEED_FOLD);
      }
      precomputedMids.set(p0, mid);
    }

    snapshot(state);
    // Explicit shift-tracking: `live[i]` is where original index i
    // currently lives, updated after every individual merge in this batch.
    const live = Array.from({ length: poly.verts.length }, (_, i) => i);
    const resolve = vi => live[vi];
    let mergedCount = 0;
    for (const { p: p0, q: q0 } of plan) {
      const p = resolve(p0), q = resolve(q0);
      if (p === q) continue; // already unified by an earlier step in this same batch
      const r = mergeVertexPair(poly, p, q, precomputedMids.get(p0));
      if (!r.ok) continue; // shouldn't happen after the dry run, but stay safe
      remapSymmetryAfterMerge(state, q, p); // keep vertexFamily/byFamily consistent too (debugging/future use -- not needed for THIS function's own correctness anymore)
      const survivorPost = p > q ? p - 1 : p;
      for (let i = 0; i < live.length; i++) {
        if (live[i] === q) live[i] = survivorPost;
        else if (live[i] > q) live[i] -= 1;
      }
      mergedCount++;
    }
    if (mergedCount === 0) { state.history.pop(); return { ok: false, reason: 'no orbit copies of this merge were applicable' }; }

    Geo.relaxBuild(poly);
    const closed = checkClosedAndFinalize(state);
    return { ok: true, closed, count: mergedCount };
  }

  // Regular n-gon centered on axis direction `dir` (unit THREE.Vector3), at
  // distance `radius` from the origin, in the plane perpendicular to `dir`,
  // wound so its Newell normal points OUTWARD (+dir) -- this module's own
  // CCW-from-outside convention. `alignE1`, if given, forces vertex 0's
  // direction (instead of an arbitrary cross-product choice) -- needed
  // whenever the pole's stabilizer includes a mirror (e.g. pyritohedral
  // Th's coordinate axes): a pure-rotation stabilizer (chiral groups like
  // O) doesn't care about in-plane orientation at all, but a mirror's
  // fixed line is a SPECIFIC direction, and the polygon must have one of
  // its own n reflection lines exactly on it or the placement is only
  // approximately, not exactly, symmetric. `extraRot` (radians, optional)
  // spins the polygon an additional amount about `dir` AFTER the alignE1
  // basis is picked -- e.g. for a square on a mirror-constrained axis this
  // is how you pick "vertex on the mirror line" (extraRot=0) vs "edge
  // midpoint on the mirror line" (extraRot=pi/n) instead of only ever
  // getting the former; the caller's own setInvariantUnder check is what
  // actually decides whether a given extraRot keeps the placement exactly
  // symmetric, so this function doesn't need to reason about validity itself.
  function regularNgonOnAxis(dir, radius, n, edgeLen, alignE1, extraRot) {
    let e1;
    if (alignE1) {
      e1 = alignE1.clone().normalize();
    } else {
      const tmp = Math.abs(dir.x) < 0.9 ? new THREE.Vector3(1, 0, 0) : new THREE.Vector3(0, 1, 0);
      e1 = new THREE.Vector3().crossVectors(dir, tmp).normalize();
    }
    if (extraRot) e1.applyAxisAngle(dir, extraRot);
    const e2 = new THREE.Vector3().crossVectors(dir, e1);
    const center = dir.clone().multiplyScalar(radius);
    const R = edgeLen / (2 * Math.sin(Math.PI / n));
    const pts = [];
    for (let i = 0; i < n; i++) {
      const ang = 2 * Math.PI * i / n;
      pts.push(center.clone().addScaledVector(e1, R * Math.cos(ang)).addScaledVector(e2, R * Math.sin(ang)));
    }
    const n0 = faceNormal(pts, Array.from({ length: n }, (_, i) => i));
    if (n0.dot(dir) < 0) pts.reverse();
    return pts;
  }

  // True if applying transform matrix m to every point in `pts` maps the
  // SET back to itself (each image lands within tol of some original
  // point, allowing relabeling) -- the actual, direct test of "is this
  // placement really invariant under this stabilizer element," used as a
  // safety check rather than trusting the n%k divisibility rule alone
  // (which was hand-derived for pyritohedral's specific mirror geometry --
  // this check catches it directly if that reasoning is ever wrong for
  // some other group, instead of silently placing an inexact polygon).
  function setInvariantUnder(pts, m, tol) {
    tol = tol || 1e-6;
    const images = pts.map(p => {
      const r = Symmetry.matApply(m, [p.x, p.y, p.z]);
      return new THREE.Vector3(r[0], r[1], r[2]);
    });
    return images.every(im => pts.some(p => p.distanceTo(im) < tol));
  }

  // Place an n-gon centered on axisDir (one of a symmetry axis-pole list's
  // directions, k = that pole's rotational degree), replicated to every
  // OTHER pole in its orbit via the group's own coset representatives --
  // each copy is a genuine rigid transform of the first (a rotation, or a
  // rotation+reflection for an achiral group like pyritohedral Th), so the
  // whole placement is exactly symmetric from the start, not just
  // approximately. `rotationDeg` (optional, default 0) spins the polygon
  // about its own axis before replication -- on a chiral (mirror-free)
  // pole any value is valid; on a mirror-bearing pole (e.g. pyritohedral
  // Th's 2-fold coordinate axes) only 0 and 180/n are exactly symmetric,
  // giving the user a choice between the two otherwise-unreachable
  // orientations (for a square: "diamond"/vertex-on-mirror at 0 vs.
  // "square"/edge-on-mirror at 45) instead of only ever getting whichever
  // one regularNgonOnAxis's default basis happens to produce.
  function placeOnAxis(state, axisDir, k, n, radius, rotationDeg) {
    if (!state.symmetry) return { ok: false, reason: 'symmetry mode not enabled' };
    if (n % k !== 0) return { ok: false, reason: `an n-gon on a ${k}-fold axis needs n divisible by ${k}` };
    radius = radius || 2.2;
    const extraRot = rotationDeg ? (rotationDeg * Math.PI / 180) : 0;
    const dir = new THREE.Vector3(axisDir[0], axisDir[1], axisDir[2]).normalize();
    const dirArr = [dir.x, dir.y, dir.z];
    const elements = state.symmetry.elements;
    const stab = Symmetry.stabilizerIndices(elements, dirArr);

    // Provisional basis, just to hand mirrorAxisInPlane something to probe
    // with -- gets overridden below if a mirror is actually found.
    const tmp = Math.abs(dir.x) < 0.9 ? new THREE.Vector3(1, 0, 0) : new THREE.Vector3(0, 1, 0);
    const probeE1 = new THREE.Vector3().crossVectors(dir, tmp).normalize();
    const probeE2 = new THREE.Vector3().crossVectors(dir, probeE1);
    const mirrorDir = Symmetry.mirrorAxisInPlane(
      elements, stab, dirArr, [probeE1.x, probeE1.y, probeE1.z], [probeE2.x, probeE2.y, probeE2.z]
    );
    const alignE1 = mirrorDir ? new THREE.Vector3(mirrorDir[0], mirrorDir[1], mirrorDir[2]) : null;

    const refPts = regularNgonOnAxis(dir, radius, n, 1.0, alignE1, extraRot);

    // Direct verification (not just trusting n%k): every stabilizer
    // element must map this SPECIFIC placed polygon (including any
    // rotationDeg offset) back to itself. When the axis has no mirror in
    // its stabilizer (chiral case), ANY rotationDeg passes here -- the
    // n-gon's own n-fold symmetry means a pure-rotation stabilizer never
    // cares about in-plane phase. When a mirror IS present, only
    // rotationDeg values that are a multiple of (180/n) deg pass (there
    // are exactly 2 distinct valid orientations up to the polygon's own
    // symmetry -- e.g. for a square that's "vertex on the mirror line" vs
    // "edge midpoint on the mirror line").
    for (const idx of stab) {
      if (!setInvariantUnder(refPts, elements[idx], 1e-5)) {
        return { ok: false, reason: `this ${n}-gon${rotationDeg ? ` at rotation ${rotationDeg}deg` : ''} is not exactly invariant under its own ${k}-fold axis's full stabilizer -- this axis has a mirror in it, so only rotations that are a multiple of ${(180 / n).toFixed(3)}deg keep it exactly symmetric (try 0 or ${(180 / n).toFixed(3)})` };
      }
    }

    // NOTE: orbit size is elements.length / stab.length (the pole's ACTUAL
    // full stabilizer order), not elements.length / k -- k is only the
    // pole's ROTATIONAL degree (used for the n%k divisibility check
    // above), which can differ from the true stabilizer order whenever
    // mirrors are also present (e.g. pyritohedral Th's coordinate axes:
    // k=2 rotationally, but stabilizer order 4 once its 2 mirror planes
    // are counted) -- conflating the two here was a real bug, caught by
    // this same cross-check failing immediately rather than silently
    // producing the wrong orbit count.
    const reps = Symmetry.cosetReps(elements, dirArr);
    if (reps.length !== elements.length / stab.length) {
      return { ok: false, reason: `internal: expected ${elements.length / stab.length} orbit copies (stabilizer order ${stab.length}), got ${reps.length}` };
    }

    const poly = state.poly;

    // Before creating anything: does an open boundary loop of length n
    // ALREADY exist right where one of this orbit's copies wants to go?
    // Added 2026-08-17 per user report ("3 12-gons spawning that make the
    // shape a self-intersecting mess with open edges") -- placeOnAxis used
    // to ALWAYS create a brand-new n-gon at every orbit copy, with no idea
    // whether an existing ring of open edges was already sitting right
    // there waiting to be closed. A fresh regularNgonOnAxis template is at
    // a fixed idealized radius/edge-length, essentially never close enough
    // (in absolute position) to an already-relaxed, differently-scaled
    // existing ring for simple position-tolerance merging to catch it --
    // so instead of matching by COORDINATE, this matches by DIRECTION (an
    // existing n-loop's vertex centroid vs. this copy's own pole
    // direction) and, on a match, SEALS directly into that loop's EXISTING
    // vertices (exactly like sealRemainingFace/symmetricSeal do) rather
    // than creating new ones -- sidestepping the scale mismatch entirely.
    // Greedy best-cosine-first bipartite matching: a copy/loop pair can
    // only be used once, ties broken by whichever pairing is most
    // directionally confident.
    const boundaryLoops = decomposeBoundaryLoops(computeBoundary(poly)) || [];
    const nLoops = boundaryLoops.filter(cyc => cyc.length === n);
    const loopDir = cyc => {
      const c = new THREE.Vector3();
      for (const vi of cyc) c.add(poly.verts[vi]);
      return c.multiplyScalar(1 / cyc.length).normalize();
    };
    const loopForRep = new Array(reps.length).fill(-1);
    if (nLoops.length > 0) {
      const pairs = [];
      for (let li = 0; li < nLoops.length; li++) {
        const ld = loopDir(nLoops[li]);
        for (let ri = 0; ri < reps.length; ri++) {
          const rp = new THREE.Vector3(reps[ri].pos[0], reps[ri].pos[1], reps[ri].pos[2]).normalize();
          const cos = ld.dot(rp);
          if (cos > 0.5) pairs.push({ li, ri, cos }); // >0.5 => within 60deg, comfortably below any real orbit's pole spacing
        }
      }
      pairs.sort((a, b) => b.cos - a.cos);
      const usedLoop = new Set();
      for (const { li, ri } of pairs) {
        if (loopForRep[ri] !== -1 || usedLoop.has(li)) continue;
        loopForRep[ri] = li;
        usedLoop.add(li);
      }
    }

    // ALL-OR-NOTHING pre-check for every SEAL target, matching
    // sealRemainingFace's own gate -- reject before creating anything if
    // even one matched loop would go flat/hyperbolic.
    for (let ri = 0; ri < reps.length; ri++) {
      if (loopForRep[ri] === -1) continue;
      for (const vtx of nLoops[loopForRep[ri]]) {
        if (idealAngleSumAt(poly, vtx) + idealCornerDeg(n) >= 360 - IDEAL_DEG_EPS) {
          return { ok: false, reason: `an existing ${n}-edge open loop near one of this axis's orbit copies matches by direction, but sealing it would make a flat or hyperbolic vertex` };
        }
      }
    }

    snapshot(state);
    const familyIds = [];
    for (let i = 0; i < n; i++) familyIds.push(state.symmetry.nextFamily++);
    let sealedCount = 0, createdCount = 0;

    for (let ri = 0; ri < reps.length; ri++) {
      const rep = reps[ri];

      if (loopForRep[ri] !== -1) {
        // SEAL: reuse the matched loop's EXISTING vertices, no new
        // geometry -- same winding rule as sealRemainingFace (the
        // directed boundary walk a->b means the sealing face needs b->a).
        const sealFace = nLoops[loopForRep[ri]].slice().reverse();
        poly.faces.push(sealFace);
        sealedCount++;
        continue;
      }

      // CREATE: unchanged from before this feature.
      const m = state.symmetry.elements[rep.idx];
      const rotated = refPts.map(p => {
        const rp = Symmetry.matApply(m, [p.x, p.y, p.z]);
        return new THREE.Vector3(rp[0], rp[1], rp[2]);
      });
      // IMPROPER group elements (reflections, inversion, Sn rotations --
      // det=-1, relevant for e.g. pyritohedral Th, not just chiral groups
      // like O) flip handedness, so a face built by applying one to an
      // already-correctly-wound reference and keeping the SAME vertex
      // order would come out wound backwards. Check directly against the
      // actual outward direction (this specific copy's own rotated pole
      // position) rather than trusting det(m)'s sign -- robust for any
      // group, proper or improper, without needing to compute determinants
      // here at all.
      const rotatedNormal = faceNormal(rotated, Array.from({ length: n }, (_, i) => i));
      const outward = new THREE.Vector3(rep.pos[0], rep.pos[1], rep.pos[2]);
      const order = rotatedNormal.dot(outward) < 0
        ? Array.from({ length: n }, (_, i) => n - 1 - i)
        : Array.from({ length: n }, (_, i) => i);

      const face = [];
      for (const i of order) {
        const vi = poly.verts.length;
        poly.verts.push(rotated[i]);
        tagVertex(state, vi, familyIds[i], rep.idx);
        face.push(vi);
      }
      poly.faces.push(face);
      createdCount++;
    }

    Geo.relaxBuild(poly);

    // Post-hoc exact-symmetry safety net (this project's own established
    // validation methodology, see checkFullSymmetry's own comment): the
    // mixed seal/create batch above is logically sound but geometrically
    // nontrivial (loop matching by direction, not exact combinatorics), so
    // verify directly and revert the WHOLE call rather than trust it if
    // anything's off.
    if (checkFullSymmetry(poly, elements) > 0) {
      const prev = state.history.pop();
      state.poly.verts = prev.verts;
      state.poly.faces = prev.faces;
      return { ok: false, reason: 'internal: this mixed seal/create placement did not come out exactly symmetric (reverted) -- try sealing the matching loop manually first, or a different rotation' };
    }

    const closed = checkClosedAndFinalize(state);
    return { ok: true, placed: reps.length, sealed: sealedCount, created: createdCount, closed };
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
  // This gate ALWAYS uses n's true ideal corner angle, no exceptions -- a
  // former `deformTol` parameter here let the forced-close machinery
  // discount the angle used for THIS check while idealAngleSumAt (every
  // OTHER gate in this file) kept summing the true value, so a "forced"
  // attach could pass this check while permanently recording a vertex
  // whose real ideal angle sum was AT OR PAST 360deg -- removed 2026-08-17
  // (see closestForcedSize's own fix note) once closestForcedSize stopped
  // ever proposing a size that doesn't genuinely fit, which made the
  // discount pure dead weight here.
  function attachOne(state, a, b, n) {
    const poly = state.poly;
    if (state.closed) return { ok: false, reason: 'already closed' };

    const cornerDeg = idealCornerDeg(n);
    const sumA = idealAngleSumAt(poly, a) + cornerDeg;
    const sumB = idealAngleSumAt(poly, b) + cornerDeg;
    if (sumA >= 360 - IDEAL_DEG_EPS || sumB >= 360 - IDEAL_DEG_EPS) {
      return { ok: false, reason: 'would make a flat or hyperbolic vertex at the shared edge (idealized corner sum >= 360deg)' };
    }

    const owning = findOwningFace(poly, a, b);
    if (!owning) return { ok: false, reason: 'edge is not open' };
    const adjNormal = faceNormal(poly.verts, owning);

    // Place the new face COPLANAR with the one it's attached to (a real flat
    // paper-net join), not pre-folded to an arbitrary guessed dihedral angle.
    // A perfectly flat join is an unstable equilibrium for relaxBuild on its
    // own (zero gradient in the fold direction by symmetry -- a brand-new
    // regular n-gon already has ideal corner angles, so the angle force has
    // nothing to correct, and nothing else says which way to fold), so the
    // brand-new vertices get a small seed nudge along the parent's own
    // normal just to break that symmetry -- relaxBuild's convexity-gated
    // energy descent (edge equalization + angle-regularity, now weighted
    // more heavily -- see NONTRI_ANGLE) does the actual folding from there.
    // This is safe to do now in a way it wasn't before closure became a
    // manual, user-driven action (mergeEdges): there's no automatic
    // proximity-based "which vertices should coincide" guess anymore that a
    // messy fold could mislead.
    const P0 = poly.verts[b], P1 = poly.verts[a]; // new face traverses b->a first
    const pts = regularNgonFrom2Points(P0, P1, adjNormal, n);
    const edgeLen = P0.distanceTo(P1);
    const SEED_FOLD = 0.05; // fraction of edge length -- just enough to break flat symmetry

    const newFace = [b, a];
    for (let k = 2; k < n; k++) {
      newFace.push(poly.verts.length + (k - 2));
    }
    for (let k = 2; k < n; k++) {
      poly.verts.push(pts[k].clone().addScaledVector(adjNormal, edgeLen * SEED_FOLD));
    }
    poly.faces.push(newFace);
    return { ok: true, face: newFace };
  }

  // -------------------------------------------------------------------------------
  // Attach ONE new n-gon spanning a whole CHAIN of already-adjacent open
  // boundary edges [v0,v1],[v1,v2],...,[v_{k-1},vk] at once -- the combined
  // counterpart to attachOne's single-edge case, needed when two (or more)
  // orbit copies of a symmetric attach are mirror-adjacent (meet at a
  // shared vertex sitting exactly on a mirror plane) and must become ONE
  // face, not two independently-charged ones (see planSymmetricAttach's
  // 2026-08-30 fix note). `chain` is [v0,...,vk], k+1 EXISTING vertices in
  // face-side direction (same convention as attachOne's own a,b args); the
  // new face traverses the chain reversed (vk -> ... -> v0, matching
  // attachOne's own b->a-first convention) then continues through
  // n-(k+1) brand-new vertices back to vk. Seed placement for the new
  // vertices is only a rough starting guess (same as attachOne's own,
  // relying on the SAME relax/regularize pass to fold and equalize it
  // afterward) -- built from a plain 2-point regular n-gon anchored on the
  // chain's two ENDPOINTS only (the already-fixed interior chain vertices
  // aren't free to move anyway, so they don't need a seed).
  // -------------------------------------------------------------------------------
  function attachChain(state, chain, n) {
    const poly = state.poly;
    if (state.closed) return { ok: false, reason: 'already closed' };
    const k = chain.length - 1;
    const newCount = n - (k + 1);
    if (newCount < 0) return { ok: false, reason: `a ${n}-gon is too small to span this chain of edges` };

    for (let i = 0; i < k; i++) {
      if (!findOwningFace(poly, chain[i], chain[i + 1])) return { ok: false, reason: 'chain edge is not open' };
    }
    const cornerDeg = idealCornerDeg(n);
    for (const v of chain) {
      if (idealAngleSumAt(poly, v) + cornerDeg >= 360 - IDEAL_DEG_EPS) {
        return { ok: false, reason: 'would make a flat or hyperbolic vertex at a shared vertex of this chain (idealized corner sum >= 360deg)' };
      }
    }

    const owning = findOwningFace(poly, chain[0], chain[1]);
    const adjNormal = faceNormal(poly.verts, owning);
    const vk = chain[k], v0 = chain[0];
    const P0 = poly.verts[vk], P1 = poly.verts[v0];
    const edgeLen = P0.distanceTo(P1);
    const SEED_FOLD = 0.05;

    const newFace = chain.slice().reverse();
    for (let i = 0; i < newCount; i++) newFace.push(poly.verts.length + i);

    if (newCount > 0) {
      const pts = regularNgonFrom2Points(P0, P1, adjNormal, n);
      for (let i = 0; i < newCount; i++) {
        const seedPt = pts[Math.min(2 + i, pts.length - 1)];
        poly.verts.push(seedPt.clone().addScaledVector(adjNormal, edgeLen * SEED_FOLD));
      }
    }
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
    // DIAGNOSTIC 2026-08-22: tryWeldPass's proximity weld assumes relaxBuild
    // already folded the structure into a decent 3D approximation first --
    // when a caller disables Geo.relaxBuild (csp_127_search.lib.js does, for
    // pure-combinatorics speed), every new vertex stays at attachOne's
    // nearly-COPLANAR seed position (SEED_FOLD=0.05 nudge only), so
    // proximity welding is operating on an almost-flat paper net instead of
    // a real fold -- testing whether this silently corrupts/collapses CSP
    // search states via env-gated bypass, no effect unless the flag is set.
    // BUG FIX 2026-08-30: bare `process.env` throws ReferenceError in a
    // browser (no `process` global there) -- this line was silently killing
    // EVERY attach's settle() partway through, right after the first
    // relaxBuild pass and before the weld pass + second relax that actually
    // pull a shape toward convex/spherical. Caught live: every attach in
    // the interactive builder has been throwing an uncaught exception in
    // its onclick handler (visible via read_console_messages, invisible
    // otherwise since it doesn't crash the page) -- almost certainly the
    // real cause of belts closing into non-convex "slop" instead of
    // properly folding, not a fold-quality issue.
    if (typeof process !== 'undefined' && process.env && process.env.NMJ_DISABLE_WELD === '1') return;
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
  // `precomputedMid` (optional): use this exact THREE.Vector3 as the merged
  // position instead of recomputing mid+seed-nudge from poly's CURRENT
  // (possibly already-mutated) incident faces. Needed by symmetricMerge:
  // when a whole orbit's worth of merges is applied sequentially, computing
  // each copy's seed-nudge live means later copies see a mesh already
  // perturbed by earlier copies in the SAME batch (if they share incident
  // faces), which breaks the fold direction's exact group-symmetry even
  // though the merge topology itself stays correct -- confirmed by direct
  // test (2026-08-17): plan/apply indices were exactly right, but the
  // relaxed result still came out asymmetric (fail-sym=4) purely from this
  // order-dependent nudge. Precomputing every copy's nudge from the SAME
  // untouched pre-batch snapshot fixes it, since the group maps that
  // snapshot to itself exactly.
  function mergeVertexPair(poly, p, q, precomputedMid) {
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
    let mid;
    if (precomputedMid) {
      mid = precomputedMid.clone();
    } else {
      mid = poly.verts[p].clone().add(poly.verts[q]).multiplyScalar(0.5);
      // Same unstable-flat-equilibrium problem as a fresh attach (see attachOne's
      // own SEED_FOLD comment): the flat midpoint gives relaxBuild zero gradient
      // in the fold direction, so a merge needs its own seed nudge or the two
      // wings being joined just stay coplanar. Seed along the combined incident
      // faces' averaged outward normal, scaled by the shape's own mean edge
      // length (p and q's own distance apart is exactly the gap being closed,
      // not a meaningful length scale to nudge by).
      const normal = new THREE.Vector3();
      for (const f of facesOfP) normal.add(faceNormal(poly.verts, f));
      for (const f of facesOfQ) normal.add(faceNormal(poly.verts, f));
      if (normal.lengthSq() > 1e-12) {
        normal.normalize();
        const meanLen = Geo.edgeStats(poly).meanLen || 1;
        mid.addScaledVector(normal, meanLen * MERGE_SEED_FOLD);
      }
    }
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

  // Close the gap between two SEPARATE (no shared vertex) open edges with
  // a brand-new QUAD that uses both of them as opposite sides, plus 2
  // brand-new edges connecting their near ends -- no new vertices at all.
  // Per user request 2026-08-18: symmetricAttach's own auto-replication
  // means attaching a fresh n-gon to edge A ALSO tries to independently
  // attach one to edge A's own mirror-image edge B (since B is just
  // another member of A's orbit under a mirror-bearing group) -- but
  // sometimes the actual intent is the opposite: A and B are TWO SIDES OF
  // THE SAME missing face, meant to be bridged together, not each given
  // their own separate new polygon. This is that direct primitive.
  //
  // Winding: edgeA=[a1,a2] means a1->a2 is owned (a2->a1 open); edgeB=
  // [b1,b2] means b1->b2 owned (b2->b1 open). The new quad must supply
  // BOTH missing directions, so its own vertex list is [a2,a1,b2,b1]:
  // walking it gives a2->a1 (fills A's gap), a1->b2 (new), b2->b1 (fills
  // B's gap), b1->a2 (new, wraparound) -- the only ordering where neither
  // of the two "new" edges collides with an edge either boundary already
  // owns.
  function bridgeEdges(state, edgeA, edgeB) {
    if (state.closed) return { ok: false, reason: 'already closed' };
    const poly = state.poly;
    const [a1, a2] = edgeA, [b1, b2] = edgeB;
    if (a1 === a2 || b1 === b2) return { ok: false, reason: 'invalid edge' };
    const boundary = computeBoundary(poly);
    const isOpen = (x, y) => boundary.some(([p, q]) => p === x && q === y);
    if (!isOpen(a1, a2)) return { ok: false, reason: 'first edge is not open' };
    if (!isOpen(b1, b2)) return { ok: false, reason: 'second edge is not open' };
    const four = [a1, a2, b1, b2];
    if (new Set(four).size !== 4) {
      return { ok: false, reason: 'these two edges share a vertex -- bridging needs two fully separate edges (use merge, or a normal attach, for edges that already touch)' };
    }
    for (const vtx of four) {
      if (idealAngleSumAt(poly, vtx) + idealCornerDeg(4) >= 360 - IDEAL_DEG_EPS) {
        return { ok: false, reason: 'bridging these edges would make a flat or hyperbolic vertex' };
      }
    }
    snapshot(state);
    poly.faces.push([a2, a1, b2, b1]);
    Geo.relaxBuild(poly);
    const closed = checkClosedAndFinalize(state);
    return { ok: true, closed };
  }

  // Symmetric analog: replicates the bridge across every orbit copy of the
  // (edgeA, edgeB) PAIR together, found by exact position matching (same
  // technique as symmetricMerge). A single group element's image of all
  // four reference points determines that copy's own bridging quad
  // directly -- unlike symmetricMerge there's no index-shift bookkeeping
  // to worry about, since bridging never removes a vertex, only adds
  // faces (each copy's own four vertex indices stay valid for the whole
  // batch). Dedup key is ORDER-INSENSITIVE (sorted vertex set): two group
  // elements mapping to the same 4 vertices but a role-swapped
  // correspondence (A/B swapped) produce the SAME cyclic quad (confirmed:
  // [a2,a1,b2,b1] under a 2-step rotation IS [b2,b1,a2,a1]'s own would-be
  // face for the swapped case), not a genuine second face.
  function symmetricBridgeEdges(state, edgeA, edgeB) {
    if (!state.symmetry) return { ok: false, reason: 'symmetry mode not enabled' };
    const poly = state.poly;
    const elements = state.symmetry.elements;
    const [a1, a2] = edgeA, [b1, b2] = edgeB;
    if (a1 === a2 || b1 === b2) return { ok: false, reason: 'invalid edge' };
    const boundary = computeBoundary(poly);
    const isOpen = (x, y) => boundary.some(([p, q]) => p === x && q === y);
    if (!isOpen(a1, a2)) return { ok: false, reason: 'first edge is not open' };
    if (!isOpen(b1, b2)) return { ok: false, reason: 'second edge is not open' };

    const Pa1 = poly.verts[a1].clone(), Pa2 = poly.verts[a2].clone();
    const Pb1 = poly.verts[b1].clone(), Pb2 = poly.verts[b2].clone();

    const plan = [];
    const doneKeys = new Set();
    for (const m of elements) {
      const pa1 = findVertexAtImage(poly, m, Pa1), pa2 = findVertexAtImage(poly, m, Pa2);
      const pb1 = findVertexAtImage(poly, m, Pb1), pb2 = findVertexAtImage(poly, m, Pb2);
      if (pa1 === -1 || pa2 === -1 || pb1 === -1 || pb2 === -1) continue;
      const four = [pa1, pa2, pb1, pb2];
      if (new Set(four).size !== 4) continue;
      const key = four.slice().sort((x, y) => x - y).join('_');
      if (doneKeys.has(key)) continue;
      doneKeys.add(key);
      plan.push({ pa1, pa2, pb1, pb2 });
    }
    if (plan.length === 0) return { ok: false, reason: 'no orbit copies of this bridge were applicable' };

    for (const { pa1, pa2, pb1, pb2 } of plan) {
      for (const vtx of [pa1, pa2, pb1, pb2]) {
        if (idealAngleSumAt(poly, vtx) + idealCornerDeg(4) >= 360 - IDEAL_DEG_EPS) {
          return { ok: false, reason: 'bridging would make a flat or hyperbolic vertex, for at least one orbit copy (rejected before changing anything)' };
        }
      }
    }

    snapshot(state);
    for (const { pa1, pa2, pb1, pb2 } of plan) poly.faces.push([pa2, pa1, pb2, pb1]);
    Geo.relaxBuild(poly);
    if (checkFullSymmetry(poly, elements) > 0) {
      const prev = state.history.pop();
      state.poly.verts = prev.verts;
      state.poly.faces = prev.faces;
      return { ok: false, reason: 'internal: this bridge did not come out exactly symmetric (reverted)' };
    }
    const closed = checkClosedAndFinalize(state);
    return { ok: true, count: plan.length, closed };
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

  // Split a directed boundary-edge list into its separate closed loops.
  // Returns an array of vertex-cycles, or null if the boundary isn't a
  // clean set of loops (some vertex has more than one outgoing open edge,
  // or a walk doesn't close) -- shouldn't happen on a well-formed
  // construction, but stay safe rather than assume it.
  function decomposeBoundaryLoops(boundary) {
    const next = new Map();
    for (const [a, b] of boundary) {
      if (next.has(a)) return null;
      next.set(a, b);
    }
    const visited = new Set();
    const loops = [];
    for (const [start] of boundary) {
      if (visited.has(start)) continue;
      const cyc = [start];
      visited.add(start);
      let v = next.get(start);
      while (v !== undefined && v !== start && !visited.has(v)) {
        cyc.push(v);
        visited.add(v);
        v = next.get(v);
      }
      if (v !== start) return null;
      loops.push(cyc);
    }
    return loops;
  }

  // Symmetric analog of sealRemainingFace. Unlike symmetricAttach/Merge,
  // this needs NO group-transform bookkeeping at all: sealing only ever
  // uses vertices that already exist (no new geometry to position), so if
  // the construction has been kept symmetric up to this point, its
  // boundary naturally consists of several orbit-equivalent loops already
  // (e.g. 6 equivalent gaps around a symmetric partial shape) -- sealing
  // EVERY currently-open loop at once, instead of assuming there's exactly
  // one (the plain sealRemainingFace's own hard requirement), IS the
  // symmetric action. ALL-OR-NOTHING: every loop's own idealized-angle
  // gate must pass (checked against the untouched poly first) or nothing
  // is sealed.
  function symmetricSeal(state) {
    if (!state.symmetry) return { ok: false, reason: 'symmetry mode not enabled' };
    if (state.closed) return { ok: false, reason: 'already closed' };
    const poly = state.poly;
    const boundary = computeBoundary(poly);
    if (boundary.length < 3) return { ok: false, reason: 'no open boundary to seal' };
    const loops = decomposeBoundaryLoops(boundary);
    if (!loops) return { ok: false, reason: 'boundary is not a clean set of loops' };
    for (const cyc of loops) {
      const n = cyc.length;
      for (const vtx of cyc) {
        if (idealAngleSumAt(poly, vtx) + idealCornerDeg(n) >= 360 - IDEAL_DEG_EPS) {
          return { ok: false, reason: 'sealing at least one gap would make a flat or hyperbolic vertex (rejected before changing anything)' };
        }
      }
    }
    snapshot(state);
    for (const cyc of loops) poly.faces.push(cyc.slice().reverse());
    Geo.relaxBuild(poly);
    const closed = checkClosedAndFinalize(state);
    return { ok: true, closed, count: loops.length };
  }

  // Decide what a boundary vertex's remaining idealized-angle budget forces,
  // if anything:
  //   {type:'merge'}      -- not even a triangle fits: no new face can
  //                          EVER legally go here. The only way to complete
  //                          it is to identify its own two open
  //                          (incoming/outgoing) boundary edges with each
  //                          other directly (no new face) -- a real convex-
  //                          polytope vertex needs degree>=3, so it can't
  //                          just be "left open" either.
  //   {type:'attach',n}   -- exactly ONE face size fits in the remaining
  //                          budget at all: truly no choice.
  //   null                -- 2+ sizes fit: a real choice, left to the user,
  //                          no matter how "snug" the largest one looks.
  //
  // FIX (2026-08-17): this used to also allow a size whose ideal corner
  // OVERSHOOTS the remaining budget (picking whichever n was numerically
  // closest by absolute difference, even if that meant idealCornerDeg(n) >
  // remaining), on the theory that a slight excess is just "deformation."
  // That was a real bug, not a tuning choice: idealAngleSumAt (used by
  // EVERY other gate in this file -- sealRemainingFace, mergeVertexPair,
  // placeOnAxis's seal path, this same function on the next call, etc.)
  // always sums the face's TRUE ideal corner regardless of how it was
  // attached, so an "allowed" overshoot here permanently recorded a
  // vertex whose combinatorial ideal angle sum was AT OR PAST 360deg --
  // the exact flat/hyperbolic condition this whole gate exists to
  // prevent. Confirmed by direct calculation: 275deg already used + a
  // deform-permitted "square" (90deg, discounted to 81deg for the check
  // only) passed the old gate at 356deg, while the vertex's real
  // bookkeeping became 365deg from that point on -- silently poisoning
  // every later check at that vertex and (per live user report) letting
  // auto-place walk a symmetric construction into a stuck, non-spherical
  // shape with no valid cap size left. Only ever suggesting a size that
  // GENUINELY fits (with possibly-thin but always-real slack) fixes this
  // while keeping the same "don't leave an awkward sliver unresolved"
  // spirit that motivated the original feature.
  // FIX (2026-08-18): this used to ALSO force whenever the LARGEST fitting
  // size left less than FORCED_CLOSE_DEFORM_TOL of slack, even with many
  // OTHER sizes also fitting -- a real bug, not a tuning choice, per live
  // user report: "squares at the axes + triangles at the squares' edges"
  // (two ordinary actions) left a vertex where every size from 3 to 11
  // genuinely fit, and this picked 11 anyway just because it happened to
  // be snug relative to ITS OWN ideal corner -- then chained into forcing
  // an even bigger 13-gon on top of THAT, all with zero user say in it,
  // producing a visibly broken, sprawling non-shape. Having many other
  // valid sizes available IS a real choice, regardless of how the largest
  // one's own slack looks in isolation -- so this only ever forces when
  // literally nothing else fits.
  function closestForcedSize(poly, v) {
    const sum = idealAngleSumAt(poly, v);
    const remaining = 360 - sum;
    const fits = [];
    // 2026-08-22 FIX: was hardcoded to n<=16, matching the old UI input
    // caps -- but the real legal-vertex-figure vocabulary goes up to
    // n=41 (see legal_vertex_figures.js's ALL_FINITE_VERTICES). Capping
    // this scan at 16 meant that whenever the true/only fitting size was
    // 17-41, `fits` came back EMPTY (not "no size fits", just "no size
    // *checked* fits"), so this function wrongly reported {type:'merge'}
    // as the only option -- and findForcedMove/applyForcedMoves would
    // then silently self-close a vertex the user actually wanted to leave
    // open for a large polygon, right after (or racing) the user's own
    // manual large-polygon attach. Real, reported symptom: a duplicate
    // face ends up built from the same edge, and the vertex then reads as
    // "hyperbolic" (over budget) because both the user's real attach AND
    // the wrongly-forced merge/attach contributed angle at it.
    for (let n = 3; n <= 41; n++) {
      if (idealCornerDeg(n) < remaining - IDEAL_DEG_EPS) fits.push(n);
    }
    if (fits.length === 0) return { type: 'merge' };
    if (fits.length === 1) return { type: 'attach', n: fits[0] };
    return null;
  }

  // Scan the current boundary for one deterministic ("no real choice") next
  // move (see closestForcedSize for what "forced" means, including the
  // deformed-fit case). Returns null if no such forced move exists right
  // now (a genuine multi-way choice is left for the user). Checks self-
  // closes FIRST: if a vertex has no room left at all, neither of its two
  // open edges can ever accept a new face regardless of what the far
  // endpoint would otherwise allow, so that must resolve before any
  // attach-based classification of those edges means anything.
  function findForcedMove(state) {
    const poly = state.poly;
    const boundary = computeBoundary(poly);
    if (boundary.length === 0) return null;
    const incoming = new Map(), outgoing = new Map();
    for (const [a, b] of boundary) { outgoing.set(a, b); incoming.set(b, a); }

    const bverts = new Set(boundary.flat());
    for (const v of bverts) {
      if (closestForcedSize(poly, v)?.type === 'merge') {
        const x = incoming.get(v), y = outgoing.get(v);
        if (x !== undefined && y !== undefined) {
          return { type: 'merge', edgeA: [x, v], edgeB: [v, y] };
        }
      }
    }
    for (const [a, b] of boundary) {
      const fa = closestForcedSize(poly, a), fb = closestForcedSize(poly, b);
      if (fa?.type === 'merge' || fb?.type === 'merge') continue; // handled as a self-close above
      const na = fa?.type === 'attach' ? fa.n : null;
      const nb = fb?.type === 'attach' ? fb.n : null;
      if (na != null && nb != null && na !== nb) continue; // endpoints disagree -- not actually forced
      const n = na != null ? na : nb;
      if (n != null) return { type: 'attach', a, b, n };
    }
    return null;
  }

  // Repeatedly apply forced moves (see findForcedMove) until none remain,
  // the shape closes, or a safety guard is hit -- this is what produces the
  // "chain reaction" of merges/fills the user described: closing one gap
  // routinely creates or reveals another. Each step reuses the existing
  // public attachAndSettle/mergeEdges (own snapshot + settle + closure
  // check already handled there), so every forced step is individually
  // undo-able like any manual action. A move that unexpectedly fails its
  // OWN gate (shouldn't normally happen, but e.g. a forced self-close
  // whose two neighbor vertices combined would themselves go flat/
  // hyperbolic) is blacklisted for the rest of this call instead of
  // retried forever.
  function applyForcedMoves(state) {
    let count = 0;
    const skip = new Set();
    for (let guard = 0; guard < 500 && !state.closed; guard++) {
      const move = findForcedMove(state);
      if (!move) break;
      const moveKey = move.type === 'merge'
        ? 'm_' + edgeKey(move.edgeA[0], move.edgeA[1]) + '_' + edgeKey(move.edgeB[0], move.edgeB[1])
        : 'a_' + edgeKey(move.a, move.b);
      if (skip.has(moveKey)) break; // already failed once this call, and nothing else changed since
      const r = move.type === 'merge'
        ? mergeEdges(state, move.edgeA, move.edgeB)
        : attachAndSettle(state, move.a, move.b, move.n);
      if (!r.ok) { skip.add(moveKey); continue; }
      count++;
    }
    return { count, closed: state.closed };
  }

  // Symmetric analog of applyForcedMoves -- same forced-move DETECTION
  // (findForcedMove/closestForcedSize don't know or care about symmetry,
  // they just look at the current boundary and idealized angle sums, so
  // they're reused as-is), but APPLIED via symmetricMerge/symmetricAttach
  // instead of the plain versions, so a forced close in symmetry mode
  // replicates across the whole orbit like every other symmetric action
  // instead of only fixing the one copy that happened to be found first.
  function symmetricApplyForcedMoves(state) {
    if (!state.symmetry) return { ok: false, reason: 'symmetry mode not enabled' };
    let count = 0;
    const skip = new Set();
    for (let guard = 0; guard < 500 && !state.closed; guard++) {
      const move = findForcedMove(state);
      if (!move) break;
      const moveKey = move.type === 'merge'
        ? 'm_' + edgeKey(move.edgeA[0], move.edgeA[1]) + '_' + edgeKey(move.edgeB[0], move.edgeB[1])
        : 'a_' + edgeKey(move.a, move.b);
      if (skip.has(moveKey)) break;
      const r = move.type === 'merge'
        ? symmetricMerge(state, move.edgeA, move.edgeB)
        : symmetricAttach(state, move.a, move.b, move.n);
      if (!r.ok) { skip.add(moveKey); continue; }
      count++;
    }
    return { count, closed: state.closed };
  }

  function checkClosedAndFinalize(state) {
    const poly = state.poly;
    if (computeBoundary(poly).length > 0) return false;
    // computeBoundary()===0 only proves directed-edge parity (every (a,b)
    // has some reverse (b,a) somewhere) -- NOT that this is a genuine
    // closed 2-manifold sphere. A real topology check (every undirected
    // edge shared by exactly 2 faces, every vertex touching >=3 faces,
    // Euler V-E+F===2) is required too -- see Geo.isClosedManifold's own
    // comment for how this gap let non-manifold "closures" (degree-2
    // hinge vertices, or edges over/under-shared) through undetected.
    if (!Geo.isClosedManifold(poly)) return false;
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

  // Any vertex no longer referenced by ANY face (left behind by a face
  // deletion) is removed outright, remapping every remaining face's
  // indices downward to match -- same splice-and-decrement pattern
  // mergeVertexPair already uses for a single removed vertex, just applied
  // to a whole batch (highest index first, so earlier indices already
  // processed stay valid).
  function pruneOrphanVertices(poly) {
    const used = new Set();
    for (const f of poly.faces) for (const vi of f) used.add(vi);
    const orphans = [];
    for (let i = 0; i < poly.verts.length; i++) if (!used.has(i)) orphans.push(i);
    for (let k = orphans.length - 1; k >= 0; k--) {
      const vi = orphans[k];
      poly.verts.splice(vi, 1);
      for (const f of poly.faces) {
        for (let i = 0; i < f.length; i++) if (f[i] > vi) f[i]--;
      }
    }
    return orphans.length;
  }

  // Remove any ONE face, regardless of when it was placed (not just the
  // most recent undo-able action) -- per user request 2026-08-17, a way to
  // fix a specific mistake deep in a construction without discarding
  // everything built after it via repeated undo. Reopens the boundary
  // there (un-closes the shape if it was closed) rather than trying to
  // patch a hole shut automatically -- the user decides what to do with
  // the resulting gap, same "explicit, not automatic" philosophy as
  // sealRemainingFace.
  function deleteFace(state, faceIndex) {
    const poly = state.poly;
    if (faceIndex == null || !poly.faces[faceIndex]) return { ok: false, reason: 'no such face' };
    snapshot(state);
    poly.faces.splice(faceIndex, 1);
    pruneOrphanVertices(poly);
    state.closed = false;
    state.closedRatio = null;
    Geo.relaxBuild(poly);
    return { ok: true };
  }

  // Symmetric analog: deletes the WHOLE orbit of faces congruent to the
  // clicked one under the active group, found by the same exact-position-
  // image matching (findVertexAtImage's own technique, per-face instead of
  // per-vertex) already validated elsewhere in this project for
  // correspondence-finding across differently-reduced cosets -- not the
  // old family/g tags, which don't compose across different poles. Deletes
  // whatever it finds (no strict pre-computed orbit-size assertion): if the
  // construction has been kept exactly symmetric throughout (the only way
  // to reach this state via this tool's own symmetric actions), position
  // matching can't over- or under-select, so this stays correct without
  // needing to know the face's own stabilizer order in advance.
  function symmetricDeleteFace(state, faceIndex) {
    if (!state.symmetry) return { ok: false, reason: 'symmetry mode not enabled' };
    const poly = state.poly;
    const face = poly.faces[faceIndex];
    if (!face) return { ok: false, reason: 'no such face' };
    const elements = state.symmetry.elements;
    const refPts = face.map(vi => poly.verts[vi]);
    const toDelete = new Set();
    for (const m of elements) {
      const imgPts = refPts.map(p => {
        const r = Symmetry.matApply(m, [p.x, p.y, p.z]);
        return new THREE.Vector3(r[0], r[1], r[2]);
      });
      const match = poly.faces.findIndex(f2 => {
        if (f2.length !== imgPts.length) return false;
        const pts2 = f2.map(vi => poly.verts[vi]);
        return imgPts.every(ip => pts2.some(p2 => p2.distanceTo(ip) < 1e-4));
      });
      if (match !== -1) toDelete.add(match);
    }
    if (toDelete.size === 0) return { ok: false, reason: 'internal: no matching faces found for this orbit' };
    snapshot(state);
    for (const fi of Array.from(toDelete).sort((a, b) => b - a)) poly.faces.splice(fi, 1);
    pruneOrphanVertices(poly);
    state.closed = false;
    state.closedRatio = null;
    Geo.relaxBuild(poly);
    return { ok: true, count: toDelete.size };
  }

  // Split face `faceIndex` into two along the internal chord (vi, vj) --
  // both must already be corners of this SAME face, non-adjacent (a real
  // diagonal, not one of the face's own existing edges). No new vertices:
  // the two resulting faces just partition the original's own vertex
  // list, e.g. a hexagon [0,1,2,3,4,5] split at (0,3) becomes [0,1,2,3]
  // and [3,4,5,0], sharing the new (0,3)/(3,0) edge between them.
  // Deliberately does nothing physics-wise beyond the standard
  // Geo.relaxBuild call every other action already ends with -- the new
  // edge's dihedral fold target falls straight out of the EXISTING
  // combinatorics-only machinery (edgeDihedralTargets/
  // concyclicVertexFigure don't care how a face pair came to share an
  // edge), and each piece's own regularity comes from the EXISTING
  // rigidWeight per-face force, so "the pieces must become regular" is
  // already satisfied by code that predates this feature, not something
  // new to build.
  function splitFaceAt(face, vi, vj) {
    const i0 = face.indexOf(vi), j0 = face.indexOf(vj);
    if (i0 === -1 || j0 === -1 || vi === vj) return null;
    const [lo, hi] = i0 < j0 ? [i0, j0] : [j0, i0];
    const n = face.length;
    const p1 = hi - lo + 1, p2 = n - (hi - lo) + 1;
    if (p1 < 3 || p2 < 3) return null; // adjacent corners -- not a real diagonal
    const F1 = face.slice(lo, hi + 1);
    const F2 = face.slice(hi).concat(face.slice(0, lo + 1));
    return { F1, F2, p1, p2 };
  }

  function splitFace(state, faceIndex, vi, vj) {
    if (state.closed) return { ok: false, reason: 'already closed' };
    const poly = state.poly;
    const face = poly.faces[faceIndex];
    if (!face) return { ok: false, reason: 'no such face' };
    const split = splitFaceAt(face, vi, vj);
    if (!split) return { ok: false, reason: 'pick two non-adjacent corners of this face (a real diagonal, not an existing edge)' };
    const { F1, F2, p1, p2 } = split;
    const n = face.length;
    for (const vtx of [vi, vj]) {
      const newSum = idealAngleSumAt(poly, vtx) - idealCornerDeg(n) + idealCornerDeg(p1) + idealCornerDeg(p2);
      if (newSum >= 360 - IDEAL_DEG_EPS) {
        return { ok: false, reason: 'splitting here would make a flat or hyperbolic vertex' };
      }
    }
    snapshot(state);
    poly.faces[faceIndex] = F1;
    poly.faces.push(F2);
    Geo.relaxBuild(poly);
    const closed = checkClosedAndFinalize(state);
    return { ok: true, closed };
  }

  // Symmetric analog: splits the WHOLE orbit of faces congruent to the
  // clicked one, each at its own correspondingly-mapped diagonal, found by
  // the same exact-position-image matching symmetricDeleteFace already
  // uses (per-face) plus findVertexAtImage (per the two chosen corners).
  // ALL-OR-NOTHING: every copy's own angle gate is checked against the
  // untouched poly first. Never removes or splices any existing face
  // array entry (only overwrites faceIndex's own slot and pushes new
  // ones), so every faceIndex captured during planning stays valid
  // through to application, unlike the delete/merge batch functions.
  //
  // NOT every diagonal choice is achievable at full group symmetry, and
  // that's a real mathematical fact, not a bug to work around: a face
  // sitting on an n-fold axis has n rotationally-equivalent diagonal
  // orientations (for an even-sided face, n/2 distinct ones, each hit
  // twice), and picking ONE only stays exactly symmetric across the WHOLE
  // orbit if the axis's own rotation happens to map that diagonal back to
  // itself. A 2-fold axis's 180deg rotation always does (it swaps a
  // quad's diagonal's two ENDPOINTS but the diagonal itself, as a set, is
  // unchanged) -- but a 4-fold axis's 90deg rotation swaps a square's two
  // DIFFERENT diagonals, so splitting every square on a 4-fold axis "the
  // same way" is only achievable at the tetrahedral (order-12) subgroup,
  // never the full octahedral (order-24) group. This function detects
  // that the honest way (the post-hoc checkFullSymmetry check below,
  // exactly like placeOnAxis's own mixed seal/create batches use) rather
  // than trying to special-case every group/axis/face-size combination in
  // advance -- confirmed by direct test to correctly (a) succeed exactly
  // on a 2-fold-axis case and (b) cleanly reject (revert, no partial
  // damage) a 4-fold-axis case that is genuinely impossible at this
  // group's full symmetry.
  function symmetricSplitFace(state, faceIndex, vi, vj) {
    if (!state.symmetry) return { ok: false, reason: 'symmetry mode not enabled' };
    if (state.closed) return { ok: false, reason: 'already closed' };
    const poly = state.poly;
    const face = poly.faces[faceIndex];
    if (!face) return { ok: false, reason: 'no such face' };
    if (face.indexOf(vi) === -1 || face.indexOf(vj) === -1 || vi === vj) {
      return { ok: false, reason: 'both vertices must be distinct corners of this face' };
    }
    const elements = state.symmetry.elements;
    const refPts = face.map(idx => poly.verts[idx]);
    const viPos = poly.verts[vi].clone(), vjPos = poly.verts[vj].clone();

    const plan = [];
    const doneFaces = new Set();
    for (const m of elements) {
      const imgPts = refPts.map(p => {
        const r = Symmetry.matApply(m, [p.x, p.y, p.z]);
        return new THREE.Vector3(r[0], r[1], r[2]);
      });
      const matchIdx = poly.faces.findIndex(f2 => {
        if (f2.length !== imgPts.length) return false;
        const pts2 = f2.map(idx => poly.verts[idx]);
        return imgPts.every(ip => pts2.some(p2 => p2.distanceTo(ip) < 1e-4));
      });
      if (matchIdx === -1 || doneFaces.has(matchIdx)) continue;
      doneFaces.add(matchIdx);
      const viImg = findVertexAtImage(poly, m, viPos);
      const vjImg = findVertexAtImage(poly, m, vjPos);
      if (viImg === -1 || vjImg === -1) continue;
      plan.push({ faceIdx: matchIdx, vi: viImg, vj: vjImg });
    }
    if (plan.length === 0) return { ok: false, reason: 'internal: no matching faces found for this orbit' };

    const splits = [];
    for (const p of plan) {
      const f = poly.faces[p.faceIdx];
      const split = splitFaceAt(f, p.vi, p.vj);
      if (!split) return { ok: false, reason: 'pick two non-adjacent corners (a real diagonal) -- not valid for at least one orbit copy' };
      const n = f.length;
      for (const vtx of [p.vi, p.vj]) {
        const newSum = idealAngleSumAt(poly, vtx) - idealCornerDeg(n) + idealCornerDeg(split.p1) + idealCornerDeg(split.p2);
        if (newSum >= 360 - IDEAL_DEG_EPS) {
          return { ok: false, reason: 'splitting would make a flat or hyperbolic vertex, for at least one orbit copy (rejected before changing anything)' };
        }
      }
      splits.push({ faceIdx: p.faceIdx, ...split });
    }

    snapshot(state);
    for (const { faceIdx, F1, F2 } of splits) {
      poly.faces[faceIdx] = F1;
      poly.faces.push(F2);
    }
    Geo.relaxBuild(poly);
    if (checkFullSymmetry(poly, elements) > 0) {
      const prev = state.history.pop();
      state.poly.verts = prev.verts;
      state.poly.faces = prev.faces;
      return {
        ok: false,
        reason: 'this diagonal is not preserved by this axis\'s own symmetry (rejected, nothing changed) -- ' +
          'a face on an n-fold axis has n possible diagonal orientations, and picking just one only stays ' +
          'exactly symmetric across the WHOLE orbit if that axis\'s rotation maps the diagonal back to itself ' +
          '(true for a 2-fold axis, generally false for 4-fold+ -- e.g. splitting every square on a 4-fold axis ' +
          'the same way is only achievable at tetrahedral, not full octahedral, symmetry). Try a face on a ' +
          '2-fold axis instead, or a lower-symmetry group.',
      };
    }
    const closed = checkClosedAndFinalize(state);
    return { ok: true, count: splits.length, closed };
  }

  // Live (non-final) edge-ratio reading, for display while still open.
  function liveRatio(poly) {
    if (poly.faces.length === 0) return null;
    const { minLen, maxLen } = Geo.edgeStats(poly);
    if (!isFinite(minLen) || minLen <= 0) return null;
    return maxLen / minLen;
  }

  // Close every remaining open boundary loop with plain ear-clipped filler
  // triangles, using ONLY the existing vertices (no new ones), and return
  // a NEW poly (does not mutate the live build state) -- for exporting an
  // in-progress shape per user request 2026-08-22: "I can't save
  // non-closed shapes... exporting non-closed shapes would be great...
  // convex hull should be exported (with random bad triangles and other
  // non-regular polygons serving as fillers)". This is an ear-clipping
  // triangulation of each open boundary loop, not a literal 3D convex-hull
  // recomputation (which could relocate/replace the user's own real
  // faces) -- it leaves every real placed face exactly as built and only
  // fills the remaining gap(s), matching "nothing else matters" for the
  // filler shape itself. Works even with MULTIPLE disjoint open loops
  // (e.g. two separate unfinished poles).
  //
  // Ear-clipping needs a 2D projection: each loop's own Newell-method
  // normal (same formula used throughout this file for face normals)
  // defines a consistent "outward" direction for that loop by
  // construction, so projecting onto the plane perpendicular to it and
  // ear-clipping assuming CCW winding (no separate winding detection
  // needed) produces triangles already wound consistently with the rest
  // of the mesh -- same convention as sealRemainingFace's own "boundary
  // walk reversed" rule.
  function newellNormal(pts) {
    const n = new THREE.Vector3(0, 0, 0);
    const m = pts.length;
    for (let i = 0; i < m; i++) {
      const p = pts[i], q = pts[(i + 1) % m];
      n.x += (p.y - q.y) * (p.z + q.z);
      n.y += (p.z - q.z) * (p.x + q.x);
      n.z += (p.x - q.x) * (p.y + q.y);
    }
    return n.normalize();
  }
  function earClipLoop(vertIdx, poly, usedEdges, faceCount) {
    // vertIdx: array of vertex indices forming the loop in the correct
    // (already-reversed, outward-winding) order to use directly as the
    // filler triangles' own winding.
    const pts3 = vertIdx.map(i => poly.verts[i]);
    if (pts3.length < 3) return [];
    if (pts3.length === 3) return [vertIdx.slice()];
    const normal = newellNormal(pts3);
    const p0 = pts3[0];
    let u = pts3[1].clone().sub(p0);
    u.addScaledVector(normal, -u.dot(normal)).normalize(); // project into plane, normalize
    const v = new THREE.Vector3().crossVectors(normal, u);
    const pts2 = pts3.map(p => {
      const d = p.clone().sub(p0);
      return { x: d.dot(u), y: d.dot(v) };
    });
    function cross(o, a, b) { return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x); }
    function pointInTri(p, a, b, c) {
      const d1 = cross(a, b, p), d2 = cross(b, c, p), d3 = cross(c, a, p);
      const hasNeg = d1 < 0 || d2 < 0 || d3 < 0;
      const hasPos = d1 > 0 || d2 > 0 || d3 > 0;
      return !(hasNeg && hasPos); // inside or on edge
    }
    // Reject any candidate ear/fan triangle whose NEW closing edge
    // (next->prev, the one edge not already part of the current ring)
    // would duplicate a directed edge that already exists elsewhere in
    // the mesh -- a real bug found 2026-08-22: two vertices that were
    // originally split apart by an already-fully-shared internal edge
    // (e.g. the two ends of the seam between two real placed faces) can
    // still both land on the SAME open boundary loop (just non-adjacent
    // in it), and plain ear-clipping has no reason to avoid drawing a
    // diagonal directly between them -- which recreates that exact edge
    // a THIRD time (the real internal use plus this new one), an invalid
    // non-manifold mesh (confirmed: produced a directed-edge-used-twice
    // duplicate, Euler characteristic came out wrong, isClosedManifold
    // false). `usedEdges` is shared across every loop/triangle in one
    // closeForExport call so later triangles also avoid earlier ones'
    // new diagonals.
    function edgeFree(aIdx, bIdx) { return !usedEdges.has(aIdx + '_' + bIdx) && !usedEdges.has(bIdx + '_' + aIdx); }
    function commit(aIdx, bIdx, cIdx) {
      usedEdges.add(aIdx + '_' + bIdx); usedEdges.add(bIdx + '_' + cIdx); usedEdges.add(cIdx + '_' + aIdx);
      faceCount.set(aIdx, (faceCount.get(aIdx) || 0) + 1);
      faceCount.set(bIdx, (faceCount.get(bIdx) || 0) + 1);
      faceCount.set(cIdx, (faceCount.get(cIdx) || 0) + 1);
    }
    let ring = vertIdx.map((idx, k) => ({ idx, p: pts2[k] }));
    const tris = [];
    let guard = 0;
    // BUG FIX 2026-08-23: every mesh vertex needs >=3 total incident faces
    // to be a valid manifold vertex (Geo.isClosedManifold checks this) --
    // but plain ear-clipping can clip off a vertex as a lone "ear" (1
    // triangle) even when that vertex started with only 1 REAL face,
    // leaving it stuck at 2 total. Found via a real snapshot export that
    // passed the open-edge check (0 open edges) but failed
    // isClosedManifold. Fix: on each pass, prefer ears whose tip is
    // ALREADY safe (>=2 total faces counting this new one) over ears
    // whose tip would be left at exactly 2 -- a "needy" vertex (currently
    // at 1) then tends to survive into a LATER ear where it's the prev/
    // next of some other clip too, picking up a 2nd triangle before it's
    // finally clipped itself. Falls back to accepting a needy ear anyway
    // once no safe one remains, so this never gets stuck.
    while (ring.length > 3 && guard++ < 5000) {
      let clipped = false;
      for (const requireSafe of [true, false]) {
        for (let i = 0; i < ring.length; i++) {
          const prev = ring[(i - 1 + ring.length) % ring.length];
          const cur = ring[i];
          const next = ring[(i + 1) % ring.length];
          if (cross(prev.p, cur.p, next.p) <= 1e-12) continue; // reflex or degenerate, not a valid ear
          if (!edgeFree(next.idx, prev.idx)) continue; // would recreate an edge that already exists elsewhere
          if (requireSafe && (faceCount.get(cur.idx) || 0) + 1 < 3) continue; // this ear would strand cur at <3 faces -- try a different one first
          let anyInside = false;
          for (const other of ring) {
            if (other === prev || other === cur || other === next) continue;
            if (pointInTri(other.p, prev.p, cur.p, next.p)) { anyInside = true; break; }
          }
          if (anyInside) continue;
          tris.push([prev.idx, cur.idx, next.idx]);
          commit(prev.idx, cur.idx, next.idx);
          ring.splice(i, 1);
          clipped = true;
          break;
        }
        if (clipped) break;
      }
      if (!clipped) break; // degenerate/near-planar loop with no valid ear found -- fall back below
    }
    if (ring.length === 3) {
      tris.push([ring[0].idx, ring[1].idx, ring[2].idx]);
      commit(ring[0].idx, ring[1].idx, ring[2].idx);
    } else if (ring.length > 3) {
      // fallback for a loop ear-clipping couldn't fully resolve (e.g. a
      // truly non-planar/self-crossing-when-projected boundary, or every
      // remaining ear's diagonal collides with an existing edge) -- fan
      // triangulation from whichever remaining vertex actually produces
      // edge-free diagonals to every other remaining vertex, trying each
      // apex in turn. Still uses only existing vertices, still closes the
      // mesh, even if not as clean-looking as a real ear-clip result.
      let apex = null;
      for (const cand of ring) {
        let ok = true;
        for (const other of ring) {
          if (other === cand) continue;
          if (!edgeFree(cand.idx, other.idx)) { ok = false; break; }
        }
        if (ok) { apex = cand; break; }
      }
      if (apex) {
        const rest = ring.filter(r => r !== apex);
        for (let i = 0; i < rest.length - 1; i++) {
          tris.push([apex.idx, rest[i].idx, rest[i + 1].idx]);
          commit(apex.idx, rest[i].idx, rest[i + 1].idx);
        }
      } else {
        // Genuinely no edge-free apex exists (rare, pathological input) --
        // emit nothing rather than a silently-broken/non-manifold mesh;
        // closeForExport's caller will still see this loop's boundary
        // edges unresolved.
        console.error('earClipLoop: could not find any valid closing triangulation for a', ring.length, 'vertex loop without duplicating an existing edge');
      }
    }
    return tris;
  }
  function closeForExport(poly) {
    const newPoly = { verts: poly.verts.map(v => v.clone()), faces: poly.faces.map(f => f.slice()) };
    const boundary = computeBoundary(newPoly);
    if (boundary.length === 0) return { poly: newPoly, fillerFaces: 0 };
    const nextMap = new Map();
    for (const [a, b] of boundary) nextMap.set(a, b);
    const usedEdges = new Set();
    const faceCount = new Map(); // vertex idx -> total incident faces so far (real + filler)
    for (const f of newPoly.faces) {
      for (let i = 0; i < f.length; i++) {
        usedEdges.add(f[i] + '_' + f[(i + 1) % f.length]);
        faceCount.set(f[i], (faceCount.get(f[i]) || 0) + 1);
      }
    }
    const visited = new Set();
    let fillerFaces = 0;
    for (const [start] of boundary) {
      if (visited.has(start)) continue;
      const cyc = [start];
      visited.add(start);
      let v = nextMap.get(start);
      while (v !== undefined && v !== start) { cyc.push(v); visited.add(v); v = nextMap.get(v); }
      if (v !== start) continue; // malformed/open chain, shouldn't happen for a real boundary -- skip rather than crash
      const rev = cyc.slice().reverse(); // winding convention: new faces are the boundary walk reversed
      const tris = earClipLoop(rev, newPoly, usedEdges, faceCount);
      for (const t of tris) newPoly.faces.push(t);
      fillerFaces += tris.length;
    }
    return { poly: newPoly, fillerFaces };
  }

  // OFF (Object File Format) text for the current poly -- same format used
  // throughout the near-miss project's own Python pipeline
  // (nearmiss/scripts/sesquitruncate.py's parse_off etc.), so an exported
  // shape drops directly into that toolchain. Works on an open (unclosed)
  // shape too, in case exporting a work-in-progress is useful.
  function toOFF(poly) {
    const seen = new Set();
    for (const f of poly.faces) {
      const k = f.length;
      for (let i = 0; i < k; i++) {
        const a = f[i], b = f[(i + 1) % k];
        seen.add(edgeKey(a, b));
      }
    }
    const lines = ['OFF', `${poly.verts.length} ${poly.faces.length} ${seen.size}`];
    for (const v of poly.verts) lines.push(`${v.x} ${v.y} ${v.z}`);
    for (const f of poly.faces) lines.push(`${f.length} ${f.join(' ')}`);
    return lines.join('\n') + '\n';
  }

  // MANUAL, user-triggered fold push -- a stronger, longer burst of the
  // SAME pressure+rigid+dihedral forces relaxBuild now runs by default
  // (v5, 2026-08-17), for a patch that's still stubbornly flat after
  // ordinary construction. Fully protected by relax()'s own per-step
  // convexity gate and strict-energy-decrease acceptance test.
  // BUGFIX #1 (2026-08-17): this had its own separate, hardcoded Geo.relax()
  // call that never got dihedralWeight added when relaxBuild did -- caught
  // live, watching the tool over the Chrome extension.
  // BUGFIX #2 (2026-08-17, same session): combining rigidWeight and
  // dihedralWeight in ONE relax() call is itself invalid (see relaxBuild's
  // own v5 comment for the full diagnosis -- naive per-vertex averaging of
  // the two forces is not a real descent direction of their summed energy
  // at every point during folding, confirmed by direct test). Alternates
  // full passes instead, matching relaxBuild's own fix.
  function boostFold(state, opts) {
    if (state.closed) return { ok: false, reason: 'already closed' };
    if (state.poly.faces.length === 0) return { ok: false, reason: 'no floor yet' };
    opts = opts || {};
    snapshot(state);
    const poly = state.poly;
    for (let round = 0; round < 4; round++) {
      Geo.relax(poly, {
        pressureWeight: opts.pressureWeight || 0.15, rigidWeight: opts.rigidWeight || 1,
        enforceConvexity: true, maxIter: opts.maxIter || 100, damping: 0.35,
      });
      Geo.relax(poly, {
        dihedralWeight: opts.dihedralWeight || 0.6,
        enforceConvexity: true, maxIter: opts.maxIter || 100, damping: 0.35,
      });
    }
    return { ok: true };
  }

  // Direct manual vertex placement -- puts the one genuinely hard-to-
  // automate decision (how much to fold, and which direction) in the
  // user's own hands instead of asking a weak local optimizer to guess it
  // (per user request 2026-08-15, after four different automatic-force
  // approaches all failed to produce real dihedral folding -- see
  // relaxBuild's own comments for that history). No relax runs during or
  // automatically after a drag -- the vertex goes exactly where dropped,
  // full stop, so nothing fights the user's placement. beginVertexDrag
  // snapshots ONCE per drag gesture (not per mousemove) so a whole drag
  // undoes in one step.
  function beginVertexDrag(state) {
    if (state.closed) return { ok: false, reason: 'already closed' };
    snapshot(state);
    return { ok: true };
  }
  function setVertexPosition(state, vi, pos) {
    if (state.closed) return { ok: false, reason: 'already closed' };
    const v = state.poly.verts[vi];
    if (!v) return { ok: false, reason: 'no such vertex' };
    v.copy(pos);
    return { ok: true };
  }

  global.Builder = {
    createState, createFloor, computeBoundary, attachAndSettle, surroundFace,
    mergeEdges, sealRemainingFace, undo, reset, liveRatio, idealAngleSumAt, idealCornerDeg,
    boostFold, beginVertexDrag, setVertexPosition, applyForcedMoves, toOFF, closeForExport,
    enableSymmetry, disableSymmetry, placeOnAxis, symmetricAttach, symmetricMerge, symmetricSurroundFace, symmetricSeal,
    symmetricApplyForcedMoves, findForcedMove, deleteFace, symmetricDeleteFace, checkFullSymmetry,
    splitFace, symmetricSplitFace, bridgeEdges, symmetricBridgeEdges,
  };
})(window);
