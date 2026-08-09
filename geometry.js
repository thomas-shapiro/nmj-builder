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
      const normal = new THREE.Vector3();
      for (let i = 0; i < f.length; i++) {
        const p1 = verts[f[i]], p2 = verts[f[(i + 1) % f.length]];
        normal.x += (p1.y - p2.y) * (p1.z + p2.z);
        normal.y += (p1.z - p2.z) * (p1.x + p2.x);
        normal.z += (p1.x - p2.x) * (p1.y + p2.y);
      }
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
  // Worst (largest) signed penetration of any vertex through any face's own
  // plane, for one assumed global winding sign -- 0 or negative means fully
  // convex under that orientation, positive is how far the worst offender
  // pokes through. The continuous counterpart of checkConvexGlobal's
  // pass/fail test, used to compare "did this get better or worse" rather
  // than just "is it perfect yet" (see canonicalizeStep below).
  function convexViolation(poly, sign) {
    const verts = poly.verts, faces = poly.faces;
    let worst = -Infinity;
    for (const f of faces) {
      const normal = new THREE.Vector3();
      for (let i = 0; i < f.length; i++) {
        const p1 = verts[f[i]], p2 = verts[f[(i + 1) % f.length]];
        normal.x += (p1.y - p2.y) * (p1.z + p2.z);
        normal.y += (p1.z - p2.z) * (p1.x + p2.x);
        normal.z += (p1.x - p2.x) * (p1.y + p2.y);
      }
      if (normal.lengthSq() < 1e-20) continue;
      normal.multiplyScalar(sign / normal.length());
      const p0 = verts[f[0]];
      const faceSet = new Set(f);
      for (let vi = 0; vi < verts.length; vi++) {
        if (faceSet.has(vi)) continue;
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
  function canonicalizeStep(poly, iterations, tol) {
    const before = poly.verts.map(v => v.clone());
    const beforeViolation = convexViolationScore(poly);
    canonicalize(poly, iterations || 1000, tol || 1e-9);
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

  function computeEnergy(poly, edgeWeight, areaWeight, angleWeightFn, sphereWeight) {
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
      const verts = poly.verts;
      const centroid = new THREE.Vector3();
      for (const v of verts) centroid.add(v);
      centroid.multiplyScalar(1 / verts.length);
      const radii = verts.map(v => v.distanceTo(centroid));
      const meanR = radii.reduce((a, b) => a + b, 0) / radii.length;
      if (meanR > 1e-12) {
        for (const r of radii) { const d = (r - meanR) / meanR; E += sphereWeight * d * d; }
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
    const enforceConvexity = !!opts.enforceConvexity;
    const maxIter = opts.maxIter || 400;
    const tol = opts.tol || 1e-6;
    const damping = opts.damping || 0.3;

    const verts = poly.verts, faces = poly.faces;
    const nv = verts.length;
    const targetScale = rmsRadius(verts) || 1;
    let residual = Infinity;
    let energy = computeEnergy(poly, edgeWeight, areaWeight, angleWeightFn, sphereWeight);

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
        const centroid = new THREE.Vector3();
        for (let i = 0; i < nv; i++) centroid.add(verts[i]);
        centroid.multiplyScalar(1 / nv);
        const radial = new Array(nv);
        let meanR = 0;
        for (let i = 0; i < nv; i++) {
          radial[i] = new THREE.Vector3().subVectors(verts[i], centroid);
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
        const convexOk = !enforceConvexity || checkConvexGlobal(candPoly);
        const candEnergy = computeEnergy(candPoly, edgeWeight, areaWeight, angleWeightFn, sphereWeight);
        if (convexOk && candEnergy < energy - 1e-12) { accepted = candidate; acceptedEnergy = candEnergy; break; }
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
    return relax(poly, {
      edgeWeight: 1, angleWeight: NONTRI_ANGLE, sphereWeight: 1,
      enforceConvexity: true, maxIter: 250, damping: 0.35,
    });
  }

  global.Geo = {
    planarizeStep, canonicalize, canonicalizeStep, edgeStats, faceAreaStats,
    faceInteriorAngles, checkConvex, checkConvexGlobal, convexViolationScore,
    rmsRadius, relax, relaxBuild, computeEnergy,
  };
})(window);
