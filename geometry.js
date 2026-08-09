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
  function checkConvexGlobal(poly, eps) {
    eps = eps || 1e-6;
    function testOrientation(sign) {
      const verts = poly.verts, faces = poly.faces;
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
          if (d > eps) return false;
        }
      }
      return true;
    }
    return testOrientation(1) || testOrientation(-1);
  }

  // Root-mean-square distance of every vertex from the centroid.
  function rmsRadius(verts) {
    let sumSq = 0;
    for (const v of verts) sumSq += v.lengthSq();
    return Math.sqrt(sumSq / verts.length);
  }

  function applyDisplacements(baseVerts, faces, disp, damping, targetScale) {
    const nv = baseVerts.length;
    const candidate = new Array(nv);
    for (let i = 0; i < nv; i++) {
      candidate[i] = disp[i] ? baseVerts[i].clone().addScaledVector(disp[i], damping) : baseVerts[i].clone();
    }
    const out = planarizeStep({ verts: candidate, faces });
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

  function computeEnergy(poly, edgeWeight, areaWeight, angleWeightFn, attractPairs, attractWeight) {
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
    // Attraction between vertex pairs that "want" to become the same point (used
    // by the incremental builder to fold open boundary vertices toward each
    // other -- without this, hinged-but-unconnected flaps have no force pulling
    // them together at all, and settle into a stable open shape instead of
    // closing). Plain squared-distance spring, scaled the same relative way as
    // the edge-length term above.
    if (attractPairs && attractWeight > 0) {
      const { meanLen } = edgeStats(poly);
      if (meanLen > 1e-12) {
        for (const [i, j] of attractPairs) {
          const r = poly.verts[i].distanceTo(poly.verts[j]) / meanLen;
          E += attractWeight * r * r;
        }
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
    const enforceConvexity = !!opts.enforceConvexity;
    const maxIter = opts.maxIter || 400;
    const tol = opts.tol || 1e-6;
    const damping = opts.damping || 0.3;
    const attractPairs = opts.attractPairs || null;
    const attractWeight = opts.attractWeight || 0;

    const verts = poly.verts, faces = poly.faces;
    const nv = verts.length;
    const targetScale = rmsRadius(verts) || 1;
    let residual = Infinity;
    let energy = computeEnergy(poly, edgeWeight, areaWeight, angleWeightFn, attractPairs, attractWeight);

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
          accum[f[i]].addScaledVector(outward, diff * avgAdj * 0.5 * w);
          cnt[f[i]]++;
        }
      }

      if (attractPairs && attractWeight > 0) {
        for (const [i, j] of attractPairs) {
          const d = new THREE.Vector3().subVectors(verts[j], verts[i]);
          accum[i].addScaledVector(d, 0.5 * attractWeight); cnt[i]++;
          accum[j].addScaledVector(d, -0.5 * attractWeight); cnt[j]++;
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
        // Local (adjacent-face-pairs-only) check here, not the stricter global
        // one -- checkConvexGlobal is right for deciding whether a FINISHED
        // shape is genuinely valid (see checkClosedAndFinalize), but using it
        // inside this per-iteration backtracking loop made relax() stall
        // immediately from any rough starting point: a step that's still making
        // real local progress can violate some distant, not-yet-settled face's
        // supporting-plane property, so EVERY candidate at EVERY damping level
        // gets rejected and the loop gives up on iteration 1 (confirmed by
        // direct test -- a post-merge tetrahedron never moved from its rough
        // starting position at all).
        const convexOk = !enforceConvexity || checkConvex(candPoly);
        const candEnergy = computeEnergy(candPoly, edgeWeight, areaWeight, angleWeightFn, attractPairs, attractWeight);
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
  const NONTRI_ANGLE = k => (k <= 3 ? 0 : 1);

  // The relax preset used throughout the builder: edges want to equalize, and
  // faces (other than triangles) want their interior angles at the regular-polygon
  // value, both gated by convexity. This is what makes the live "auto-fold" during
  // construction converge to something reasonable to look at, not just anything
  // combinatorially valid.
  function relaxBuild(poly, attractPairs) {
    const hasAttract = attractPairs && attractPairs.length > 0;
    return relax(poly, {
      edgeWeight: 1, angleWeight: NONTRI_ANGLE, enforceConvexity: true,
      maxIter: hasAttract ? 600 : 250, damping: 0.35,
      attractPairs, attractWeight: hasAttract ? 1.5 : 0,
    });
  }

  global.Geo = {
    planarizeStep, canonicalize, edgeStats, faceAreaStats, faceInteriorAngles,
    checkConvex, checkConvexGlobal, rmsRadius, relax, relaxBuild, computeEnergy,
  };
})(window);
