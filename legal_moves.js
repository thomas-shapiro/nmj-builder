// legal_moves.js -- computes which face sizes are actually legal to place
// next, so the UI can stop offering choices that can never lead to an
// admissible shape. Reuses the SAME trusted primitives the automated CSP
// search already validated (scripts/vertex_cycle_walk.js's
// facesAroundVertex + scripts/legal_vertex_figures.js's isExtensiblePartial
// / isLegalFiniteVertex), loaded here via their dual CommonJS/browser
// exports (window.VertexCycleWalk / window.LegalVertexFigures) -- same
// source both places, no risk of the interactive builder and the search
// engine silently drifting onto different legality rules.
//
// PALETTE caps candidate face sizes at 3..12: the near-miss project's own
// proven result (every admissible hit's faces are <=12, independently
// checked against the full 47-file known-hit census) -- there's never a
// reason to offer a choice already proven to lead nowhere. Infinite-family
// vertex types (3.3.n, 3.4.n, 3.5.n, 3.6.n, 4.4.n degree-3; 3.3.3.n
// degree-4) need no separate ban here: legal_vertex_figures.js's own
// DEGREE3_FINITE/DEGREE4_FINITE tables already exclude every one of them
// (verified directly, 2026-08-29 session), so isExtensiblePartial already
// rejects them as a side effect of reusing that exact table.
'use strict';
(function () {
  const { facesAroundVertex } = window.VertexCycleWalk;
  const { isExtensiblePartial } = window.LegalVertexFigures;

  const PALETTE_MIN = 3;
  const PALETTE_MAX = 12;
  const FULL_PALETTE = [];
  for (let n = PALETTE_MIN; n <= PALETTE_MAX; n++) FULL_PALETTE.push(n);

  // Same logic as csp_127_search.lib.js's attachPreFilterSizes/
  // attachPreFilterOk (attaching a new face of size n to open boundary edge
  // (a,b) prepends n to a's current arc and appends it to b's) -- that
  // exact prediction was validated there against 19,000+ real attach
  // candidates with 0 mismatches against the ground-truth validateAll gate.
  // Copied rather than shared via require() because this file runs in the
  // browser with no module loader; kept logically identical to avoid drift.
  function attachOptionsForEdge(poly, a, b) {
    const sizesA = facesAroundVertex(poly, a).sizes;
    const sizesB = facesAroundVertex(poly, b).sizes;
    const out = [];
    for (const n of FULL_PALETTE) {
      if (isExtensiblePartial([n, ...sizesA]) && isExtensiblePartial([...sizesB, n])) out.push(n);
    }
    return out;
  }

  // NOTE: surroundFace (builder.js) is really a BATCH of plain attachOne
  // calls, one per open edge of the target face -- adjacent selected edges
  // share a corner vertex, so a correct legal-options check would need the
  // same cumulative pending-arc accounting surroundFace's own idealAngleSum
  // pre-check already does, generalized to exact arc-legality instead of
  // angle-sum. Not implemented here yet (2026-08-30) -- scoped out to keep
  // this change limited to what's been verified correct: surroundN keeps
  // its free-form input for now, just capped at PALETTE_MAX like everywhere
  // else, rather than shipping an unverified multi-edge legality check.

  window.LegalMoves = { PALETTE_MIN, PALETTE_MAX, FULL_PALETTE, attachOptionsForEdge };
})();
