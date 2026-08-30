// Correct cyclic-order-around-a-vertex walker, needed because the 127-
// legal-vertex table (legal_vertex_figures.js) requires TRUE cyclic order
// at degree 4 (a.b.c.d != a.c.b.d in general). poly.faces are consistently
// CCW-from-outside cycles, so the face sharing directed edge (v -> prev)
// with a given face's own (prev -> v) edge is the next face walking
// around v in a fixed rotational direction.
'use strict';

function facesAroundVertex(poly, v) {
  const touching = poly.faces.filter(f => f.indexOf(v) !== -1);
  if (touching.length === 0) return { sizes: [], closed: false };
  const dirEdgeToFace = new Map();
  for (const f of poly.faces) {
    for (let i = 0; i < f.length; i++) {
      const a = f[i], b = f[(i + 1) % f.length];
      dirEdgeToFace.set(a + '_' + b, f);
    }
  }
  const order = [];
  let curFace = touching[0];
  const startFace = curFace;
  for (let guard = 0; guard < touching.length; guard++) {
    order.push(curFace.length);
    const i = curFace.indexOf(v);
    const prev = curFace[(i - 1 + curFace.length) % curFace.length];
    const nextFace = dirEdgeToFace.get(v + '_' + prev);
    if (!nextFace) {
      // Open boundary hit walking this direction -- BUT there may be more
      // faces at v on the OTHER side of the starting face that this
      // one-directional walk never visited (a real bug: `touching[0]` is
      // an arbitrary array-order pick, not necessarily a fan endpoint).
      // Walk the opposite direction from startFace (via the `next`-side
      // edge instead of the `prev`-side edge) and prepend whatever that
      // finds, until it too hits an open boundary.
      const backward = [];
      let bFace = startFace;
      for (let bguard = 0; bguard < touching.length; bguard++) {
        const bi = bFace.indexOf(v);
        const next = bFace[(bi + 1) % bFace.length];
        const otherFace = dirEdgeToFace.get(next + '_' + v);
        if (!otherFace) break; // open boundary this direction too -- true fan end
        backward.unshift(otherFace.length);
        bFace = otherFace;
      }
      return { sizes: backward.concat(order), closed: false };
    }
    if (nextFace === startFace) return { sizes: order, closed: true }; // walked all the way around
    curFace = nextFace;
  }
  return { sizes: order, closed: touching.length === order.length };
}

// Dual CommonJS/browser export (2026-08-30, additive only, no logic
// changed) -- csp_127_search.lib.js requires() this as a Node module;
// the interactive builder (index.html <script> tags, no bundler) needs the
// exact same trusted walker as a plain global instead, for the new
// choice-limiting UI feature. Same source, both contexts, no drift risk.
if (typeof module !== 'undefined' && module.exports) module.exports = { facesAroundVertex };
if (typeof window !== 'undefined') window.VertexCycleWalk = { facesAroundVertex };
