// JS port of nearmiss/scripts/legal_vertex_figures.py -- see that file's
// docstring for the underlying math (independently re-derived from the
// spherical angle-sum convexity condition sum(1/n_i) > (d-2)/2, NOT just
// trusted from the screenshot-sourced narrative flagged as fabricated in
// feedback_fork_scope_creep.md -- the CONTENT was verified correct from
// first principles, only the "user derived this" attribution was fake).
// 127 total finite legal vertex figures: 99 degree-3, 25 degree-4 (cyclic-
// order-sensitive), 3 degree-5. Degree 6+ has none (6 faces of size>=3
// always sum to >=360 deg).
'use strict';

const DEGREE3_FINITE = [];
const DEG3_RANGES = [
  [3, 7, 7, 42], [3, 8, 8, 24], [3, 9, 9, 18], [3, 10, 10, 15], [3, 11, 11, 14],
  [4, 5, 5, 20], [4, 6, 6, 12], [4, 7, 7, 10], [5, 5, 5, 10], [5, 6, 6, 8],
];
for (const [a, b, lo, hi] of DEG3_RANGES) {
  for (let c = lo; c < hi; c++) DEGREE3_FINITE.push([a, b, c].sort((x, y) => x - y));
}
if (DEGREE3_FINITE.length !== 99) throw new Error(`expected 99 degree-3, got ${DEGREE3_FINITE.length}`);

const DEGREE4_FINITE = [];
for (let c = 4; c < 12; c++) { DEGREE4_FINITE.push([3, 3, 4, c]); DEGREE4_FINITE.push([3, 4, 3, c]); }
for (let c = 5; c < 8; c++) { DEGREE4_FINITE.push([3, 3, 5, c]); DEGREE4_FINITE.push([3, 5, 3, c]); }
DEGREE4_FINITE.push([3, 4, 4, 4]);
DEGREE4_FINITE.push([3, 4, 4, 5]);
DEGREE4_FINITE.push([3, 4, 5, 4]);
if (DEGREE4_FINITE.length !== 25) throw new Error(`expected 25 degree-4, got ${DEGREE4_FINITE.length}`);

const DEGREE5_FINITE = [[3, 3, 3, 3, 3], [3, 3, 3, 3, 4], [3, 3, 3, 3, 5]];

const ALL_FINITE_VERTICES = DEGREE3_FINITE.concat(DEGREE4_FINITE).concat(DEGREE5_FINITE);
if (ALL_FINITE_VERTICES.length !== 127) throw new Error(`expected 127 total, got ${ALL_FINITE_VERTICES.length}`);

function key(arr) { return arr.join(','); }

const DEGREE3_FINITE_SET = new Set(DEGREE3_FINITE.map(key));
function isLegalFiniteVertexDeg3(faces) {
  return DEGREE3_FINITE_SET.has(key(faces.slice().sort((x, y) => x - y)));
}

function cyclicRotations(seq) {
  const out = [];
  for (let i = 0; i < seq.length; i++) out.push(seq.slice(i).concat(seq.slice(0, i)));
  return out;
}
const DEG4_FINITE_ALL_ROTATIONS = new Set();
for (const v of DEGREE4_FINITE) for (const r of cyclicRotations(v)) DEG4_FINITE_ALL_ROTATIONS.add(key(r));

function isLegalFiniteVertexDeg4(facesCyclic) {
  if (DEG4_FINITE_ALL_ROTATIONS.has(key(facesCyclic))) return true;
  return DEG4_FINITE_ALL_ROTATIONS.has(key(facesCyclic.slice().reverse()));
}

const DEG5_FINITE_SET = new Set(DEGREE5_FINITE.map(v => key(v.slice().sort((x, y) => x - y))));
function isLegalFiniteVertexDeg5(faces) {
  return DEG5_FINITE_SET.has(key(faces.slice().sort((x, y) => x - y)));
}

function isLegalFiniteVertex(facesCyclic) {
  const d = facesCyclic.length;
  if (d === 3) return isLegalFiniteVertexDeg3(facesCyclic);
  if (d === 4) return isLegalFiniteVertexDeg4(facesCyclic);
  if (d === 5) return isLegalFiniteVertexDeg5(facesCyclic);
  return false;
}

// ---------------------------------------------------------------------------
// PARTIAL/prefix legality -- needed for CSP search, where a vertex is built
// up incrementally and we need to know "can this partial cyclic sequence of
// faces still extend to SOME legal complete vertex?" before its final
// degree is known. Degree-3 is order-irrelevant so this is a sub-multiset
// check against all degree>=3 targets' multisets (truncated to length 3 for
// full-3 case) -- actually simplest: a partial sequence of length j (j<5)
// is extensible iff there EXISTS some complete legal vertex V (degree
// 3, 4, or 5) such that the partial sequence matches a PREFIX of V under
// some rotation+reflection alignment (degree 4/5) or is a sub-multiset of V
// (degree 3, where order truly doesn't matter and "prefix" isn't
// meaningful since there's no fixed cyclic reading direction expected by
// the caller).
// ---------------------------------------------------------------------------

// All (rotation, reflection)-aligned linear sequences of every degree-4/5
// target, used as the source of valid "prefixes" -- e.g. target [3,3,4,7]
// contributes prefixes [3],[3,3],[3,3,4],[3,3,4,7] AND (from the reflected
// cyclic form) more, since the search doesn't know in advance which
// direction/offset around the vertex it started reading from.
function allAlignedSequences(target) {
  const seqs = [];
  for (const base of [target, target.slice().reverse()]) {
    for (const r of cyclicRotations(base)) seqs.push(r);
  }
  return seqs;
}
const DEG4_ALIGNED = DEGREE4_FINITE.flatMap(allAlignedSequences);
const DEG5_ALIGNED = DEGREE5_FINITE.flatMap(allAlignedSequences);

function isExtensiblePartial(partialCyclic) {
  const d = partialCyclic.length;
  if (d === 0) return true;
  if (d >= 5) return isLegalFiniteVertexDeg5(partialCyclic); // degree 5 is max; must already be complete+legal
  if (d === 1 || d === 2) {
    // too short to distinguish degree-3 vs 4 vs 5 targets meaningfully via
    // sub-multiset; just check it's a prefix (as multiset, order-agnostic
    // at this short length) of SOME target of degree>=d.
    const sorted = partialCyclic.slice().sort((x, y) => x - y);
    const counts = {}; for (const n of sorted) counts[n] = (counts[n] || 0) + 1;
    const fits = (target) => {
      const tc = {}; for (const n of target) tc[n] = (tc[n] || 0) + 1;
      for (const k of Object.keys(counts)) if (counts[k] > (tc[k] || 0)) return false;
      return true;
    };
    return DEGREE3_FINITE.some(fits) || DEGREE4_FINITE.some(fits) || DEGREE5_FINITE.some(fits);
  }
  if (d === 3) {
    // degree-3 is order-irrelevant when it's the FINAL degree, but as a
    // partial (degree-4/5 vertex with 3 faces placed so far) order DOES
    // matter for matching against degree-4/5 prefixes. Check both: (a) is
    // it already a complete, legal degree-3 vertex (sub check not needed,
    // order-agnostic), or (b) is it a legal cyclic prefix of some degree-4
    // or degree-5 target.
    if (isLegalFiniteVertexDeg3(partialCyclic)) return true;
    const k3 = key(partialCyclic);
    return DEG4_ALIGNED.some(s => s.length >= 3 && key(s.slice(0, 3)) === k3) ||
           DEG5_ALIGNED.some(s => s.length >= 3 && key(s.slice(0, 3)) === k3);
  }
  if (d === 4) {
    if (isLegalFiniteVertexDeg4(partialCyclic)) return true;
    const k4 = key(partialCyclic);
    return DEG5_ALIGNED.some(s => s.length >= 4 && key(s.slice(0, 4)) === k4);
  }
  return false;
}

const EXPORTS = {
  DEGREE3_FINITE, DEGREE4_FINITE, DEGREE5_FINITE, ALL_FINITE_VERTICES,
  isLegalFiniteVertex, isLegalFiniteVertexDeg3, isLegalFiniteVertexDeg4, isLegalFiniteVertexDeg5,
  isExtensiblePartial,
  isCompletablePartial: isExtensiblePartial, // alias -- pre-existing scripts (search_127_vertices*.js) expect this name
};
// Dual CommonJS/browser export (2026-08-30, additive only, no logic
// changed) -- see matching note in vertex_cycle_walk.js.
if (typeof module !== 'undefined' && module.exports) module.exports = EXPORTS;
if (typeof window !== 'undefined') window.LegalVertexFigures = EXPORTS;

if (typeof require !== 'undefined' && require.main === module) {
  console.log('degree-3 finite:', DEGREE3_FINITE.length);
  console.log('degree-4 finite:', DEGREE4_FINITE.length);
  console.log('degree-5 finite:', DEGREE5_FINITE.length);
  console.log('TOTAL:', ALL_FINITE_VERTICES.length, '(expect 127)');
}
