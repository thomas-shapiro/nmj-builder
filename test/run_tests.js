// Headless logic test for geometry.js + builder.js, without a browser/WebGL.
// Run with: node test/run_tests.js
const path = require('path');
const { Vector3, Vector2 } = require('./vector3_stub.js');

global.THREE = { Vector3, Vector2 };
global.window = global;
require(path.join(__dirname, '..', 'geometry.js'));
require(path.join(__dirname, '..', 'builder.js'));

let passed = 0, failed = 0;
function check(name, cond, detail) {
  if (cond) { passed++; console.log(`  ok   ${name}`); }
  else { failed++; console.log(`  FAIL ${name}${detail ? ' -- ' + detail : ''}`); }
}

function ratioReport(state) {
  const { minLen, maxLen } = Geo.edgeStats(state.poly);
  return maxLen / minLen;
}

// Merge, for each listed original floor vertex still on the boundary, its
// two incident open edges (incoming/outgoing in the boundary walk) -- the
// shared floor vertex trivially self-merges, the two far ends (one per
// adjacent side face) get identified. Mirrors what a user does by clicking
// two edges that visually meet at the same corner.
function mergeAtFloorVertices(state, floorVerts) {
  let mergedCount = 0;
  for (const fv of floorVerts) {
    if (state.closed) break;
    const b = Builder.computeBoundary(state.poly);
    const incoming = b.find(([, y]) => y === fv);
    const outgoing = b.find(([x]) => x === fv);
    if (!incoming || !outgoing) continue;
    const r = Builder.mergeEdges(state, incoming, outgoing);
    if (r.ok) mergedCount++;
    else console.log(`  merge at floor vertex ${fv} failed:`, r.reason, incoming, outgoing);
  }
  return mergedCount;
}

// -----------------------------------------------------------------------------
console.log('Test 1: tetrahedron (floor triangle + 3 side triangles, closed via manual merge)');
{
  const state = Builder.createState();
  check('createFloor(3) ok', Builder.createFloor(state, 3).ok);
  for (let i = 0; i < 3; i++) {
    const boundary = Builder.computeBoundary(state.poly);
    check(`boundary has edges before attach ${i}`, boundary.length > 0, `boundary=${JSON.stringify(boundary)}`);
    const [a, b] = boundary[0];
    const r = Builder.attachAndSettle(state, a, b, 3);
    check(`attach ${i} ok`, r.ok, r.reason);
  }
  console.log(`  after 3 sides: boundary=${JSON.stringify(Builder.computeBoundary(state.poly))}`);
  mergeAtFloorVertices(state, [0, 1, 2]);
  check('tetrahedron closed', state.closed, `boundary=${JSON.stringify(Builder.computeBoundary(state.poly))}`);
  if (state.closed) {
    console.log(`  V=${state.poly.verts.length} F=${state.poly.faces.length} ratio=${state.closedRatio.toFixed(6)}`);
    check('V=4', state.poly.verts.length === 4);
    check('F=4', state.poly.faces.length === 4);
    check('ratio close to 1.0 (regular tetrahedron)', Math.abs(state.closedRatio - 1) < 0.01, state.closedRatio);
  }
}

// -----------------------------------------------------------------------------
console.log('\nTest 2: cube (floor square + 4 sides, closed via manual merge)');
{
  const state = Builder.createState();
  check('createFloor(4) ok', Builder.createFloor(state, 4).ok);
  for (let i = 0; i < 4; i++) {
    const boundary = Builder.computeBoundary(state.poly);
    const [a, b] = boundary[0];
    const r = Builder.attachAndSettle(state, a, b, 4);
    check(`side attach ${i} ok`, r.ok, r.reason);
  }
  let boundary = Builder.computeBoundary(state.poly);
  console.log(`  after 4 sides: boundary edges = ${boundary.length}, V=${state.poly.verts.length}`);
  mergeAtFloorVertices(state, [0, 1, 2, 3]);
  // Merging only glues two EXISTING flaps together -- 4 sides + 4 merged
  // vertical edges leaves exactly one open square gap at the top (the cube's
  // 6th face). Seal it directly (existing vertices already form it).
  boundary = Builder.computeBoundary(state.poly);
  console.log(`  after vertical merges: boundary=${JSON.stringify(boundary)}`);
  if (!state.closed && boundary.length > 0) {
    const r = Builder.sealRemainingFace(state);
    check('seal remaining face ok', r.ok, r.reason);
  }
  check('cube closed', state.closed, `boundary=${JSON.stringify(Builder.computeBoundary(state.poly))}`);
  if (state.closed) {
    console.log(`  V=${state.poly.verts.length} F=${state.poly.faces.length} ratio=${state.closedRatio.toFixed(6)}`);
    check('V=8', state.poly.verts.length === 8);
    check('F=6', state.poly.faces.length === 6);
    check('ratio close to 1.0 (cube)', Math.abs(state.closedRatio - 1) < 0.02, state.closedRatio);
  }
}

// -----------------------------------------------------------------------------
console.log('\nTest 3: idealized-angle gate rejects a flat vertex (6 triangles around a point)');
{
  const state = Builder.createState();
  Builder.createFloor(state, 3);
  // Fan 5 more triangles around vertex 0 by always picking the boundary edge
  // touching vertex 0. After 5 total (floor + 4 more), vertex 0 has 5*60=300deg;
  // a 6th should be rejected (300+60=360).
  let lastResult = null;
  for (let i = 0; i < 5; i++) {
    if (state.closed) break;
    const boundary = Builder.computeBoundary(state.poly);
    if (boundary.length === 0) break;
    const edge = boundary.find(([a, b]) => a === 0 || b === 0) || boundary[0];
    lastResult = Builder.attachAndSettle(state, edge[0], edge[1], 3);
    if (!lastResult.ok) break;
  }
  const sumAt0 = Builder.idealAngleSumAt(state.poly, 0);
  console.log(`  ideal angle sum at vertex 0 after fan: ${sumAt0.toFixed(2)}deg, last result ok=${lastResult.ok}`);
  check('gate eventually rejects before reaching >=360deg', sumAt0 < 360 - 1e-6);
}

// -----------------------------------------------------------------------------
console.log('\nTest 4: surroundFace batch-attach + reject-if-any-edge-would-go-flat');
{
  const state = Builder.createState();
  Builder.createFloor(state, 8); // octagon floor
  const r = Builder.surroundFace(state, 0, 3, 1); // surround with 8 triangles, one per edge
  check('surround(3, stride1) on octagon ok', r.ok, r.reason);
  if (r.ok) console.log(`  attached ${r.count} triangles, closed=${r.closed}`);
  const boundary = Builder.computeBoundary(state.poly);
  console.log(`  boundary edges remaining: ${boundary.length}, V=${state.poly.verts.length} F=${state.poly.faces.length}`);
}

// -----------------------------------------------------------------------------
console.log('\nTest 5: cube via MANUAL mergeEdges (no auto-attraction/weld)');
{
  const state = Builder.createState();
  Builder.createFloor(state, 4);
  for (let i = 0; i < 4; i++) {
    const boundary = Builder.computeBoundary(state.poly);
    const [a, b] = boundary[0];
    const r = Builder.attachAndSettle(state, a, b, 4);
    check(`side attach ${i} ok`, r.ok, r.reason);
  }
  let boundary = Builder.computeBoundary(state.poly);
  console.log(`  after 4 sides: boundary edges = ${boundary.length}, V=${state.poly.verts.length}`);
  check('no auto-weld happened (still 12 open edges, all 8 side-tip vertices distinct)', boundary.length === 12, JSON.stringify(boundary));

  const mergedCount = mergeAtFloorVertices(state, [0, 1, 2, 3]);
  console.log(`  merges performed: ${mergedCount}`);
  boundary = Builder.computeBoundary(state.poly);
  check('exactly the top-square gap remains after 4 vertical-edge merges', boundary.length === 4, JSON.stringify(boundary));
  if (!state.closed && boundary.length > 0) {
    const r = Builder.sealRemainingFace(state);
    check('seal remaining face ok', r.ok, r.reason);
  }
  check('cube closed via manual merge', state.closed, `boundary=${JSON.stringify(Builder.computeBoundary(state.poly))}`);
  if (state.closed) {
    console.log(`  V=${state.poly.verts.length} F=${state.poly.faces.length} ratio=${state.closedRatio.toFixed(6)}`);
    check('V=8', state.poly.verts.length === 8);
    check('F=6', state.poly.faces.length === 6);
    check('ratio close to 1.0 (cube)', Math.abs(state.closedRatio - 1) < 0.02, state.closedRatio);
  }
}

// -----------------------------------------------------------------------------
console.log('\nTest 6: mergeEdges rejects invalid input');
{
  const state = Builder.createState();
  Builder.createFloor(state, 4);
  const boundary = Builder.computeBoundary(state.poly);
  const r1 = Builder.mergeEdges(state, boundary[0], boundary[0]);
  check('merging an edge with itself is rejected', !r1.ok, JSON.stringify(r1));
  const r2 = Builder.mergeEdges(state, [0, 1], [99, 98]);
  check('merging a non-open edge is rejected', !r2.ok, JSON.stringify(r2));
}

// -----------------------------------------------------------------------------
console.log('\nTest 7: sealRemainingFace does not fire on its own after a plain attach');
{
  const state = Builder.createState();
  Builder.createFloor(state, 3);
  const b = Builder.computeBoundary(state.poly);
  Builder.attachAndSettle(state, b[0][0], b[0][1], 3);
  check('boundary still open after a plain attach (no auto-seal)', Builder.computeBoundary(state.poly).length > 0);
  check('not closed after a plain attach', !state.closed);
}

// -----------------------------------------------------------------------------
console.log('\nTest 8: no duplicate-vertex-set faces after a mixed multi-attach sequence');
{
  // Regression test for a real corruption bug found by direct test: with
  // canonicalizeStep's stronger midsphere pull active, the safety-net weld
  // pass could pull a fresh vertex toward an unrelated, already-fully-used
  // vertex instead of its true partner, silently duplicating a face (e.g.
  // the floor face and a side face both ending up as {0,1,2}). Fixed via
  // wouldCreateDuplicateFace; this locks the fix in.
  const state = Builder.createState();
  Builder.createFloor(state, 3);
  for (let i = 0; i < 3; i++) {
    const b = Builder.computeBoundary(state.poly);
    if (b.length === 0) break;
    Builder.attachAndSettle(state, b[0][0], b[0][1], 3);
  }
  const keys = state.poly.faces.map(f => Array.from(new Set(f)).sort((a, b) => a - b).join(','));
  const unique = new Set(keys);
  check('every face has a distinct vertex set', unique.size === keys.length, JSON.stringify(state.poly.faces));
}

// -----------------------------------------------------------------------------
console.log('\nTest 9: stays globally convex at every step of a mixed-size multi-attach chain');
{
  // Coplanar-start attaches (see attachOne) rely on the angle/edge relax
  // forces to do the actual folding, unlike the old pre-folded-guess
  // approach -- this is the property that actually matters: a real user
  // build (e.g. reconstructing a sesquitruncate by hand) chains together
  // several differently-sized attaches before ever merging anything, and
  // every intermediate state needs to stay a genuine, non-self-intersecting
  // shape, not just the final closed one.
  const state = Builder.createState();
  Builder.createFloor(state, 5);
  const sizes = [5, 4, 3, 3, 4, 3];
  let allConvex = true;
  for (const n of sizes) {
    const b = Builder.computeBoundary(state.poly);
    if (b.length === 0) break;
    const r = Builder.attachAndSettle(state, b[0][0], b[0][1], n);
    if (!r.ok) continue; // gate rejections are fine, not what this test checks
    if (!Geo.checkConvexGlobal(state.poly)) allConvex = false;
  }
  check('every intermediate state was globally convex', allConvex);
}

// -----------------------------------------------------------------------------
console.log(`\n${passed} passed, ${failed} failed`);
process.exit(failed > 0 ? 1 : 0);
