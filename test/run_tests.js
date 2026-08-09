// Headless logic test for geometry.js + builder.js, without a browser/WebGL.
// Run with: node test/run_tests.js
const path = require('path');
const { Vector3 } = require('./vector3_stub.js');

global.THREE = { Vector3 };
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

// -----------------------------------------------------------------------------
console.log('Test 1: tetrahedron (floor triangle + 3 side triangles)');
{
  const state = Builder.createState();
  check('createFloor(3) ok', Builder.createFloor(state, 3).ok);
  let closed = false;
  for (let i = 0; i < 3; i++) {
    const boundary = Builder.computeBoundary(state.poly);
    check(`boundary has edges before attach ${i}`, boundary.length > 0, `boundary=${JSON.stringify(boundary)}`);
    const [a, b] = boundary[0];
    const r = Builder.attachAndSettle(state, a, b, 3);
    check(`attach ${i} ok`, r.ok, r.reason);
    if (r.ok && r.closed) closed = true;
  }
  check('tetrahedron closed', state.closed, `boundary=${JSON.stringify(Builder.computeBoundary(state.poly))}`);
  if (state.closed) {
    console.log(`  V=${state.poly.verts.length} F=${state.poly.faces.length} ratio=${state.closedRatio.toFixed(6)}`);
    check('V=4', state.poly.verts.length === 4);
    check('F=4', state.poly.faces.length === 4);
    check('ratio close to 1.0 (regular tetrahedron)', Math.abs(state.closedRatio - 1) < 0.01, state.closedRatio);
  }
}

// -----------------------------------------------------------------------------
console.log('\nTest 2: cube (floor square + 4 sides + 1 cap)');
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
  if (boundary.length > 0 && !state.closed) {
    const [a, b] = boundary[0];
    const r = Builder.attachAndSettle(state, a, b, 4);
    check('cap attach ok', r.ok, r.reason);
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
console.log(`\n${passed} passed, ${failed} failed`);
process.exit(failed > 0 ? 1 : 0);
