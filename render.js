// ===================================================================================
// render.js — Three.js scene, hand-rolled orbit camera (r128 has no OrbitControls
// bundled, same situation as the fullerene-viewer sister project), face/edge
// rendering, and raycasting to pick open (boundary) edges and existing faces.
// ===================================================================================
(function (global) {
  'use strict';

  let canvas, rendererGL, scene, camera, world;
  let faceMesh = null, edgeLines = null, boundaryLines = null, edgeProxies = null, faceHighlight = null;
  let triFaceIndex = []; // triangle index -> face index, for face picking
  let orbitQuat = new THREE.Quaternion();
  let dragging = false, lastX = 0, lastY = 0;
  let camDistance = 4.2;
  const raycaster = new THREE.Raycaster();
  raycaster.params.Line = { threshold: 0.05 };

  function init(canvasEl) {
    canvas = canvasEl;
    try {
      rendererGL = new THREE.WebGLRenderer({ canvas, antialias: true });
    } catch (e) {
      return false;
    }
    scene = new THREE.Scene();
    scene.background = new THREE.Color(0xf7f6f3);
    camera = new THREE.PerspectiveCamera(38, 1, 0.05, 200);
    camera.position.set(0, 0, camDistance);
    rendererGL.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));

    world = new THREE.Group();
    scene.add(world);

    const key = new THREE.DirectionalLight(0xffffff, 0.9);
    key.position.set(3, 4, 5);
    scene.add(key);
    const fill = new THREE.DirectionalLight(0xffffff, 0.45);
    fill.position.set(-4, -2, -3);
    scene.add(fill);
    scene.add(new THREE.AmbientLight(0xffffff, 0.55));

    resize();
    window.addEventListener('resize', resize);
    canvas.addEventListener('mousedown', onDown);
    window.addEventListener('mousemove', onMove);
    window.addEventListener('mouseup', onUp);
    canvas.addEventListener('wheel', onWheel, { passive: false });
    canvas.addEventListener('click', onClick);
    return true;
  }

  function resize() {
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (w === 0 || h === 0) return;
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    rendererGL.setSize(w, h, false);
  }

  let didDrag = false;
  function onDown(e) { dragging = true; didDrag = false; lastX = e.clientX; lastY = e.clientY; }
  function onMove(e) {
    if (!dragging) return;
    const dx = e.clientX - lastX, dy = e.clientY - lastY;
    if (Math.abs(dx) + Math.abs(dy) > 2) didDrag = true;
    lastX = e.clientX; lastY = e.clientY;
    const qx = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), dx * 0.006);
    const qy = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), dy * 0.006);
    orbitQuat.premultiply(qx).premultiply(qy);
    world.quaternion.copy(orbitQuat);
  }
  function onUp() { dragging = false; }
  function onWheel(e) {
    e.preventDefault();
    camDistance *= (1 + e.deltaY * 0.001);
    camDistance = Math.max(1.0, Math.min(20, camDistance));
    camera.position.set(0, 0, camDistance);
  }

  let clickHandler = null;
  function onClickHandler(fn) { clickHandler = fn; }

  function onClick(e) {
    if (didDrag) return; // was a drag, not a click
    const rect = canvas.getBoundingClientRect();
    const mouse = new THREE.Vector2(
      ((e.clientX - rect.left) / rect.width) * 2 - 1,
      -((e.clientY - rect.top) / rect.height) * 2 + 1
    );
    raycaster.setFromCamera(mouse, camera);

    if (edgeProxies) {
      const hits = raycaster.intersectObjects(edgeProxies.children);
      if (hits.length > 0) {
        const edge = hits[0].object.userData.edge;
        if (clickHandler) clickHandler({ type: 'edge', edge });
        return;
      }
    }
    if (faceMesh) {
      const hits = raycaster.intersectObject(faceMesh);
      if (hits.length > 0) {
        const triIndex = Math.floor(hits[0].faceIndex);
        const fi = triFaceIndex[triIndex];
        if (clickHandler) clickHandler({ type: 'face', faceIndex: fi });
        return;
      }
    }
    if (clickHandler) clickHandler({ type: 'none' });
  }

  // -------------------------------------------------------------------------------
  // Scene rebuild from the current Poly + open-boundary edge list.
  // -------------------------------------------------------------------------------
  function faceCentroid(poly, f) {
    const c = new THREE.Vector3();
    for (const vi of f) c.add(poly.verts[vi]);
    return c.multiplyScalar(1 / f.length);
  }

  function buildFaceGeometry(poly) {
    const positions = [], colors = [], normals = [];
    triFaceIndex = [];
    const colorObj = new THREE.Color(0x7fa8c9);
    poly.faces.forEach((f, fi) => {
      if (f.length < 3) return;
      const centroid = faceCentroid(poly, f);
      let normal = new THREE.Vector3();
      for (let i = 0; i < f.length; i++) {
        const p1 = poly.verts[f[i]], p2 = poly.verts[f[(i + 1) % f.length]];
        normal.add(new THREE.Vector3().crossVectors(p1, p2));
      }
      normal.normalize();
      for (let i = 0; i < f.length; i++) {
        const a = poly.verts[f[i]], b = poly.verts[f[(i + 1) % f.length]];
        positions.push(a.x, a.y, a.z, b.x, b.y, b.z, centroid.x, centroid.y, centroid.z);
        for (let k = 0; k < 3; k++) { colors.push(colorObj.r, colorObj.g, colorObj.b); normals.push(normal.x, normal.y, normal.z); }
        triFaceIndex.push(fi);
      }
    });
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
    geo.setAttribute('color', new THREE.Float32BufferAttribute(colors, 3));
    geo.setAttribute('normal', new THREE.Float32BufferAttribute(normals, 3));
    return geo;
  }

  function buildEdgeLines(poly, skipKeys) {
    const seen = new Set();
    const pts = [];
    for (const f of poly.faces) {
      const n = f.length;
      for (let i = 0; i < n; i++) {
        const a = f[i], b = f[(i + 1) % n];
        const key = Math.min(a, b) + '_' + Math.max(a, b);
        if (seen.has(key) || (skipKeys && skipKeys.has(key))) continue;
        seen.add(key);
        pts.push(poly.verts[a], poly.verts[b]);
      }
    }
    const geo = new THREE.BufferGeometry().setFromPoints(pts);
    return geo;
  }

  function setPoly(poly, boundaryEdges, selectedEdges, selectedFace) {
    selectedEdges = selectedEdges || [];
    if (faceMesh) { world.remove(faceMesh); faceMesh.geometry.dispose(); }
    if (edgeLines) { world.remove(edgeLines); edgeLines.geometry.dispose(); }
    if (boundaryLines) { world.remove(boundaryLines); boundaryLines.geometry.dispose(); }
    if (edgeProxies) { world.remove(edgeProxies); }
    if (faceHighlight) { world.remove(faceHighlight); faceHighlight.geometry.dispose(); faceHighlight = null; }

    if (poly.faces.length === 0) { faceMesh = edgeLines = boundaryLines = edgeProxies = null; return; }

    const faceGeo = buildFaceGeometry(poly);
    const faceMat = new THREE.MeshLambertMaterial({ vertexColors: true, side: THREE.DoubleSide });
    faceMesh = new THREE.Mesh(faceGeo, faceMat);
    world.add(faceMesh);

    // Highlight the selected face by overlaying a translucent colored twin.
    if (selectedFace != null && poly.faces[selectedFace]) {
      const f = poly.faces[selectedFace];
      const centroid = faceCentroid(poly, f);
      const positions = [];
      for (let i = 0; i < f.length; i++) {
        const a = poly.verts[f[i]], b = poly.verts[f[(i + 1) % f.length]];
        positions.push(a.x, a.y, a.z, b.x, b.y, b.z, centroid.x, centroid.y, centroid.z);
      }
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
      const mat = new THREE.MeshBasicMaterial({ color: 0xffd23f, transparent: true, opacity: 0.45, side: THREE.DoubleSide, depthTest: false });
      faceHighlight = new THREE.Mesh(geo, mat);
      world.add(faceHighlight);
    }

    const boundaryKeys = new Set((boundaryEdges || []).map(([a, b]) => Math.min(a, b) + '_' + Math.max(a, b)));
    const edgeGeo = buildEdgeLines(poly, boundaryKeys);
    edgeLines = new THREE.LineSegments(edgeGeo, new THREE.LineBasicMaterial({ color: 0x22333f }));
    world.add(edgeLines);

    if (boundaryEdges && boundaryEdges.length) {
      const bpts = [];
      for (const [a, b] of boundaryEdges) { bpts.push(poly.verts[a], poly.verts[b]); }
      const bgeo = new THREE.BufferGeometry().setFromPoints(bpts);
      boundaryLines = new THREE.LineSegments(bgeo, new THREE.LineBasicMaterial({ color: 0xe8590c, linewidth: 2 }));
      world.add(boundaryLines);

      edgeProxies = new THREE.Group();
      const { meanLen } = Geo.edgeStats(poly);
      const radius = Math.max(meanLen * 0.06, 0.01);
      for (const [a, b] of boundaryEdges) {
        const pa = poly.verts[a], pb = poly.verts[b];
        const dir = pb.clone().sub(pa);
        const len = dir.length();
        const cyl = new THREE.CylinderGeometry(radius, radius, len, 6, 1);
        const selIdx = selectedEdges.findIndex(([x, y]) => (x === a && y === b) || (x === b && y === a));
        // 1st selected edge: yellow (matches the single-edge "attach" flow).
        // 2nd selected edge: magenta (marks the pending "merge these two" pair).
        const color = selIdx === 0 ? 0xffd23f : selIdx === 1 ? 0xd6336c : 0xe8590c;
        const mat = new THREE.MeshBasicMaterial({ color, transparent: true, opacity: selIdx === -1 ? 0.55 : 0.95 });
        const mesh = new THREE.Mesh(cyl, mat);
        mesh.position.copy(pa).addScaledVector(dir, 0.5);
        mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.clone().normalize());
        mesh.userData.edge = [a, b];
        edgeProxies.add(mesh);
      }
      world.add(edgeProxies);
    } else {
      boundaryLines = null; edgeProxies = null;
    }
  }

  function render() {
    if (!rendererGL) return;
    resize();
    rendererGL.render(scene, camera);
  }

  function loop() {
    render();
    requestAnimationFrame(loop);
  }

  global.Render = { init, setPoly, onClickHandler, loop };
})(window);
