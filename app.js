// ===================================================================================
// app.js — UI wiring: floor creation, click-to-select an open edge or an existing
// face, attach / surround / undo / reset, live status (edge ratio, open/closed).
// ===================================================================================
(function () {
  'use strict';

  const state = Builder.createState();
  let selectedEdge = null; // [a,b]
  let selectedFace = null; // index

  const el = id => document.getElementById(id);

  function refresh(message) {
    const boundary = Builder.computeBoundary(state.poly);
    if (selectedEdge && !boundary.some(([a, b]) => (a === selectedEdge[0] && b === selectedEdge[1]))) {
      selectedEdge = null;
    }
    if (selectedFace != null && !state.poly.faces[selectedFace]) selectedFace = null;

    Render.setPoly(state.poly, boundary, selectedEdge, selectedFace);

    const hasFloor = state.poly.faces.length > 0;
    el('floorPanel').style.display = hasFloor ? 'none' : '';
    el('mainPanel').style.display = hasFloor ? '' : 'none';
    el('edgePanel').style.display = (hasFloor && selectedEdge && !state.closed) ? '' : 'none';
    el('facePanel').style.display = (hasFloor && selectedFace != null && !state.closed) ? '' : 'none';
    el('closedPanel').style.display = state.closed ? '' : 'none';

    if (state.closed) {
      const admissible = state.closedRatio < 1.10;
      el('closedStatus').innerHTML =
        `<b>CLOSED</b><br>canonical edge ratio = <b>${state.closedRatio.toFixed(5)}</b>` +
        `<br><span style="color:${admissible ? '#2b8a3e' : '#c92a2a'}">${admissible ? 'admissible (< 1.10)' : 'not admissible (>= 1.10)'}</span>` +
        `<br>V=${state.poly.verts.length} F=${state.poly.faces.length}`;
    } else if (hasFloor) {
      const r = Builder.liveRatio(state.poly);
      const openCount = boundary.length;
      el('liveStatus').innerHTML =
        `open boundary edges: ${openCount}<br>` +
        `current edge ratio (mid-build, not canonical): ${r != null ? r.toFixed(4) : '—'}<br>` +
        `V=${state.poly.verts.length} F=${state.poly.faces.length}`;
    }

    if (selectedFace != null) {
      const f = state.poly.faces[selectedFace];
      const boundarySet = new Set(boundary.map(([a, b]) => a + '_' + b));
      let openCount = 0;
      for (let i = 0; i < f.length; i++) {
        const a = f[i], b = f[(i + 1) % f.length];
        if (boundarySet.has(a + '_' + b)) openCount++;
      }
      el('faceInfo').textContent = `face has ${f.length} sides, ${openCount} still open`;
      const strideDiv = el('strideButtons');
      strideDiv.innerHTML = '';
      for (const s of [1, 2, 3, 4, 6, 8, 12]) {
        if (s > f.length) continue;
        if (f.length % s !== 0 && s !== 1) continue;
        const suffix = s === 1 ? '' : (s === 2 ? 'nd' : s === 3 ? 'rd' : 'th');
        const btn = document.createElement('button');
        btn.textContent = s === 1 ? 'every edge' : `every ${s}${suffix}`;
        btn.onclick = () => doSurround(s);
        strideDiv.appendChild(btn);
      }
    }

    el('msg').textContent = message || '';
    el('msg').style.color = (message && message.startsWith('OK')) ? '#2b8a3e' : '#c92a2a';
  }

  function doCreateFloor() {
    const n = parseInt(el('floorN').value, 10);
    const r = Builder.createFloor(state, n);
    refresh(r.ok ? '' : ('Error: ' + r.reason));
  }

  function doAttach() {
    if (!selectedEdge) return;
    const n = parseInt(el('attachN').value, 10);
    const r = Builder.attachAndSettle(state, selectedEdge[0], selectedEdge[1], n);
    selectedEdge = null;
    refresh(r.ok ? (r.closed ? 'OK — structure closed!' : 'OK — attached.') : ('Rejected: ' + r.reason));
  }

  function doSurround(stride) {
    if (selectedFace == null) return;
    const n = parseInt(el('surroundN').value, 10);
    const r = Builder.surroundFace(state, selectedFace, n, stride);
    selectedFace = null;
    refresh(r.ok ? (r.closed ? `OK — attached ${r.count}, structure closed!` : `OK — attached ${r.count}.`) : ('Rejected: ' + r.reason));
  }

  function doUndo() { Builder.undo(state); selectedEdge = null; selectedFace = null; refresh(); }
  function doReset() { Builder.reset(state); selectedEdge = null; selectedFace = null; refresh(); }

  window.addEventListener('DOMContentLoaded', () => {
    const canvas = el('c');
    if (!Render.init(canvas)) {
      el('msg').textContent = 'WebGL unavailable in this browser.';
      return;
    }
    Render.onClickHandler(hit => {
      if (hit.type === 'edge') { selectedEdge = hit.edge; selectedFace = null; }
      else if (hit.type === 'face') { selectedFace = hit.faceIndex; selectedEdge = null; }
      else { selectedEdge = null; selectedFace = null; }
      refresh();
    });
    Render.loop();

    el('createFloorBtn').addEventListener('click', doCreateFloor);
    el('attachBtn').addEventListener('click', doAttach);
    el('undoBtn').addEventListener('click', doUndo);
    el('resetBtn').addEventListener('click', doReset);
    el('resetBtn2').addEventListener('click', doReset);

    refresh();
  });
})();
