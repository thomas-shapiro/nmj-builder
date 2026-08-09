// ===================================================================================
// app.js — UI wiring: floor creation, click-to-select open edges (1 to attach a
// new polygon, 2 to merge them into one) or an existing face (to surround it
// symmetrically), plus an always-available "seal remaining gap" action, undo,
// reset, and live status (edge ratio, open/closed).
// ===================================================================================
(function () {
  'use strict';

  const state = Builder.createState();
  let selectedEdges = []; // up to 2, [a,b] each
  let selectedFace = null; // index

  const el = id => document.getElementById(id);
  const sameEdge = (e1, e2) => (e1[0] === e2[0] && e1[1] === e2[1]) || (e1[0] === e2[1] && e1[1] === e2[0]);

  function refresh(message) {
    const boundary = Builder.computeBoundary(state.poly);
    selectedEdges = selectedEdges.filter(se => boundary.some(be => sameEdge(se, be)));
    if (selectedFace != null && !state.poly.faces[selectedFace]) selectedFace = null;

    Render.setPoly(state.poly, boundary, selectedEdges, selectedFace);

    const hasFloor = state.poly.faces.length > 0;
    el('floorPanel').style.display = hasFloor ? 'none' : '';
    el('mainPanel').style.display = hasFloor ? '' : 'none';
    el('edgePanel').style.display = (hasFloor && selectedEdges.length === 1 && !state.closed) ? '' : 'none';
    el('mergePanel').style.display = (hasFloor && selectedEdges.length === 2 && !state.closed) ? '' : 'none';
    el('facePanel').style.display = (hasFloor && selectedFace != null && !state.closed) ? '' : 'none';
    el('sealPanel').style.display = (hasFloor && !state.closed && boundary.length >= 3) ? '' : 'none';
    el('closedPanel').style.display = state.closed ? '' : 'none';

    if (state.closed) {
      const admissible = state.closedRatio < 1.10;
      el('closedStatus').innerHTML =
        `<b>CLOSED</b><br>canonical edge ratio = <b>${state.closedRatio.toFixed(5)}</b>` +
        `<br><span style="color:${admissible ? '#2b8a3e' : '#c92a2a'}">${admissible ? 'admissible (< 1.10)' : 'not admissible (>= 1.10)'}</span>` +
        `<br>V=${state.poly.verts.length} F=${state.poly.faces.length}`;
    } else if (hasFloor) {
      const r = Builder.liveRatio(state.poly);
      el('liveStatus').innerHTML =
        `open boundary edges: ${boundary.length}<br>` +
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
    if (selectedEdges.length !== 1) return;
    const n = parseInt(el('attachN').value, 10);
    const r = Builder.attachAndSettle(state, selectedEdges[0][0], selectedEdges[0][1], n);
    selectedEdges = [];
    refresh(r.ok ? (r.closed ? 'OK — structure closed!' : 'OK — attached.') : ('Rejected: ' + r.reason));
  }

  function doMerge() {
    if (selectedEdges.length !== 2) return;
    const r = Builder.mergeEdges(state, selectedEdges[0], selectedEdges[1]);
    selectedEdges = [];
    refresh(r.ok ? (r.closed ? 'OK — merged, structure closed!' : 'OK — merged.') : ('Rejected: ' + r.reason));
  }

  function doSeal() {
    const r = Builder.sealRemainingFace(state);
    selectedEdges = [];
    refresh(r.ok ? (r.closed ? 'OK — sealed, structure closed!' : 'OK — sealed.') : ('Rejected: ' + r.reason));
  }

  function doSurround(stride) {
    if (selectedFace == null) return;
    const n = parseInt(el('surroundN').value, 10);
    const r = Builder.surroundFace(state, selectedFace, n, stride);
    selectedFace = null;
    refresh(r.ok ? (r.closed ? `OK — attached ${r.count}, structure closed!` : `OK — attached ${r.count}.`) : ('Rejected: ' + r.reason));
  }

  function doUndo() { Builder.undo(state); selectedEdges = []; selectedFace = null; refresh(); }
  function doReset() { Builder.reset(state); selectedEdges = []; selectedFace = null; refresh(); }

  window.addEventListener('DOMContentLoaded', () => {
    const canvas = el('c');
    if (!Render.init(canvas)) {
      el('msg').textContent = 'WebGL unavailable in this browser.';
      return;
    }
    Render.onClickHandler(hit => {
      if (hit.type === 'edge') {
        selectedFace = null;
        const idx = selectedEdges.findIndex(se => sameEdge(se, hit.edge));
        if (idx !== -1) {
          selectedEdges.splice(idx, 1); // clicking a selected edge again deselects it
        } else {
          selectedEdges.push(hit.edge);
          if (selectedEdges.length > 2) selectedEdges.shift(); // keep only the 2 most recent
        }
      } else if (hit.type === 'face') { selectedFace = hit.faceIndex; selectedEdges = []; }
      else { selectedEdges = []; selectedFace = null; }
      refresh();
    });
    Render.loop();

    el('createFloorBtn').addEventListener('click', doCreateFloor);
    el('attachBtn').addEventListener('click', doAttach);
    el('mergeBtn').addEventListener('click', doMerge);
    el('sealBtn').addEventListener('click', doSeal);
    el('undoBtn').addEventListener('click', doUndo);
    el('resetBtn').addEventListener('click', doReset);
    el('resetBtn2').addEventListener('click', doReset);

    refresh();
  });
})();
