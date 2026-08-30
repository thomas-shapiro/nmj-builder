// ===================================================================================
// app.js — UI wiring: floor creation, click-to-select open edges (1 to attach a
// new polygon, 2 to merge them into one) or an existing face (to surround it
// symmetrically), plus an always-available "seal remaining gap" action, undo,
// reset, and live status (edge ratio, open/closed).
// ===================================================================================
(function () {
  'use strict';

  const state = Builder.createState();
  window.__state = state; // debug/inspection handle only, not used by app logic
  let selectedEdges = []; // up to 2, [a,b] each
  let selectedFace = null; // index
  let wasClosed = false; // tracks the false->true transition, to re-frame the camera exactly once
  let symmetryMode = null; // null, 'Octahedral', or 'Pyritohedral'
  let symmetryPoles = null; // poles list matching the active mode
  let selectedAxis = null; // pole index, or null

  const el = id => document.getElementById(id);
  const sameEdge = (e1, e2) => (e1[0] === e2[0] && e1[1] === e2[1]) || (e1[0] === e2[1] && e1[1] === e2[0]);

  // Guards dynamically-rebuilt action buttons (attach-size options, stride
  // buttons, ...) against a fast double-click's SECOND click landing on a
  // brand-new element that a refresh() just drew in the same screen
  // position as whatever was under the first click -- confirmed live
  // 2026-08-30: a double-click on an attach-size button attached once, the
  // panel rebuilt underneath the cursor, and the second click landed on
  // "Seal remaining gap" instead (rejected cleanly that time, but the same
  // mechanism could just as easily land on a real, unwanted second attach).
  // Not a race condition -- refresh() runs fully synchronously so there's
  // no actual overlap -- just stale screen coordinates meeting new content;
  // a short dead zone after every rebuild is the standard, sufficient fix.
  let uiLockedUntil = 0;
  function guarded(fn) { return (...args) => { if (Date.now() < uiLockedUntil) return; fn(...args); }; }

  // Undo, fixed 2026-08-30: Builder.snapshot() gets called once per
  // INTERNAL step (one per attach, one per forced merge/fill inside
  // Builder.applyForcedMoves, one per auto-forced attach inside
  // tryAutoAttachForced below) -- a single user click can now easily cause
  // several of those in a row. Builder.undo() only ever pops ONE, so a
  // user hitting Undo once landed on some mid-cascade state that was never
  // a real decision point, not "back to my last move" -- exactly the
  // complaint. Fix: record how deep state.history was BEFORE each
  // user-initiated action starts (beginCheckpoint, called from userAction
  // below -- never from the internal auto/forced-move helpers themselves),
  // and have Undo pop Builder-level snapshots until it's back at that
  // depth, so one Undo press always lands exactly before the user's last
  // real click, however many internal steps that click actually triggered.
  let checkpoints = [];
  function beginCheckpoint() {
    checkpoints.push(state.history.length);
    if (checkpoints.length > 50) checkpoints.shift();
  }
  // Use for every button/shortcut that actually mutates the shape via a
  // user decision (attach, merge, bridge, seal, surround, split, delete,
  // create floor, symmetry setup, axis placement). NOT for undo/reset/
  // export/UI-only controls (axisFlip, splitEven) -- those don't belong in
  // the checkpoint stack.
  function userAction(fn) { return guarded((...args) => { beginCheckpoint(); fn(...args); }); }

  // Auto-apply attaches that have exactly one legal face size (per
  // LegalMoves.attachOptionsForEdge -- the same trusted vertex-figure
  // legality check the automated CSP search uses, not a heuristic) --
  // "when there's truly no choice, the tool should just make the move" per
  // 2026-08-30 direction. Loops (a forced attach can immediately open a
  // NEW forced situation at the newly-grown vertex) with a bounded
  // iteration count as a safety guard, matching the existing
  // Builder.applyForcedMoves' own guard-trip philosophy -- this should
  // always terminate on its own (every attach consumes the selected edge)
  // but a guard costs nothing and prevents a genuine bug from hanging the
  // UI instead of surfacing as a visible, debuggable stall.
  function tryAutoAttachForced() {
    let applied = 0;
    // Scaled back 2026-08-30 ("too aggressive" per direct feedback): only
    // ever continues a forced chain at the vertices the user's OWN
    // selection (or the immediately-preceding forced step) actually
    // touched -- never scans the whole boundary for an unrelated forced
    // spot elsewhere in the shape. A vertex opened up by a merge/seal
    // elsewhere still gets resolved, just via the existing, separate
    // Builder.applyForcedMoves sweep below (unchanged, project-wide, but
    // that's merge/fill moves specifically -- a different, already-trusted
    // mechanism, not this new attach-size one).
    let watchVerts = null;
    for (let guard = 0; guard < 500; guard++) {
      if (state.closed) return applied;
      const boundary = Builder.computeBoundary(state.poly);
      if (boundary.length === 0) return applied;
      let target = null;
      if (selectedEdges.length === 1) {
        const opts = LegalMoves.attachOptionsForEdge(state.poly, selectedEdges[0][0], selectedEdges[0][1]);
        if (opts.length === 1) target = { edge: selectedEdges[0], n: opts[0] };
      }
      if (!target && watchVerts) {
        for (const [a, b] of boundary) {
          if (!watchVerts.has(a) && !watchVerts.has(b)) continue;
          const opts = LegalMoves.attachOptionsForEdge(state.poly, a, b);
          if (opts.length === 1) { target = { edge: [a, b], n: opts[0] }; break; }
        }
      }
      if (!target) return applied;
      const r = symmetryMode !== null
        ? Builder.symmetricAttach(state, target.edge[0], target.edge[1], target.n)
        : Builder.attachAndSettle(state, target.edge[0], target.edge[1], target.n);
      if (!r.ok) return applied; // shouldn't happen (options are pre-filtered legal), but never loop on a rejection
      applied++;
      lastForcedAttachSizes.push(target.n);
      watchVerts = new Set(target.edge);
      selectedEdges = [];
      // sweep merge/fill forced moves too, same as every other action does
      if (symmetryMode !== null) Builder.symmetricApplyForcedMoves(state); else Builder.applyForcedMoves(state);
    }
    return applied; // guard tripped -- bail out rather than hang
  }
  let lastForcedAttachSizes = [];

  function refresh(message) {
    uiLockedUntil = Date.now() + 250; // see `guarded` above
    lastForcedAttachSizes = [];
    const forcedCount = tryAutoAttachForced();
    if (forcedCount > 0) {
      const sizesMsg = lastForcedAttachSizes.map(n => n + '-gon').join(', ');
      const forcedNote = `forced ${forcedCount} automatic placement${forcedCount > 1 ? 's' : ''} (no real choice): ${sizesMsg}`;
      message = message ? `${message}; ${forcedNote}` : `OK — ${forcedNote}.`;
    }

    const boundary = Builder.computeBoundary(state.poly);
    selectedEdges = selectedEdges.filter(se => boundary.some(be => sameEdge(se, be)));
    if (selectedFace != null && !state.poly.faces[selectedFace]) selectedFace = null;

    Render.setPoly(state.poly, boundary, selectedEdges, selectedFace);
    // canonicalize() (run once on closure) rescales to an absolute size
    // unrelated to the mid-build shape's own growing scale -- re-fit the
    // camera right when that happens, not on every refresh (so the user's
    // own zoom/pan during ordinary construction is never fought).
    if (state.closed && !wasClosed) Render.frameShape(state.poly);
    wasClosed = state.closed;

    const hasFloor = state.poly.faces.length > 0;
    el('floorPanel').style.display = (!hasFloor && symmetryMode === null) ? '' : 'none';
    el('mainPanel').style.display = hasFloor ? '' : 'none';
    const showEdgePanel = hasFloor && selectedEdges.length === 1 && !state.closed;
    el('edgePanel').style.display = showEdgePanel ? '' : 'none';
    if (showEdgePanel) {
      // tryAutoAttachForced() above already resolved any single-option
      // case, so by construction whatever's left here is either a real
      // choice (2+ legal sizes) or a genuine dead end (0) -- never 1.
      const [a, b] = selectedEdges[0];
      const options = LegalMoves.attachOptionsForEdge(state.poly, a, b);
      const optsDiv = el('attachOptions');
      optsDiv.innerHTML = '';
      el('attachNone').style.display = options.length === 0 ? '' : 'none';
      for (const n of options) {
        const btn = document.createElement('button');
        btn.textContent = `${n}-gon`;
        btn.onclick = userAction(() => doAttach(n));
        optsDiv.appendChild(btn);
      }
    }
    el('mergePanel').style.display = (hasFloor && selectedEdges.length === 2 && !state.closed) ? '' : 'none';
    el('facePanel').style.display = (hasFloor && selectedFace != null) ? '' : 'none';
    el('surroundBlock').style.display = state.closed ? 'none' : '';
    el('sealPanel').style.display = (hasFloor && !state.closed && boundary.length >= 3) ? '' : 'none';
    el('exportOpenBtn').style.display = (hasFloor && !state.closed) ? '' : 'none';
    el('closedPanel').style.display = state.closed ? '' : 'none';
    el('axisPanel').style.display = (symmetryMode !== null && !state.closed) ? '' : 'none';

    if (symmetryMode !== null) {
      const statusEl = el('symmetryStatus');
      statusEl.style.display = '';
      statusEl.textContent = `Symmetry mode: ${symmetryMode}`;
      if (selectedAxis != null) {
        const pole = symmetryPoles[selectedAxis];
        el('axisInfo').textContent = `Selected: ${pole.k}-fold axis (dir ${pole.dir.map(x => x.toFixed(2)).join(', ')}) -- n must be a multiple of ${pole.k}.`;
        el('axisN').min = pole.k;
      } else {
        el('axisInfo').textContent = 'Click any colored axis marker to place an n-gon there (auto-replicated to its whole orbit).';
      }
    }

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
        btn.onclick = userAction(() => doSurround(s));
        strideDiv.appendChild(btn);
      }

      // Split-face corner pickers: option value = actual global vertex
      // index, label = its position around this face (0-based) so the
      // user can tell adjacent corners (invalid, no diagonal) from a real
      // diagonal at a glance.
      for (const selId of ['splitVA', 'splitVB']) {
        const sel = el(selId);
        const prevVal = sel.value;
        sel.innerHTML = '';
        f.forEach((vi, i) => {
          const opt = document.createElement('option');
          opt.value = vi;
          opt.textContent = `corner ${i} (v${vi})`;
          sel.appendChild(opt);
        });
        if (f.some(vi => String(vi) === prevVal)) sel.value = prevVal;
      }
      if (el('splitVA').value === el('splitVB').value) {
        el('splitVA').selectedIndex = 0;
        el('splitVB').selectedIndex = Math.floor(f.length / 2) % f.length;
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

  // Generic pole/group resolution for any mode -- axisPolesForGroup works
  // uniformly for all four (validated 2026-08-17 to exactly reproduce the
  // old hardcoded Octahedral/Pyritohedral pole lists, so there's no
  // separate code path needed per group anymore).
  function doEnableSymmetry(mode, dihedralN) {
    if (state.poly.faces.length > 0 || symmetryMode !== null) return; // only from the initial screen
    let elements, candidateDirs, label;
    if (mode === 'Octahedral') { elements = Symmetry.groupO(); candidateDirs = Symmetry.cubeCandidateDirections(); label = mode; }
    else if (mode === 'Pyritohedral') { elements = Symmetry.groupTh(); candidateDirs = Symmetry.cubeCandidateDirections(); label = mode; }
    else if (mode === 'Tetrahedral') { elements = Symmetry.groupT(); candidateDirs = Symmetry.cubeCandidateDirections(); label = mode; }
    else if (mode === 'Dihedral') { elements = Symmetry.groupD(dihedralN); candidateDirs = Symmetry.dihedralCandidateDirections(dihedralN); label = `Dihedral (n=${dihedralN})`; }
    else if (mode === 'Pyramidal') { elements = Symmetry.groupCnv(dihedralN); candidateDirs = Symmetry.cnvCandidateDirections(); label = `Pyramidal (n=${dihedralN})`; }
    else return;
    Builder.enableSymmetry(state, elements);
    symmetryMode = label;
    symmetryPoles = Symmetry.axisPolesForGroup(elements, candidateDirs);
    Render.setAxisPoles(symmetryPoles);
    refresh();
  }

  function doPlaceAxis() {
    if (selectedAxis == null) return;
    const pole = symmetryPoles[selectedAxis];
    const n = parseInt(el('axisN').value, 10);
    const rot = parseFloat(el('axisRot').value) || 0;
    const r = Builder.placeOnAxis(state, pole.dir, pole.k, n, undefined, rot);
    selectedAxis = null;
    if (!r.ok) { refresh('Rejected: ' + r.reason); return; }
    Render.frameShape(state.poly); // first placement(s) can be far outside the old default view
    let placedMsg;
    if (r.sealed > 0 && r.created > 0) {
      placedMsg = `sealed ${r.sealed} existing gap${r.sealed === 1 ? '' : 's'} and placed ${r.created} new`;
    } else if (r.sealed > 0) {
      placedMsg = `sealed ${r.sealed} existing gap${r.sealed === 1 ? '' : 's'} (no new geometry needed)`;
    } else {
      placedMsg = `placed, replicated to ${r.placed} equivalent axis position${r.placed === 1 ? '' : 's'}`;
    }
    if (r.closed) { refresh(`OK — ${placedMsg}, structure closed!`); return; }
    const f = Builder.symmetricApplyForcedMoves(state);
    if (f.count === 0) { refresh(`OK — ${placedMsg}.`); return; }
    const suffix = f.count === 1 ? '1 forced move' : f.count + ' forced moves';
    refresh(`OK — ${placedMsg}, then ${suffix} (merge/fill with no real choice)${f.closed ? ' — structure closed!' : '.'}`);
  }

  // After any action that changes the boundary, sweep for forced ("no real
  // choice") moves -- a vertex with no room left even for a triangle must
  // self-close, an open edge where every endpoint agrees only a triangle
  // fits gets one attached -- and fold that into the status message so the
  // user sees it happened. Applies until no more forced moves remain, the
  // shape closes, or the safety guard trips (see Builder.applyForcedMoves).
  function withForcedMoves(r, msgIfOk) {
    if (!r.ok) return { closed: r.closed, msg: 'Rejected: ' + r.reason };
    if (r.closed) return { closed: true, msg: msgIfOk + ', structure closed!' };
    const orbitSuffix = r.count ? ` (${r.count} orbit ${r.count === 1 ? 'copy' : 'copies'})` : '';
    // In symmetry mode, sweep with symmetricApplyForcedMoves (applies each
    // forced close across its whole orbit, same as every other symmetric
    // action) instead of the plain, non-symmetry-aware applyForcedMoves.
    const f = symmetryMode !== null ? Builder.symmetricApplyForcedMoves(state) : Builder.applyForcedMoves(state);
    if (f.count === 0) return { closed: false, msg: `OK — ${msgIfOk}${orbitSuffix}.` };
    const suffix = f.count === 1 ? '1 forced move' : f.count + ' forced moves';
    return { closed: f.closed, msg: `OK — ${msgIfOk}${orbitSuffix}, then ${suffix} (merge/fill with no real choice)${f.closed ? ' — structure closed!' : '.'}` };
  }

  function doAttach(n) {
    if (selectedEdges.length !== 1) return;
    const r = symmetryMode !== null
      ? Builder.symmetricAttach(state, selectedEdges[0][0], selectedEdges[0][1], n)
      : Builder.attachAndSettle(state, selectedEdges[0][0], selectedEdges[0][1], n);
    selectedEdges = [];
    const { msg } = withForcedMoves(r, 'attached');
    refresh(msg);
  }

  function doMerge() {
    if (selectedEdges.length !== 2) return;
    const r = symmetryMode !== null
      ? Builder.symmetricMerge(state, selectedEdges[0], selectedEdges[1])
      : Builder.mergeEdges(state, selectedEdges[0], selectedEdges[1]);
    selectedEdges = [];
    const { msg } = withForcedMoves(r, 'merged');
    refresh(msg);
  }

  function doBridge() {
    if (selectedEdges.length !== 2) return;
    const r = symmetryMode !== null
      ? Builder.symmetricBridgeEdges(state, selectedEdges[0], selectedEdges[1])
      : Builder.bridgeEdges(state, selectedEdges[0], selectedEdges[1]);
    selectedEdges = [];
    const { msg } = withForcedMoves(r, 'bridged');
    refresh(msg);
  }

  function doSeal() {
    const r = symmetryMode !== null ? Builder.symmetricSeal(state) : Builder.sealRemainingFace(state);
    selectedEdges = [];
    const { msg } = withForcedMoves(r, r.ok && r.count > 1 ? `sealed ${r.count} gaps` : 'sealed');
    refresh(msg);
  }

  function doSurround(stride) {
    if (selectedFace == null) return;
    const n = parseInt(el('surroundN').value, 10);
    const r = symmetryMode !== null
      ? Builder.symmetricSurroundFace(state, selectedFace, n, stride)
      : Builder.surroundFace(state, selectedFace, n, stride);
    selectedFace = null;
    const { msg } = withForcedMoves(r, r.ok ? `attached ${r.count}` : '');
    refresh(msg);
  }

  function doSplitEven() {
    if (selectedFace == null) return;
    const f = state.poly.faces[selectedFace];
    if (!f) return;
    el('splitVA').selectedIndex = 0;
    el('splitVB').selectedIndex = Math.floor(f.length / 2) % f.length;
  }

  function doSplitFace() {
    if (selectedFace == null) return;
    const vi = parseInt(el('splitVA').value, 10), vj = parseInt(el('splitVB').value, 10);
    const r = symmetryMode !== null
      ? Builder.symmetricSplitFace(state, selectedFace, vi, vj)
      : Builder.splitFace(state, selectedFace, vi, vj);
    selectedFace = null;
    if (!r.ok) { refresh('Rejected: ' + r.reason); return; }
    refresh(`OK — split${r.count > 1 ? ` ${r.count} faces (whole orbit)` : ''}${r.closed ? ', structure closed!' : '.'}`);
  }

  function doDeleteFace() {
    if (selectedFace == null) return;
    const r = symmetryMode !== null
      ? Builder.symmetricDeleteFace(state, selectedFace)
      : Builder.deleteFace(state, selectedFace);
    selectedFace = null;
    if (!r.ok) { refresh('Rejected: ' + r.reason); return; }
    refresh(`OK — deleted${r.count > 1 ? ` ${r.count} faces (whole orbit)` : ' face'}.`);
  }

  function doFlipAxisRot() {
    const n = parseInt(el('axisN').value, 10);
    if (!n) return;
    const step = 180 / n;
    const cur = parseFloat(el('axisRot').value) || 0;
    // Toggle between 0 and step, the two exactly-symmetric orientations a
    // mirror-bearing axis actually has (any other axis just ignores this --
    // rotation is unconstrained there, so flipping is harmless either way).
    el('axisRot').value = (Math.abs(cur) < 1e-6) ? step : 0;
  }

  function doUndo() {
    // Jump back to the last real user checkpoint (see beginCheckpoint's
    // comment), not just one internal Builder-level snapshot -- falls back
    // to a single plain undo if the checkpoint stack is empty (e.g. right
    // after Reset) so Undo still does SOMETHING sane rather than nothing.
    const target = checkpoints.length > 0 ? checkpoints.pop() : Math.max(0, state.history.length - 1);
    let guard = 0;
    while (state.history.length > target && guard++ < 1000) {
      if (!Builder.undo(state)) break;
    }
    selectedEdges = []; selectedFace = null; refresh();
  }
  function doReset() {
    Builder.reset(state);
    checkpoints = [];
    selectedEdges = []; selectedFace = null; selectedAxis = null;
    symmetryMode = null; symmetryPoles = null;
    Render.clearAxisPoles();
    refresh();
  }

  // Local file save, the user's own generated data, on the user's own
  // machine -- a plain client-side Blob download, same mechanism any
  // normal web page uses, no different than e.g. a spreadsheet app's
  // "export CSV" button.
  function doExportOff() {
    const text = Builder.toOFF(state.poly);
    const blob = new Blob([text], { type: 'text/plain' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = `nmj_${state.poly.verts.length}v_${state.poly.faces.length}f.off`;
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);
    URL.revokeObjectURL(url);
  }

  // Same plain client-side download as doExportOff, but for a still-open
  // (in-progress) shape: fills every remaining open boundary loop with
  // plain ear-clipped filler triangles first (Builder.closeForExport,
  // user's own real faces untouched), so it can be saved as a valid
  // closed .off even before the user is done. Per user request 2026-08-22.
  function doExportOpen() {
    const { poly, fillerFaces } = Builder.closeForExport(state.poly);
    const text = Builder.toOFF(poly);
    const blob = new Blob([text], { type: 'text/plain' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = `nmj_${poly.verts.length}v_${poly.faces.length}f_${fillerFaces}filler.off`;
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);
    URL.revokeObjectURL(url);
  }

  window.addEventListener('DOMContentLoaded', () => {
    const canvas = el('c');
    if (!Render.init(canvas)) {
      el('msg').textContent = 'WebGL unavailable in this browser.';
      return;
    }
    Render.onClickHandler(hit => {
      if (hit.type === 'axis') {
        selectedAxis = hit.poleIndex; selectedEdges = []; selectedFace = null;
        el('axisRot').value = 0; // fresh axis, don't carry over a stale rotation from a previous selection
      } else if (hit.type === 'edge') {
        selectedFace = null; selectedAxis = null;
        const idx = selectedEdges.findIndex(se => sameEdge(se, hit.edge));
        if (idx !== -1) {
          selectedEdges.splice(idx, 1); // clicking a selected edge again deselects it
        } else {
          selectedEdges.push(hit.edge);
          if (selectedEdges.length > 2) selectedEdges.shift(); // keep only the 2 most recent
        }
      } else if (hit.type === 'face') { selectedFace = hit.faceIndex; selectedEdges = []; selectedAxis = null; }
      else { selectedEdges = []; selectedFace = null; selectedAxis = null; }
      refresh();
    });

    // Manual "Fold more" and vertex dragging removed from the UI
    // (2026-08-17) -- automatic folding (relaxBuild's per-face-rigid
    // dihedral targeting) now handles this on its own, per user direction
    // once that was confirmed working well live. Builder.boostFold/
    // beginVertexDrag/setVertexPosition still exist, just unwired here.

    Render.loop();

    // Mutating actions go through `userAction()` (debounce guard + records
    // an undo checkpoint); undo/reset/export/UI-only controls just get the
    // plain debounce guard -- see beginCheckpoint's comment for why undo
    // itself must NOT push a checkpoint. Debounce rationale (2026-08-30):
    // a second click can land on WHATEVER static or dynamic element a
    // refresh() just placed at those same screen coordinates -- confirmed
    // live, a double-click's stray second click landed on the (at-the-time
    // unguarded) static "Seal remaining gap" button and still fired.
    el('createFloorBtn').addEventListener('click', userAction(doCreateFloor));
    el('symOctBtn').addEventListener('click', userAction(() => doEnableSymmetry('Octahedral')));
    el('symPyrBtn').addEventListener('click', userAction(() => doEnableSymmetry('Pyritohedral')));
    el('symTetBtn').addEventListener('click', userAction(() => doEnableSymmetry('Tetrahedral')));
    el('symDihBtn').addEventListener('click', userAction(() => doEnableSymmetry('Dihedral', parseInt(el('symDihN').value, 10))));
    el('symPyrCnvBtn').addEventListener('click', userAction(() => doEnableSymmetry('Pyramidal', parseInt(el('symPyrCnvN').value, 10))));
    el('axisPlaceBtn').addEventListener('click', userAction(doPlaceAxis));
    el('axisFlipBtn').addEventListener('click', guarded(doFlipAxisRot));
    el('deleteFaceBtn').addEventListener('click', userAction(doDeleteFace));
    el('splitEvenBtn').addEventListener('click', guarded(doSplitEven));
    el('splitFaceBtn').addEventListener('click', userAction(doSplitFace));
    el('mergeBtn').addEventListener('click', userAction(doMerge));
    el('bridgeBtn').addEventListener('click', userAction(doBridge));
    el('sealBtn').addEventListener('click', userAction(doSeal));
    el('undoBtn').addEventListener('click', guarded(doUndo));
    el('resetBtn').addEventListener('click', guarded(doReset));
    el('resetBtn2').addEventListener('click', guarded(doReset));
    el('exportOffBtn').addEventListener('click', guarded(doExportOff));
    el('exportOpenBtn').addEventListener('click', guarded(doExportOpen));

    // Keyboard shortcuts for the actions that would otherwise need a click
    // every single time -- a attach, m merge, s seal, u undo. Only fires
    // the ones whose panel is actually showing/relevant (same guard the
    // buttons themselves have: e.g. 'm' does nothing unless exactly 2
    // edges are already selected), and never while focus is in a text/number
    // input (so typing a face-size value doesn't get hijacked).
    window.addEventListener('keydown', e => {
      if (state.closed) return;
      const tag = document.activeElement && document.activeElement.tagName;
      if (tag === 'INPUT' || tag === 'TEXTAREA') return;
      const key = e.key.toLowerCase();
      // Ctrl/Cmd+Z checked BEFORE the generic modifier-key bailout below
      // (which exists so e.g. Ctrl+R/Ctrl+T etc. still reach the browser
      // untouched) -- this is the one modifier combo worth capturing,
      // since it's the standard undo shortcut everywhere else.
      if ((e.ctrlKey || e.metaKey) && !e.altKey && !e.shiftKey && key === 'z') {
        e.preventDefault(); guarded(doUndo)(); return;
      }
      if (e.metaKey || e.ctrlKey || e.altKey) return;
      switch (key) {
        case 'm': if (selectedEdges.length === 2) { e.preventDefault(); userAction(doMerge)(); } break;
        case 's': e.preventDefault(); userAction(doSeal)(); break;
        case 'u': e.preventDefault(); guarded(doUndo)(); break;
        case 'delete':
          if (selectedFace != null) { e.preventDefault(); userAction(doDeleteFace)(); }
          break;
      }
    });

    refresh();
  });
})();
