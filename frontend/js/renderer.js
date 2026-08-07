/**
 * ros2-dds-viewer — Canvas 2D Map Renderer
 * Renders all map layers, LiDAR scan, footprint, nav path,
 * waypoints, and interactive overlays onto a single <canvas>.
 *
 * Coordinate system:
 *  - Canvas origin = top-left corner
 *  - Map origin    = bottom-left (ROS convention, Y up)
 *  - View matrix   = pan + scale transform
 */

const Renderer = (() => {
  'use strict';

  // ── State ────────────────────────────────────────────────────────────────
  let canvas, ctx;
  let W = 0, H = 0;

  // View transform
  const view = { x: 0, y: 0, scale: 80.0 }; // pixels per meter

  // Layer data
  const layers = {
    staticMap:     null,  // { img: ImageBitmap, meta: {...} }
    globalCostmap: null,
    localCostmap:  null,
    scan:          null,  // { frame_id, points: [[x,y],...] }
    footprint:     null,  // { frame_id, points: [[x,y],...] }
    path:          null,  // { frame_id, points: [[x,y],...] }
    waypoints:     [],    // [{x,y,yaw}, ...]
  };

  // TF tree: child_frame → { parent, tx, ty, yaw }
  let tfFrames = {};
  let fixedFrame = 'map';

  // Layer visibility toggles
  const visible = {
    staticMap:     true,
    globalCostmap: false,
    localCostmap:  true,
    scan:          true,
    footprint:     true,
    path:          true,
    waypoints:     true,
    grid:          true,
  };

  // Interaction
  const interact = {
    mode:        'none',  // 'none' | 'pose' | 'goal' | 'waypoint'
    dragStart:   null,    // {wx, wy} world coords
    dragCurrent: null,    // {wx, wy}
    dragging:    false,
    panning:     false,
    lastMouse:   null,
  };

  // Callbacks
  let onPoseSelected = null; // (mode, wx, wy, yaw) => void

  // ── Init ─────────────────────────────────────────────────────────────────
  function init(canvasEl) {
    canvas = canvasEl;
    ctx = canvas.getContext('2d');
    _resize();
    window.addEventListener('resize', _resize);
    _bindMouse();
    _loop();
  }

  function _resize() {
    canvas.width  = canvas.offsetWidth  * window.devicePixelRatio;
    canvas.height = canvas.offsetHeight * window.devicePixelRatio;
    ctx.scale(window.devicePixelRatio, window.devicePixelRatio);
    W = canvas.offsetWidth;
    H = canvas.offsetHeight;
    render();
  }

  // ── TF transform helpers ─────────────────────────────────────────────────
  function _buildChain(frame) {
    const chain = [];
    let curr = frame;
    const visited = new Set([curr]);
    while (tfFrames[curr]) {
      const tf = tfFrames[curr];
      chain.push(tf);
      if (tf.parent === fixedFrame || visited.has(tf.parent)) break;
      curr = tf.parent;
      visited.add(curr);
    }
    return chain;
  }

  function _transformPoint(wx, wy, sourceFrame) {
    if (sourceFrame === fixedFrame) return { x: wx, y: wy };
    const chain = _buildChain(sourceFrame);
    let x = wx, y = wy;
    for (const tf of chain) {
      const c = Math.cos(tf.yaw), s = Math.sin(tf.yaw);
      const nx = c * x - s * y + tf.tx;
      const ny = s * x + c * y + tf.ty;
      x = nx; y = ny;
      if (tf.parent === fixedFrame) break;
    }
    return { x, y };
  }

  function _transformPoints(points, sourceFrame) {
    if (sourceFrame === fixedFrame || !points.length) return points;
    return points.map(([wx, wy]) => {
      const { x, y } = _transformPoint(wx, wy, sourceFrame);
      return [x, y];
    });
  }

  // ── World ↔ Canvas projection ─────────────────────────────────────────────
  function worldToCanvas(wx, wy) {
    return {
      cx: view.x + wx * view.scale,
      cy: view.y - wy * view.scale   // flip Y (ROS Y-up → canvas Y-down)
    };
  }

  function canvasToWorld(cx, cy) {
    return {
      wx: (cx - view.x) / view.scale,
      wy: -(cy - view.y) / view.scale
    };
  }

  // ── Render loop ───────────────────────────────────────────────────────────
  let _rafId = null;
  let _dirty = true;

  function _loop() {
    _rafId = requestAnimationFrame(_loop);
    if (_dirty) {
      render();
      _dirty = false;
    }
  }

  function markDirty() { _dirty = true; }

  // ── Main render ───────────────────────────────────────────────────────────
  function render() {
    if (!ctx) return;
    ctx.save();
    ctx.setTransform(1, 0, 0, 1, 0, 0);

    // Background
    ctx.fillStyle = '#020617';
    ctx.fillRect(0, 0, canvas.width / window.devicePixelRatio, canvas.height / window.devicePixelRatio);
    ctx.restore();

    ctx.save();
    // Don't scale by devicePixelRatio here — we draw in logical CSS px

    if (visible.grid) _drawGrid();
    if (visible.staticMap && layers.staticMap) _drawMapLayer(layers.staticMap);
    if (visible.globalCostmap && layers.globalCostmap) _drawMapLayer(layers.globalCostmap);
    if (visible.localCostmap && layers.localCostmap) _drawMapLayer(layers.localCostmap);
    if (visible.path && layers.path) _drawPath();
    if (visible.scan && layers.scan) _drawScan();
    if (visible.footprint && layers.footprint) _drawFootprint();
    _drawRobotAxes();
    if (visible.waypoints) _drawWaypoints();
    _drawInteractionGizmo();
    _drawHUD();

    ctx.restore();
  }

  // ── Grid ─────────────────────────────────────────────────────────────────
  function _drawGrid() {
    const step = 1.0; // 1 meter
    const range = 20; // ±20 m
    ctx.save();
    ctx.strokeStyle = 'rgba(51, 65, 85, 0.35)';
    ctx.lineWidth = 0.5;
    ctx.setLineDash([4, 8]);

    for (let xw = -range; xw <= range; xw += step) {
      const { cx: x0, cy: y0 } = worldToCanvas(xw, -range);
      const { cx: x1, cy: y1 } = worldToCanvas(xw,  range);
      ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x1, y1); ctx.stroke();
    }
    for (let yw = -range; yw <= range; yw += step) {
      const { cx: x0, cy: y0 } = worldToCanvas(-range, yw);
      const { cx: x1, cy: y1 } = worldToCanvas( range, yw);
      ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x1, y1); ctx.stroke();
    }

    // Origin axes
    ctx.setLineDash([]);
    ctx.lineWidth = 1;
    ctx.strokeStyle = 'rgba(239, 68, 68, 0.5)';
    const { cx: ox, cy: oy } = worldToCanvas(0, 0);
    const { cx: ax, cy: ay } = worldToCanvas(1, 0);
    ctx.beginPath(); ctx.moveTo(ox, oy); ctx.lineTo(ax, ay); ctx.stroke();

    ctx.strokeStyle = 'rgba(34, 197, 94, 0.5)';
    const { cx: bx, cy: by } = worldToCanvas(0, 1);
    ctx.beginPath(); ctx.moveTo(ox, oy); ctx.lineTo(bx, by); ctx.stroke();

    ctx.restore();
  }

  // ── Map layer (ImageBitmap + origin transform) ────────────────────────────
  function _drawMapLayer(layer) {
    const { img, meta } = layer;
    if (!img) return;

    const { origin_x, origin_y, origin_yaw, resolution, raw_width, raw_height } = meta;
    // Pixel size in canvas pixels
    const pw = raw_width  * resolution * view.scale;
    const ph = raw_height * resolution * view.scale;

    ctx.save();
    // Translate to origin in canvas space
    const { cx, cy } = worldToCanvas(origin_x, origin_y);
    ctx.translate(cx, cy);
    ctx.rotate(-origin_yaw);         // ROS map rotation
    ctx.scale(1, -1);                // Flip Y (ROS Y-up)
    ctx.drawImage(img, 0, 0, pw, ph);
    ctx.restore();
  }

  // ── LiDAR scan ───────────────────────────────────────────────────────────
  function _drawScan() {
    const { frame_id, points } = layers.scan;
    const pts = _transformPoints(points, frame_id);
    ctx.save();
    for (const [wx, wy] of pts) {
      const { cx, cy } = worldToCanvas(wx, wy);
      const dist = Math.hypot(wx, wy);
      const norm = Math.min(1.0, dist / 6.0);
      const g = Math.round(220 + 35 * (1 - norm));
      const b = Math.round(20 * (1 - norm));
      ctx.fillStyle = `rgba(255,${g},${b},0.9)`;
      ctx.beginPath();
      ctx.arc(cx, cy, 2.5, 0, Math.PI * 2);
      ctx.fill();
    }
    ctx.restore();
  }

  // ── Robot footprint ───────────────────────────────────────────────────────
  function _drawFootprint() {
    const { frame_id, points } = layers.footprint;
    const pts = _transformPoints(points, frame_id);
    if (pts.length < 3) return;

    const canvasPts = pts.map(([wx, wy]) => worldToCanvas(wx, wy));
    ctx.save();
    ctx.beginPath();
    ctx.moveTo(canvasPts[0].cx, canvasPts[0].cy);
    for (let i = 1; i < canvasPts.length; i++) {
      ctx.lineTo(canvasPts[i].cx, canvasPts[i].cy);
    }
    ctx.closePath();
    ctx.strokeStyle = 'rgba(45, 212, 191, 0.9)';
    ctx.lineWidth = 2.5;
    ctx.fillStyle  = 'rgba(45, 212, 191, 0.12)';
    ctx.fill();
    ctx.stroke();
    ctx.restore();
  }

  // ── Nav path ─────────────────────────────────────────────────────────────
  function _drawPath() {
    const { frame_id, points } = layers.path;
    const pts = _transformPoints(points, frame_id);
    if (pts.length < 2) return;

    ctx.save();
    ctx.strokeStyle = 'rgba(34, 197, 94, 0.85)';
    ctx.lineWidth = 3;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';

    ctx.beginPath();
    const { cx: sx, cy: sy } = worldToCanvas(pts[0][0], pts[0][1]);
    ctx.moveTo(sx, sy);
    for (let i = 1; i < pts.length; i++) {
      const { cx, cy } = worldToCanvas(pts[i][0], pts[i][1]);
      ctx.lineTo(cx, cy);
    }
    ctx.stroke();

    // Dot markers every N points
    const step = Math.max(1, Math.floor(pts.length / 25));
    ctx.fillStyle = 'rgba(74, 222, 128, 0.9)';
    for (let i = 0; i < pts.length; i += step) {
      const { cx, cy } = worldToCanvas(pts[i][0], pts[i][1]);
      ctx.beginPath(); ctx.arc(cx, cy, 3, 0, Math.PI * 2); ctx.fill();
    }
    ctx.restore();
  }

  // ── Robot axes ────────────────────────────────────────────────────────────
  function _drawRobotAxes() {
    // Only draw if we have a base_link transform
    const bl = tfFrames['base_link'] || tfFrames['base_footprint'];
    if (!bl) return;
    const { x: wx, y: wy } = _transformPoint(0, 0, 'base_link');
    const yaw = _getWorldYaw('base_link');

    const L = 0.4; // axis length in meters
    const { cx: ox, cy: oy } = worldToCanvas(wx, wy);
    const { cx: xx, cy: xy } = worldToCanvas(
      wx + L * Math.cos(yaw), wy + L * Math.sin(yaw)
    );
    const { cx: yx, cy: yy } = worldToCanvas(
      wx + L * Math.cos(yaw + Math.PI / 2),
      wy + L * Math.sin(yaw + Math.PI / 2)
    );

    ctx.save();
    ctx.lineWidth = 2.5; ctx.lineCap = 'round';
    ctx.strokeStyle = 'rgb(255,90,90)';
    ctx.beginPath(); ctx.moveTo(ox, oy); ctx.lineTo(xx, xy); ctx.stroke();
    ctx.strokeStyle = 'rgb(45,212,191)';
    ctx.beginPath(); ctx.moveTo(ox, oy); ctx.lineTo(yx, yy); ctx.stroke();
    ctx.restore();
  }

  function _getWorldYaw(frame) {
    let yaw = 0;
    let curr = frame;
    const visited = new Set([curr]);
    while (tfFrames[curr]) {
      const tf = tfFrames[curr];
      yaw += tf.yaw;
      if (tf.parent === fixedFrame || visited.has(tf.parent)) break;
      curr = tf.parent;
      visited.add(curr);
    }
    return yaw;
  }

  // ── Waypoints ─────────────────────────────────────────────────────────────
  function _drawWaypoints() {
    const wpts = layers.waypoints;
    if (!wpts.length) return;

    ctx.save();
    // Path line
    if (wpts.length >= 2) {
      ctx.strokeStyle = 'rgba(56, 189, 248, 0.5)';
      ctx.lineWidth = 1.5;
      ctx.setLineDash([6, 6]);
      ctx.beginPath();
      for (let i = 0; i < wpts.length; i++) {
        const { cx, cy } = worldToCanvas(wpts[i].x, wpts[i].y);
        i === 0 ? ctx.moveTo(cx, cy) : ctx.lineTo(cx, cy);
      }
      ctx.stroke();
      ctx.setLineDash([]);
    }

    // Waypoint circles + numbers
    for (let i = 0; i < wpts.length; i++) {
      const { x, y, yaw } = wpts[i];
      const { cx, cy } = worldToCanvas(x, y);

      // Circle
      ctx.beginPath(); ctx.arc(cx, cy, 12, 0, Math.PI * 2);
      ctx.fillStyle = 'rgba(56, 189, 248, 0.85)';
      ctx.strokeStyle = '#fff';
      ctx.lineWidth = 1.5;
      ctx.fill(); ctx.stroke();

      // Number
      ctx.fillStyle = '#fff';
      ctx.font = 'bold 9px "Fira Code", monospace';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(String(i + 1), cx, cy);

      // Yaw arrow
      const { cx: ax, cy: ay } = worldToCanvas(
        x + 0.6 * Math.cos(yaw), y + 0.6 * Math.sin(yaw)
      );
      ctx.strokeStyle = 'rgba(250, 204, 21, 0.9)';
      ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(ax, ay); ctx.stroke();
    }

    ctx.restore();
  }

  // ── Interaction gizmo (pose picker) ──────────────────────────────────────
  function _drawInteractionGizmo() {
    if (!interact.dragging || !interact.dragStart) return;
    const { wx: sx, wy: sy } = interact.dragStart;
    const { cx: ox, cy: oy } = worldToCanvas(sx, sy);

    let color;
    if (interact.mode === 'pose')     color = '#22c55e';
    else if (interact.mode === 'goal') color = '#ef4444';
    else                               color = '#38bdf8';

    ctx.save();

    // Circle
    ctx.beginPath(); ctx.arc(ox, oy, 16, 0, Math.PI * 2);
    ctx.strokeStyle = color;
    ctx.lineWidth = 2;
    ctx.setLineDash([4, 4]);
    ctx.fillStyle = color + '20';
    ctx.fill(); ctx.stroke();
    ctx.setLineDash([]);

    // Arrow
    if (interact.dragCurrent) {
      const { wx: ex, wy: ey } = interact.dragCurrent;
      const { cx: ax, cy: ay } = worldToCanvas(ex, ey);
      ctx.strokeStyle = color;
      ctx.lineWidth = 3;
      ctx.beginPath(); ctx.moveTo(ox, oy); ctx.lineTo(ax, ay); ctx.stroke();

      // Arrowhead
      const angle = Math.atan2(ay - oy, ax - ox);
      const alen = 10;
      ctx.beginPath();
      ctx.moveTo(ax, ay);
      ctx.lineTo(
        ax - alen * Math.cos(angle - 0.4),
        ay - alen * Math.sin(angle - 0.4)
      );
      ctx.moveTo(ax, ay);
      ctx.lineTo(
        ax - alen * Math.cos(angle + 0.4),
        ay - alen * Math.sin(angle + 0.4)
      );
      ctx.stroke();
    }

    ctx.restore();
  }

  // ── HUD ───────────────────────────────────────────────────────────────────
  function _drawHUD() {
    // HUD is rendered in HTML overlay #hud — nothing to draw on canvas
  }

  // ── Mouse interaction ─────────────────────────────────────────────────────
  function _bindMouse() {
    canvas.addEventListener('mousedown',  _onMouseDown);
    canvas.addEventListener('mousemove',  _onMouseMove);
    canvas.addEventListener('mouseup',    _onMouseUp);
    canvas.addEventListener('wheel',      _onWheel, { passive: false });
    canvas.addEventListener('contextmenu', e => e.preventDefault());
  }

  function _getMouseWorld(e) {
    const rect = canvas.getBoundingClientRect();
    const cx = e.clientX - rect.left;
    const cy = e.clientY - rect.top;
    return { wx: (cx - view.x) / view.scale, wy: -(cy - view.y) / view.scale };
  }

  function _onMouseDown(e) {
    e.preventDefault();
    const pos = _getMouseWorld(e);

    if (interact.mode !== 'none' && e.button === 0) {
      // Pose selection: start drag
      interact.dragStart   = pos;
      interact.dragCurrent = pos;
      interact.dragging    = true;
    } else if (e.button === 1 || e.button === 2) {
      // Pan: middle or right button
      interact.panning  = true;
      interact.lastMouse = { x: e.clientX, y: e.clientY };
    } else if (e.button === 0 && interact.mode === 'none') {
      // Pan: left button when no mode
      interact.panning  = true;
      interact.lastMouse = { x: e.clientX, y: e.clientY };
    }
  }

  function _onMouseMove(e) {
    if (interact.dragging) {
      interact.dragCurrent = _getMouseWorld(e);
      markDirty();
      return;
    }
    if (interact.panning && interact.lastMouse) {
      const dx = e.clientX - interact.lastMouse.x;
      const dy = e.clientY - interact.lastMouse.y;
      view.x += dx;
      view.y += dy;
      interact.lastMouse = { x: e.clientX, y: e.clientY };
      markDirty();
    }
  }

  function _onMouseUp(e) {
    if (interact.dragging && interact.dragStart && e.button === 0) {
      const { wx: sx, wy: sy } = interact.dragStart;
      let yaw = 0;
      if (interact.dragCurrent) {
        const { wx: ex, wy: ey } = interact.dragCurrent;
        const dx = ex - sx, dy = ey - sy;
        if (Math.hypot(dx, dy) > 0.1) yaw = Math.atan2(dy, dx);
      }
      if (onPoseSelected) onPoseSelected(interact.mode, sx, sy, yaw);
      interact.dragging    = false;
      interact.dragStart   = null;
      interact.dragCurrent = null;
      markDirty();
    }
    interact.panning  = false;
    interact.lastMouse = null;
  }

  function _onWheel(e) {
    e.preventDefault();
    const rect = canvas.getBoundingClientRect();
    const mx = e.clientX - rect.left;
    const my = e.clientY - rect.top;
    const factor = e.deltaY < 0 ? 1.12 : (1 / 1.12);
    // Zoom toward cursor
    view.x = mx + (view.x - mx) * factor;
    view.y = my + (view.y - my) * factor;
    view.scale = Math.max(5, Math.min(600, view.scale * factor));
    markDirty();
  }

  // ── Data update methods ───────────────────────────────────────────────────
  async function updateMap(msg) {
    // Decode base64 PNG → ImageBitmap
    const b64 = msg.data_b64;
    const binary = atob(b64);
    const bytes = new Uint8Array(binary.length);
    for (let i = 0; i < binary.length; i++) bytes[i] = binary.charCodeAt(i);
    const blob = new Blob([bytes], { type: 'image/png' });
    const img  = await createImageBitmap(blob);

    const meta = {
      resolution:  msg.resolution,
      raw_width:   msg.raw_width,
      raw_height:  msg.raw_height,
      origin_x:    msg.origin_x,
      origin_y:    msg.origin_y,
      origin_yaw:  msg.origin_yaw || 0,
      frame_id:    msg.frame_id,
    };

    if (msg.layer === 'static') {
      const isFirst = !layers.staticMap;
      layers.staticMap = { img, meta };
      if (isFirst) autoFitMap(meta);
    } else if (msg.layer === 'global_costmap') {
      layers.globalCostmap = { img, meta };
    } else {
      layers.localCostmap = { img, meta };
    }
    markDirty();
  }

  function autoFitMap(meta) {
    const wm = meta.raw_width  * meta.resolution;
    const hm = meta.raw_height * meta.resolution;
    const cx = meta.origin_x + wm / 2;
    const cy = meta.origin_y + hm / 2;
    const scaleW = (W * 0.85) / wm;
    const scaleH = (H * 0.85) / hm;
    view.scale = Math.min(scaleW, scaleH);
    view.x = W / 2 - cx * view.scale;
    view.y = H / 2 + cy * view.scale;
    markDirty();
  }

  function updateScan(msg) {
    layers.scan = msg;
    markDirty();
  }

  function updateFootprint(msg) {
    layers.footprint = msg;
    markDirty();
  }

  function updatePath(msg) {
    layers.path = msg;
    markDirty();
  }

  function updateTF(msg) {
    // Merge frames
    Object.assign(tfFrames, msg.frames);
    markDirty();
  }

  function setWaypoints(wpts) {
    layers.waypoints = wpts;
    markDirty();
  }

  function setVisible(layerName, val) {
    if (layerName in visible) {
      visible[layerName] = val;
      markDirty();
    }
  }

  function setInteractionMode(mode) {
    interact.mode     = mode;
    interact.dragging = false;
    interact.dragStart = null;
    markDirty();
  }

  function setOnPoseSelected(cb) {
    onPoseSelected = cb;
  }

  function setFixedFrame(frame) {
    fixedFrame = frame;
    markDirty();
  }

  function resetView() {
    if (layers.staticMap) {
      autoFitMap(layers.staticMap.meta);
    } else {
      view.x = W / 2; view.y = H / 2; view.scale = 80;
      markDirty();
    }
  }

  function getKnownFrames() {
    return Object.keys(tfFrames);
  }

  // ── Public API ────────────────────────────────────────────────────────────
  return {
    init,
    render,
    markDirty,
    updateMap,
    updateScan,
    updateFootprint,
    updatePath,
    updateTF,
    setWaypoints,
    setVisible,
    setInteractionMode,
    setOnPoseSelected,
    setFixedFrame,
    resetView,
    getKnownFrames,
    get fixedFrame() { return fixedFrame; },
    get waypoints()  { return layers.waypoints; },
  };
})();
