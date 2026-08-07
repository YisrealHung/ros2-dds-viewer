/**
 * ros2-dds-viewer — Controls Panel Logic
 * Manages all UI control interactions:
 *  - Mode selection (Nav2 / SLAM)
 *  - Localization lock state
 *  - Navigation status badge
 *  - Waypoint list management
 *  - Event log
 *  - Layer toggle checkboxes
 */

const Controls = (() => {
  'use strict';

  // ── State ──────────────────────────────────────────────────────────────
  let appMode = 'navigation'; // 'navigation' | 'slam'
  let isLocalized = false;
  let lastStatusCode = -1;
  let waypoints = [];
  let sendCommand = null; // injected from app.js

  // ── Init ───────────────────────────────────────────────────────────────
  function init(sendCb) {
    sendCommand = sendCb;
    _bindEvents();
    _applyMode('navigation');
    _updateLocalizationLock(false);
  }

  // ── Event bindings ─────────────────────────────────────────────────────
  function _bindEvents() {
    // Mode dialog
    document.getElementById('btn-mode-nav').addEventListener('click', () => {
      _initDdsAndApplyMode('navigation');
    });
    document.getElementById('btn-mode-slam').addEventListener('click', () => {
      _initDdsAndApplyMode('slam');
    });

    // App mode combo
    document.getElementById('combo-mode').addEventListener('change', e => {
      _applyMode(e.target.value);
    });

    // Fixed frame
    document.getElementById('combo-frame').addEventListener('change', e => {
      Renderer.setFixedFrame(e.target.value);
      log(`Fixed Frame → ${e.target.value}`, 'info');
    });

    // Reset view
    document.getElementById('btn-reset-view').addEventListener('click', () => {
      Renderer.resetView();
      log('View reset to map extent', 'default');
    });

    // Layer checkboxes
    const checks = {
      'chk-static-map':     'staticMap',
      'chk-footprint':      'footprint',
      'chk-global-costmap': 'globalCostmap',
      'chk-local-costmap':  'localCostmap',
      'chk-nav-path':       'path',
      'chk-scan':           'scan',
      'chk-grid':           'grid',
    };
    for (const [id, layer] of Object.entries(checks)) {
      const el = document.getElementById(id);
      if (el) el.addEventListener('change', e => Renderer.setVisible(layer, e.target.checked));
    }

    // 2D Pose Estimate
    document.getElementById('btn-pose').addEventListener('click', () => {
      _setInteractionMode('pose');
    });

    // Nav2 Goal
    document.getElementById('btn-goal').addEventListener('click', () => {
      _setInteractionMode('goal');
    });

    // Cancel nav
    document.getElementById('btn-cancel-nav').addEventListener('click', () => {
      sendCommand({ cmd: 'cancel_navigation' });
      log('Cancel navigation sent', 'warn');
    });

    // Add waypoint
    document.getElementById('btn-add-wpt').addEventListener('click', () => {
      _setInteractionMode('waypoint');
    });

    // Clear waypoints
    document.getElementById('btn-clear-wpts').addEventListener('click', () => {
      waypoints = [];
      Renderer.setWaypoints(waypoints);
      _renderWaypointList();
      log('All waypoints cleared', 'default');
    });

    // Follow waypoints
    document.getElementById('btn-follow-wpts').addEventListener('click', () => {
      if (!waypoints.length) { log('No waypoints set!', 'warn'); return; }
      sendCommand({
        cmd: 'follow_waypoints',
        waypoints: waypoints.map(w => ({ x: w.x, y: w.y, yaw: w.yaw })),
        frame_id: Renderer.fixedFrame
      });
      _setNavigatingState(true, `Waypoint Following (${waypoints.length} pts)`);
      log(`Waypoint Following → ${waypoints.length} waypoints dispatched`, 'success');
    });

    // Nav through poses
    document.getElementById('btn-through-poses').addEventListener('click', () => {
      if (!waypoints.length) { log('No waypoints set!', 'warn'); return; }
      sendCommand({
        cmd: 'nav_through_poses',
        waypoints: waypoints.map(w => ({ x: w.x, y: w.y, yaw: w.yaw })),
        frame_id: Renderer.fixedFrame
      });
      _setNavigatingState(true, `Nav Through Poses (${waypoints.length} pts)`);
      log(`Nav Through Poses → ${waypoints.length} waypoints dispatched`, 'info');
    });

    // Teleop buttons
    const teleop = {
      'btn-fwd':   [ 1.0,  0.0],
      'btn-back':  [-1.0,  0.0],
      'btn-left':  [ 0.0,  1.0],
      'btn-right': [ 0.0, -1.0],
    };
    for (const [id, [lx, az]] of Object.entries(teleop)) {
      const btn = document.getElementById(id);
      if (!btn) continue;
      btn.addEventListener('mousedown', () => sendCommand({
        cmd: 'cmd_vel',
        linear_x: lx * _linearSpeed(),
        angular_z: az * _angularSpeed()
      }));
      btn.addEventListener('mouseup',   () => sendCommand({ cmd: 'stop_cmd_vel' }));
      btn.addEventListener('mouseleave',() => sendCommand({ cmd: 'stop_cmd_vel' }));
    }

    document.getElementById('btn-estop').addEventListener('click', () => {
      sendCommand({ cmd: 'stop_cmd_vel' });
    });

    // Keyboard teleop
    const keyMap = {
      'ArrowUp':    'btn-fwd',
      'ArrowDown':  'btn-back',
      'ArrowLeft':  'btn-left',
      'ArrowRight': 'btn-right',
    };
    const pressed = new Set();
    window.addEventListener('keydown', e => {
      if (appMode !== 'slam') return;
      if (e.code in keyMap && !pressed.has(e.code)) {
        pressed.add(e.code);
        document.getElementById(keyMap[e.code])?.dispatchEvent(new MouseEvent('mousedown'));
      }
      if (e.code === 'Space') {
        e.preventDefault();
        sendCommand({ cmd: 'stop_cmd_vel' });
      }
    });
    window.addEventListener('keyup', e => {
      if (e.code in keyMap) {
        pressed.delete(e.code);
        document.getElementById(keyMap[e.code])?.dispatchEvent(new MouseEvent('mouseup'));
      }
    });

    // Clear log
    document.getElementById('btn-clear-log').addEventListener('click', () => {
      document.getElementById('log-list').innerHTML = '';
    });

    // Renderer pose callback
    Renderer.setOnPoseSelected((mode, wx, wy, yaw) => {
      _onPoseSelected(mode, wx, wy, yaw);
    });
  }

  function _linearSpeed()  { return parseFloat(document.getElementById('spin-linear')?.value  || '0.2'); }
  function _angularSpeed() { return parseFloat(document.getElementById('spin-angular')?.value || '0.5'); }

  // ── Pose selection callback ────────────────────────────────────────────
  function _onPoseSelected(mode, wx, wy, yaw) {
    const frame = Renderer.fixedFrame;
    const deg   = (yaw * 180 / Math.PI).toFixed(1);

    if (mode === 'pose') {
      sendCommand({ cmd: 'publish_initial_pose', x: wx, y: wy, yaw, frame_id: frame });
      _updateLocalizationLock(true);
      Renderer.setInteractionMode('none');
      _setBtn('btn-pose', false);
      log(`Initial pose set @ (${wx.toFixed(2)}, ${wy.toFixed(2)}, ${deg}°) — All features unlocked!`, 'success');

    } else if (mode === 'goal') {
      sendCommand({ cmd: 'publish_goal_pose', x: wx, y: wy, yaw, frame_id: frame });
      Renderer.setInteractionMode('none');
      _setBtn('btn-goal', false);
      log(`Nav2 Goal → (${wx.toFixed(2)}, ${wy.toFixed(2)}, ${deg}°)`, 'warn');

    } else if (mode === 'waypoint') {
      waypoints.push({ x: wx, y: wy, yaw });
      Renderer.setWaypoints(waypoints);
      _renderWaypointList();
      log(`Waypoint W${waypoints.length} added @ (${wx.toFixed(2)}, ${wy.toFixed(2)})`, 'info');
      // Keep in waypoint mode for continuous adding
    }
  }

  // ── Interaction mode ───────────────────────────────────────────────────
  function _setInteractionMode(mode) {
    Renderer.setInteractionMode(mode);
    // Toggle button active states
    ['btn-pose', 'btn-goal', 'btn-add-wpt'].forEach(id => _setBtn(id, false));
    const map = { pose: 'btn-pose', goal: 'btn-goal', waypoint: 'btn-add-wpt' };
    if (map[mode]) _setBtn(map[mode], true);
    // CSS cursor
    document.body.classList.toggle('mode-pose',     mode === 'pose');
    document.body.classList.toggle('mode-goal',     mode === 'goal');
    document.body.classList.toggle('mode-waypoint', mode === 'waypoint');
  }

  function _setBtn(id, active) {
    const el = document.getElementById(id);
    if (el) el.classList.toggle('active', active);
  }

  // ── App mode ───────────────────────────────────────────────────────────
  function _initDdsAndApplyMode(mode) {
    const ip = document.getElementById('network-select').value;
    const peer = document.getElementById('peer-input').value || '192.168.50.1';
    
    // Send init command to backend
    if (sendCommand) {
      sendCommand({ cmd: 'init_dds', mode: mode, ip: ip, peer: peer });
      log(`Initialize DDS requested on ${ip} (Peer: ${peer})`, 'info');
    }
    
    _applyMode(mode);
    _closeDialog();
  }

  function _applyMode(mode) {
    appMode = mode;
    const isSLAM = mode === 'slam';

    document.getElementById('nav-panel').classList.toggle('hidden', isSLAM);
    document.getElementById('wpt-panel').classList.toggle('hidden', isSLAM);
    document.getElementById('teleop-panel').classList.toggle('hidden', !isSLAM);

    const combo = document.getElementById('combo-mode');
    if (combo) combo.value = mode;

    if (isSLAM) {
      // SLAM mode: auto-unlock all layers
      _updateLocalizationLock(true);
      isLocalized = true;
      setStatus('🗺️ SLAM 建圖模式 — /cmd_vel 實時控制中', 'status-localized');
      log('Switched to SLAM Mapping mode', 'success');
    } else {
      _updateLocalizationLock(isLocalized);
      log('Switched to Nav2 Navigation mode', 'info');
    }
  }

  function _closeDialog() {
    const dlg = document.getElementById('mode-dialog-overlay');
    if (dlg) {
      dlg.style.animation = 'overlayIn 0.2s ease reverse';
      setTimeout(() => dlg.classList.add('hidden'), 200);
    }
  }

  // ── Localization lock ──────────────────────────────────────────────────
  function _updateLocalizationLock(unlocked) {
    isLocalized = unlocked;

    const lockEls  = document.querySelectorAll('[data-lock="true"]');
    const layerEls = document.querySelectorAll('[data-lock-layer="true"]');

    lockEls.forEach(el => {
      el.disabled = !unlocked;
      el.parentElement?.classList.toggle('disabled', !unlocked);
    });
    layerEls.forEach(el => {
      el.disabled = !unlocked;
      el.closest('.checkbox-item')?.classList.toggle('disabled', !unlocked);
    });

    if (!unlocked) {
      setStatus('🔒 請點擊「2D Pose Estimate」完成機器人初始定位', 'status-locked');
    } else if (appMode !== 'slam') {
      setStatus('📍 已完成初始定位，所有功能已解鎖！', 'status-localized');
    }
  }

  // ── Navigation state ───────────────────────────────────────────────────
  function _setNavigatingState(navigating, label = '') {
    const followBtn  = document.getElementById('btn-follow-wpts');
    const throughBtn = document.getElementById('btn-through-poses');
    const poseBtn    = document.getElementById('btn-pose');
    const goalBtn    = document.getElementById('btn-goal');
    const addBtn     = document.getElementById('btn-add-wpt');

    if (navigating) {
      if (followBtn)  { followBtn.disabled  = true; followBtn.textContent  = `⏳ ${label}`; }
      if (throughBtn) { throughBtn.disabled = true; throughBtn.textContent = `⏳ ${label}`; }
      if (poseBtn)    poseBtn.disabled  = true;
      if (goalBtn)    goalBtn.disabled  = true;
      if (addBtn)     addBtn.disabled   = true;
    } else {
      if (followBtn)  { followBtn.disabled  = false; followBtn.textContent  = '🚩 Waypoint Following'; }
      if (throughBtn) { throughBtn.disabled = false; throughBtn.textContent = '🚀 Nav Through Poses'; }
      if (poseBtn)    poseBtn.disabled  = false;
      if (goalBtn)    goalBtn.disabled  = false;
      if (addBtn)     addBtn.disabled   = false;
    }
  }

  // ── Navigation status badge ────────────────────────────────────────────
  function onNavStatus(msg) {
    const code = msg.status_code;
    if (code === lastStatusCode) return;
    lastStatusCode = code;

    const action = msg.action || '';
    let prefix = '🎯 [Nav2]';
    if (action.includes('follow_waypoints'))       prefix = '🚩 [Waypoint Following]';
    else if (action.includes('navigate_through'))  prefix = '🚀 [Nav Through Poses]';

    const statusMap = {
      1: ['📍 [ACCEPTED] 目標點已接收',     'status-localized', 'info'],
      2: ['🔄 [EXECUTING] 導航執行中...',   'status-executing', 'info'],
      3: ['⏳ [CANCELING] 取消中...',        'status-locked',    'warn'],
      4: ['🎉 [SUCCEEDED] 導航成功到達！',  'status-succeeded', 'success'],
      5: ['⚠️ [ABORTED] 導航失敗 (障礙)',    'status-aborted',   'danger'],
      6: ['🛑 [CANCELED] 導航已取消',        'status-canceled',  'warn'],
    };

    const [text, cls, logType] = statusMap[code] || [`[${code}] ${msg.status_str}`, 'status-searching', 'default'];
    setStatus(`${prefix} ${text}`, cls);
    log(`${prefix} ${text}`, logType);

    if (code === 4 || code === 5 || code === 6) {
      _setNavigatingState(false);
    }
  }

  // ── Waypoint list rendering ────────────────────────────────────────────
  function _renderWaypointList() {
    const el = document.getElementById('waypoint-list');
    if (!el) return;
    el.innerHTML = waypoints.map((w, i) => {
      const deg = (w.yaw * 180 / Math.PI).toFixed(0);
      return `<div class="wpt-item">
        <span class="wpt-idx">W${i + 1}</span>
        <span>(${w.x.toFixed(2)}, ${w.y.toFixed(2)}) ${deg}°</span>
      </div>`;
    }).join('');
  }

  // ── TF frame combo update ──────────────────────────────────────────────
  function updateFrameCombo() {
    const frames = Renderer.getKnownFrames();
    const combo  = document.getElementById('combo-frame');
    if (!combo || !frames.length) return;
    const current = combo.value;
    combo.innerHTML = frames.map(f => `<option value="${f}">${f}</option>`).join('');
    if (frames.includes(current)) combo.value = current;
    else if (frames.includes('map')) combo.value = 'map';
  }

  // ── Status badge ───────────────────────────────────────────────────────
  function setStatus(text, cls = 'status-searching') {
    const el = document.getElementById('nav-status-badge');
    if (!el) return;
    el.textContent = text;
    el.className = `${cls}`;
    el.setAttribute('id', 'nav-status-badge');
  }

  // ── HUD update ─────────────────────────────────────────────────────────
  function updateHUD(connected, extra = {}) {
    const el = document.getElementById('hud');
    if (!el) return;
    const mode  = Renderer.fixedFrame || 'map';
    const wpts  = Renderer.waypoints?.length || 0;
    const locStr = isLocalized
      ? `<span class="hud-badge badge-ok">LOCALIZED</span>`
      : `<span class="hud-badge badge-locked">UNLOCALIZED</span>`;

    el.innerHTML = `
      Fixed Frame: <b>${mode}</b>${locStr}<br>
      Waypoints: <b>${wpts}</b> | Mode: <b>${appMode.toUpperCase()}</b>
    `;
  }

  // ── AMCL pose notification ─────────────────────────────────────────────
  function onAmclPose(msg) {
    const deg = (msg.yaw * 180 / Math.PI).toFixed(1);
    log(`AMCL pose detected @ (${msg.x.toFixed(2)}, ${msg.y.toFixed(2)}, ${deg}°) — Click 2D Pose Estimate to confirm`, 'default');
    if (appMode !== 'slam') {
      setStatus('⏳ 偵測到 AMCL 定位，請點擊「2D Pose Estimate」確認', 'status-searching');
    }
  }

  // ── Log ───────────────────────────────────────────────────────────────
  function log(msg, type = 'default') {
    const list = document.getElementById('log-list');
    if (!list) return;
    const now = new Date().toLocaleTimeString('en', { hour12: false });
    const item = document.createElement('div');
    item.className = `log-item ${type}`;
    item.innerHTML = `<span class="log-time">[${now}]</span> ${msg}`;
    list.appendChild(item);
    list.scrollTop = list.scrollHeight;
    // Keep max 200 entries
    while (list.childElementCount > 200) {
      list.removeChild(list.firstChild);
    }
  }

  // ── Network Init ───────────────────────────────────────────────────────
  function onInitRequest(ips) {
    const select = document.getElementById('network-select');
    if (!select) return;
    
    select.innerHTML = '';
    ips.forEach(ip => {
      const opt = document.createElement('option');
      opt.value = ip;
      if (ip === 'auto') {
        opt.textContent = 'auto (自動尋找預設網卡)';
      } else {
        opt.textContent = ip;
      }
      select.appendChild(opt);
    });
  }

  // ── Public API ────────────────────────────────────────────────────────
  return {
    init,
    log,
    setStatus,
    updateHUD,
    updateFrameCombo,
    onNavStatus,
    onAmclPose,
    onInitRequest,
    get appMode() { return appMode; },
    get isLocalized() { return isLocalized; },
  };
})();
