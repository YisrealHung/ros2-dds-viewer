/**
 * ros2-dds-viewer — Main Application Controller
 * Manages WebSocket connection, message routing, and app lifecycle.
 *
 * Architecture:
 *   WebSocket ← Backend (DDS data push)
 *   WebSocket → Backend (commands: publish_initial_pose, cmd_vel, etc.)
 *   Renderer  ← App (data updates → canvas)
 *   Controls  ← App (UI state, status, log)
 */

const App = (() => {
  'use strict';

  const WS_URL  = `ws://${location.hostname}:9090`;
  const HUD_INTERVAL = 500; // ms

  let ws       = null;
  let wsReady  = false;
  let reconnectTimer = null;
  let reconnectDelay = 1000;
  let tfUpdateTimer  = null;

  // ── Init ─────────────────────────────────────────────────────────────
  function init() {
    const canvas = document.getElementById('map-canvas');
    Renderer.init(canvas);
    Controls.init(_sendCommand);

    Controls.log('ros2-dds-viewer initialized — connecting to backend...', 'info');
    _connect();

    // HUD refresh
    setInterval(() => {
      Controls.updateHUD(wsReady);
    }, HUD_INTERVAL);

    // TF frame combo refresh
    tfUpdateTimer = setInterval(() => {
      Controls.updateFrameCombo();
    }, 2000);
  }

  // ── WebSocket ─────────────────────────────────────────────────────────
  function _connect() {
    if (ws) { try { ws.close(); } catch(e) {} }

    ws = new WebSocket(WS_URL);
    _setIndicator(false);

    ws.addEventListener('open', () => {
      wsReady = true;
      reconnectDelay = 1000;
      _setIndicator(true);
      Controls.setStatus('⏳ [SEARCHING] 正在搜尋 /amcl_pose 機器人定位...', 'status-searching');
      Controls.log('WebSocket connected to backend', 'success');
      // Request TF snapshot
      _sendCommand({ cmd: 'get_tf_frames' });
    });

    ws.addEventListener('close', () => {
      wsReady = false;
      _setIndicator(false);
      Controls.log(`WebSocket disconnected — retrying in ${reconnectDelay / 1000}s...`, 'warn');
      clearTimeout(reconnectTimer);
      reconnectTimer = setTimeout(() => {
        reconnectDelay = Math.min(reconnectDelay * 1.5, 10000);
        _connect();
      }, reconnectDelay);
    });

    ws.addEventListener('error', () => {
      wsReady = false;
    });

    ws.addEventListener('message', e => {
      try {
        const msg = JSON.parse(e.data);
        _dispatch(msg);
      } catch(err) {
        console.warn('[App] Parse error:', err);
      }
    });
  }

  function _sendCommand(cmd) {
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify(cmd));
    } else {
      Controls.log('WebSocket not connected — command dropped', 'warn');
    }
  }

  // ── Message dispatch ──────────────────────────────────────────────────
  function _dispatch(msg) {
    switch (msg.type) {
      case 'init_request':
        Controls.onInitRequest(msg.ips);
        break;

      case 'connected':
        Controls.log('Backend connected. DDS Engine ready.', 'success');
        break;

      case 'map':
        Renderer.updateMap(msg).catch(err => {
          console.error('[App] Map decode error:', err);
        });
        break;

      case 'scan':
        Renderer.updateScan(msg);
        break;

      case 'footprint':
        Renderer.updateFootprint(msg);
        break;

      case 'path':
        Renderer.updatePath(msg);
        break;

      case 'tf':
        Renderer.updateTF(msg);
        break;

      case 'nav_status':
        Controls.onNavStatus(msg);
        break;

      case 'amcl_pose':
        Controls.onAmclPose(msg);
        break;

      case 'cmd_ack':
        if (!msg.ok) {
          Controls.log(`Command failed: ${msg.cmd} — ${msg.error || ''}`, 'danger');
        }
        break;

      case 'pong':
        break;

      default:
        console.debug('[App] Unknown message type:', msg.type);
    }
  }

  // ── WS indicator ─────────────────────────────────────────────────────
  function _setIndicator(connected) {
    const dot   = document.getElementById('ws-dot');
    const label = document.getElementById('ws-label');
    if (dot) {
      dot.classList.toggle('connected', connected);
    }
    if (label) {
      label.textContent = connected ? 'Connected' : 'Disconnected';
    }
  }

  // ── Public ────────────────────────────────────────────────────────────
  return { init };
})();

// Boot when DOM is ready
document.addEventListener('DOMContentLoaded', () => App.init());
