(() => {
  'use strict';

  const HOST_NAME = 'com.greenlaserdetection.taranis_bridge';

  let activePagePort = null;
  let nativePort = null;

  function sendToPage(msg) {
    if (!activePagePort) return;
    try {
      activePagePort.postMessage(msg);
    } catch (_) {}
  }

  function validateMap(m) {
    if (!m || typeof m !== 'object') return null;
    const keys = ['roll', 'pitch', 'throttle', 'yaw'];
    const invKeys = ['inv_roll', 'inv_pitch', 'inv_throttle', 'inv_yaw'];
    const out = {};
    const seen = new Set();
    for (const k of keys) {
      const v = m[k];
      if (!Number.isInteger(v) || v < 0 || v > 31) return null;
      if (seen.has(v)) return null;
      seen.add(v);
      out[k] = v;
    }
    for (const k of invKeys) {
      if (typeof m[k] !== 'boolean') return null;
      out[k] = m[k];
    }
    return out;
  }

  function disconnectNative(sendDisconnectMsg, reason) {
    if (!nativePort) return;
    const p = nativePort;
    nativePort = null;
    if (sendDisconnectMsg) {
      try {
        p.postMessage({ type: 'disconnect' });
      } catch (_) {}
    }
    try {
      p.disconnect();
    } catch (_) {}
    sendToPage({ type: 'host_disconnected', reason: reason || 'Disconnected' });
  }

  function connectNative() {
    if (nativePort) {
      sendToPage({ type: 'host_status', host_connected: true, message: 'Helper already running' });
      return;
    }
    try {
      nativePort = browser.runtime.connectNative(HOST_NAME);
    } catch (err) {
      nativePort = null;
      sendToPage({
        type: 'error',
        error: 'Native helper failed to start. Run tools/librewolf_controller_bridge/install.ps1 first. (' +
          ((err && err.message) ? err.message : 'connectNative failed') + ')'
      });
      return;
    }

    nativePort.onMessage.addListener((msg) => {
      if (!msg || typeof msg !== 'object') return;
      sendToPage(msg);
    });

    nativePort.onDisconnect.addListener(() => {
      const lastErr = browser.runtime.lastError && browser.runtime.lastError.message
        ? browser.runtime.lastError.message
        : 'Native helper exited';
      nativePort = null;
      sendToPage({ type: 'host_disconnected', reason: lastErr });
    });

    sendToPage({ type: 'host_status', host_connected: true, message: 'Native helper launched' });
  }

  browser.runtime.onConnect.addListener((port) => {
    if (port.name !== 'gld-taranis-page') return;
    if (activePagePort && activePagePort !== port) {
      disconnectNative(true, 'Replaced by newer ESP tab');
    }
    activePagePort = port;

    port.onMessage.addListener((msg) => {
      if (!msg || typeof msg !== 'object' || typeof msg.type !== 'string') return;

      if (msg.type === 'connect') {
        connectNative();
        return;
      }
      if (msg.type === 'disconnect') {
        disconnectNative(true, 'Disconnected by user');
        return;
      }
      if (!nativePort) {
        sendToPage({ type: 'error', error: 'Native helper not connected' });
        return;
      }

      if (msg.type === 'set_map') {
        const clean = validateMap(msg.map);
        if (!clean) {
          sendToPage({ type: 'error', error: 'Invalid axis map (need 4 distinct axes 0..31)' });
          return;
        }
        nativePort.postMessage({ type: 'set_map', map: clean });
      } else if (msg.type === 'confirm_tx' || msg.type === 'lock_tx') {
        nativePort.postMessage({ type: msg.type });
      } else if (msg.type === 'select_device') {
        if (!Number.isInteger(msg.device_index) || msg.device_index < 0 || msg.device_index > 15) {
          sendToPage({ type: 'error', error: 'Invalid device_index' });
          return;
        }
        nativePort.postMessage({ type: 'select_device', device_index: msg.device_index });
      }
    });

    port.onDisconnect.addListener(() => {
      if (activePagePort === port) {
        activePagePort = null;
        disconnectNative(true, 'Page closed');
      }
    });
  });
})();
