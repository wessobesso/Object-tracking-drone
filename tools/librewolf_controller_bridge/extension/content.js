(() => {
  'use strict';

  const ALLOWED_ORIGIN = 'http://192.168.4.1';
  const PAGE_SRC = 'gld-taranis-page';
  const EXT_SRC = 'gld-taranis-ext';
  const EXT_VERSION = '1.0.0';

  const ALLOWED_PAGE_TYPES = new Set([
    'page_hello',
    'connect',
    'disconnect',
    'set_map',
    'confirm_tx',
    'lock_tx',
    'select_device'
  ]);

  if (window.location.origin !== ALLOWED_ORIGIN) {
    return;
  }

  let bgPort = null;

  function postToPage(payload) {
    window.postMessage(Object.assign({ source: EXT_SRC, version: EXT_VERSION }, payload), ALLOWED_ORIGIN);
  }

  function ensureBgPort() {
    if (bgPort) return bgPort;
    bgPort = browser.runtime.connect({ name: 'gld-taranis-page' });
    bgPort.onMessage.addListener((msg) => {
      if (!msg || typeof msg !== 'object') return;
      postToPage(msg);
    });
    bgPort.onDisconnect.addListener(() => {
      bgPort = null;
      postToPage({ type: 'host_disconnected', reason: 'Extension background disconnected' });
    });
    return bgPort;
  }

  window.addEventListener('message', (event) => {
    if (event.source !== window || event.origin !== ALLOWED_ORIGIN) return;
    const data = event.data;
    if (!data || typeof data !== 'object' || data.source !== PAGE_SRC) return;
    if (typeof data.type !== 'string' || !ALLOWED_PAGE_TYPES.has(data.type)) return;

    if (data.type === 'page_hello') {
      postToPage({ type: 'ext_ready' });
      return;
    }

    try {
      const port = ensureBgPort();
      if (data.type === 'set_map') {
        port.postMessage({ type: 'set_map', map: data.map });
      } else if (data.type === 'select_device') {
        port.postMessage({ type: 'select_device', device_index: data.device_index });
      } else {
        port.postMessage({ type: data.type });
      }
    } catch (err) {
      postToPage({
        type: 'error',
        error: (err && err.message) ? err.message : 'Failed to message extension background'
      });
    }
  });

  window.addEventListener('pagehide', () => {
    if (bgPort) {
      try {
        bgPort.postMessage({ type: 'disconnect' });
        bgPort.disconnect();
      } catch (_) {}
      bgPort = null;
    }
  });

  postToPage({ type: 'ext_ready' });
})();
