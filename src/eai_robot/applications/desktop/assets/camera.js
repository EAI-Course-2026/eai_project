/* Camera preview: one capture session, MJPEG pushed by the local service. */
(() => {
  const $ = id => document.getElementById(id);
  let timer = null, streaming = false, busy = false, visible = false, streamFailed = false;

  const status = (text, bad = false) => {
    const node = $('camera-status');
    node.textContent = text;
    node.classList.toggle('error', bad);
  };

  function closeStream() {
    streaming = false;
    const image = $('camera-feed');
    image.hidden = true;
    image.removeAttribute('src');
    $('camera-placeholder').hidden = false;
  }

  function openStream() {
    streaming = true;
    const image = $('camera-feed');
    image.hidden = false;
    $('camera-placeholder').hidden = true;
    image.src = `/api/camera/stream.mjpg?t=${Date.now()}`;
  }

  function render(state) {
    const mode = state.mode === 'aruco' ? 'ArUco 叠加' : '原图';
    $('camera-tag').textContent = state.running ? 'LIVE' : (state.error ? 'ERROR' : 'IDLE');
    $('camera-fps').textContent = state.running ? state.fps.toFixed(1) : '—';
    $('camera-resolution').textContent = state.width && state.height ? `${state.width} × ${state.height}` : '—';
    $('camera-age').textContent = state.frame_age_s == null ? '—' : `${state.frame_age_s.toFixed(2)} s`;
    $('camera-markers').textContent = state.mode !== 'aruco' ? '—'
      : (state.markers.length ? state.markers.join(', ') : '未检测到');
    ['camera-index', 'camera-mode', 'camera-size'].forEach(id => { $(id).disabled = state.running; });
    $('camera-start').disabled = busy || state.running;
    $('camera-stop').disabled = busy || !state.running;
    if (state.error) {
      status(state.error, true);
      if (streaming) closeStream();
    } else if (state.running) {
      if (streamFailed) {
        status('画面中断；检查相机是否被其他程序占用，或用「停止」后重新启动', true);
      } else {
        status(`运行中 · 相机 ${state.index} · ${mode}`);
        if (!streaming) openStream();
      }
    } else {
      status('未启动');
      if (streaming) closeStream();
    }
  }

  async function request(path, body) {
    const response = await fetch(path, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json', 'X-Arm-Desk': '1' },
      body: JSON.stringify(body),
      signal: AbortSignal.timeout(8000),
    });
    const data = await response.json().catch(() => ({}));
    if (!response.ok) throw new Error(data.error || `HTTP ${response.status}`);
    return data;
  }

  async function refresh() {
    if (!visible) return;
    try {
      const response = await fetch('/api/camera/state', { cache: 'no-store', signal: AbortSignal.timeout(3000) });
      if (!response.ok) throw new Error(`HTTP ${response.status}`);
      render(await response.json());
    } catch (error) {
      status(`界面服务不可用：${error.message}`, true);
    }
  }

  async function start() {
    if (busy) return;
    busy = true;
    streamFailed = false;
    render({ running: false, mode: $('camera-mode').value, markers: [], error: null, fps: 0 });
    status('正在打开相机…');
    const [width, height] = $('camera-size').value.split('x').map(Number);
    try {
      render(await request('/api/camera/start', {
        index: Number($('camera-index').value),
        mode: $('camera-mode').value,
        width, height,
      }));
      await refresh();
    } catch (error) {
      status(error.message, true);
    } finally {
      busy = false;
      await refresh();
    }
  }

  async function stop() {
    if (busy) return;
    busy = true;
    try {
      render(await request('/api/camera/stop', {}));
    } catch (error) {
      status(error.message, true);
    } finally {
      busy = false;
      closeStream();
      await refresh();
    }
  }

  function activate() {
    visible = true;
    if (timer === null) timer = setInterval(refresh, 1000);
    refresh();
  }

  function deactivate() {
    visible = false;
    if (timer !== null) { clearInterval(timer); timer = null; }
    closeStream();
    request('/api/camera/stop', {}).catch(() => {});
  }

  $('camera-start').addEventListener('click', start);
  $('camera-stop').addEventListener('click', stop);
  $('camera-feed').addEventListener('error', () => {
    streamFailed = true;
    closeStream();
    refresh();
  });
  document.addEventListener('desk:view', event => {
    if (event.detail.view === 'camera') activate();
    else if (visible) deactivate();
  });
  window.addEventListener('pagehide', () => {
    if (visible) request('/api/camera/stop', {}).catch(() => {});
  });
})();
