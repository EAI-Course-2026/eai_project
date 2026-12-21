/* Camera preview: pick a device by name, one capture session, MJPEG from the service. */
(() => {
  const $ = id => document.getElementById(id);
  const STORE = 'desk-camera-device';
  const ORIENTATION = 'desk-camera-orientation';
  let timer = null, watchdog = null, polling = null, attempts = 0;
  let streaming = false, busy = false, visible = false, streamFailed = false, fallback = false;
  let devices = [];
  let orientation = { rotation: 0, mirror: 'none' };

  const status = (text, bad = false) => {
    const node = $('camera-status');
    node.textContent = text;
    node.classList.toggle('error', bad);
  };

  const remembered = () => { try { return localStorage.getItem(STORE) || ''; } catch { return ''; } };
  const remember = name => { try { localStorage.setItem(STORE, name); } catch { /* storage disabled */ } };
  const savedOrientation = () => {
    try {
      const stored = localStorage.getItem(ORIENTATION);
      if (!stored) return null;
      const [rotation, mirror] = stored.split(':');
      return { rotation: Number(rotation) || 0, mirror: mirror || 'none' };
    } catch { return null; }
  };
  const rememberOrientation = (rotation, mirror) => {
    try { localStorage.setItem(ORIENTATION, `${rotation}:${mirror}`); } catch { /* storage disabled */ }
  };

  function clearStreamTimers() {
    if (watchdog !== null) { clearTimeout(watchdog); watchdog = null; }
    if (polling !== null) { clearTimeout(polling); polling = null; }
  }

  function closeStream() {
    streaming = false;
    fallback = false;
    attempts = 0;
    clearStreamTimers();
    const image = $('camera-feed');
    image.hidden = true;
    image.removeAttribute('src');
    $('camera-placeholder').hidden = false;
  }

  function pollFrame() {
    polling = null;
    if (!streaming) return;
    $('camera-feed').src = `/api/camera/frame.jpg?t=${Date.now()}`;
  }

  function openStream() {
    streaming = true;
    fallback = false;
    attempts = 0;
    const image = $('camera-feed');
    image.hidden = false;
    $('camera-placeholder').hidden = true;
    image.src = `/api/camera/stream.mjpg?t=${Date.now()}`;
    // A browser can accept the multipart response and never paint a frame; the
    // readout keeps moving because the state poll is a separate request. If
    // nothing decoded shortly after, request one JPEG at a time instead.
    watchdog = setTimeout(() => {
      watchdog = null;
      if (!streaming || image.naturalWidth > 0) return;
      fallback = true;
      pollFrame();
    }, 1200);
  }

  function fillDevices(list, defaultIndex) {
    devices = list;
    const select = $('camera-device');
    const keep = select.value || remembered();
    select.replaceChildren();
    if (!list.length) {
      select.append(new Option('未检测到相机', ''));
      return;
    }
    list.forEach(device => select.append(new Option(`${device.name} · ${device.index}`, device.name)));
    const configured = list.find(device => device.index === defaultIndex);
    const target = list.find(device => device.name === keep) || configured || list[0];
    select.value = target.name;
  }

  async function loadDevices() {
    try {
      const response = await fetch('/api/camera/devices', { cache: 'no-store', signal: AbortSignal.timeout(10000) });
      if (!response.ok) throw new Error(`HTTP ${response.status}`);
      const payload = await response.json();
      fillDevices(payload.devices || [], payload.default_index);
      if (payload.error) status(payload.error, true);
      return payload;
    } catch (error) {
      fillDevices([], null);
      status(`枚举相机失败：${error.message}`, true);
      return { devices: [], default_index: null };
    }
  }

  function render(state) {
    const mode = state.mode === 'aruco' ? 'ArUco 叠加' : '原图';
    orientation = { rotation: state.rotation ?? 0, mirror: state.mirror || 'none' };
    $('camera-orientation').textContent = state.orientation || '0°';
    $('camera-mirror').textContent = orientation.mirror === 'none' ? '镜像' : '取消镜像';
    $('camera-tag').textContent = state.running ? 'LIVE' : (state.error ? 'ERROR' : 'IDLE');
    $('camera-fps').textContent = state.running ? state.fps.toFixed(1) : '—';
    const width = state.frame_width || state.width, height = state.frame_height || state.height;
    $('camera-resolution').textContent = width && height ? `${width} × ${height}` : '—';
    $('camera-age').textContent = state.frame_age_s == null ? '—' : `${state.frame_age_s.toFixed(2)} s`;
    $('camera-markers').textContent = state.mode !== 'aruco' ? '—'
      : (state.markers.length ? state.markers.join(', ') : '未检测到');
    ['camera-device', 'camera-mode', 'camera-size'].forEach(id => { $(id).disabled = state.running; });
    $('camera-start').disabled = busy || state.running || !$('camera-device').value;
    $('camera-stop').disabled = busy || !state.running;
    if (state.error) {
      status(state.error, true);
      if (streaming) closeStream();
    } else if (state.running) {
      if (streamFailed) {
        status('画面中断；先「停止」再「启动」；刚更新过代码的话，上位机进程也要重启', true);
      } else {
        status(`运行中 · ${state.name || `序号 ${state.index}`} · ${mode}`);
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
    // Assets are read from disk per request but routes are fixed at start, so a
    // process older than this page answers 404 for anything newly added.
    if (response.status === 404) {
      throw new Error(`上位机进程是旧版本，没有 ${path} 这个接口：在启动它的终端 Ctrl+C 后重新运行 uv run --locked eai-robot desk，再刷新本页`);
    }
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
    const name = $('camera-device').value;
    if (!name) { status('先选择一台相机', true); return; }
    busy = true;
    streamFailed = false;
    remember(name);
    status('正在打开相机…');
    const [width, height] = $('camera-size').value.split('x').map(Number);
    try {
      render(await request('/api/camera/start', { name, mode: $('camera-mode').value, width, height }));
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

  async function applyOrientation(patch) {
    const next = { rotation: orientation.rotation, mirror: orientation.mirror, ...patch };
    try {
      render(await request('/api/camera/orientation', next));
      rememberOrientation(next.rotation, next.mirror);
    } catch (error) {
      status(error.message, true);
    }
  }

  const turn = delta => applyOrientation({
    rotation: (((orientation.rotation + delta) % 360) + 360) % 360,
  });

  function activate() {
    visible = true;
    if (timer === null) timer = setInterval(refresh, 1000);
    const saved = savedOrientation();
    if (saved) request('/api/camera/orientation', saved).then(render).catch(() => {});
    loadDevices().then(refresh);
  }

  function deactivate() {
    visible = false;
    if (timer !== null) { clearInterval(timer); timer = null; }
    closeStream();
    request('/api/camera/stop', {}).catch(() => {});
  }

  $('camera-start').addEventListener('click', start);
  $('camera-stop').addEventListener('click', stop);
  $('camera-rotate-left').addEventListener('click', () => turn(-90));
  $('camera-rotate-right').addEventListener('click', () => turn(90));
  $('camera-mirror').addEventListener('click', () => applyOrientation({
    mirror: orientation.mirror === 'none' ? 'horizontal' : 'none',
  }));
  $('camera-device').addEventListener('change', () => { remember($('camera-device').value); });
  $('camera-feed').addEventListener('load', () => {
    attempts = 0;
    if (streaming && fallback && polling === null) polling = setTimeout(pollFrame, 60);
  });
  $('camera-feed').addEventListener('error', () => {
    if (!streaming) return;
    if (fallback && ++attempts <= 5) { polling = setTimeout(pollFrame, 400); return; }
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
