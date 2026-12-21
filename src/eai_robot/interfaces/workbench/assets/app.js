(() => {
  "use strict";

  const $ = (id) => document.getElementById(id);

  const state = {
    config: null,
    stepMm: 10,
    planeHeight: 20,
    crosshair: true,
    busy: false,
    latestArm: null,
    detections: [],
    selectedObjectId: null,
    lastMeasure: null,
    lastClick: null, // {u, v, xyz_mm, planeHeight}
    topStreamOk: false,
    wristStreamOk: false,
  };

  const JOINT_LABELS = {
    shoulder_pan: "J1 pan",
    shoulder_lift: "J2 lift",
    elbow_flex: "J3 elbow",
    wrist_flex: "J4 w_flex",
    wrist_roll: "J5 w_roll",
    gripper: "J6 grip",
  };

  async function apiGet(url) {
    const res = await fetch(url, { cache: "no-store" });
    return res.json();
  }

  async function apiAction(action, payload = {}) {
    const res = await fetch("/api/action", {
      method: "POST",
      headers: {
        "Content-Type": "application/json",
        "X-Workbench": "1",
      },
      body: JSON.stringify({ action, payload }),
    });
    const data = await res.json();
    return { status: res.status, data };
  }

  function setBanner(text, tone = "idle") {
    const el = $("result-banner");
    el.textContent = text;
    el.className = `result-banner result-${tone}`;
  }

  function setMotionDisabled(disabled) {
    state.busy = disabled;
    const motionSelectors = [
      ".btn-jog",
      "#btn-grip-open",
      "#btn-grip-close",
      "#btn-grip-minus",
      "#btn-grip-plus",
      "#btn-grip-set",
      "#btn-goto",
      "#btn-home",
      "#btn-enable",
    ];
    for (const sel of motionSelectors) {
      document.querySelectorAll(sel).forEach((el) => {
        el.disabled = disabled;
      });
    }
  }

  function updateStepButtons() {
    document.querySelectorAll("[data-step]").forEach((btn) => {
      btn.classList.toggle("active", Number(btn.dataset.step) === state.stepMm);
    });
    const labels = {
      "x:1": `+X 前 (+${state.stepMm})`,
      "x:-1": `-X 后 (-${state.stepMm})`,
      "y:1": `+Y 左 (+${state.stepMm})`,
      "y:-1": `-Y 右 (-${state.stepMm})`,
      "z:1": `+Z 上 (+${state.stepMm})`,
      "z:-1": `-Z 下 (-${state.stepMm})`,
    };
    document.querySelectorAll(".btn-jog").forEach((btn) => {
      const key = `${btn.dataset.axis}:${btn.dataset.sign}`;
      if (labels[key]) btn.textContent = labels[key];
    });
  }

  function updatePlaneButtons() {
    document.querySelectorAll("[data-plane]").forEach((btn) => {
      btn.classList.toggle("active", Number(btn.dataset.plane) === state.planeHeight);
    });
    $("btn-measure").textContent = `MEASURE 测距 (Z=${state.planeHeight})`;
  }

  function fillGotoXYZ(xyz) {
    if (!Array.isArray(xyz) || xyz.length !== 3) return;
    $("input-x").value = Number(xyz[0]).toFixed(1);
    $("input-y").value = Number(xyz[1]).toFixed(1);
    $("input-z").value = Number(xyz[2]).toFixed(1);
  }

  function formatMotionStatus(armState, armOnline, busyAction) {
    const badge = $("status-badge");
    if (!armOnline || !armState) {
      badge.textContent = "OFFLINE";
      badge.className = "status-badge status-offline";
      return;
    }
    if (busyAction || armState.busy) {
      badge.textContent = "MOVING...";
      badge.className = "status-badge status-moving";
      return;
    }
    if (armState.ownership && armState.ownership.faulted) {
      badge.textContent = "FAULT";
      badge.className = "status-badge status-fault";
      return;
    }
    if (armState.error) {
      badge.textContent = "ERROR";
      badge.className = "status-badge status-error";
      return;
    }
    const m = String(armState.motion || "idle").toUpperCase();
    badge.textContent = m;
    if (m === "REACHED" || m === "SETTLED" || m === "IDLE") {
      badge.className = "status-badge status-reached";
    } else if (m === "PAUSED") {
      badge.className = "status-badge status-paused";
    } else {
      badge.className = "status-badge status-moving";
    }
  }

  function renderState(snap) {
    state.latestArm = snap.state;
    const arm = snap.state;
    formatMotionStatus(arm, snap.arm_online, snap.busy_action);

    // TCP XYZ
    const tcp = arm && arm.tcp && arm.tcp.xyz_mm;
    if (Array.isArray(tcp) && tcp.length === 3) {
      $("tcp-x").textContent = Number(tcp[0]).toFixed(1);
      $("tcp-y").textContent = Number(tcp[1]).toFixed(1);
      $("tcp-z").textContent = Number(tcp[2]).toFixed(1);
    } else {
      $("tcp-x").textContent = "—";
      $("tcp-y").textContent = "—";
      $("tcp-z").textContent = "—";
    }

    // Vitals & joints
    const joints = (arm && Array.isArray(arm.joints)) ? arm.joints : [];
    const grip = joints.find((j) => j.name === "gripper");
    $("vital-grip").textContent = grip ? `${Math.round(Number(grip.ratio || 0) * 100)}%` : "—";

    const volts = joints.map((j) => j.voltage).filter((v) => typeof v === "number");
    const minVolt = volts.length ? Math.min(...volts) : null;
    const voltEl = $("vital-volt");
    voltEl.textContent = minVolt !== null ? `${minVolt.toFixed(1)}V` : "—";
    voltEl.className = minVolt !== null && minVolt < 4.5 ? "vital-danger"
      : minVolt !== null && minVolt < 4.7 ? "vital-warn" : "";

    const loads = joints.map((j) => Math.abs(Number(j.load || 0)));
    const maxLoad = loads.length ? Math.max(...loads) : null;
    const loadEl = $("vital-load");
    loadEl.textContent = maxLoad !== null ? `${maxLoad}` : "—";
    loadEl.className = maxLoad !== null && maxLoad > 450 ? "vital-danger"
      : maxLoad !== null && maxLoad > 300 ? "vital-warn" : "";

    const torqueEl = $("vital-torque");
    if (arm) {
      torqueEl.textContent = arm.torque ? "ON" : "OFF";
      torqueEl.className = arm.torque ? "" : "vital-warn";
    } else {
      torqueEl.textContent = "—";
      torqueEl.className = "";
    }

    // Enable button visibility (only when online and torque is off)
    $("btn-enable").hidden = !(snap.arm_online && arm && !arm.torque);

    // Lease badge
    const leaseBadge = $("lease-badge");
    const leaseBtn = $("btn-lease");
    const allowRelease = state.config && state.config.capabilities.allow_lease_release;
    if (snap.lease) {
      leaseBadge.textContent = `租约: ${snap.lease.holder}`;
      leaseBadge.className = "pill pill-ok";
      leaseBtn.textContent = "归还";
      leaseBtn.hidden = !allowRelease;
    } else if (arm && arm.ownership && arm.ownership.holder) {
      leaseBadge.textContent = `占用: ${arm.ownership.holder}`;
      leaseBadge.className = "pill pill-eval";
      leaseBtn.textContent = "接管";
      leaseBtn.hidden = false;
    } else {
      leaseBadge.textContent = "未持租约";
      leaseBadge.className = "pill pill-muted";
      leaseBtn.textContent = "接管";
      leaseBtn.hidden = false;
    }

    // Joints strip
    if (joints.length === 6) {
      const strip = $("joints-strip");
      strip.innerHTML = "";
      for (const j of joints) {
        const cell = document.createElement("div");
        const alarm = Boolean(j.status) || (typeof j.voltage === "number" && j.voltage < 4.5);
        cell.className = `joint-cell${alarm ? " alarm" : ""}`;
        const label = JOINT_LABELS[j.name] || `J${j.id}`;
        const ratio = typeof j.ratio === "number" ? j.ratio.toFixed(2) : "—";
        const volt = typeof j.voltage === "number" ? `${j.voltage.toFixed(1)}V` : "—";
        const load = j.load !== undefined ? j.load : "—";
        cell.innerHTML =
          `<span>${label} (${ratio})</span>` +
          `<strong>raw ${j.raw}</strong>` +
          `<small>L:${load} · ${volt}${j.status ? ` · ERR:${j.status}` : ""}</small>`;
        strip.appendChild(cell);
      }
    }

    // Camera pills
    const camStats = (snap.camera && snap.camera.stats) || {};
    updateCamPill("top", snap.camera && snap.camera.running, camStats.top, state.topStreamOk);
    updateCamPill("wrist", snap.camera && snap.camera.running, camStats.wrist, state.wristStreamOk);
  }

  function updateCamPill(role, running, stat, streamOk) {
    const el = $(`${role}-cam-status`);
    if (running && streamOk) {
      const fps = stat && typeof stat.fps === "number" ? `${stat.fps.toFixed(0)} fps` : "LIVE";
      el.textContent = `LIVE · ${fps}`;
      el.className = "cam-live-pill live";
    } else if (running) {
      el.textContent = "连接画面…";
      el.className = "cam-live-pill";
    } else {
      el.textContent = "未启动";
      el.className = "cam-live-pill";
    }
  }

  function renderDetections() {
    const list = $("det-list");
    if (!state.detections.length) {
      list.innerHTML = `<div class="det-empty">尚无检测结果，点击 FIND 查找物体</div>`;
      $("btn-measure").disabled = true;
      return;
    }
    list.innerHTML = "";
    for (const det of state.detections) {
      const btn = document.createElement("button");
      btn.type = "button";
      btn.className = `det-item${det.object_id === state.selectedObjectId ? " selected" : ""}`;
      const score = typeof det.score === "number" ? det.score.toFixed(2) : "—";
      const c = Array.isArray(det.center_px)
        ? `(${Math.round(det.center_px[0])}, ${Math.round(det.center_px[1])})`
        : "";
      btn.innerHTML = `<span>${det.object_id} · ${det.label}</span><span>${score} ${c}</span>`;
      btn.addEventListener("click", () => {
        state.selectedObjectId = det.object_id;
        renderDetections();
        drawTopOverlay();
      });
      list.appendChild(btn);
    }
    $("btn-measure").disabled = !state.selectedObjectId;
  }

  function syncCanvasToImage(imgEl, canvasEl) {
    const rect = imgEl.getBoundingClientRect();
    const stageRect = imgEl.parentElement.getBoundingClientRect();
    if (rect.width <= 0 || rect.height <= 0) return null;
    canvasEl.style.left = `${rect.left - stageRect.left}px`;
    canvasEl.style.top = `${rect.top - stageRect.top}px`;
    canvasEl.style.width = `${rect.width}px`;
    canvasEl.style.height = `${rect.height}px`;
    const nw = imgEl.naturalWidth || 640;
    const nh = imgEl.naturalHeight || 480;
    if (canvasEl.width !== nw || canvasEl.height !== nh) {
      canvasEl.width = nw;
      canvasEl.height = nh;
    }
    return { width: nw, height: nh };
  }

  function drawTopOverlay() {
    const img = $("cam-top");
    const canvas = $("top-canvas");
    const dims = syncCanvasToImage(img, canvas);
    if (!dims) return;
    const ctx = canvas.getContext("2d");
    ctx.clearRect(0, 0, canvas.width, canvas.height);

    // Draw SAM3 detections
    for (const det of state.detections) {
      const box = det.box_px;
      const center = det.center_px;
      const isSelected = det.object_id === state.selectedObjectId;
      const stroke = isSelected ? "#e11d48" : "#f59e0b";

      if (Array.isArray(box) && box.length === 4) {
        const [x, y, w, h] = box;
        ctx.lineWidth = isSelected ? 3 : 2;
        ctx.strokeStyle = stroke;
        ctx.strokeRect(x, y, w, h);

        const tag = `${det.object_id}: ${det.label} ${Number(det.score || 0).toFixed(2)}`;
        ctx.font = "bold 15px ui-monospace, monospace";
        const tw = ctx.measureText(tag).width + 10;
        const ty = Math.max(22, y - 4);
        ctx.fillStyle = "rgba(15, 23, 42, 0.88)";
        ctx.fillRect(x, ty - 18, tw, 20);
        ctx.fillStyle = isSelected ? "#fda4af" : "#fde68a";
        ctx.fillText(tag, x + 5, ty - 3);
      }

      if (Array.isArray(center) && center.length === 2) {
        const [cx, cy] = center;
        ctx.strokeStyle = stroke;
        ctx.lineWidth = 2.5;
        ctx.beginPath();
        ctx.moveTo(cx - 8, cy);
        ctx.lineTo(cx + 8, cy);
        ctx.moveTo(cx, cy - 8);
        ctx.lineTo(cx, cy + 8);
        ctx.stroke();
      }
    }

    // Draw clicked pixel crosshair
    if (state.lastClick) {
      const { u, v } = state.lastClick;
      ctx.strokeStyle = "#22d3ee";
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.arc(u, v, 10, 0, Math.PI * 2);
      ctx.moveTo(u - 16, v);
      ctx.lineTo(u + 16, v);
      ctx.moveTo(u, v - 16);
      ctx.lineTo(u, v + 16);
      ctx.stroke();
    }
  }

  function drawWristOverlay() {
    const img = $("cam-wrist");
    const canvas = $("wrist-canvas");
    const dims = syncCanvasToImage(img, canvas);
    if (!dims) return;
    const ctx = canvas.getContext("2d");
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    if (!state.crosshair) return;
    const cx = canvas.width / 2;
    const cy = canvas.height / 2;
    ctx.strokeStyle = "rgba(34, 197, 94, 0.9)";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(cx - 26, cy);
    ctx.lineTo(cx + 26, cy);
    ctx.moveTo(cx, cy - 26);
    ctx.lineTo(cx, cy + 26);
    ctx.stroke();
    ctx.beginPath();
    ctx.arc(cx, cy, 18, 0, Math.PI * 2);
    ctx.stroke();
  }

  function startCameraStreams() {
    const bust = Date.now();
    for (const role of ["top", "wrist"]) {
      const img = $(`cam-${role}`);
      const placeholder = $(`${role}-placeholder`);
      img.onload = () => {
        if (role === "top") {
          state.topStreamOk = true;
          drawTopOverlay();
        } else {
          state.wristStreamOk = true;
          drawWristOverlay();
        }
        placeholder.hidden = true;
      };
      img.onerror = () => {
        if (role === "top") state.topStreamOk = false;
        else state.wristStreamOk = false;
        placeholder.hidden = false;
      };
      img.src = `/api/camera/${role}/stream.mjpg?t=${bust}`;
    }
  }

  function handleActionOutcome(label, resp) {
    const { data } = resp;
    if (!data || !data.ok) {
      const msg = (data && data.error) || "执行失败";
      setBanner(`${label} 失败：${msg}`, "err");
      return false;
    }
    const fb = data.feedback || {};
    const tel = fb.telemetry || {};
    const motion = tel.motion ? String(tel.motion).toUpperCase() : "OK";
    const tcp = Array.isArray(tel.tcp_mm)
      ? `TCP (${tel.tcp_mm.map((v) => Number(v).toFixed(1)).join(", ")})`
      : "";
    const dur = fb.elapsed_s !== undefined ? ` · ${fb.elapsed_s}s` : "";
    setBanner(`#${fb.seq || ""} ${label} → ${motion} ${tcp}${dur}`, "ok");
    return true;
  }

  async function runMotion(label, action, payload) {
    setMotionDisabled(true);
    setBanner(`正在执行：${label}…`, "moving");
    try {
      const resp = await apiAction(action, payload);
      handleActionOutcome(label, resp);
      await pollState();
      return resp;
    } catch (err) {
      setBanner(`${label} 请求异常：${err.message}`, "err");
      return null;
    } finally {
      setMotionDisabled(false);
    }
  }

  async function pollState() {
    try {
      const snap = await apiGet("/api/state");
      renderState(snap);
    } catch (_) {
      formatMotionStatus(null, false, null);
    }
  }

  async function sendClientMeta() {
    try {
      await apiAction("client_meta", {
        viewport: [window.innerWidth, window.innerHeight],
        screen: [window.screen.width, window.screen.height],
        dpr: window.devicePixelRatio || 1,
      });
    } catch (_) {
      // non-fatal
    }
  }

  function applyProfile(cfg) {
    state.config = cfg;
    $("profile-badge").textContent = cfg.profile.toUpperCase();
    $("eval-badge").hidden = !cfg.eval_mode;
    $("btn-stop").hidden = !cfg.capabilities.allow_stop;

    const hasTools = cfg.capabilities.tools;
    const hasGeo = cfg.capabilities.geometry;

    $("tools-panel").hidden = !hasTools;
    $("quick-queries").hidden = !hasTools;
    $("basic-guide").hidden = hasTools;
    if (!hasTools) {
      $("perception-title").textContent = hasGeo ? "3. 几何定位 (Geometry)" : "3. 基础模式 (Basic)";
      $("geometry-hint").textContent = hasGeo
        ? "• 点击左侧 TOP 画面任意位置即可换算 base_B 坐标并填入 GOTO。"
        : "• 点击左侧 TOP 画面可读取像素坐标；当前未开放 Pixel→World 与 SAM3。";
    }
    $("btn-fill-click").hidden = !hasGeo;
    $("plane-0").hidden = !hasGeo;
    $("plane-20").hidden = !hasGeo;
  }

  function bindEvents() {
    // Step size buttons
    document.querySelectorAll("[data-step]").forEach((btn) => {
      btn.addEventListener("click", () => {
        state.stepMm = Number(btn.dataset.step);
        updateStepButtons();
      });
    });

    // Jog buttons
    document.querySelectorAll(".btn-jog").forEach((btn) => {
      btn.addEventListener("click", () => {
        const axis = btn.dataset.axis;
        const mm = Number(btn.dataset.sign) * state.stepMm;
        const speed = Number($("input-speed").value || 15);
        const pitchVal = $("input-pitch").value.trim();
        const payload = { axis, mm, speed };
        if (pitchVal !== "") payload.pitch = Number(pitchVal);
        runMotion(`step ${axis.toUpperCase()} ${mm > 0 ? "+" : ""}${mm}mm`, "step", payload);
      });
    });

    // Plane height buttons
    document.querySelectorAll("[data-plane]").forEach((btn) => {
      btn.addEventListener("click", () => {
        state.planeHeight = Number(btn.dataset.plane);
        updatePlaneButtons();
      });
    });

    // Gripper controls
    $("btn-grip-open").addEventListener("click", () => runMotion("夹爪张开", "gripper", { mode: "open" }));
    $("btn-grip-close").addEventListener("click", () => runMotion("夹爪闭合", "gripper", { mode: "close" }));
    $("btn-grip-set").addEventListener("click", () => {
      const mm = Number($("input-grip-mm").value);
      runMotion(`夹爪开口 ${mm}mm`, "gripper", { mode: "opening_mm", value: mm });
    });
    $("btn-grip-minus").addEventListener("click", () => {
      const next = Math.max(10, Number($("input-grip-mm").value || 24) - 5);
      $("input-grip-mm").value = next;
      runMotion(`夹爪开口 ${next}mm`, "gripper", { mode: "opening_mm", value: next });
    });
    $("btn-grip-plus").addEventListener("click", () => {
      const next = Math.min(45, Number($("input-grip-mm").value || 24) + 5);
      $("input-grip-mm").value = next;
      runMotion(`夹爪开口 ${next}mm`, "gripper", { mode: "opening_mm", value: next });
    });

    // Fill current TCP
    $("btn-fill-tcp").addEventListener("click", () => {
      const tcp = state.latestArm && state.latestArm.tcp && state.latestArm.tcp.xyz_mm;
      if (Array.isArray(tcp) && tcp.length === 3) {
        fillGotoXYZ(tcp);
        setBanner(`已填入当前 TCP: (${tcp.map((v) => Number(v).toFixed(1)).join(", ")})`, "idle");
      } else {
        setBanner("当前无有效 TCP 读数", "warn");
      }
    });

    // Goto
    $("btn-goto").addEventListener("click", () => {
      const x = Number($("input-x").value);
      const y = Number($("input-y").value);
      const z = Number($("input-z").value);
      if ([x, y, z].some((v) => !Number.isFinite(v))) {
        setBanner("请输入有效的 X / Y / Z 坐标数值", "warn");
        return;
      }
      const speed = Number($("input-speed").value || 15);
      const pitchStr = $("input-pitch").value.trim();
      const payload = { xyz: [x, y, z], speed, dry_run: false };
      if (pitchStr !== "") payload.pitch = Number(pitchStr);
      runMotion(`goto (${x.toFixed(1)}, ${y.toFixed(1)}, ${z.toFixed(1)})`, "goto", payload);
    });

    // Top bar actions
    $("btn-enable").addEventListener("click", () => runMotion("启用扭矩接管", "enable", {}));
    $("btn-home").addEventListener("click", () => runMotion("HOME 归位", "home", {}));
    $("btn-pause").addEventListener("click", async () => {
      setBanner("发送 PAUSE 暂停指令…", "warn");
      const resp = await apiAction("pause", {});
      handleActionOutcome("PAUSE 暂停", resp);
      await pollState();
    });

    // Stop (human only)
    $("btn-stop").addEventListener("click", () => {
      $("stop-dialog").showModal();
    });
    $("btn-stop-cancel").addEventListener("click", () => $("stop-dialog").close());
    $("btn-stop-confirm").addEventListener("click", async () => {
      $("stop-dialog").close();
      const resp = await apiAction("stop", { confirm: true });
      handleActionOutcome("释放扭矩 STOP", resp);
      await pollState();
    });

    // Lease acquire / release
    $("btn-lease").addEventListener("click", async () => {
      const op = $("btn-lease").textContent.includes("归还") ? "release" : "acquire";
      const resp = await apiAction("lease", { op });
      if (resp.data && resp.data.ok) {
        setBanner(op === "acquire" ? "已获取机械臂控制租约" : "已归还机械臂控制租约", "ok");
      } else {
        setBanner(`租约操作失败：${(resp.data && resp.data.error) || ""}`, "err");
      }
      await pollState();
    });

    // Refresh state
    $("btn-refresh").addEventListener("click", async () => {
      await pollState();
      setBanner("已刷新机械臂与传感器实时读数", "idle");
    });

    // Camera controls
    $("btn-crosshair").addEventListener("click", () => {
      state.crosshair = !state.crosshair;
      $("btn-crosshair").classList.toggle("active", state.crosshair);
      $("btn-crosshair").textContent = state.crosshair ? "准星 ON" : "准星 OFF";
      drawWristOverlay();
    });
    $("btn-reload-cams").addEventListener("click", startCameraStreams);
    $("btn-clear-overlay").addEventListener("click", async () => {
      state.detections = [];
      state.selectedObjectId = null;
      state.lastClick = null;
      state.lastMeasure = null;
      $("click-readout").textContent = "点击画面读取像素 / 坐标";
      $("btn-fill-click").disabled = true;
      $("measure-readout").textContent = "测距结果：—";
      $("btn-fill-measure").disabled = true;
      renderDetections();
      drawTopOverlay();
      await apiAction("clear_overlay", {});
    });

    // Top camera click -> pixel + to_world
    $("top-stage").addEventListener("click", async (ev) => {
      const img = $("cam-top");
      const rect = img.getBoundingClientRect();
      if (rect.width <= 0 || rect.height <= 0) return;
      if (ev.clientX < rect.left || ev.clientX > rect.right || ev.clientY < rect.top || ev.clientY > rect.bottom) {
        return;
      }
      const nw = img.naturalWidth || 640;
      const nh = img.naturalHeight || 480;
      const u = Math.round(((ev.clientX - rect.left) / rect.width) * nw * 10) / 10;
      const v = Math.round(((ev.clientY - rect.top) / rect.height) * nh * 10) / 10;
      state.lastClick = { u, v, xyz_mm: null, planeHeight: state.planeHeight };
      drawTopOverlay();

      const hasGeo = state.config && state.config.capabilities.geometry;
      if (!hasGeo) {
        $("click-readout").textContent = `像素 UV: (${u.toFixed(0)}, ${v.toFixed(0)})`;
        $("btn-fill-click").disabled = true;
        return;
      }

      $("click-readout").textContent = `UV (${u.toFixed(0)}, ${v.toFixed(0)}) → 计算中…`;
      const resp = await apiAction("to_world", {
        uv: [u, v],
        plane_height_mm: state.planeHeight,
      });
      if (resp.data && resp.data.ok && resp.data.reply && resp.data.reply.xyz_mm) {
        const xyz = resp.data.reply.xyz_mm;
        state.lastClick.xyz_mm = xyz;
        $("click-readout").textContent =
          `UV(${u.toFixed(0)},${v.toFixed(0)}) → X ${xyz[0].toFixed(1)} Y ${xyz[1].toFixed(1)} Z ${xyz[2].toFixed(1)}`;
        $("btn-fill-click").disabled = false;
      } else {
        $("click-readout").textContent =
          `UV(${u.toFixed(0)},${v.toFixed(0)}) 换算失败：${(resp.data && resp.data.error) || ""}`;
        $("btn-fill-click").disabled = true;
      }
    });

    $("btn-fill-click").addEventListener("click", () => {
      if (state.lastClick && state.lastClick.xyz_mm) {
        fillGotoXYZ(state.lastClick.xyz_mm);
        setBanner("已将点击换算的 base_B 坐标填入 GOTO", "idle");
      }
    });

    // Quick query chips
    document.querySelectorAll("[data-query]").forEach((btn) => {
      btn.addEventListener("click", () => {
        $("input-query").value = btn.dataset.query;
      });
    });

    // SAM3 Find
    $("btn-find").addEventListener("click", async () => {
      const query = $("input-query").value.trim();
      if (!query) return;
      $("btn-find").disabled = true;
      setBanner(`SAM3 查找 "${query}"…`, "moving");
      try {
        const resp = await apiAction("find", { query });
        if (resp.data && resp.data.ok && resp.data.reply) {
          const dets = resp.data.reply.detections || [];
          state.detections = dets;
          state.selectedObjectId = dets.length ? dets[0].object_id : null;
          renderDetections();
          drawTopOverlay();
          setBanner(`FIND "${query}" 检出 ${dets.length} 个目标`, dets.length ? "ok" : "warn");
        } else {
          setBanner(`FIND 失败：${(resp.data && resp.data.error) || ""}`, "err");
        }
      } finally {
        $("btn-find").disabled = false;
      }
    });

    // SAM3 Measure
    $("btn-measure").addEventListener("click", async () => {
      const target = state.selectedObjectId || $("input-query").value.trim();
      if (!target) return;
      $("btn-measure").disabled = true;
      setBanner(`正在测距 ${target} (Z=${state.planeHeight}mm)…`, "moving");
      try {
        const resp = await apiAction("measure", {
          query: target,
          plane_height_mm: state.planeHeight,
        });
        const m = resp.data && resp.data.ok && resp.data.reply && resp.data.reply.measurement;
        if (m && Array.isArray(m.position_mm)) {
          state.lastMeasure = m;
          const [x, y, z] = m.position_mm;
          $("measure-readout").textContent =
            `${m.object_id || target}: X ${x.toFixed(1)}  Y ${y.toFixed(1)}  Z ${z.toFixed(1)} mm`;
          $("btn-fill-measure").disabled = false;
          setBanner(`MEASURE ${target} → (${x.toFixed(1)}, ${y.toFixed(1)}, ${z.toFixed(1)}) mm`, "ok");
        } else {
          setBanner(`MEASURE 失败：${(resp.data && resp.data.error) || ""}`, "err");
        }
      } finally {
        $("btn-measure").disabled = !state.selectedObjectId;
      }
    });

    $("btn-fill-measure").addEventListener("click", () => {
      if (state.lastMeasure && Array.isArray(state.lastMeasure.position_mm)) {
        fillGotoXYZ(state.lastMeasure.position_mm);
        setBanner(`已将 ${state.lastMeasure.object_id || "目标"} 坐标填入 GOTO`, "idle");
      }
    });

    window.addEventListener("resize", () => {
      drawTopOverlay();
      drawWristOverlay();
    });
  }

  async function init() {
    updateStepButtons();
    updatePlaneButtons();
    bindEvents();
    const cfg = await apiGet("/api/config");
    applyProfile(cfg);
    startCameraStreams();
    await pollState();
    await sendClientMeta();
    setInterval(pollState, 350);
    // Periodically keep canvas aligned as image loads/resizes
    setInterval(() => {
      if (state.topStreamOk) drawTopOverlay();
      if (state.wristStreamOk) drawWristOverlay();
    }, 1000);
  }

  init();
})();
