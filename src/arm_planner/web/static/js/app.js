/* global api, ArmViz */

let syncLock = false;
let poseTimer = null;
let workflowState = {
  model: false,
  scene: false,
  plan: false,
  traj: false,
  export: false,
};

function setWorkflowSteps(patch, hint) {
  if (patch) {
    Object.keys(patch).forEach(function (k) {
      workflowState[k] = !!patch[k];
    });
  }
  const order = ["model", "scene", "plan", "traj", "export"];
  // Active = first incomplete step (so 1/2 stay visible until really done)
  let active = "model";
  for (let i = 0; i < order.length; i++) {
    if (!workflowState[order[i]]) {
      active = order[i];
      break;
    }
    active = order[i];
  }
  document.querySelectorAll(".workflow-step").forEach(function (el) {
    const step = el.getAttribute("data-step");
    el.classList.toggle("is-done", !!workflowState[step]);
    el.classList.toggle("is-active", step === active);
  });
  if (hint != null) {
    const h = document.getElementById("workflowHint");
    if (h) h.textContent = hint;
  }
}

function pulseEl(el, ms) {
  if (!el) return;
  el.classList.add("is-pulse");
  setTimeout(function () {
    el.classList.remove("is-pulse");
  }, ms || 1800);
}

function openRecordPanel(opts) {
  const vizTab = document.querySelector('.tab[data-tab="viz"]');
  if (vizTab) vizTab.click();
  const panel = document.getElementById("recordPanel");
  if (panel) panel.hidden = false;
  const btn = document.getElementById("btnRecordOpen");
  if (btn) {
    btn.scrollIntoView({ behavior: "smooth", block: "nearest" });
    btn.focus();
    pulseEl(btn);
    pulseEl(panel);
  }
  if (opts && opts.preset) applyRecordPreset(opts.preset);
}

function focusWorkflowStep(step) {
  const map = {
    model: "#profileSelect",
    scene: "#obstacleList",
    plan: ".plan-actions-card",
    traj: "#btnPause",
    export: "#btnRecordOpen",
  };
  if (step === "traj") {
    const vizTab = document.querySelector('.tab[data-tab="viz"]');
    if (vizTab) vizTab.click();
  } else if (step === "export") {
    openRecordPanel();
  } else if (step === "scene") {
    const vizTab = document.querySelector('.tab[data-tab="viz"]');
    if (vizTab) vizTab.click();
  } else if (step === "plan") {
    const metricsTab = document.querySelector('.tab[data-tab="metrics"]');
    // stay on current result tab; just scroll plan card
  }
  const sel = map[step];
  const el = sel ? document.querySelector(sel) : null;
  if (el && el.scrollIntoView) {
    el.scrollIntoView({ behavior: "smooth", block: "nearest" });
  }
  if (step === "model") {
    const profileSel = document.getElementById("profileSelect");
    if (profileSel) {
      profileSel.focus();
      try {
        if (typeof profileSel.showPicker === "function") profileSel.showPicker();
        else profileSel.click();
      } catch (_) {
        try {
          profileSel.click();
        } catch (__) {}
      }
    }
  } else if (step !== "export" && el && el.focus) {
    try {
      el.focus();
    } catch (_) {}
  }
  document.querySelectorAll(".workflow-step").forEach(function (node) {
    node.classList.toggle("is-active", node.getAttribute("data-step") === step);
  });
}

function parseVec(text) {
  return String(text || "")
    .split(",")
    .map(function (s) {
      return s.trim();
    })
    .filter(Boolean)
    .map(Number);
}

function fmtVec(arr, digits) {
  digits = digits == null ? 4 : digits;
  return (arr || [])
    .map(function (v) {
      return Number(v).toFixed(digits);
    })
    .join(",");
}

function radToDegArr(a) {
  return (a || []).map(function (v) {
    return (v * 180) / Math.PI;
  });
}

function degToRadArr(a) {
  return (a || []).map(function (v) {
    return (v * Math.PI) / 180;
  });
}

const VEC_FIELDS = {
  startXyz: ["startX", "startY", "startZ"],
  startRpy: ["startRx", "startRy", "startRz"],
  goalXyz: ["goalX", "goalY", "goalZ"],
  goalRpy: ["goalRx", "goalRy", "goalRz"],
  obsEditXyz: ["obsEditX", "obsEditY", "obsEditZ"],
  obsEditRpy: ["obsEditRx", "obsEditRy", "obsEditRz"],
  obsEditSize: ["obsEditSx", "obsEditSy", "obsEditSz"],
  toolXyz: ["toolX", "toolY", "toolZ"],
  toolRpy: ["toolRx", "toolRy", "toolRz"],
  toolSize: ["toolSx", "toolSy", "toolSz"],
};

function readVec3(key) {
  const ids = VEC_FIELDS[key];
  if (!ids) return [];
  return ids.map(function (id) {
    return Number(document.getElementById(id).value);
  });
}

function writeVec3(key, arr, digits) {
  const ids = VEC_FIELDS[key];
  if (!ids) return;
  digits = digits == null ? 4 : digits;
  for (let i = 0; i < ids.length; i++) {
    const v = arr && arr[i] != null && isFinite(Number(arr[i])) ? Number(arr[i]) : 0;
    document.getElementById(ids[i]).value = Number(v).toFixed(digits);
  }
}

function copyVec3(key) {
  const text = fmtVec(readVec3(key), 6);
  const done = function () {
    document.getElementById("status").textContent = "已复制: " + text;
  };
  if (navigator.clipboard && navigator.clipboard.writeText) {
    navigator.clipboard.writeText(text).then(done).catch(function () {
      window.prompt("复制以下内容", text);
    });
  } else {
    window.prompt("复制以下内容", text);
  }
}

async function copyTextToClipboard(text, okMsg) {
  const t = text == null ? "" : String(text);
  const empty =
    !t.trim() ||
    t === "尚无结果" ||
    t === "未加载" ||
    t === "尚无结果。";
  if (empty) {
    notify("没有可复制的 JSON", "warn", 1800);
    return false;
  }
  try {
    if (navigator.clipboard && navigator.clipboard.writeText) {
      await navigator.clipboard.writeText(t);
    } else {
      const ta = document.createElement("textarea");
      ta.value = t;
      ta.style.position = "fixed";
      ta.style.left = "-9999px";
      document.body.appendChild(ta);
      ta.select();
      document.execCommand("copy");
      document.body.removeChild(ta);
    }
    notify(okMsg || "已复制 JSON", "ok", 1600);
    return true;
  } catch (e) {
    notify("复制失败: " + (e.message || String(e)), "err", 2200);
    return false;
  }
}

document.addEventListener("click", function (ev) {
  const btn = ev.target && ev.target.closest && ev.target.closest("[data-copy-json]");
  if (!btn) return;
  ev.preventDefault();
  ev.stopPropagation();
  const sel = btn.getAttribute("data-copy-json");
  const el = sel ? document.querySelector(sel) : null;
  const text = el ? el.value || el.textContent || "" : "";
  copyTextToClipboard(text, "JSON 已复制");
});

function readStartPose() {
  return {
    xyz: readVec3("startXyz"),
    rpy: degToRadArr(readVec3("startRpy")),
  };
}

function readGoalPose() {
  return {
    xyz: readVec3("goalXyz"),
    rpy: degToRadArr(readVec3("goalRpy")),
  };
}

function writePoseInputs(prefix, pose) {
  if (!pose) return;
  writeVec3(prefix + "Xyz", pose.xyz, 4);
  writeVec3(prefix + "Rpy", radToDegArr(pose.rpy), 2);
}

function drawEndpointPosesLive() {
  ArmViz.setEndpointPoses(readStartPose(), readGoalPose());
}

function setStatus(text, kind) {
  const el = document.getElementById("status");
  if (el) el.textContent = text || "";
  // U2-1: only toast success / error / warn — progress "info" stays in status line
  if (text && kind && kind !== "info") notify(text, kind);
}

function notify(message, kind, ms) {
  const host = document.getElementById("toastHost");
  if (!host || !message) return;
  const t = document.createElement("div");
  t.className = "toast " + (kind || "info");
  t.textContent = String(message);
  host.appendChild(t);
  const life = ms != null ? ms : kind === "err" ? 5200 : 3200;
  setTimeout(function () {
    t.style.opacity = "0";
    t.style.transition = "opacity 0.2s ease";
    setTimeout(function () {
      if (t.parentNode) t.parentNode.removeChild(t);
    }, 220);
  }, life);
}

function setPlanning(active) {
  document.getElementById("btnRun").disabled = active;
  document.getElementById("btnCancel").disabled = !active;
  const busy = document.getElementById("vizBusy");
  if (busy) {
    busy.hidden = !active;
    if (active) {
      const t = document.getElementById("vizBusyText");
      if (t) t.textContent = "规划中…";
      const vizTab = document.querySelector('.tab[data-tab="viz"]');
      if (vizTab && !vizTab.classList.contains("active")) vizTab.click();
    }
  }
  setTaskProgress(active, active ? "规划进行中…" : "");
  document.body.classList.toggle("is-planning", !!active);
}

function setHealth(ok, text) {
  const pill = document.getElementById("healthPill");
  const icon = document.getElementById("healthIcon");
  const label = document.getElementById("healthText");
  label.textContent = text;
  pill.className = "pill " + (ok ? "ok" : "warn");
  icon.src = ok ? "/icons/health-ok.png" : "/icons/health-warn.png";
}

async function refreshHealth() {
  try {
    const h = await api("/api/health");
    const name =
      (lastModel && lastModel.name) ||
      (h.robot_name || h.model_name || "");
    setHealth(
      !!h.ok,
      h.model_loaded ? (name ? "ready · " + name : "ready") : "no model"
    );
    const fv = document.getElementById("footerVersion");
    if (fv && h.version) fv.textContent = "Arm Planner v" + h.version;
    else if (fv && h.app) fv.textContent = String(h.app);
    const ipEl = document.getElementById("footerIp");
    if (ipEl) {
      const listen = h.listen || (h.bind_host && h.port ? h.bind_host + ":" + h.port : "");
      const visit = window.location.host || "";
      ipEl.textContent = listen
        ? "监听 " + listen + (visit && visit !== listen ? " · 访问 " + visit : "")
        : "访问 " + (visit || "—");
      ipEl.title = "bind=" + (h.bind_host || "") + " port=" + (h.port || "") + " location=" + visit;
    }
  } catch (_) {
    setHealth(false, "down");
  }
}

function tickFooterClock() {
  const el = document.getElementById("footerClock");
  if (!el) return;
  const d = new Date();
  const pad = function (n) {
    return String(n).padStart(2, "0");
  };
  const text =
    d.getFullYear() +
    "-" +
    pad(d.getMonth() + 1) +
    "-" +
    pad(d.getDate()) +
    " " +
    pad(d.getHours()) +
    ":" +
    pad(d.getMinutes()) +
    ":" +
    pad(d.getSeconds());
  el.textContent = text;
  el.setAttribute("datetime", d.toISOString());
}

const PREFS_KEY = "arm_planner_ui_prefs_v1";
const ACCEPT_KEY = "arm_planner_accept_v1";

function loadPrefs() {
  try {
    return JSON.parse(localStorage.getItem(PREFS_KEY) || "{}") || {};
  } catch (_) {
    return {};
  }
}

function savePrefs(patch) {
  const cur = loadPrefs();
  Object.keys(patch || {}).forEach(function (k) {
    cur[k] = patch[k];
  });
  try {
    localStorage.setItem(PREFS_KEY, JSON.stringify(cur));
  } catch (_) {}
}

function applyTheme(theme) {
  const t = theme === "light" ? "light" : "dark";
  document.documentElement.setAttribute("data-theme", t);
  savePrefs({ theme: t });
  const label = t === "light" ? "深色" : "浅色";
  const btn = document.getElementById("btnTheme");
  if (btn) btn.textContent = label;
  const btnAcc = document.getElementById("btnAcceptTheme");
  if (btnAcc) btnAcc.textContent = label;
  if (window.ArmViz && ArmViz.setTheme) ArmViz.setTheme(t);
  // Canvas may need a layout pass after chrome color/size shifts
  if (window.ArmViz && ArmViz.resize) {
    setTimeout(function () {
      ArmViz.resize();
    }, 30);
  }
}

function getSideCollapseState() {
  const layout = document.getElementById("mainLayout");
  return {
    model: !!(layout && layout.classList.contains("col-hide-model")),
    plan: !!(layout && layout.classList.contains("col-hide-plan")),
  };
}

function isR8Collapsed() {
  const el = document.getElementById("r8Section");
  return !el || el.classList.contains("is-collapsed");
}

function syncPanelExpandRail(state) {
  const top = document.getElementById("panelExpandTop");
  if (!top) return;
  const btnModel = top.querySelector('[data-expand-col="model"]');
  const btnPlan = top.querySelector('[data-expand-col="plan"]');
  const btnR8 = top.querySelector("[data-expand-r8]");
  const r8 = state && state.r8 != null ? !!state.r8 : isR8Collapsed();
  if (btnModel) btnModel.hidden = !state.model;
  if (btnPlan) btnPlan.hidden = !state.plan;
  if (btnR8) btnR8.hidden = !r8;
  top.hidden = !(state.model || state.plan || r8);
}

function applySideCollapse(state, opts) {
  opts = opts || {};
  const layout = document.getElementById("mainLayout");
  const modelPanel = document.getElementById("modelPanel");
  const planPanel = document.getElementById("planPanel");
  if (!layout) return;
  const next = {
    model: !!state.model,
    plan: !!state.plan,
    r8: state.r8 != null ? !!state.r8 : isR8Collapsed(),
  };
  layout.classList.toggle("col-hide-model", next.model);
  layout.classList.toggle("col-hide-plan", next.plan);
  if (modelPanel) modelPanel.classList.toggle("is-collapsed", next.model);
  if (planPanel) planPanel.classList.toggle("is-collapsed", next.plan);
  syncPanelExpandRail(next);
  if (!opts.skipSave) {
    savePrefs({ collapseModel: next.model, collapsePlan: next.plan });
  }
  if (window.ArmViz && ArmViz.resize) {
    requestAnimationFrame(function () {
      ArmViz.resize();
      setTimeout(function () {
        if (ArmViz.resize) ArmViz.resize();
      }, 40);
    });
  }
}

function applyR8Collapse(collapsed, opts) {
  opts = opts || {};
  const el = document.getElementById("r8Section");
  if (el) el.classList.toggle("is-collapsed", !!collapsed);
  const side = getSideCollapseState();
  side.r8 = !!collapsed;
  syncPanelExpandRail(side);
  if (!opts.skipSave) savePrefs({ collapseR8: !!collapsed });
}

function setSideCollapsed(col, collapsed) {
  const cur = getSideCollapseState();
  if (col === "model") cur.model = !!collapsed;
  if (col === "plan") cur.plan = !!collapsed;
  applySideCollapse(cur);
}

function wireSideCollapse() {
  document.querySelectorAll("[data-collapse-col]").forEach(function (btn) {
    btn.addEventListener("click", function () {
      const col = btn.getAttribute("data-collapse-col");
      if (!col) return;
      setSideCollapsed(col, true);
    });
  });
  document.querySelectorAll("[data-expand-col]").forEach(function (btn) {
    btn.addEventListener("click", function () {
      const col = btn.getAttribute("data-expand-col");
      if (!col) return;
      setSideCollapsed(col, false);
    });
  });
  const btnCollapseR8 = document.getElementById("btnCollapseR8");
  if (btnCollapseR8) {
    btnCollapseR8.addEventListener("click", function () {
      applyR8Collapse(true);
    });
  }
  const btnExpandR8 = document.querySelector("[data-expand-r8]");
  if (btnExpandR8) {
    btnExpandR8.addEventListener("click", function () {
      applyR8Collapse(false);
      const planPanel = document.getElementById("planPanel");
      if (planPanel && planPanel.classList.contains("is-collapsed")) {
        setSideCollapsed("plan", false);
      }
      if (planPanel && planPanel.scrollIntoView) {
        planPanel.scrollIntoView({ block: "nearest", behavior: "smooth" });
      }
    });
  }
}

/** Block mouse-wheel from nudging focused/hovered number inputs. */
function wireDisableNumberWheel() {
  document.addEventListener(
    "wheel",
    function (ev) {
      const t = ev.target;
      if (!t || t.tagName !== "INPUT") return;
      if (String(t.type || "").toLowerCase() !== "number") return;
      ev.preventDefault();
    },
    { passive: false, capture: true }
  );
}

function restoreUiPrefs() {
  const p = loadPrefs();
  if (p.theme) applyTheme(p.theme);
  else applyTheme(document.documentElement.getAttribute("data-theme") || "dark");
  if (p.playSpeed != null) {
    const el = document.getElementById("playSpeed");
    if (el) {
      el.value = p.playSpeed;
      el.dispatchEvent(new Event("input"));
    }
  }
  if (p.recordSpeed != null) {
    const el = document.getElementById("recordSpeed");
    if (el) el.value = p.recordSpeed;
  }
  if (Array.isArray(p.recordCams)) {
    document.querySelectorAll("#recordCameras input[type=checkbox]").forEach(function (cb) {
      cb.checked = p.recordCams.indexOf(cb.value) >= 0;
    });
  }
  applySideCollapse(
    { model: !!p.collapseModel, plan: !!p.collapsePlan },
    { skipSave: true }
  );
  // MoveIt defaults collapsed when preference is unset
  const r8Collapsed = Object.prototype.hasOwnProperty.call(p, "collapseR8")
    ? !!p.collapseR8
    : true;
  applyR8Collapse(r8Collapsed, { skipSave: true });
}

function persistRecordPrefs() {
  const cams = Array.from(
    document.querySelectorAll("#recordCameras input[type=checkbox]:checked")
  ).map(function (el) {
    return el.value;
  });
  savePrefs({
    recordCams: cams,
    recordSpeed: Number((document.getElementById("recordSpeed") || {}).value) || 0.5,
  });
}

const ACCEPT_ITEMS = [
  { id: "model", title: "模型加载", desc: "内置或客户端案例构型可加载，FK/网格可见" },
  { id: "scene", title: "场景与障碍", desc: "可添加障碍（也可空场景规划）" },
  { id: "plan", title: "路径规划", desc: "规划成功并显示路点/指标" },
  { id: "traj", title: "时间轨迹", desc: "自动生成轨迹且可三维回放" },
  { id: "video", title: "多机位录像", desc: "已导出 MP4（画布或服务端）" },
  { id: "demo_pack", title: "演示包 ZIP", desc: "已导出含结果的演示压缩包" },
  { id: "api", title: "HTTP API", desc: "Swagger /docs 可调用主要接口" },
  { id: "r8", title: "R8 MoveIt（可选）", desc: "Linux 旁路：启动→同步→规划或「同步 RViz 结果」叠到 MoveIt 图层" },
  { id: "gplus", title: "G+ 服务项（可选）", desc: "顶栏 G+ → 一键跑 G3/G4/G6/G7" },
  { id: "gplus_server", title: "G+ 服务示教", desc: "示教「G+ 服务项演示」跑通门禁/场景/诊断/段模板" },
  { id: "gplus_g1_client", title: "G1 交卷分析（Client）", desc: "Client 配方 ec616_gplus_g1：执行采数后 analyze" },
];

function loadAcceptState() {
  try {
    return JSON.parse(localStorage.getItem(ACCEPT_KEY) || "{}") || {};
  } catch (_) {
    return {};
  }
}

function saveAcceptState(state) {
  try {
    localStorage.setItem(ACCEPT_KEY, JSON.stringify(state || {}));
  } catch (_) {}
}

function renderAcceptList() {
  const host = document.getElementById("acceptList");
  if (!host) return;
  const st = loadAcceptState();
  host.innerHTML = ACCEPT_ITEMS.map(function (it) {
    const on = !!st[it.id];
    return (
      '<li class="' +
      (on ? "is-done" : "") +
      '">' +
      '<input type="checkbox" id="acc_' +
      it.id +
      '" data-accept="' +
      it.id +
      '"' +
      (on ? " checked" : "") +
      " />" +
      '<label for="acc_' +
      it.id +
      '">' +
      it.title +
      '<span class="accept-desc">' +
      it.desc +
      "</span></label></li>"
    );
  }).join("");
}

function openAcceptModal() {
  renderAcceptList();
  const t = document.documentElement.getAttribute("data-theme") || "dark";
  const btnAcc = document.getElementById("btnAcceptTheme");
  if (btnAcc) btnAcc.textContent = t === "light" ? "深色" : "浅色";
  const m = document.getElementById("acceptModal");
  if (m) {
    m.hidden = false;
    trapFocus(m);
  }
}

function closeAcceptModal() {
  const m = document.getElementById("acceptModal");
  if (m) m.hidden = true;
}

function setTaskProgress(on, label) {
  const box = document.getElementById("taskProgress");
  const lab = document.getElementById("taskProgressLabel");
  if (lab && label) lab.textContent = label;
  if (box) box.hidden = !on;
}

function setPlanInlineError(msg) {
  const el = document.getElementById("planInlineErr");
  if (!el) return;
  if (!msg) {
    el.hidden = true;
    el.textContent = "";
    ["start", "goal", "startX", "goalX"].forEach(function (id) {
      const n = document.getElementById(id);
      if (n) n.classList.remove("input-invalid");
    });
    return;
  }
  el.hidden = false;
  el.textContent = msg;
}

function validatePlanInputs() {
  const dof = (lastModel && lastModel.dof) || 6;
  const start = parseVec(document.getElementById("start").value);
  const goal = parseVec(document.getElementById("goal").value);
  const startEl = document.getElementById("start");
  const goalEl = document.getElementById("goal");
  if (startEl) startEl.classList.remove("input-invalid");
  if (goalEl) goalEl.classList.remove("input-invalid");
  if (start.length !== dof) {
    if (startEl) startEl.classList.add("input-invalid");
    setPlanInlineError("起点关节维数应为 " + dof + "，当前 " + start.length);
    return false;
  }
  if (goal.length !== dof) {
    if (goalEl) goalEl.classList.add("input-invalid");
    setPlanInlineError("终点关节维数应为 " + dof + "，当前 " + goal.length);
    return false;
  }
  if (start.some(function (v) { return !isFinite(v); }) || goal.some(function (v) { return !isFinite(v); })) {
    setPlanInlineError("起终点含无效数字");
    return false;
  }
  setPlanInlineError("");
  return true;
}

let _focusTrap = null;
function trapFocus(modal) {
  _focusTrap = modal;
  const focusables = modal.querySelectorAll(
    'button, [href], input, select, textarea, [tabindex]:not([tabindex="-1"])'
  );
  const first = focusables[0];
  const last = focusables[focusables.length - 1];
  if (first && first.focus) first.focus();
  modal.onkeydown = function (ev) {
    if (ev.key !== "Tab" || !focusables.length) return;
    if (ev.shiftKey && document.activeElement === first) {
      ev.preventDefault();
      last.focus();
    } else if (!ev.shiftKey && document.activeElement === last) {
      ev.preventDefault();
      first.focus();
    }
  };
}

async function downloadDemoPack() {
  setTaskProgress(true, "正在打包演示包…");
  try {
    const res = await fetch("/api/plan/export/demo-pack", {
      method: "POST",
      credentials: "same-origin",
      headers: { "Content-Type": "application/json" },
      body: "{}",
    });
    if (!res.ok) {
      let msg = res.statusText;
      try {
        const err = await res.json();
        msg = (err && err.message) || msg;
      } catch (_) {}
      throw new Error(msg);
    }
    const blob = await res.blob();
    const cd = res.headers.get("Content-Disposition") || "";
    let fname = "demo_pack.zip";
    const m = /filename[^;=\n]*=((['"]).*?\2|[^;\n]*)/.exec(cd);
    if (m && m[1]) fname = m[1].replace(/['"]/g, "");
    triggerBlobDownload(blob, fname);
    setStatus("已下载演示包 " + fname, "ok");
    setWorkflowSteps({ export: true }, "演示包已导出 · 可继续录像或调整场景");
    const st = loadAcceptState();
    // ZIP ≠ 录像；只记交付包，不冒充 video/plan
    st.demo_pack = true;
    saveAcceptState(st);
    if (typeof renderAcceptList === "function") renderAcceptList();
  } catch (e) {
    setStatus(e.message || String(e), "err");
  } finally {
    setTaskProgress(false);
  }
}

function openHelpModal() {
  const m = document.getElementById("helpModal");
  if (m) m.hidden = false;
}

function closeHelpModal() {
  const m = document.getElementById("helpModal");
  if (m) m.hidden = true;
}

function isTypingTarget(el) {
  if (!el) return false;
  const tag = (el.tagName || "").toLowerCase();
  return (
    tag === "input" ||
    tag === "textarea" ||
    tag === "select" ||
    el.isContentEditable
  );
}

const COACH_KEY = "arm_planner_coach_v1";
const COACH_STEPS = [
  {
    title: "欢迎使用 Arm Planner",
    body: "这是本机仿真路径规划工作台：加载机械臂构型、布置障碍、规划避障路径，再三维回放或导出多机位录像。",
  },
  {
    title: "最快路径：点「示教」",
    body: "顶部「示教」可选择多种分步流程（主路径、空场景、R5/R9、MoveIt、录像等）。选一条即可高亮界面并跟着做。",
  },
  {
    title: "规划 → 回放 → 录像",
    body: "Ctrl+Enter 点「规划」；Ctrl+Shift+O 或顶栏「路径对比」看 R5/R9。Linux 上可展开栏底「R8 MoveIt」做旁路对照（不替代本机规划）。对外演示打开「录像」导出 MP4。",
  },
];
let coachIndex = 0;

function renderCoachStep() {
  const step = COACH_STEPS[coachIndex] || COACH_STEPS[0];
  const title = document.getElementById("coachTitle");
  const body = document.getElementById("coachBody");
  const prev = document.getElementById("btnCoachPrev");
  const next = document.getElementById("btnCoachNext");
  const dots = document.getElementById("coachStepDot");
  if (title) title.textContent = step.title;
  if (body) body.textContent = step.body;
  if (prev) prev.hidden = coachIndex <= 0;
  if (next)
    next.textContent =
      coachIndex >= COACH_STEPS.length - 1 ? "选择示教" : "下一步";
  if (dots) {
    dots.innerHTML = COACH_STEPS.map(function (_, i) {
      return "<i class=\"" + (i === coachIndex ? "is-on" : "") + "\"></i>";
    }).join("");
  }
}

function openCoachModal() {
  // If model already loaded at boot, skip the "pick profile" emphasis page
  coachIndex = workflowState.model ? 1 : 0;
  if (coachIndex >= COACH_STEPS.length) coachIndex = COACH_STEPS.length - 1;
  renderCoachStep();
  const m = document.getElementById("coachModal");
  if (m) m.hidden = false;
}

function closeCoachModal(persist) {
  const m = document.getElementById("coachModal");
  if (m) m.hidden = true;
  if (persist) {
    try {
      localStorage.setItem(COACH_KEY, "1");
    } catch (_) {}
    const demo = document.getElementById("btnDemo");
    if (demo) {
      demo.focus();
      pulseEl(demo);
    }
  }
}

function maybeShowFirstRunCoach() {
  try {
    if (localStorage.getItem(COACH_KEY) === "1") return;
  } catch (_) {}
  openCoachModal();
}

function setActiveProfileBadge(profile, adapterHint) {
  const badge = document.getElementById("activeProfileBadge");
  if (!badge) return;
  if (!profile || !profile.id) {
    badge.hidden = true;
    badge.textContent = "";
    return;
  }
  const kind = profile.builtin ? "内置" : "用户";
  const extra = adapterHint
    ? '<span class="badge-adapter">' + adapterHint + "</span>"
    : "";
  badge.hidden = false;
  badge.innerHTML =
    '<span class="badge-kind">' +
    kind +
    "</span>" +
    (profile.label || profile.id) +
    extra;
}

async function refreshProfileAdapterBinding(profile) {
  const hint = document.getElementById("execProfileBinding");
  const sel = document.getElementById("execAdapterId");
  let adapterHint = "";
  try {
    const list = await api("/api/execution/adapters");
    const binding = (list && list.profile_adapter) || null;
    const def = (list && list.default) || "cs66_servoj";
    if (sel && def && Array.from(sel.options).some(function (o) {
      return o.value === def;
    })) {
      sel.value = def;
      if (typeof syncExecAdapterFields === "function") syncExecAdapterFields();
    }
    if (binding && binding.adapter_id) {
      const ip = binding.robot_ip || "";
      const port = binding.primary_port != null ? ":" + binding.primary_port : "";
      adapterHint = binding.adapter_id;
      if (hint) {
        hint.hidden = false;
        hint.textContent =
          "构型已上传 adapter：" +
          binding.adapter_id +
          (ip ? " · " + ip + port : "") +
          "（下发时可省略 adapter_id）";
      }
    } else if (hint) {
      hint.hidden = true;
      hint.textContent = "";
    }
  } catch (_) {
    if (hint) {
      hint.hidden = true;
      hint.textContent = "";
    }
  }
  if (profile) setActiveProfileBadge(profile, adapterHint);
  return adapterHint;
}

function applyRecordPreset(name) {
  const cams = document.querySelectorAll("#recordCameras input[type=checkbox]");
  const speed = document.getElementById("recordSpeed");
  const layout = document.getElementById("recordLayout");
  const want =
    name === "preview"
      ? { cams: ["iso", "front"], speed: 1, layout: "grid" }
      : { cams: ["iso", "front", "side", "top"], speed: 0.5, layout: "grid" };
  cams.forEach(function (el) {
    el.checked = want.cams.indexOf(el.value) >= 0;
  });
  if (speed) speed.value = String(want.speed);
  if (layout) layout.value = want.layout;
  document.querySelectorAll("[data-record-preset]").forEach(function (btn) {
    btn.classList.toggle("is-active", btn.getAttribute("data-record-preset") === name);
  });
  notify(name === "preview" ? "已套用「快速预览」" : "已套用「清晰演示」", "info", 1800);
}

let demoTour = {
  active: false,
  step: 0,
  wait: null,
  target: null,
};

function demoSleep(ms) {
  return new Promise(function (resolve) {
    setTimeout(resolve, ms);
  });
}

function pickDemoProfileId() {
  const prefer = ["elite_ec616", "elite_cs66", "demo_6r"];
  for (let i = 0; i < prefer.length; i++) {
    if (profileCatalog.some(function (p) { return p.id === prefer[i]; })) {
      return prefer[i];
    }
  }
  return (profileCatalog[0] && profileCatalog[0].id) || null;
}

function layoutDemoHighlight() {
  const ring = document.getElementById("demoRing");
  const annot = document.getElementById("demoAnnot");
  if (!ring || !annot || !demoTour.active) return;
  const el = demoTour.target;
  const pad = 8;
  let r;
  if (el && el.getBoundingClientRect) {
    r = el.getBoundingClientRect();
  } else {
    r = { top: 80, left: 24, width: 280, height: 80, right: 304, bottom: 160 };
  }
  const top = Math.max(8, r.top - pad);
  const left = Math.max(8, r.left - pad);
  const width = Math.max(40, Math.min(window.innerWidth - left - 8, r.width + pad * 2));
  const height = Math.max(36, Math.min(window.innerHeight - top - 8, r.height + pad * 2));
  ring.style.top = top + "px";
  ring.style.left = left + "px";
  ring.style.width = width + "px";
  ring.style.height = height + "px";

  const aw = annot.offsetWidth || 320;
  const ah = annot.offsetHeight || 180;
  let ax = r.right + 14;
  let ay = Math.max(12, r.top);
  if (ax + aw > window.innerWidth - 12) ax = r.left - aw - 14;
  if (ax < 12) ax = 12;
  if (ay + ah > window.innerHeight - 12) ay = Math.max(12, window.innerHeight - ah - 12);
  // If overlap with box, place below
  const overlap =
    ax < left + width && ax + aw > left && ay < top + height && ay + ah > top;
  if (overlap) {
    ay = Math.min(window.innerHeight - ah - 12, top + height + 12);
    ax = Math.min(Math.max(12, left), window.innerWidth - aw - 12);
  }
  annot.style.left = ax + "px";
  annot.style.top = ay + "px";
}

function showDemoStepUi(step, index, total) {
  const tour = document.getElementById("demoTour");
  const kicker = document.getElementById("demoAnnotKicker");
  const title = document.getElementById("demoAnnotTitle");
  const body = document.getElementById("demoAnnotBody");
  const next = document.getElementById("btnDemoNext");
  if (tour) tour.hidden = false;
  if (kicker) kicker.textContent = "示教 " + (index + 1) + " / " + total;
  if (title) title.textContent = step.title;
  if (body) body.textContent = step.body;
  if (next) {
    next.disabled = !!step.busy;
    next.textContent = step.nextLabel || (index >= total - 1 ? "完成" : "下一步");
  }
  const el = step.selector ? document.querySelector(step.selector) : null;
  demoTour.target = el;
  if (el && el.scrollIntoView) {
    el.scrollIntoView({ behavior: "smooth", block: "nearest", inline: "nearest" });
  }
  requestAnimationFrame(function () {
    layoutDemoHighlight();
    setTimeout(layoutDemoHighlight, 280);
  });
}

function endDemoTour(msg) {
  demoTour.active = false;
  const tour = document.getElementById("demoTour");
  if (tour) tour.hidden = true;
  demoTour.target = null;
  if (demoTour.wait) {
    const w = demoTour.wait;
    demoTour.wait = null;
    w(false);
  }
  const btn = document.getElementById("btnDemo");
  if (btn) {
    btn.disabled = false;
    btn.textContent = "示教";
  }
  if (msg) setStatus(msg, "ok");
}

function waitDemoAdvance() {
  return new Promise(function (resolve) {
    demoTour.wait = resolve;
  });
}

function closeTourPicker() {
  const m = document.getElementById("tourPickerModal");
  if (m) m.hidden = true;
}

function openTourPicker() {
  closeHelpModal();
  closeCoachModal(false);
  const list = document.getElementById("tourPickerList");
  const tours =
    (window.ArmPlannerTours && ArmPlannerTours.list && ArmPlannerTours.list()) ||
    [];
  if (list) {
    list.innerHTML = tours
      .map(function (t) {
        return (
          '<button type="button" class="tour-pick-card" data-tour-id="' +
          t.id +
          '" role="listitem">' +
          '<div class="tour-pick-top">' +
          '<span class="tour-pick-badge">' +
          (t.badge || "示教") +
          "</span>" +
          '<span class="tour-pick-mins">约 ' +
          (t.minutes || 2) +
          " 分钟</span>" +
          "</div>" +
          '<div class="tour-pick-title">' +
          t.title +
          "</div>" +
          '<p class="tour-pick-summary">' +
          (t.summary || "") +
          "</p>" +
          "</button>"
        );
      })
      .join("");
  }
  const m = document.getElementById("tourPickerModal");
  if (m) m.hidden = false;
}

async function applyDemoScene(pid) {
  const demoScene = {
    frame: "world",
    collision_mode:
      pid === "elite_cs66" || pid === "elite_ec616" ? "mesh" : "sphere_approx",
    check_self_collision: pid === "elite_cs66",
    obstacles: [
      {
        id: "table",
        type: "aabb",
        enabled: true,
        xyz: [0.45, 0.1, 0.05],
        rpy: [0, 0, 0],
        size: [0.35, 0.4, 0.08],
      },
      {
        id: "pillar",
        type: "aabb",
        enabled: true,
        xyz: [0.28, -0.15, 0.35],
        rpy: [0, 0, 0],
        size: [0.1, 0.1, 0.4],
      },
    ],
  };
  await api("/api/scene?persist=false", {
    method: "PUT",
    body: JSON.stringify(demoScene),
  });
  await refreshModelScene();
}

async function runProductDemo(tourId) {
  if (demoTour.active) {
    endDemoTour("已结束示教");
    return;
  }
  const id =
    tourId ||
    (window.ArmPlannerTours && ArmPlannerTours.defaultId) ||
    "quick_start";
  const meta =
    (window.ArmPlannerTours &&
      ArmPlannerTours.getMeta &&
      ArmPlannerTours.getMeta(id)) ||
    { title: id };
  const steps =
    (window.ArmPlannerTours &&
      ArmPlannerTours.build &&
      ArmPlannerTours.build(id, {
        pickDemoProfileId: pickDemoProfileId,
        loadProfileById: loadProfileById,
        applyDemoScene: applyDemoScene,
        demoSleep: demoSleep,
        runPlan: runPlan,
        openRecordPanel: openRecordPanel,
        skipSceneStep: skipSceneStep,
        openHelpModal: openHelpModal,
        closeHelpModal: closeHelpModal,
      })) ||
    [];
  if (!steps.length) {
    notify("示教目录未加载", "err", 2400);
    return;
  }

  closeTourPicker();
  closeHelpModal();
  closeCoachModal(true);
  const btn = document.getElementById("btnDemo");
  if (btn) btn.textContent = "停止";
  demoTour.active = true;
  demoTour.step = 0;
  window.addEventListener("resize", layoutDemoHighlight);

  try {
    for (let i = 0; i < steps.length; i++) {
      if (!demoTour.active) return;
      demoTour.step = i;
      const step = steps[i];
      if (step.wf) focusWorkflowStep(step.wf);
      showDemoStepUi(step, i, steps.length);
      if (step.run) {
        const next = document.getElementById("btnDemoNext");
        if (next && step.busy) {
          next.disabled = true;
          next.textContent = step.nextLabel || "请稍候…";
        }
        await step.run();
        if (!demoTour.active) return;
        if (next) {
          next.disabled = false;
          next.textContent = i >= steps.length - 1 ? "完成" : "下一步";
        }
        showDemoStepUi(
          Object.assign({}, step, {
            busy: false,
            nextLabel: i >= steps.length - 1 ? "完成" : "下一步",
          }),
          i,
          steps.length
        );
      }
      const go = await waitDemoAdvance();
      if (!go) return;
    }
    endDemoTour("示教结束 · " + (meta.title || id));
    notify("已完成示教：「" + (meta.title || id) + "」", "ok", 4200);
  } catch (e) {
    endDemoTour("");
    setStatus(e.message || String(e), "err");
  } finally {
    window.removeEventListener("resize", layoutDemoHighlight);
    if (demoTour.active) endDemoTour("");
  }
}

async function skipSceneStep() {
  // Prefer catalog 「空场景」when available so list + pose pairs stay consistent.
  const hasEmpty =
    sceneCatalog &&
    sceneCatalog.scenes &&
    sceneCatalog.scenes.some(function (s) {
      return s.id === "empty";
    });
  if (hasEmpty) {
    try {
      await applyCatalogScene("empty", { persist: true, silent: true });
    } catch (_) {
      /* ignore — still mark scene skipped */
    }
  }
  setWorkflowSteps(
    { scene: true },
    "③ 空场景已确认 · 确认起终点后点击「规划」"
  );
  focusWorkflowStep("plan");
  notify("已跳过障碍布置（空场景规划）", "ok", 2200);
}

let sceneSyncLock = false;
let sceneDirty = false;
let paused = false;
let lastModel = null;
let lastScene = null;

function chip(html, cls) {
  return '<span class="chip' + (cls ? " " + cls : "") + '">' + html + "</span>";
}

function radToDeg(v) {
  return (Number(v) * 180) / Math.PI;
}

function clamp01(t) {
  return Math.max(0, Math.min(1, t));
}

function pctOnRange(v, lo, hi) {
  if (!isFinite(v) || !isFinite(lo) || !isFinite(hi) || hi <= lo) return 50;
  return clamp01((v - lo) / (hi - lo)) * 100;
}

function renderModelCard(model) {
  lastModel = model || null;
  const nameEl = document.getElementById("modelName");
  const chips = document.getElementById("modelChips");
  const warns = document.getElementById("modelWarns");
  if (!model) {
    nameEl.textContent = "未加载";
    chips.innerHTML = "";
    warns.innerHTML = "";
    document.getElementById("jointScales").innerHTML =
      '<div class="obs-empty">加载模型后显示限位刻度</div>';
    renderToolPanel(null);
    return;
  }
  nameEl.textContent = model.name || "unnamed";
  const tool = model.tool || null;
  const toolOn = tool && tool.enabled;
  chips.innerHTML = [
    chip("DOF <strong>" + model.dof + "</strong>"),
    chip("源 <strong>" + (model.source || "-") + "</strong>"),
    model.has_collision_geometry
      ? chip("碰撞网格 <strong>有</strong>", "ok")
      : chip("碰撞 <strong>球近似</strong>", "warn"),
    toolOn
      ? chip(
          "工具 <strong>" +
            (tool.use_mesh ? (tool.mesh_ready ? "mesh" : "mesh?") : "OBB") +
            "</strong>",
          tool.use_mesh && tool.mesh_ready ? "ok" : tool.use_mesh ? "warn" : "ok"
        )
      : chip("工具 <strong>关</strong>"),
  ].join("");
  warns.innerHTML = (model.warnings || [])
    .map(function (w) {
      return "<div>· " + w + "</div>";
    })
    .join("");
  renderJointScales();
  renderToolPanel(model.tool || null);
}

function syncToolTypeFields() {
  const isSphere = document.getElementById("toolType").value === "sphere";
  document.getElementById("toolRadiusLab").hidden = !isSphere;
  document.getElementById("toolSizeLab").hidden = isSphere;
}

function syncToolFieldsVisible() {
  const on = document.getElementById("toolEnabled").checked;
  document.getElementById("toolFields").hidden = !on;
}

function syncToolMeshStatus(tool) {
  const el = document.getElementById("toolMeshStatus");
  if (!el) return;
  const useMesh = !!(tool && tool.use_mesh);
  if (!useMesh) {
    el.hidden = true;
    el.textContent = "";
    return;
  }
  const sum = (tool && tool.mesh_summary) || null;
  const ready = !!(tool && tool.mesh_ready);
  if (ready && sum) {
    el.textContent =
      "已加载 " +
      (sum.n_meshes || 0) +
      " 个 STL" +
      (sum.fcl ? " · FCL" : " · GJK") +
      (sum.files && sum.files.length
        ? " · " + sum.files.slice(0, 3).join(", ") + (sum.files.length > 3 ? "…" : "")
        : "");
    el.hidden = false;
  } else {
    const warns =
      sum && sum.warnings && sum.warnings.length
        ? sum.warnings[0]
        : "mesh 未就绪，将回退 OBB";
    el.textContent = warns;
    el.hidden = false;
  }
}

function renderToolPanel(tool) {
  const t = tool || {
    enabled: false,
    name: "tool",
    type: "sphere",
    pose: { xyz: [0, 0, 0.08], rpy: [0, 0, 0] },
    radius: 0.05,
    size: [0.08, 0.08, 0.12],
    use_mesh: false,
  };
  document.getElementById("toolEnabled").checked = !!t.enabled;
  document.getElementById("toolName").value = t.name || "tool";
  const useMeshEl = document.getElementById("toolUseMesh");
  if (useMeshEl) useMeshEl.checked = !!t.use_mesh;
  document.getElementById("toolType").value = t.type === "aabb" ? "aabb" : "sphere";
  writeVec3("toolXyz", (t.pose && t.pose.xyz) || [0, 0, 0.08], 4);
  writeVec3("toolRpy", radToDegArr((t.pose && t.pose.rpy) || [0, 0, 0]), 2);
  document.getElementById("toolRadius").value = String(
    t.radius != null ? Number(t.radius) : 0.05
  );
  writeVec3("toolSize", t.size || [0.08, 0.08, 0.12], 3);
  syncToolTypeFields();
  syncToolFieldsVisible();
  syncToolMeshStatus(t);
}

function collectToolBody() {
  const useMesh = !!(document.getElementById("toolUseMesh") || {}).checked;
  return {
    enabled: document.getElementById("toolEnabled").checked,
    name: document.getElementById("toolName").value.trim() || "tool",
    type: document.getElementById("toolType").value,
    use_mesh: useMesh,
    pose: {
      xyz: readVec3("toolXyz"),
      rpy: degToRadArr(readVec3("toolRpy")),
    },
    radius: Number(document.getElementById("toolRadius").value),
    size: readVec3("toolSize"),
  };
}

let toolTimer = null;

function refreshToolChipOnly(tool) {
  if (!lastModel) return;
  lastModel.tool = tool;
  const toolOn = tool && tool.enabled;
  const chips = document.getElementById("modelChips");
  if (!chips) return;
  // Rebuild chips from lastModel without rewriting tool form fields.
  chips.innerHTML = [
    chip("DOF <strong>" + lastModel.dof + "</strong>"),
    chip("源 <strong>" + (lastModel.source || "-") + "</strong>"),
    lastModel.has_collision_geometry
      ? chip("碰撞网格 <strong>有</strong>", "ok")
      : chip("碰撞 <strong>球近似</strong>", "warn"),
    toolOn
      ? chip(
          "工具 <strong>" +
            (tool.use_mesh ? (tool.mesh_ready ? "mesh" : "mesh?") : "OBB") +
            "</strong>",
          tool.use_mesh && tool.mesh_ready ? "ok" : tool.use_mesh ? "warn" : "ok"
        )
      : chip("工具 <strong>关</strong>"),
  ].join("");
}

async function applyToolSettings(opts) {
  opts = opts || {};
  try {
    const saved = await api("/api/model/tool", {
      method: "PUT",
      body: JSON.stringify(collectToolBody()),
    });
    if (opts.skipPanel) {
      refreshToolChipOnly(saved);
    } else {
      if (lastModel) lastModel.tool = saved;
      renderToolPanel(saved);
      renderModelCard(lastModel);
      // Explicit apply: jump to 3D so the translucent tool is visible.
      const vizTab = document.querySelector('.tab[data-tab="viz"]');
      if (vizTab) vizTab.click();
    }
    // Keep current orbit/zoom; only refresh tool geometry at start pose.
    await previewArmAtStart({ keepCamera: true });
    if (saved.enabled) {
      const r = saved.use_mesh
        ? saved.mesh_ready
          ? "mesh×" +
            ((saved.mesh_summary && saved.mesh_summary.n_meshes) || 0) +
            (saved.mesh_summary && saved.mesh_summary.fcl ? "+FCL" : "+GJK")
          : "mesh未就绪→OBB"
        : saved.type === "aabb" && saved.size
          ? "size=[" +
            saved.size.map(function (v) {
              return Number(v).toFixed(3);
            }).join(",") +
            "]"
          : "r=" + Number(saved.radius).toFixed(3) + "m";
      const xyz = (saved.pose && saved.pose.xyz) || [0, 0, 0];
      document.getElementById("status").textContent =
        "工具已应用并刷新画布 · " +
        r +
        " · xyz=[" +
        xyz.map(function (v) {
          return Number(v).toFixed(3);
        }).join(",") +
        "]";
      if (ArmViz.resize) ArmViz.resize();
    } else {
      document.getElementById("status").textContent = "工具碰撞已关闭（仅连杆）";
    }
  } catch (e) {
    document.getElementById("status").textContent =
      "工具设置失败: " + (e.message || String(e));
  }
}

function scheduleToolLiveUpdate() {
  syncToolFieldsVisible();
  syncToolTypeFields();
  if (toolTimer) clearTimeout(toolTimer);
  toolTimer = setTimeout(function () {
    applyToolSettings({ skipPanel: true });
  }, 200);
}

function renderJointScales() {
  const host = document.getElementById("jointScales");
  if (!lastModel || !lastModel.joint_names) {
    host.innerHTML = '<div class="obs-empty">加载模型后显示限位刻度</div>';
    return;
  }
  const qStart = parseVec(document.getElementById("start").value);
  const qGoal = parseVec(document.getElementById("goal").value);
  const names = lastModel.joint_names;
  const qMin = lastModel.q_min || [];
  const qMax = lastModel.q_max || [];
  host.innerHTML = "";
  names.forEach(function (name, i) {
    const lo = Number(qMin[i]);
    const hi = Number(qMax[i]);
    const row = document.createElement("div");
    row.className = "scale-row";
    const head = document.createElement("div");
    head.className = "scale-head";
    head.innerHTML =
      '<span class="name">' +
      name +
      '</span><span class="vals">' +
      radToDeg(lo).toFixed(0) +
      "° … " +
      radToDeg(hi).toFixed(0) +
      "°</span>";
    const track = document.createElement("div");
    track.className = "scale-track";
    track.innerHTML = '<div class="scale-fill"></div>';
    const ticks = document.createElement("div");
    ticks.className = "scale-ticks";
    [0, 0.25, 0.5, 0.75, 1].forEach(function (t) {
      const s = document.createElement("span");
      if (t === 0 || t === 0.5 || t === 1) s.className = "major";
      s.style.left = t * 100 + "%";
      ticks.appendChild(s);
    });
    // zero tick if within range
    if (lo < 0 && hi > 0) {
      const z = document.createElement("span");
      z.className = "major";
      z.style.left = pctOnRange(0, lo, hi) + "%";
      z.style.background = "rgba(240,180,41,0.7)";
      ticks.appendChild(z);
    }
    track.appendChild(ticks);
    if (isFinite(qStart[i])) {
      const m = document.createElement("div");
      m.className = "scale-marker start";
      m.style.left = pctOnRange(qStart[i], lo, hi) + "%";
      m.title = "start " + radToDeg(qStart[i]).toFixed(1) + "°";
      track.appendChild(m);
    }
    if (isFinite(qGoal[i])) {
      const m = document.createElement("div");
      m.className = "scale-marker goal";
      m.style.left = pctOnRange(qGoal[i], lo, hi) + "%";
      m.title = "goal " + radToDeg(qGoal[i]).toFixed(1) + "°";
      track.appendChild(m);
    }
    const foot = document.createElement("div");
    foot.className = "scale-foot";
    foot.innerHTML =
      "<span>" +
      (isFinite(qStart[i]) ? radToDeg(qStart[i]).toFixed(1) + "°" : "—") +
      "</span><span>" +
      (isFinite(qGoal[i]) ? radToDeg(qGoal[i]).toFixed(1) + "°" : "—") +
      "</span>";
    row.appendChild(head);
    row.appendChild(track);
    row.appendChild(foot);
    host.appendChild(row);
  });
}

function renderSceneCard(scene) {
  lastScene = scene || null;
  const chips = document.getElementById("sceneChips");
  if (!scene) {
    chips.innerHTML = chip("未加载");
    return;
  }
  const obs = scene.obstacles || [];
  const on = obs.filter(function (o) {
    return o.enabled !== false;
  }).length;
  const active =
    (sceneCatalog &&
      sceneCatalog.scenes &&
      sceneCatalog.scenes.find(function (s) {
        return s.id === activeSceneId;
      })) ||
    null;
  const parts = [];
  if (active) {
    parts.push(chip("场景 <strong>" + (active.label || active.id) + "</strong>"));
  }
  parts.push(
    chip("frame <strong>" + (scene.frame || "world") + "</strong>"),
    chip("碰撞 <strong>" + (scene.collision_mode || "-") + "</strong>"),
    chip("障碍 <strong>" + on + "</strong>/" + obs.length)
  );
  chips.innerHTML = parts.join("");
}

function sceneObstaclesToViz(scene) {
  return (scene.obstacles || []).map(function (o) {
    return {
      id: o.id,
      type: o.type || "aabb",
      xyz: (o.pose && o.pose.xyz) || o.xyz || [0, 0, 0],
      rpy: (o.pose && o.pose.rpy) || o.rpy || [0, 0, 0],
      radius: o.radius,
      size: o.size,
      enabled: o.enabled !== false,
    };
  });
}

function vizObstaclesToScene(list, base) {
  return {
    frame: (base && base.frame) || "world",
    collision_mode: (base && base.collision_mode) || "sphere_approx",
    obstacles: (list || []).map(function (o) {
      return {
        id: o.id,
        type: o.type,
        pose: { xyz: o.xyz, rpy: o.rpy || [0, 0, 0] },
        radius: o.type === "sphere" ? o.radius : null,
        size: o.type === "aabb" ? o.size : null,
        enabled: o.enabled !== false,
      };
    }),
  };
}

function obsExtent(obs) {
  if (obs.type === "sphere") return Number(obs.radius) || 0.05;
  const s = obs.size || [0.1, 0.1, 0.1];
  return Math.max(Number(s[0]) || 0, Number(s[1]) || 0, Number(s[2]) || 0);
}

function syncObsEditTypeFields() {
  const isSphere = document.getElementById("obsEditType").value === "sphere";
  document.getElementById("obsEditRadiusLab").hidden = !isSphere;
  document.getElementById("obsEditSizeLab").hidden = isSphere;
}

function closeObstacleEditor() {
  document.getElementById("obsModal").hidden = true;
  document.getElementById("obsEditErr").hidden = true;
}

function openObstacleEditor(id) {
  const obs = ArmViz.getObstacle(id);
  if (!obs) return;
  document.getElementById("obsEditOrigId").value = obs.id;
  document.getElementById("obsEditId").value = obs.id;
  document.getElementById("obsEditType").value = obs.type === "sphere" ? "sphere" : "aabb";
  writeVec3("obsEditXyz", obs.xyz, 4);
  writeVec3("obsEditRpy", radToDegArr(obs.rpy || [0, 0, 0]), 2);
  document.getElementById("obsEditRadius").value = String(
    obs.radius != null ? Number(obs.radius) : 0.05
  );
  writeVec3("obsEditSize", obs.size || [0.1, 0.1, 0.1], 3);
  document.getElementById("obsEditEnabled").checked = obs.enabled !== false;
  document.getElementById("obsEditErr").hidden = true;
  document.getElementById("obsModalTitle").textContent = "编辑障碍物 · " + obs.id;
  syncObsEditTypeFields();
  document.getElementById("obsModal").hidden = false;
  document.getElementById("obsEditId").focus();
}

function confirmObstacleEditor() {
  const origId = document.getElementById("obsEditOrigId").value;
  const type = document.getElementById("obsEditType").value;
  const xyz = readVec3("obsEditXyz");
  const rpyDeg = readVec3("obsEditRpy");
  const patch = {
    id: document.getElementById("obsEditId").value.trim(),
    type: type,
    xyz: xyz,
    rpy: degToRadArr(rpyDeg),
    enabled: document.getElementById("obsEditEnabled").checked,
    radius: Number(document.getElementById("obsEditRadius").value),
    size: readVec3("obsEditSize"),
  };
  const res = ArmViz.updateObstacle(origId, patch);
  const err = document.getElementById("obsEditErr");
  if (!res.ok) {
    err.textContent = res.error || "保存失败";
    err.hidden = false;
    return;
  }
  closeObstacleEditor();
  document.getElementById("status").textContent =
    "已更新障碍物 " + res.obstacle.id + " 并写回场景";
}

function renderObstacleList(list) {
  const host = document.getElementById("obstacleList");
  host.innerHTML = "";
  if (!list || !list.length) {
    const empty = document.createElement("div");
    empty.className = "obs-empty";
    empty.textContent = "无障碍物 · 可在三维里手绘添加";
    host.appendChild(empty);
    return;
  }
  const toolbar = document.createElement("div");
  toolbar.className = "obs-toolbar";
  const clearBtn = document.createElement("button");
  clearBtn.type = "button";
  clearBtn.className = "btn compact danger";
  clearBtn.textContent = "清空全部";
  clearBtn.addEventListener("click", function () {
    if (!confirm("确认删除全部障碍物并保存到场景？")) return;
    ArmViz.clearObstacles();
  });
  toolbar.appendChild(clearBtn);
  host.appendChild(toolbar);

  const maxExt = Math.max.apply(
    null,
    list.map(obsExtent).concat([0.2])
  );
  list.forEach(function (obs) {
    const row = document.createElement("div");
    row.className = "obs-row" + (obs.enabled === false ? " off" : "");
    row.title = "点击编辑参数";
    row.addEventListener("click", function (ev) {
      if (ev.target.closest(".obs-toggle, .obs-del")) return;
      openObstacleEditor(obs.id);
    });
    const toggle = document.createElement("label");
    toggle.className = "obs-toggle";
    toggle.title = "显示并参与碰撞";
    const cb = document.createElement("input");
    cb.type = "checkbox";
    cb.checked = obs.enabled !== false;
    cb.addEventListener("change", function () {
      ArmViz.setObstacleEnabled(obs.id, cb.checked);
    });
    toggle.appendChild(cb);
    const idEl = document.createElement("span");
    idEl.className = "obs-id";
    idEl.textContent = obs.id;
    const typeEl = document.createElement("span");
    typeEl.className = "obs-type";
    typeEl.textContent = obs.type;
    const delBtn = document.createElement("button");
    delBtn.type = "button";
    delBtn.className = "btn compact danger obs-del";
    delBtn.textContent = "删除";
    delBtn.title = "删除并保存";
    delBtn.addEventListener("click", function () {
      if (!confirm("删除障碍物「" + obs.id + "」并保存？")) return;
      closeObstacleEditor();
      ArmViz.removeObstacle(obs.id);
      document.getElementById("status").textContent =
        "已删除 " + obs.id + " 并写回场景";
    });
    const meta = document.createElement("div");
    meta.className = "obs-meta";
    const ext = obsExtent(obs);
    const meter = document.createElement("div");
    meter.className = "obs-meter";
    meter.innerHTML = "<i style=\"width:" + clamp01(ext / maxExt) * 100 + "%\"></i>";
    const text = document.createElement("div");
    text.className = "obs-meta-text";
    const xyz = (obs.xyz || [0, 0, 0]).map(function (v) {
      return Number(v).toFixed(2);
    });
    const dim =
      obs.type === "sphere"
        ? "r=" + (Number(obs.radius) || 0).toFixed(3) + " m"
        : "size=" +
          ((obs.size || []).map(function (v) {
            return Number(v).toFixed(2);
          }).join("×") || "-") +
          " m";
    text.innerHTML = "<span>" + dim + "</span><span>xyz " + xyz.join(",") + "</span>";
    meta.appendChild(meter);
    meta.appendChild(text);
    row.appendChild(toggle);
    row.appendChild(idEl);
    row.appendChild(typeEl);
    row.appendChild(delBtn);
    row.appendChild(meta);
    host.appendChild(row);
  });
}

async function persistObstaclesFromViz() {
  if (sceneSyncLock) {
    sceneDirty = true;
    return;
  }
  sceneSyncLock = true;
  try {
    do {
      sceneDirty = false;
      const current = await api("/api/scene");
      const body = vizObstaclesToScene(ArmViz.getObstacles(), current);
      const saved = await api("/api/scene", {
        method: "PUT",
        body: JSON.stringify(body),
      });
      document.getElementById("sceneBox").textContent = JSON.stringify(saved, null, 2);
      renderSceneCard(saved);
      renderObstacleList(sceneObstaclesToViz(saved));
      const n = (saved.obstacles && saved.obstacles.length) || 0;
      if (n > 0) {
        setWorkflowSteps(
          { scene: true },
          "③ 确认起终点后点击「规划」"
        );
      }
      if (saved.persisted_to) {
        document.getElementById("status").textContent =
          "障碍物已保存到本地 · " + saved.persisted_to;
      }
    } while (sceneDirty);
  } catch (e) {
    document.getElementById("status").textContent =
      "场景保存失败: " + (e.message || String(e));
  } finally {
    sceneSyncLock = false;
  }
}

async function refreshModelScene() {
  let hasModel = false;
  let hasScene = false;
  try {
    const model = await api("/api/model");
    document.getElementById("modelBox").textContent = JSON.stringify(model, null, 2);
    renderModelCard(model);
    hasModel = !!(model && (model.name || model.dof));
  } catch (_) {
    document.getElementById("modelBox").textContent = "未加载";
    renderModelCard(null);
  }
  let nObs = 0;
  try {
    const scene = await api("/api/scene");
    document.getElementById("sceneBox").textContent = JSON.stringify(scene, null, 2);
    renderSceneCard(scene);
    const vizObs = sceneObstaclesToViz(scene);
    renderObstacleList(vizObs);
    ArmViz.setObstacles(vizObs, false);
    nObs = (vizObs && vizObs.length) || 0;
    // Empty scene is legal; mark scene done if obstacles exist, skipped, or already planned
    hasScene = nObs > 0 || !!workflowState.scene || !!workflowState.plan;
  } catch (_) {
    document.getElementById("sceneBox").textContent = "";
    renderSceneCard(null);
    renderObstacleList([]);
    hasScene = !!workflowState.scene || !!workflowState.plan;
  }
  setWorkflowSteps(
    { model: hasModel, scene: hasScene },
    !hasModel
      ? "① 选择顶部构型，或点「演示」"
      : !hasScene
        ? "② 障碍可选：三维绘制，或点「跳过（空场景）」直接规划"
        : !workflowState.plan
          ? "③ 确认起终点后点击「规划」"
          : null
  );
  if (ArmViz.setVizEmpty) ArmViz.setVizEmpty(!hasModel);
}

const EXTRA_BY_ALGO = {
  rrt: ["goal_bias"],
  bi_rrt: ["goal_bias"],
  bi_apf_rrt: ["goal_bias"],
  rrt_star: ["goal_bias", "rewire_radius"],
  informed_rrt_star: ["goal_bias", "rewire_radius"],
  apf_rrt: ["goal_bias", "apf_weight", "k_att", "k_rep", "rho0"],
  apf: ["k_att", "k_rep", "rho0"],
  prm: ["n_samples", "k_neighbors"],
  astar: ["grid_resolution"],
};

function numInput(id, fallback) {
  const el = document.getElementById(id);
  const v = Number(el && el.value);
  return isFinite(v) ? v : fallback;
}

function setNumInput(id, value) {
  if (value == null || !isFinite(Number(value))) return;
  const el = document.getElementById(id);
  if (el) el.value = String(value);
}

function updateExtraVisibility() {
  const algo = document.getElementById("algorithm").value;
  const keys = EXTRA_BY_ALGO[algo] || [];
  const hint = document.getElementById("extraAlgoHint");
  hint.textContent = keys.length ? "(" + algo + ")" : "(" + algo + " · 无专属项)";
  document.querySelectorAll("#extraParamGrid [data-extra]").forEach(function (lab) {
    const key = lab.getAttribute("data-extra");
    if (keys.indexOf(key) >= 0) lab.removeAttribute("hidden");
    else lab.setAttribute("hidden", "");
  });
}

function collectR5Extra() {
  const enabled = !!(document.getElementById("r5Enable") && document.getElementById("r5Enable").checked);
  if (!enabled) return { path_optimize: false };
  return {
    path_optimize: {
      enabled: true,
      shortcut: !!(document.getElementById("r5Shortcut") && document.getElementById("r5Shortcut").checked),
      smooth: !!(document.getElementById("r5Smooth") && document.getElementById("r5Smooth").checked),
      clearance: !!(document.getElementById("r5Clearance") && document.getElementById("r5Clearance").checked),
      shortcut_rounds: numInput("r5ShortcutRounds", 64),
      smooth_passes: numInput("r5SmoothPasses", 4),
      clearance_passes: numInput("r5ClearancePasses", 2),
    },
  };
}

function collectR9Extra() {
  const enabled = !!(document.getElementById("r9Enable") && document.getElementById("r9Enable").checked);
  if (!enabled) return { traj_optimize: false };
  return {
    traj_optimize: {
      enabled: true,
      n_points: numInput("r9NPoints", 48),
      max_iters: numInput("r9MaxIters", 40),
      w_obstacle: numInput("r9WObs", 8),
      obstacle_epsilon_m: numInput("r9Eps", 0.06),
    },
  };
}

function applyR9Controls(ex) {
  ex = ex || {};
  const raw = ex.traj_optimize;
  const enEl = document.getElementById("r9Enable");
  if (!enEl) return;
  let enabled = false;
  let cfg = {};
  if (raw === true || raw === 1 || raw === "true") enabled = true;
  else if (raw && typeof raw === "object") {
    cfg = raw;
    enabled = raw.enabled !== false;
  }
  enEl.checked = enabled;
  if (cfg.n_points != null) setNumInput("r9NPoints", cfg.n_points);
  if (cfg.max_iters != null) setNumInput("r9MaxIters", cfg.max_iters);
  if (cfg.w_obstacle != null) setNumInput("r9WObs", cfg.w_obstacle);
  if (cfg.obstacle_epsilon_m != null) setNumInput("r9Eps", cfg.obstacle_epsilon_m);
  else if (cfg.epsilon != null) setNumInput("r9Eps", cfg.epsilon);
}

function setR9Report(text, kind) {
  const box = document.getElementById("r9ReportBox");
  if (!box) return;
  box.textContent = text || "规划后显示 R9 光滑/障碍代价。";
  box.classList.toggle("is-on", kind === "on");
  box.classList.toggle("is-off", kind === "off");
}

async function refreshR9Report() {
  try {
    const rep = await api("/api/plan/last/traj-optimize");
    if (!rep || rep.enabled === false) {
      setR9Report("R9 未启用（traj_optimize=false）。勾选后重跑。", "off");
      return rep;
    }
    const msg =
      (rep.message || "R9") +
      "\n路点 " +
      rep.before_waypoints +
      " → " +
      rep.after_waypoints +
      " · 光滑 " +
      Number(rep.before_smooth_cost || 0).toFixed(4) +
      " → " +
      Number(rep.after_smooth_cost || 0).toFixed(4) +
      "\n障碍势 " +
      Number(rep.before_obs_cost || 0).toFixed(4) +
      " → " +
      Number(rep.after_obs_cost || 0).toFixed(4) +
      " · iters " +
      (rep.iters_ran || 0) +
      "/" +
      (rep.accepted_steps || 0);
    setR9Report(msg, rep.ok === false ? "off" : "on");
    return rep;
  } catch (_) {
    setR9Report("尚无 R9 报告（先启用并规划）。", "off");
    return null;
  }
}

function applyR5Controls(ex) {
  ex = ex || {};
  const raw = ex.path_optimize;
  const enEl = document.getElementById("r5Enable");
  if (!enEl) return;
  let enabled = true;
  let cfg = {};
  if (raw === false || raw === 0 || raw === "false") enabled = false;
  else if (raw && typeof raw === "object") {
    cfg = raw;
    if (raw.enabled === false) enabled = false;
  }
  enEl.checked = enabled;
  const map = [
    ["r5Shortcut", "shortcut", true],
    ["r5Smooth", "smooth", true],
    ["r5Clearance", "clearance", true],
  ];
  map.forEach(function (row) {
    const el = document.getElementById(row[0]);
    if (!el) return;
    if (cfg[row[1]] == null) el.checked = row[2];
    else el.checked = !!cfg[row[1]];
  });
  if (cfg.shortcut_rounds != null) setNumInput("r5ShortcutRounds", cfg.shortcut_rounds);
  if (cfg.smooth_passes != null) setNumInput("r5SmoothPasses", cfg.smooth_passes);
  if (cfg.clearance_passes != null) setNumInput("r5ClearancePasses", cfg.clearance_passes);
}

function setR5Report(text, kind) {
  const box = document.getElementById("r5ReportBox");
  if (!box) return;
  box.textContent = text || "规划后显示 R5 指标（路点数 / 长度 / 折角）。";
  box.classList.toggle("is-on", kind === "on");
  box.classList.toggle("is-off", kind === "off");
}

async function refreshR5Report() {
  try {
    const rep = await api("/api/plan/last/path-optimize");
    if (!rep || rep.enabled === false) {
      setR5Report("R5 未启用（path_optimize=false）。勾选后重跑可对比。", "off");
      return rep;
    }
    const msg =
      (rep.message || "R5") +
      "\n路点 " +
      rep.before_waypoints +
      " → " +
      rep.after_waypoints +
      " · 长度 " +
      Number(rep.before_length || 0).toFixed(4) +
      " → " +
      Number(rep.after_length || 0).toFixed(4) +
      " (Δ " +
      Number(rep.length_delta || 0).toFixed(4) +
      ")" +
      "\n折角 " +
      Number(rep.before_corner || 0).toFixed(3) +
      " → " +
      Number(rep.after_corner || 0).toFixed(3) +
      " · stages: " +
      ((rep.stages && rep.stages.join(", ")) || "—");
    setR5Report(msg, "on");
    return rep;
  } catch (_) {
    setR5Report("尚无 R5 报告（先规划）。", "off");
    return null;
  }
}

function collectPlanParams() {
  const algo = document.getElementById("algorithm").value;
  const keys = EXTRA_BY_ALGO[algo] || [];
  const extraAll = {
    goal_bias: numInput("goalBias", 0.25),
    rewire_radius: numInput("rewireRadius", 0.45),
    apf_weight: numInput("apfWeight", 0.35),
    k_att: numInput("kAtt", 1.0),
    k_rep: numInput("kRep", 0.4),
    rho0: numInput("rho0", 0.35),
    n_samples: numInput("nSamples", 400),
    k_neighbors: numInput("kNeighbors", 10),
    grid_resolution: numInput("gridRes", 0.15),
  };
  const extra = {};
  keys.forEach(function (k) {
    extra[k] = extraAll[k];
  });
  const be = document.getElementById("plannerBackend");
  if (be && be.value) extra.backend = be.value;
  Object.assign(extra, collectR5Extra());
  Object.assign(extra, collectR9Extra());
  return {
    algorithm: algo,
    space: "joint",
    seed: numInput("seed", 42),
    max_iterations: numInput("maxIter", 5000),
    step_size: numInput("stepSize", 0.15),
    goal_tolerance: numInput("goalTol", 0.12),
    collision_resolution: numInput("collRes", 0.08),
    timeout_s: numInput("timeoutS", 30),
    extra: extra,
  };
}

function applyPlanDefaults(d) {
  if (!d) return;
  if (d.default_algorithm || d.algorithm) {
    const algo = d.default_algorithm || d.algorithm;
    const sel = document.getElementById("algorithm");
    if ([].some.call(sel.options, function (o) { return o.value === algo; })) {
      sel.value = algo;
    }
  }
  setNumInput("seed", d.seed);
  setNumInput("maxIter", d.max_iterations);
  setNumInput("stepSize", d.step_size);
  setNumInput("goalTol", d.goal_tolerance);
  setNumInput("collRes", d.collision_resolution);
  setNumInput("timeoutS", d.timeout_s);
  const ex = d.extra || {};
  setNumInput("goalBias", ex.goal_bias != null ? ex.goal_bias : 0.25);
  setNumInput("rewireRadius", ex.rewire_radius != null ? ex.rewire_radius : (d.step_size || 0.18) * 3);
  setNumInput("apfWeight", ex.apf_weight);
  applyR5Controls(ex);
  applyR9Controls(ex);
  setNumInput("kAtt", ex.k_att);
  setNumInput("kRep", ex.k_rep);
  setNumInput("rho0", ex.rho0);
  setNumInput("nSamples", ex.n_samples);
  setNumInput("kNeighbors", ex.k_neighbors);
  setNumInput("gridRes", ex.grid_resolution != null ? ex.grid_resolution : d.step_size);
  updateExtraVisibility();
}

async function loadPlanDefaults() {
  try {
    const d = await api("/api/plan/defaults");
    applyPlanDefaults(d);
  } catch (_) {
    updateExtraVisibility();
  }
  try {
    const td = await api("/api/plan/trajectory/defaults");
    applyTrajDefaults(td);
  } catch (_) {
    /* keep HTML defaults */
  }
}

async function loadAlgorithms() {
  const sel = document.getElementById("algorithm");
  sel.innerHTML = "";
  const data = await api("/api/plan/algorithms");
  (data.algorithms || []).forEach(function (name) {
    const opt = document.createElement("option");
    opt.value = name;
    opt.textContent = name;
    sel.appendChild(opt);
  });
  sel.addEventListener("change", updateExtraVisibility);
  updateExtraVisibility();
}

async function loadPlannerBackend() {
  const sel = document.getElementById("plannerBackend");
  if (!sel) return;
  try {
    const info = await api("/api/runtime/planner-backend");
    if (info.backend) sel.value = info.backend;
    if (!info.native_available) {
      const opt = sel.querySelector('option[value="native"]');
      if (opt) {
        opt.disabled = true;
        opt.textContent = "native（未编译）";
      }
    }
  } catch (_) {
    /* keep default */
  }
  sel.addEventListener("change", async function () {
    try {
      await api("/api/runtime/planner-backend", {
        method: "PUT",
        body: JSON.stringify({ backend: sel.value }),
      });
    } catch (e) {
      document.getElementById("status").textContent = e.message || String(e);
      sel.value = "python";
    }
  });
}

async function syncPoseFromQ(which) {
  const q = parseVec(document.getElementById(which === "start" ? "start" : "goal").value);
  if (q.length < 1) return null;
  const res = await api("/api/model/fk", {
    method: "POST",
    body: JSON.stringify({ q: q }),
  });
  writePoseInputs(which === "start" ? "start" : "goal", res.pose);
  return res.pose;
}

/** true: plan/compare trust joint fields (FK→pose only). false: pose was edited → IK→joints. */
let jointSpaceAuthority = true;

async function syncQFromPose(which) {
  const pose = which === "start" ? readStartPose() : readGoalPose();
  if (!pose.xyz || pose.xyz.length < 3) return null;
  const seed = parseVec(document.getElementById(which === "start" ? "start" : "goal").value);
  const res = await api("/api/model/ik", {
    method: "POST",
    body: JSON.stringify({
      xyz: pose.xyz,
      rpy: pose.rpy,
      seed_q: seed.length ? seed : null,
    }),
  });
  document.getElementById(which === "start" ? "start" : "goal").value = fmtVec(res.q, 4);
  if (!res.ok) {
    const kept = res.kept_seed ? "，已保留原关节角" : "，已用近似关节角";
    const msg =
      (which === "start" ? "起点" : "终点") +
      " IK 未完全收敛 (residual=" +
      Number(res.residual).toFixed(4) +
      ")" +
      kept;
    setStatus(msg, "warn");
  }
  return res;
}

/** Joint-space plan: refresh poses from q. Pose-edited: IK into q first. */
async function syncEndpointsForPlan() {
  if (jointSpaceAuthority) {
    await syncPoseFromQ("start");
    await syncPoseFromQ("goal");
    return;
  }
  await syncQFromPose("start");
  await syncQFromPose("goal");
  jointSpaceAuthority = true;
}

async function previewArmAtStart(opts) {
  opts = opts || {};
  const traj = await api("/api/model/preview_fk", {
    method: "POST",
    body: JSON.stringify({ q: parseVec(document.getElementById("start").value) }),
  });
  traj.start_pose = readStartPose();
  traj.goal_pose = readGoalPose();
  traj.path_frames = traj.frames || [];
  traj.traj_frames = [];
  if (ArmViz.showWorkspace) {
    // Pose preview only — must not wipe local path/traj or MoveIt layers.
    ArmViz.showWorkspace(traj, {
      keepCamera: opts.fitCamera ? false : opts.keepCamera !== false,
      fitCamera: !!opts.fitCamera,
      preserveRoutes: true,
    });
  } else if (ArmViz.applyFrame && traj.frames && traj.frames[0]) {
    ArmViz.applyFrame(traj.frames[0]);
  } else {
    ArmViz.showTrajectory(traj, {
      keepCamera: opts.fitCamera ? false : opts.keepCamera !== false,
      fitCamera: !!opts.fitCamera,
    });
  }
  drawEndpointPosesLive();
}

async function refreshVizFromLast(opts) {
  opts = opts || {};
  try {
    const viz = await api("/api/plan/last/workspace_viz");
    viz.start_pose = readStartPose();
    viz.goal_pose = readGoalPose();
    const cv =
      (viz.trajectory && viz.trajectory.collision_verify) ||
      viz.collision_verify ||
      null;
    // Timed traj may fail collision while geometric path is still useful to show.
    if (cv && cv.ok === false) {
      viz.traj_frames = [];
      if (!viz.path_frames || !viz.path_frames.length) {
        viz.frames = [];
      } else {
        viz.frames = viz.path_frames;
      }
    } else if (!viz.success && (!viz.path_frames || !viz.path_frames.length)) {
      viz.path_frames = [];
      viz.traj_frames = [];
      viz.frames = [];
    }
    if (ArmViz.showWorkspace) {
      ArmViz.showWorkspace(viz, {
        keepCamera: opts.fitCamera ? false : opts.keepCamera !== false,
        fitCamera: !!opts.fitCamera,
      });
    } else {
      ArmViz.showTrajectory(viz, {
        keepCamera: opts.fitCamera ? false : opts.keepCamera !== false,
        fitCamera: !!opts.fitCamera,
      });
    }
    drawEndpointPosesLive();
    syncVizRouteControls();
    return viz;
  } catch (_) {
    await previewArmAtStart(opts);
    return null;
  }
}

function _dialectNominalFrames(payload) {
  payload = payload || {};
  if (payload.commands_truncated || (payload.summary && payload.summary.commands_truncated)) {
    return null;
  }
  let nominal = Array.isArray(payload.nominal) ? payload.nominal : null;
  if ((!nominal || !nominal.length) && Array.isArray(payload.commands)) {
    nominal = [];
    for (let i = 0; i < payload.commands.length; i++) {
      const c = payload.commands[i];
      if (!c) continue;
      const op = String(c.op || "");
      if (
        op !== "tt_add_joint" &&
        op !== "writeServoj" &&
        op !== "writeTrajectoryPoint"
      ) {
        continue;
      }
      const q = c.joints_rad || c.q_rad || c.positions;
      if (!Array.isArray(q) || !q.length) continue;
      nominal.push({
        t: c.t != null ? Number(c.t) : nominal.length * 0.008,
        q_rad: q,
      });
    }
  }
  if (!nominal || nominal.length < 2) return null;
  const frames = [];
  for (let i = 0; i < nominal.length; i++) {
    const n = nominal[i];
    const q = n.q_rad || n.q || n.joints_rad;
    if (!Array.isArray(q) || !q.length) continue;
    frames.push({ t: n.t != null ? Number(n.t) : i * 0.008, q: q.slice() });
  }
  return frames.length >= 2 ? frames : null;
}

async function syncCanvasAfterDialect(payload) {
  payload = payload || {};
  try {
    const viz = (await refreshVizFromLast({ keepCamera: true, fitCamera: false })) || {};
    const dialectFrames = _dialectNominalFrames(payload);
    if (dialectFrames && ArmViz.showWorkspace) {
      const n = dialectFrames.length;
      const stride = n > 40 ? Math.max(1, Math.floor(n / 40)) : 1;
      const path = [];
      for (let i = 0; i < n; i += stride) path.push(dialectFrames[i]);
      if (path.length && path[path.length - 1] !== dialectFrames[n - 1]) {
        path.push(dialectFrames[n - 1]);
      }
      const data = Object.assign({}, viz, {
        path_frames: path,
        traj_frames: dialectFrames,
        frames: dialectFrames,
        source: "dialect",
        trajectory: Object.assign({}, viz.trajectory || {}, {
          n_samples: dialectFrames.length,
          duration: dialectFrames[dialectFrames.length - 1].t,
          method: "dialect_nominal",
        }),
      });
      ArmViz.showWorkspace(data, { keepCamera: true, fitCamera: false });
      drawEndpointPosesLive();
      syncVizRouteControls();
    }
    const src = document.getElementById("playSource");
    if (src) src.value = "trajectory";
    if (ArmViz.setPlayMode) ArmViz.setPlayMode("trajectory");
    if (ArmViz.restartPlayback) ArmViz.restartPlayback();
    paused = false;
    if (ArmViz.setPaused) ArmViz.setPaused(false);
    const btnPause = document.getElementById("btnPause");
    if (btnPause) btnPause.textContent = "暂停";
    const n =
      (dialectFrames && dialectFrames.length) ||
      (viz && viz.traj_frames && viz.traj_frames.length) ||
      (viz && viz.path_frames && viz.path_frames.length) ||
      0;
    notify(
      "方言轨迹已同步三维画布" + (n ? " · " + n + " 采样" : ""),
      "ok",
      1800
    );
  } catch (e) {
    notify("方言轨迹同步画布失败: " + (e.message || String(e)), "warn", 2200);
  }
}

function syncVizRouteControls() {
  const pathCb = document.getElementById("showPathLine");
  const trajCb = document.getElementById("showTrajLine");
  const moveitCb = document.getElementById("showMoveitLayer");
  const robotCb = document.getElementById("showRobotLayer");
  const sceneCb = document.getElementById("showSceneLayer");
  const src = document.getElementById("playSource");
  const layerOpts = {
    path: !pathCb || pathCb.checked,
    traj: !trajCb || trajCb.checked,
    moveit: !moveitCb || moveitCb.checked,
    robot: !robotCb || robotCb.checked,
    scene: !sceneCb || sceneCb.checked,
  };
  if (ArmViz.setLayerVisibility) {
    ArmViz.setLayerVisibility({
      local_path: layerOpts.path,
      local_traj: layerOpts.traj,
      moveit: layerOpts.moveit,
      robot: layerOpts.robot,
      scene: layerOpts.scene,
    });
  } else if (ArmViz.setRouteVisibility) {
    ArmViz.setRouteVisibility(layerOpts);
  }
  // Keep R8 arm compare overlay aligned with「本地路径」checkbox.
  if (ArmViz.setOptimizeCompareVisibility) {
    ArmViz.setOptimizeCompareVisibility({ r8_arm: layerOpts.path });
  }
  if (ArmViz.setPlayMode && src) {
    ArmViz.setPlayMode(src.value || "trajectory");
  }
}

function fmtMetricNum(v, digits) {
  if (v == null || v === "") return "—";
  const n = Number(v);
  if (!isFinite(n)) return String(v);
  if (digits == null) return String(Math.round(n) === n ? n : Number(n.toFixed(3)));
  return Number(n.toFixed(digits)).toString();
}

function metricCell(label, value) {
  return (
    '<div class="metric-cell">' +
    '<div class="metric-label">' +
    label +
    "</div>" +
    '<div class="metric-value mono">' +
    value +
    "</div>" +
    "</div>"
  );
}

function renderMetricsView(result, extra) {
  const host = document.getElementById("metricsView");
  const raw = document.getElementById("metricsBox");
  if (!result) {
    host.innerHTML =
      '<div class="metrics-empty">' +
      '<div class="empty-title">还没有规划结果</div>' +
      '<p class="empty-desc">选好构型与起终点后，点击「规划」或按 Ctrl+Enter。成功后这里会显示耗时、路点与算法摘要。</p>' +
      '<button type="button" class="btn primary compact" data-action="run-plan">规划</button>' +
      "</div>";
    raw.textContent = "尚无结果";
    return;
  }
  const m = result.metrics || {};
  const ok = !!result.success;
  const msg = m.message || (ok ? "规划成功" : "规划失败");
  const warns = result.warnings || [];
  const payload = {
    success: result.success,
    algorithm: result.algorithm,
    seed_used: result.seed_used,
    metrics: result.metrics,
    warnings: result.warnings,
  };
  if (extra) payload.compare = extra;

  raw.textContent = JSON.stringify(payload, null, 2);

  let html = "";
  html += '<div class="metrics-section summary">';
  html +=
    '<div class="metrics-banner ' +
    (ok ? "ok" : "fail") +
    '">' +
    '<span class="metrics-badge">' +
    (ok ? "成功" : "失败") +
    "</span>" +
    '<div class="metrics-banner-body">' +
    '<div class="metrics-msg">' +
    msg +
    "</div>" +
    '<div class="metrics-sub muted">' +
    (result.algorithm || "—") +
    " · seed " +
    (result.seed_used != null ? result.seed_used : "—") +
    "</div>" +
    "</div></div>";

  html += '<div class="subhead">摘要</div><div class="metrics-grid">';
  html += metricCell("路径长度", fmtMetricNum(m.path_length, 4));
  html += metricCell("路点数", fmtMetricNum(m.n_waypoints));
  html += metricCell("树节点", fmtMetricNum(m.n_nodes));
  html += metricCell("迭代次数", fmtMetricNum(m.n_iterations));
  html += metricCell("耗时", fmtMetricNum(m.time_ms, 2) + " ms");
  html += metricCell("算法", result.algorithm || "—");
  html += "</div></div>";

  if (warns.length) {
    html += '<div class="metrics-section warns"><div class="subhead">警告</div><ul class="metrics-warns">';
    warns.forEach(function (w) {
      html += "<li>" + w + "</li>";
    });
    html += "</ul></div>";
  }

  if (extra && extra.ranking && extra.ranking.length) {
    const selectedAlgo =
      (extra.selectedAlgorithm || (result && result.algorithm) || "").toString();
    html +=
      '<div class="metrics-section compare"><div class="subhead">算法对比' +
      '<span class="subhead-hint">点击行切换查看</span></div>' +
      '<table class="metrics-table"><thead><tr>' +
      "<th>#</th><th>算法</th><th>结果</th><th>耗时 ms</th><th>路点</th><th>路径长</th>" +
      "</tr></thead><tbody>";
    extra.ranking.forEach(function (row, i) {
      const algo = row.algorithm || row.name || "";
      const rOk = !!(row.success || (row.metrics && row.metrics.success));
      const ms =
        row.time_ms != null
          ? row.time_ms
          : row.metrics && row.metrics.time_ms;
      let nwp =
        row.n_waypoints != null
          ? row.n_waypoints
          : row.metrics && row.metrics.n_waypoints;
      if (nwp == null && extra.runs) {
        const run = extra.runs.find(function (r) {
          return r.algorithm === algo;
        });
        if (run && run.metrics) nwp = run.metrics.n_waypoints;
      }
      const plen =
        row.path_length != null
          ? row.path_length
          : row.metrics && row.metrics.path_length;
      const active = algo && algo === selectedAlgo;
      html +=
        '<tr class="compare-row' +
        (active ? " is-active" : "") +
        '" data-algo="' +
        algo +
        '" data-job="' +
        (row.job_id || "") +
        '" title="切换到 ' +
        algo +
        '">' +
        "<td>" +
        (i + 1) +
        "</td><td class='mono'>" +
        (algo || "—") +
        "</td><td>" +
        (rOk ? '<span class="chip ok">成功</span>' : '<span class="chip warn">失败</span>') +
        "</td><td class='mono'>" +
        fmtMetricNum(ms, 2) +
        "</td><td class='mono'>" +
        fmtMetricNum(nwp) +
        "</td><td class='mono'>" +
        fmtMetricNum(plen, 4) +
        "</td></tr>";
    });
    html += "</tbody></table></div>";
  }

  host.innerHTML = html;
  bindCompareRowClicks(extra || null);
  if (ok) {
    const st = loadAcceptState();
    st.plan = true;
    saveAcceptState(st);
  }
}

let lastCompareExtra = null;

function bindCompareRowClicks(extra) {
  if (!extra || !extra.ranking || !extra.ranking.length) return;
  lastCompareExtra = extra;
  document.querySelectorAll(".metrics-compare tr.compare-row").forEach(function (tr) {
    tr.addEventListener("click", function () {
      const algo = tr.getAttribute("data-algo");
      const job = tr.getAttribute("data-job");
      selectCompareRun({ algorithm: algo || null, job_id: job || null });
    });
  });
}

async function selectCompareRun(sel) {
  const status = document.getElementById("status");
  try {
    status.textContent = "切换算法结果…";
    const body = {};
    if (sel.job_id) body.job_id = sel.job_id;
    else if (sel.algorithm) body.algorithm = sel.algorithm;
    else if (sel.index != null) body.index = sel.index;
    const result = await api("/api/plan/compare/select", {
      method: "POST",
      body: JSON.stringify(body),
    });
    const extra = lastCompareExtra
      ? {
          ranking: lastCompareExtra.ranking || [],
          runs: lastCompareExtra.runs || null,
          selectedAlgorithm: result.algorithm,
        }
      : { ranking: [], selectedAlgorithm: result.algorithm };
    showResult(result, extra);
    status.textContent = "已切换到 " + (result.algorithm || "—");
  } catch (e) {
    status.textContent = e.message || String(e);
  }
}

function setPathTabEnabled(enabled) {
  const btn = document.querySelector('.tab[data-tab="path"]');
  if (!btn) return;
  btn.disabled = !enabled;
  btn.classList.toggle("is-disabled", !enabled);
  btn.title = enabled ? "" : "规划未成功，无路径可查看";
  if (!enabled && btn.classList.contains("active")) {
    const metricsBtn = document.querySelector('.tab[data-tab="metrics"]');
    if (metricsBtn) metricsBtn.click();
  }
}

function setTrajTabEnabled(enabled) {
  const btn = document.querySelector('.tab[data-tab="traj"]');
  if (!btn) return;
  btn.disabled = !enabled;
  btn.classList.toggle("is-disabled", !enabled);
  btn.title = enabled ? "" : "尚无时间轨迹";
  if (!enabled && btn.classList.contains("active")) {
    const metricsBtn = document.querySelector('.tab[data-tab="metrics"]');
    if (metricsBtn) metricsBtn.click();
  }
  setExecTabEnabled(enabled);
}

function setExecTabEnabled(enabled) {
  const btn = document.querySelector('.tab[data-tab="exec"]');
  if (!btn) return;
  btn.disabled = !enabled;
  btn.classList.toggle("is-disabled", !enabled);
  btn.title = enabled ? "Adapter 将轨迹译为控制器命令流" : "尚无时间轨迹";
  if (!enabled && btn.classList.contains("active")) {
    const metricsBtn = document.querySelector('.tab[data-tab="metrics"]');
    if (metricsBtn) metricsBtn.click();
  }
}

function collectTrajParams() {
  const methodEl = document.getElementById("trajMethod");
  const contEl = document.getElementById("trajContinuity");
  return {
    v_max: numInput("trajVmax", 1.0),
    a_max: numInput("trajAmax", 2.0),
    j_max: numInput("trajJmax", 15),
    speed_scale: numInput("trajScale", 1.0),
    dt: numInput("trajDt", 0.02),
    densify_step: numInput("trajDensify", 0.12),
    continuity: contEl ? contEl.value : "coast",
    method: methodEl ? methodEl.value : "scurve",
  };
}

function applyTrajDefaults(d) {
  if (!d) return;
  const vmax = Array.isArray(d.v_max) ? d.v_max[0] : d.v_max;
  const amax = Array.isArray(d.a_max) ? d.a_max[0] : d.a_max;
  setNumInput("trajVmax", vmax);
  setNumInput("trajAmax", amax);
  setNumInput("trajJmax", d.j_max != null ? d.j_max : 15);
  setNumInput("trajScale", d.speed_scale != null ? d.speed_scale : 1.0);
  setNumInput("trajDt", d.dt);
  setNumInput("trajDensify", d.densify_step);
  const contEl = document.getElementById("trajContinuity");
  if (contEl && d.continuity) contEl.value = d.continuity;
  const methodEl = document.getElementById("trajMethod");
  if (methodEl && d.method) {
    const m = d.method.indexOf("scurve") >= 0 ? "scurve" : "trapezoid";
    methodEl.value = m;
  }
}

async function pushTrajDefaults() {
  await api("/api/plan/trajectory/defaults", {
    method: "PUT",
    body: JSON.stringify(collectTrajParams()),
  });
}

function _samplePeakAbs(arr) {
  let m = 0;
  (arr || []).forEach(function (v) {
    const a = Math.abs(Number(v) || 0);
    if (a > m) m = a;
  });
  return m;
}

function _fmtSampleLine(s) {
  return (
    s.t.toFixed(3) +
    "  [" +
    (s.q || [])
      .map(function (v) {
        return Number(v).toFixed(3);
      })
      .join(", ") +
    "]  qd≤" +
    _samplePeakAbs(s.qd).toFixed(2) +
    "  qdd≤" +
    _samplePeakAbs(s.qdd).toFixed(2)
  );
}

function _trajVerifyBanner(cv) {
  if (!cv) return "";
  const ok = !!cv.ok;
  const nHit =
    cv.collision_count != null
      ? cv.collision_count
      : (cv.collisions && cv.collisions.length) || 0;
  const who = cv.triggered_by === "auto" || cv.auto ? "自动" : "手动";
  const src = cv.source || "timed";
  const pts = cv.points_checked != null ? cv.points_checked : cv.checked;
  const segs = cv.segments_checked != null ? cv.segments_checked : 0;
  const cls = ok ? "metrics-banner ok" : "metrics-banner fail";
  const msg = ok
    ? who +
      "复核通过 · source=" +
      src +
      " · 点 " +
      pts +
      " / 段 " +
      segs
    : who +
      "复核未通过 · source=" +
      src +
      " · " +
      nHit +
      " 处 · 点下方列表可在三维查看";
  const why = cv.why
    ? '<div class="metrics-sub muted">' + cv.why + "</div>"
    : "";
  return (
    '<div class="' +
    cls +
    '"><span class="metrics-badge">' +
    (ok ? "OK" : "碰撞") +
    '</span><div class="metrics-banner-body"><div class="metrics-msg">' +
    msg +
    "</div>" +
    why +
    "</div></div>"
  );
}

function _collisionItemsHtml(cv) {
  const hits = (cv && cv.collisions) || [];
  if (!hits.length) return "";
  let html = "";
  hits.forEach(function (c, i) {
    const kind = c.kind === "segment" ? "段" : "点";
    const title =
      c.label ||
      (c.kind === "segment" ? "段#" + c.index : "点#" + c.index);
    const reason = c.reason || "";
    const obs = c.obstacle_id ? String(c.obstacle_id) : "";
    html +=
      '<button type="button" class="collision-item" data-ci="' +
      i +
      '">' +
      '<span class="ci-idx">' +
      (i + 1) +
      "</span>" +
      '<span class="ci-body">' +
      '<span class="ci-top">' +
      '<span class="ci-kind">' +
      kind +
      "</span>" +
      '<span class="ci-title">' +
      title +
      "</span>" +
      (obs
        ? '<span class="ci-tag">' + obs + "</span>"
        : "") +
      "</span>" +
      (reason ? '<span class="ci-reason">' + reason + "</span>" : "") +
      "</span></button>";
  });
  if (cv.collisions_truncated) {
    html +=
      '<div class="ci-more">仅列出前 ' +
      hits.length +
      " 处，完整见 API collision_verify</div>";
  }
  return html;
}

function _collisionListHtml(cv) {
  const items = _collisionItemsHtml(cv);
  if (!items) return "";
  return (
    '<div class="collision-list"><div class="subhead">碰撞位置（点击 → 三维查看原因）</div>' +
    items +
    "</div>"
  );
}

function setTrajCollisionBadge(n) {
  const badge = document.getElementById("trajCollisionBadge");
  const btn = document.querySelector('.tab[data-tab="traj"]');
  const count = Number(n) || 0;
  if (badge) {
    badge.hidden = count <= 0;
    badge.textContent = count > 0 ? String(count) : "";
  }
  if (btn) btn.classList.toggle("has-collision", count > 0);
}

function syncVizCollisionPanel(cv) {
  const panel = document.getElementById("vizCollisionPanel");
  const list = document.getElementById("vizCollisionList");
  if (!panel || !list) return;
  const hits = (cv && cv.collisions) || [];
  if (!hits.length || (cv && cv.ok)) {
    panel.hidden = true;
    list.innerHTML = "";
    return;
  }
  list.innerHTML = _collisionItemsHtml(cv);
  panel.hidden = false;
  bindCollisionListClicks(cv, list);
}

async function focusCollisionHit(hit) {
  if (!hit) return;
  const st = document.getElementById("status");
  try {
    if (ArmViz.setPaused) ArmViz.setPaused(true);
    const pauseBtn = document.getElementById("btnPause");
    if (pauseBtn) pauseBtn.textContent = "继续";
    const vizTab = document.querySelector('.tab[data-tab="viz"]');
    if (vizTab) vizTab.click();

    const qShow =
      hit.kind === "segment" && hit.q_hit && hit.q_hit.length
        ? hit.q_hit
        : hit.q;
    const preview = await api("/api/model/preview_fk", {
      method: "POST",
      body: JSON.stringify({ q: qShow }),
    });
    const fr = (preview.frames && preview.frames[0]) || null;
    if (fr && ArmViz.applyFrame) ArmViz.applyFrame(fr);
    if (preview.obstacles && ArmViz.setObstacles) {
      ArmViz.setObstacles(preview.obstacles, false);
    }

    let eeA = null;
    let eeB = null;
    if (hit.kind === "segment" && hit.q && hit.q_b) {
      const pa = await api("/api/model/preview_fk", {
        method: "POST",
        body: JSON.stringify({ q: hit.q }),
      });
      const pb = await api("/api/model/preview_fk", {
        method: "POST",
        body: JSON.stringify({ q: hit.q_b }),
      });
      eeA = pa.frames && pa.frames[0] && pa.frames[0].ee;
      eeB = pb.frames && pb.frames[0] && pb.frames[0].ee;
    }

    if (ArmViz.showCollisionHit) {
      ArmViz.showCollisionHit({
        label: hit.label,
        reason: hit.reason,
        obstacleId: hit.obstacle_id,
        hitType: hit.hit_type,
        ee: fr && fr.ee,
        eeA: eeA,
        eeB: eeB,
      });
    }
    if (st) st.textContent = "三维：查看碰撞 — " + (hit.label || hit.reason || "");
  } catch (e) {
    if (st) st.textContent = e.message || String(e);
  }
}

function bindCollisionListClicks(cv, root) {
  const host = root || document.getElementById("trajSummary");
  if (!host) return;
  host.querySelectorAll(".collision-item").forEach(function (btn) {
    btn.addEventListener("click", function () {
      document.querySelectorAll(".collision-item").forEach(function (b) {
        b.classList.remove("is-active");
      });
      btn.classList.add("is-active");
      const i = Number(btn.getAttribute("data-ci"));
      const hit = cv.collisions && cv.collisions[i];
      focusCollisionHit(hit);
    });
  });
}

function renderTrajectoryView(traj) {
  const host = document.getElementById("trajSummary");
  const box = document.getElementById("trajBox");
  if (!traj) {
    host.innerHTML =
      '<div class="metrics-empty">' +
      '<div class="empty-title">尚无时间轨迹</div>' +
      '<p class="empty-desc">规划成功后会自动生成可播放的时间轨迹；也可在「轨迹生成」里调整速度与加加速度。</p>' +
      "</div>";
    box.textContent = "";
    setTrajTabEnabled(false);
    setTrajCollisionBadge(0);
    syncVizCollisionPanel(null);
    if (ArmViz.clearCollisionHit) ArmViz.clearCollisionHit();
    return;
  }
  setTrajTabEnabled(true);
  const cv = traj.collision_verify;
  const nHit =
    cv && !cv.ok
      ? cv.collision_count != null
        ? cv.collision_count
        : ((cv.collisions && cv.collisions.length) || 0)
      : 0;
  setTrajCollisionBadge(nHit);
  syncVizCollisionPanel(cv && !cv.ok ? cv : null);
  let html = _trajVerifyBanner(cv);
  html += _collisionListHtml(cv);
  html += '<div class="metrics-grid">';
  html += metricCell("方法", traj.method || "—");
  html += metricCell("连续模式", traj.continuity || "coast");
  html += metricCell("时长", fmtMetricNum(traj.duration, 3) + " s");
  html += metricCell("采样点", fmtMetricNum(traj.n_samples));
  html += metricCell("speed_scale", fmtMetricNum(traj.speed_scale, 2));
  html += metricCell("j_max", fmtMetricNum(traj.j_max, 1));
  html += "</div>";
  if (traj.warnings && traj.warnings.length) {
    html += '<div class="metrics-warns"><div class="subhead">提示</div><ul>';
    traj.warnings.forEach(function (w) {
      html += "<li>" + w + "</li>";
    });
    html += "</ul></div>";
  }
  host.innerHTML = html;
  if (cv && cv.collisions && cv.collisions.length) bindCollisionListClicks(cv, host);

  // Compact preview: only start / a few evenly spaced / end (full dump via API).
  const samples = traj.samples || [];
  const lines = [];
  if (!samples.length) {
    lines.push("(无采样点；完整数据见 GET /api/plan/last/trajectory)");
  } else {
    const nShow = Math.min(6, samples.length);
    const idxs = [];
    if (nShow === 1) {
      idxs.push(0);
    } else {
      for (let k = 0; k < nShow; k++) {
        idxs.push(Math.round((k * (samples.length - 1)) / (nShow - 1)));
      }
    }
    const uniq = [];
    idxs.forEach(function (i) {
      if (uniq.indexOf(i) < 0) uniq.push(i);
    });
    lines.push(
      "# 抽样 " +
        uniq.length +
        "/" +
        samples.length +
        "  ·  t  q  |qd|_max  |qdd|_max"
    );
    uniq.forEach(function (i) {
      lines.push(_fmtSampleLine(samples[i]));
    });
    lines.push("");
    lines.push(
      "完整 " +
        samples.length +
        " 点不在此展开（避免刷屏）。Swagger：GET /api/plan/last/trajectory"
    );
  }
  box.textContent = lines.join("\n");
}

async function refreshTrajectoryView() {
  try {
    // Still need a few samples for preview; response is OK for typical sizes.
    const traj = await api("/api/plan/last/trajectory?include_samples=true");
    renderTrajectoryView(traj);
    return traj;
  } catch (e) {
    // Geometric path kept but timed traj discarded: still surface collision list.
    if (e && (e.status === 404 || /尚无时间轨迹|not found/i.test(String(e.message || "")))) {
      try {
        const viz = await api("/api/plan/last/workspace_viz");
        const cv =
          (viz.trajectory && viz.trajectory.collision_verify) ||
          viz.collision_verify ||
          null;
        if (cv && cv.ok === false) {
          const stub = {
            n_samples: 0,
            duration: 0,
            method: "(discarded)",
            collision_verify: cv,
            samples: [],
            warnings: ["赋时轨迹因碰撞未发布；下方为最近一次复核明细"],
          };
          renderTrajectoryView(stub);
          return stub;
        }
      } catch (_) {}
      renderTrajectoryView(null);
      return null;
    }
    renderTrajectoryView(null);
    setStatus("轨迹刷新失败: " + (e.message || String(e)), "warn");
    return null;
  }
}

function showResult(result, extra) {
  renderMetricsView(result, extra || null);
  const hasPath = !!(result && result.path && result.path.length);
  let ok = !!(result && result.success && hasPath);
  setPathTabEnabled(hasPath);
  document.getElementById("pathBox").textContent = hasPath
    ? (result.path || [])
        .map(function (p, i) {
          return i + ": [" + p.q.map(function (v) { return v.toFixed(4); }).join(", ") + "]";
        })
        .join("\n")
    : "规划未成功，无几何路径。";
  document.getElementById("status").textContent =
    (result.metrics && result.metrics.message) || "";
  setWorkflowSteps(
    { scene: hasPath || workflowState.scene, plan: ok, traj: false },
    ok
      ? "规划成功 · 正在生成时间轨迹…"
      : hasPath
        ? "有几何路径 · 赋时轨迹未通过（可三维查看路径）"
        : "规划未成功 · 检查起终点或障碍后重试"
  );
  // New local plan replaces local path/traj (+ stale compare overlays).
  // Do NOT clear MoveIt layer — cross-layer isolation.
  if (window.ArmViz && ArmViz.clearOptimizeCompare) {
    ArmViz.clearOptimizeCompare();
  }
  refreshVizFromLast({ keepCamera: true });
  refreshTrajectoryView().then(async function (traj) {
    let cvBad = !!(traj && traj.collision_verify && traj.collision_verify.ok === false);
    if (!traj && hasPath && !ok) {
      // Path kept after timed-traj discard: pull verify from workspace_viz if any.
      try {
        const viz = await api("/api/plan/last/workspace_viz");
        const cv =
          (viz.trajectory && viz.trajectory.collision_verify) ||
          viz.collision_verify ||
          null;
        if (cv && cv.ok === false) cvBad = true;
      } catch (_) {}
    }
    if (cvBad || (hasPath && !ok)) {
      ok = false;
      // Keep geometric path visible; only refuse timed traj.
      setPathTabEnabled(hasPath);
      if (hasPath) {
        document.getElementById("pathBox").textContent =
          (cvBad
            ? "赋时轨迹碰撞复核未通过（已保留几何路径供查看，未发布可执行轨迹）。\n\n"
            : "规划未完全成功（已保留几何路径）。\n\n") +
          (result.path || [])
            .map(function (p, i) {
              return (
                i +
                ": [" +
                p.q.map(function (v) {
                  return v.toFixed(4);
                }).join(", ") +
                "]"
              );
            })
            .join("\n");
      }
      setWorkflowSteps(
        { scene: workflowState.scene, plan: false, traj: false },
        cvBad
          ? "轨迹碰撞 · 路径仍可查看 · 请调障碍或重规划"
          : "有几何路径 · 无可用时间轨迹"
      );
      if (cvBad) {
        notify("赋时轨迹碰撞：已隐藏轨迹，几何路径仍可查看", "warn");
      }
      refreshVizFromLast({ keepCamera: true });
      return;
    }
    const hasTraj = !!(traj && traj.n_samples && !cvBad);
    setWorkflowSteps(
      { scene: hasPath || workflowState.scene, plan: ok, traj: hasTraj },
      hasTraj
        ? "④ 轨迹就绪 · 点步骤「轨迹」回放，或「导出」打开录像"
        : ok
          ? "路径已有 · 轨迹生成中或未启用"
          : hasPath
            ? "有几何路径 · 无可用时间轨迹"
            : "规划未成功 · 检查起终点或障碍后重试"
    );
    if (hasTraj) {
      const st = loadAcceptState();
      st.traj = true;
      saveAcceptState(st);
    }
    if (ok) {
      const host = document.getElementById("metricsView");
      if (host && !host.querySelector(".metrics-actions")) {
        const actions = document.createElement("div");
        actions.className = "metrics-actions";
        actions.innerHTML =
          '<button type="button" class="btn primary compact" data-action="goto-viz">去三维回放</button>' +
          '<button type="button" class="btn compact" data-action="open-record">打开录像</button>';
        host.insertBefore(actions, host.firstChild.nextSibling);
      }
    }
    if (traj && result && result.success) {
      const host = document.getElementById("metricsView");
      if (host && !host.querySelector(".metric-traj")) {
        const wrap = document.createElement("div");
        wrap.className = "metrics-grid metric-traj";
        const cv = traj.collision_verify;
        let cells =
          metricCell("轨迹时长", fmtMetricNum(traj.duration, 3) + " s") +
          metricCell("轨迹采样", fmtMetricNum(traj.n_samples));
        if (cv) {
          const nHit =
            cv.collision_count != null
              ? cv.collision_count
              : (cv.collisions && cv.collisions.length) || 0;
          cells += metricCell(
            "轨迹碰撞复核",
            cv.ok ? "通过" : "未通过 (" + nHit + ")"
          );
        }
        wrap.innerHTML = cells;
        host.appendChild(wrap);
      }
    }
  });
}

function _fmtDeg6(arr) {
  return (arr || [])
    .slice(0, 6)
    .map(function (v) {
      return Number(v).toFixed(2);
    })
    .join(", ");
}

/** Joint vector for table cells: 2 lines × 3 joints, never mid-number wrap. */
function _fmtDeg6Cell(arr) {
  const vals = (arr || []).slice(0, 6).map(function (v) {
    return Number(v).toFixed(2);
  });
  while (vals.length < 6) vals.push("—");
  return vals.slice(0, 3).join(", ") + "\n" + vals.slice(3, 6).join(", ");
}

function renderExecPreview(preview) {
  const host = document.getElementById("execSummary");
  const box = document.getElementById("execBox");
  if (!host || !box) return;
  if (!preview || !preview.ok) {
    host.innerHTML =
      '<div class="metrics-empty muted">翻译失败或不完整</div>';
    box.textContent = preview ? JSON.stringify(preview, null, 2) : "";
    return;
  }
  const sum = preview.summary || {};
  const src = preview.source || {};
  const map = preview.map_example || {};
  const cmp = preview.compare || {};
  const origin = cmp.origin || {};
  const adapted = cmp.adapted || {};
  let html = "";
  html +=
    '<div class="metrics-banner ok"><span class="metrics-badge">对比</span>' +
    '<div class="metrics-banner-body"><div class="metrics-msg">' +
    (cmp.title || "Origin → Adapter") +
    "</div>";
  if (preview.why) {
    html += '<div class="metrics-sub muted">' + preview.why + "</div>";
  }
  html += "</div></div>";

  // Side-by-side origin vs adapted
  html += '<div class="exec-compare">';
  html += '<div class="exec-pane exec-pane-origin">';
  html +=
    '<div class="exec-pane-head"><span class="exec-pill origin">Origin</span>' +
    (origin.label || "规划轨迹") +
    "</div>";
  html += '<div class="metrics-grid">';
  html += metricCell("点数", fmtMetricNum(origin.n_samples));
  html += metricCell("dt", fmtMetricNum(origin.dt, 3) + " s");
  html += metricCell("时长", fmtMetricNum(origin.duration_s, 3) + " s");
  html += metricCell(
    "峰值 |qd|",
    fmtMetricNum(origin.peak_qd_deg_s, 2) + " °/s"
  );
  html += metricCell(
    "字段",
    (origin.fields || ["t", "q", "qd", "qdd"]).join(", ")
  );
  html += metricCell(
    "qd/qdd",
    origin.carries_velocity ? "有（名义）" : "无"
  );
  html += "</div>";
  if (origin.note) {
    html += '<div class="muted exec-pane-note">' + origin.note + "</div>";
  }
  html += "</div>";

  html += '<div class="exec-pane-arrow" aria-hidden="true">→</div>';

  html += '<div class="exec-pane exec-pane-adapted">';
  html +=
    '<div class="exec-pane-head"><span class="exec-pill adapted">Adapted</span>' +
    (adapted.label || "Adapter 后") +
    "</div>";
  html += '<div class="metrics-grid">';
  html += metricCell("点数", fmtMetricNum(adapted.n_samples));
  html += metricCell("dt", fmtMetricNum(adapted.dt, 3) + " s");
  html += metricCell("时长", fmtMetricNum(adapted.duration_s, 3) + " s");
  html += metricCell(
    "峰值 |Δq|/dt",
    fmtMetricNum(adapted.peak_speed_from_delta_deg_s, 2) + " °/s"
  );
  html += metricCell(
    "字段",
    (adapted.fields || ["t", "joints_rad"]).join(", ")
  );
  html += metricCell(
    "qd/qdd",
    adapted.carries_velocity ? "有" : "已丢弃"
  );
  html += "</div>";
  if (adapted.note) {
    html += '<div class="muted exec-pane-note">' + adapted.note + "</div>";
  }
  html += "</div></div>";

  // Diff list
  const changes = cmp.changes || [];
  if (changes.length) {
    html += '<div class="subhead" style="margin-top:12px">Adapter 做了什么</div>';
    html += '<ul class="exec-change-list">';
    changes.forEach(function (c) {
      html += "<li>" + (c.text || c.key) + "</li>";
    });
    html += "</ul>";
  }

  html +=
    '<div class="metrics-grid" style="margin-top:8px">' +
    metricCell("重采样比", fmtMetricNum(sum.resample_ratio, 2)) +
    metricCell("限速命中", fmtMetricNum(sum.rate_limit_hits)) +
    metricCell(
      "碰撞复核",
      src.collision_verify_ok == null
        ? "—"
        : src.collision_verify_ok
          ? "通过"
          : "未通过"
    ) +
    metricCell("命令总数", fmtMetricNum(preview.commands_total)) +
    "</div>";

  if (map.formula) {
    html +=
      '<div class="muted" style="margin:6px 0 4px;font-size:12px">关节映射：' +
      map.formula +
      " · 首点 " +
      _fmtDeg6(map.planner_q_deg) +
      "° → " +
      _fmtDeg6(map.machine_q_deg) +
      "°</div>";
  }

  // Aligned table
  const rows = cmp.aligned || [];
  const trajMode = !!(adapted.fields || []).some(function (f) {
    return f === "speed" || f === "acceleration";
  });
  if (rows.length) {
    html +=
      '<div class="subhead" style="margin-top:10px">同时刻对照（origin vs adapted）</div>';
    html += '<div class="exec-table-scroll">';
    if (trajMode) {
      html +=
        '<table class="exec-cmd-table exec-compare-table"><thead><tr>' +
        '<th class="col-t">t</th><th>Origin q°</th><th>Origin qd °/s</th>' +
        '<th>Adapted q°</th><th class="col-num">speed °/s</th>' +
        '<th class="col-num">acc °/s²</th></tr></thead><tbody>';
      rows.forEach(function (row) {
        const o = row.origin || {};
        const a = row.adapted || {};
        html +=
          '<tr><td class="mono-cell col-t">' +
          (row.t != null ? Number(row.t).toFixed(2) : "") +
          '</td><td class="mono-cell joint-vec">' +
          _fmtDeg6Cell(o.q_deg) +
          '</td><td class="mono-cell joint-vec">' +
          _fmtDeg6Cell(o.qd_deg_s) +
          '</td><td class="mono-cell joint-vec">' +
          _fmtDeg6Cell(a.q_deg) +
          '</td><td class="mono-cell col-num">' +
          (a.speed_deg_s != null ? Number(a.speed_deg_s).toFixed(2) : "—") +
          '</td><td class="mono-cell col-num">' +
          (a.acceleration_deg_s2 != null
            ? Number(a.acceleration_deg_s2).toFixed(1)
            : "—") +
          "</td></tr>";
      });
      html += "</tbody></table>";
    } else {
      html +=
        '<table class="exec-cmd-table exec-compare-table"><thead><tr>' +
        '<th class="col-t">t</th><th>Origin q°</th><th>Origin qd °/s</th>' +
        "<th>Adapted q°（机台）</th><th>Adapted qd</th></tr></thead><tbody>";
      rows.forEach(function (row) {
        const o = row.origin || {};
        const a = row.adapted || {};
        html +=
          '<tr><td class="mono-cell col-t">' +
          (row.t != null ? Number(row.t).toFixed(2) : "") +
          '</td><td class="mono-cell joint-vec">' +
          _fmtDeg6Cell(o.q_deg) +
          '</td><td class="mono-cell joint-vec">' +
          _fmtDeg6Cell(o.qd_deg_s) +
          '</td><td class="mono-cell joint-vec">' +
          _fmtDeg6Cell(a.q_deg) +
          '</td><td class="mono-cell joint-vec' +
          (a.has_qd ? "" : " exec-drop") +
          '">' +
          (a.has_qd ? _fmtDeg6Cell(a.qd_deg_s) : "— 不下发") +
          "</td></tr>";
      });
      html += "</tbody></table>";
    }
    html += "</div>";
  }

  if (preview.warnings && preview.warnings.length) {
    html += '<div class="metrics-warns"><div class="subhead">提示</div><ul>';
    preview.warnings.forEach(function (w) {
      html += "<li>" + w + "</li>";
    });
    html += "</ul></div>";
  }

  if (preview.preamble && preview.preamble.length) {
    html += '<div class="subhead" style="margin-top:8px">握手 preamble</div><ul>';
    preview.preamble.forEach(function (p) {
      html +=
        "<li><code>" +
        (p.op || "?") +
        "</code>" +
        (p.note ? " · " + p.note : "") +
        "</li>";
    });
    html += "</ul>";
  }

  const cmds = preview.commands || [];
  if (cmds.length) {
    html +=
      '<details class="adv" style="margin-top:10px"><summary>Adapter 命令流' +
      (preview.commands_truncated ? "（头尾抽样）" : "") +
      "</summary>";
    html += '<div class="exec-table-scroll">';
    html +=
      '<table class="exec-cmd-table"><thead><tr>' +
      '<th class="col-num">#</th><th class="col-t">t</th><th>op</th>' +
      '<th>joints°</th><th class="col-num">v</th>' +
      '<th class="col-num">a</th></tr></thead><tbody>';
    cmds.forEach(function (c) {
      let joints = "—";
      let speed = "—";
      let acc = "—";
      if (c.joints_deg != null) joints = _fmtDeg6Cell(c.joints_deg);
      else if (c.positions_deg != null) {
        joints = _fmtDeg6Cell(c.positions_deg);
        if (c.speed_deg_s != null) speed = Number(c.speed_deg_s).toFixed(1);
        if (c.acceleration_deg_s2 != null)
          acc = Number(c.acceleration_deg_s2).toFixed(0);
      } else if (c.note) joints = c.note;
      else if (c.action) joints = String(c.action);
      html +=
        '<tr><td class="mono-cell col-num">' +
        (c.i != null ? c.i : "") +
        '</td><td class="mono-cell col-t">' +
        (c.t != null ? Number(c.t).toFixed(2) : "") +
        "</td><td><code>" +
        (c.op || "") +
        '</code></td><td class="mono-cell joint-vec">' +
        joints +
        '</td><td class="mono-cell col-num">' +
        speed +
        '</td><td class="mono-cell col-num">' +
        acc +
        "</td></tr>";
    });
    html += "</tbody></table></div></details>";
  }

  host.innerHTML = html;
  box.textContent = JSON.stringify(
    {
      compare: preview.compare,
      summary: preview.summary,
      map_example: preview.map_example,
      warnings: preview.warnings,
      source: preview.source,
      why: preview.why,
    },
    null,
    2
  );
}

function syncExecAdapterFields() {
  const id =
    (document.getElementById("execAdapterId") || {}).value || "cs66_servoj";
  const isTraj = id === "cs66_trajectory";
  const isEc = id === "ec616_tt";
  const fServo = document.getElementById("execFieldServojTime");
  const fBlend = document.getElementById("execFieldBlend");
  const fStride = document.getElementById("execFieldStride");
  if (fServo) {
    fServo.hidden = isTraj;
    const lab = fServo.querySelector(".exec-field-label");
    if (lab) lab.textContent = isEc ? "tt_t" : "servoj_time";
  }
  if (fBlend) fBlend.hidden = !isTraj;
  if (fStride) fStride.hidden = !isTraj;
}

async function previewAdapterTranslation(opts) {
  opts = opts || {};
  const st = document.getElementById("status");
  const adapterId =
    (document.getElementById("execAdapterId") || {}).value || "cs66_servoj";
  const servojTime = Number(
    (document.getElementById("execServojTime") || {}).value || 0.008
  );
  const maxCmd = Number((document.getElementById("execMaxCmd") || {}).value || 80);
  const blend = Number(
    (document.getElementById("execBlendRadius") || {}).value || 0.05
  );
  const stride = Number(
    (document.getElementById("execWaypointStride") || {}).value || 1
  );
  if (st) st.textContent = "Adapter 翻译中…";
  try {
    const body = {
      adapter_id: adapterId,
      include_commands: true,
      max_commands: maxCmd,
    };
    if (adapterId === "cs66_trajectory") {
      body.blend_radius = blend;
      body.waypoint_stride = Math.max(1, stride | 0);
    } else if (adapterId === "ec616_tt") {
      body.tt_t = servojTime;
    } else {
      body.servoj_time = servojTime;
    }
    const preview = await api("/api/execution/preview", {
      method: "POST",
      body: JSON.stringify(body),
    });
    renderExecPreview(preview);
    setExecTabEnabled(true);
    if (!opts.silent) {
      const execTab = document.querySelector('.tab[data-tab="exec"]');
      if (execTab) execTab.click();
    }
    await syncCanvasAfterDialect(preview);
    const sum = preview.summary || {};
    const n =
      sum.n_waypoints != null
        ? sum.n_waypoints
        : sum.n_servoj != null
          ? sum.n_servoj
          : sum.n_tt != null
            ? sum.n_tt
            : 0;
    const opLabel =
      adapterId === "cs66_trajectory"
        ? "writeTrajectoryPoint"
        : adapterId === "ec616_tt"
          ? "tt_add_joint"
          : "writeServoj";
    if (st) {
      st.textContent =
        "Adapter 预览 · " +
        adapterId +
        " · " +
        n +
        " 个 " +
        opLabel +
        "（已同步三维画布）";
    }
    return preview;
  } catch (e) {
    if (st) st.textContent = e.message || String(e);
    const host = document.getElementById("execSummary");
    if (host) {
      host.innerHTML =
        '<div class="metrics-empty muted">' +
        (e.message || String(e)) +
        "</div>";
    }
    throw e;
  }
}

async function verifyTrajectoryManual() {
  const st = document.getElementById("status");
  if (st) st.textContent = "轨迹碰撞复核中（timed 采样 + 邻接段）…";
  try {
    const v = await api("/api/plan/last/trajectory/verify", {
      method: "POST",
      body: JSON.stringify({
        source: "timed",
        check_segments: true,
        stride: 1,
        max_samples: 0,
      }),
    });
    await refreshTrajectoryView();
    const nHit =
      v.collision_count != null
        ? v.collision_count
        : (v.collisions && v.collisions.length) || 0;
    if (st) {
      st.textContent = v.ok
        ? "手动复核通过 · 点 " +
          v.points_checked +
          " / 段 " +
          v.segments_checked
        : "手动复核未通过 · " +
          nHit +
          " 处（「三维」页上方列表可点选）";
    }
    if (!v.ok) {
      const vizTab = document.querySelector('.tab[data-tab="viz"]');
      if (vizTab) vizTab.click();
    }
  } catch (e) {
    if (st) st.textContent = e.message || String(e);
  }
}

async function runPlan() {
  setPlanInlineError("");
  setPlanning(true);
  setStatus("规划中…", "info");
  try {
    await pushTrajDefaults();
    // Default joint-space: do not re-IK from possibly stale pose fields.
    await syncEndpointsForPlan();
    drawEndpointPosesLive();
    if (!validatePlanInputs()) {
      setStatus("请修正起终点后重试", "warn");
      notify("请修正起终点后再点「规划」", "warn", 2800);
      return;
    }
    const body = {
      start: parseVec(document.getElementById("start").value),
      goal: parseVec(document.getElementById("goal").value),
      params: collectPlanParams(),
    };
    const result = await api("/api/plan/run", {
      method: "POST",
      body: JSON.stringify(body),
    });
    showResult(result);
    refreshR5Report().catch(function () {});
    refreshR9Report().catch(function () {});
    if (result && result.success) {
      notify(
        (result.metrics && result.metrics.message) || "规划成功",
        "ok"
      );
    } else {
      notify(
        (result && result.metrics && result.metrics.message) || "规划未成功",
        "warn"
      );
    }
  } catch (e) {
    setStatus(e.message || String(e), "err");
    notify(e.message || String(e), "err", 4200);
  } finally {
    setPlanning(false);
    setTaskProgress(false);
    refreshHealth();
  }
}

function schedulePoseLiveUpdate(fromPoseEdit) {
  drawEndpointPosesLive();
  if (poseTimer) clearTimeout(poseTimer);
  poseTimer = setTimeout(async function () {
    if (syncLock) return;
    syncLock = true;
    try {
      if (fromPoseEdit) {
        jointSpaceAuthority = false;
        await syncQFromPose("start");
        await syncQFromPose("goal");
        renderJointScales();
        await previewArmAtStart({ keepCamera: true });
      } else {
        jointSpaceAuthority = true;
        await syncPoseFromQ("start");
        await syncPoseFromQ("goal");
        renderJointScales();
        drawEndpointPosesLive();
        await previewArmAtStart({ keepCamera: true });
      }
    } catch (e) {
      document.getElementById("status").textContent = e.message || String(e);
      drawEndpointPosesLive();
    } finally {
      syncLock = false;
    }
  }, 180);
}

["startX", "startY", "startZ", "startRx", "startRy", "startRz", "goalX", "goalY", "goalZ", "goalRx", "goalRy", "goalRz"].forEach(function (id) {
  const el = document.getElementById(id);
  el.addEventListener("input", function () {
    jointSpaceAuthority = false;
    schedulePoseLiveUpdate(true);
  });
  el.addEventListener("change", function () {
    jointSpaceAuthority = false;
    schedulePoseLiveUpdate(true);
  });
});
document.querySelectorAll("[data-copy-vec]").forEach(function (btn) {
  btn.addEventListener("click", function () {
    copyVec3(btn.getAttribute("data-copy-vec"));
  });
});
["start", "goal"].forEach(function (id) {
  const el = document.getElementById(id);
  el.addEventListener("input", function () {
    jointSpaceAuthority = true;
    renderJointScales();
    schedulePoseLiveUpdate(false);
  });
  el.addEventListener("change", function () {
    jointSpaceAuthority = true;
    renderJointScales();
    schedulePoseLiveUpdate(false);
  });
});

document.querySelectorAll(".tab").forEach(function (btn) {
  btn.addEventListener("click", function () {
    if (btn.disabled || btn.classList.contains("is-disabled")) return;
    document.querySelectorAll(".tab").forEach(function (b) {
      b.classList.remove("active");
    });
    document.querySelectorAll(".tab-pane").forEach(function (p) {
      p.classList.remove("active");
    });
    btn.classList.add("active");
    document.getElementById("tab-" + btn.dataset.tab).classList.add("active");
    if (btn.dataset.tab === "viz") {
      setTimeout(function () {
        ArmViz.resize();
        drawEndpointPosesLive();
      }, 0);
    }
  });
});
setPathTabEnabled(false);
setTrajTabEnabled(false);
setExecTabEnabled(false);

function applyPlanPreset(kind) {
  // Quality-preserving presets: same collision_resolution / step as plan_defaults.
  // Speed comes from bi_rrt + NN index / midpoint reject / OBB broadphase — not coarsening.
  const sel = document.getElementById("algorithm");
  if (sel && [].some.call(sel.options, function (o) { return o.value === "bi_rrt"; })) {
    sel.value = "bi_rrt";
  }
  setNumInput("maxIter", 8000);
  setNumInput("stepSize", 0.18);
  setNumInput("goalTol", 0.10);
  setNumInput("collRes", 0.08);
  setNumInput("timeoutS", 30);
  setNumInput("goalBias", kind === "fast" ? 0.30 : 0.25);
  updateExtraVisibility();
  document.getElementById("status").textContent =
    kind === "fast"
      ? "已切 bi_rrt（质量分辨率不变，偏双向连接）"
      : "已恢复 plan_defaults 质量参数";
}
const btnFast = document.getElementById("btnPresetFast");
const btnBal = document.getElementById("btnPresetBalanced");
if (btnFast) btnFast.addEventListener("click", function () { applyPlanPreset("fast"); });
if (btnBal) btnBal.addEventListener("click", function () { applyPlanPreset("balanced"); });
document.querySelectorAll("[data-stop-toggle]").forEach(function (el) {
  el.addEventListener("click", function (ev) {
    ev.preventDefault();
    ev.stopPropagation();
  });
});

(function bindRunPlanButton() {
  const btn = document.getElementById("btnRun");
  if (!btn) return;
  btn.disabled = false;
  btn.addEventListener("click", function (ev) {
    ev.preventDefault();
    runPlan().catch(function (e) {
      setPlanning(false);
      setTaskProgress(false);
      notify((e && e.message) || String(e), "err", 4200);
    });
  });
})();
(function bindR6Ui() {
  const box = document.getElementById("r6ReportBox");
  function setR6(text, kind) {
    if (!box) return;
    box.textContent = text || "";
    box.className = "r5-report " + (kind === "ok" ? "" : "muted");
  }
  async function refreshR6() {
    const cal = await api("/api/model/calibration");
    const iner = cal.inertia || {};
    const viz = cal.viz || {};
    const lines = [
      "profile=" + (cal.profile_id || "—"),
      "viz offset=[" +
        (viz.joint_offset_rad || [])
          .map(function (v) {
            return Number(v).toFixed(3);
          })
          .join(", ") +
        "]",
      "inertia: " + (iner.message || "—") + (iner.usable ? " · usable" : ""),
      cal.store_path ? "store=" + cal.store_path : "store=—",
    ];
    setR6(lines.join("\n"), iner.usable ? "ok" : "off");
    return cal;
  }
  const btnRef = document.getElementById("btnR6Refresh");
  if (btnRef) {
    btnRef.addEventListener("click", async function () {
      try {
        await refreshR6();
        notify("已刷新 R6 标定快照", "ok");
      } catch (e) {
        notify(String(e.message || e), "err");
      }
    });
  }
  const btnFk = document.getElementById("btnR6FkCheck");
  if (btnFk) {
    btnFk.addEventListener("click", async function () {
      try {
        const q = parseVec(document.getElementById("start").value);
        const pose = readStartPose();
        const body = { q: q };
        if (pose && pose.xyz && pose.xyz.length === 3) {
          body.measured_xyz = pose.xyz;
          body.measured_rpy = pose.rpy;
        }
        const rep = await api("/api/model/calibration/fk-check", {
          method: "POST",
          body: JSON.stringify(body),
        });
        setR6(rep.message || JSON.stringify(rep), rep.ok ? "ok" : "off");
        notify(rep.message || "FK 核对完成", rep.ok ? "ok" : "warn");
      } catch (e) {
        notify(String(e.message || e), "err");
      }
    });
  }
  const btnPersist = document.getElementById("btnR6Persist");
  if (btnPersist) {
    btnPersist.addEventListener("click", async function () {
      try {
        const rep = await api("/api/model/calibration/persist", {
          method: "POST",
          body: "{}",
        });
        await refreshR6();
        notify("已写入 " + (rep.persisted_to || "calibration.yaml"), "ok");
      } catch (e) {
        notify(String(e.message || e), "err");
      }
    });
  }
})();
(function bindSceneCatalogUi() {
  const sel = document.getElementById("sceneSelect");
  if (sel) {
    sel.addEventListener("change", async function () {
      const id = sel.value;
      if (!id) return;
      try {
        await applyCatalogScene(id, { persist: true });
      } catch (_) {
        /* notify already shown */
      }
    });
  }
  const chips = document.getElementById("posePairChips");
  if (chips) {
    chips.addEventListener("click", async function (ev) {
      const btn = ev.target && ev.target.closest
        ? ev.target.closest("[data-pose-pair]")
        : null;
      if (!btn) return;
      const id = btn.getAttribute("data-pose-pair");
      if (!id) return;
      try {
        await applyCatalogPosePair(id);
      } catch (_) {
        /* notify already shown */
      }
    });
  }
})();
(function bindR5Ui() {
  const demoBtn = document.getElementById("btnR5DemoPose");
  const teachBtn = document.getElementById("btnR5TeachPose");
  function activeProfileMeta() {
    const sel = document.getElementById("profileSelect");
    const id = sel && sel.value;
    return (
      (profileCatalog || []).find(function (p) {
        return p.id === id;
      }) || null
    );
  }
  // Keep in sync with config/examples/ec616/robot_ec616.yaml (works even if API/catalog stale).
  const EC616_R5_DEMO = {
    start: [2.28624, -2.12658, 1.66393, -1.65629, 1.30951, -0.11071],
    goal: [4.06453, -1.68556, 1.8265, -1.86809, 1.15855, -0.00759],
  };
  let lastOptimizeCompare = null;
  async function resolveR5DemoPoses() {
    // Prefer catalog pose pair when dual_wall / r5_demo exists.
    try {
      if (!sceneCatalog) {
        await refreshSceneCatalog({ silent: true });
      }
      const dual =
        sceneCatalog &&
        sceneCatalog.scenes &&
        sceneCatalog.scenes.find(function (s) {
          return s.id === "dual_wall";
        });
      const pp =
        dual &&
        (dual.pose_pairs || []).find(function (p) {
          return p.id === "r5_demo";
        });
      if (pp && pp.start_q && pp.goal_q) {
        return { start: pp.start_q, goal: pp.goal_q, fromCatalog: true };
      }
    } catch (_) {
      /* fall through */
    }
    let meta = activeProfileMeta();
    if (meta && meta.r5_demo_start_q && meta.r5_demo_goal_q) {
      return { start: meta.r5_demo_start_q, goal: meta.r5_demo_goal_q };
    }
    try {
      const data = await api("/api/runtime/profiles");
      profileCatalog = data.profiles || profileCatalog;
      meta = activeProfileMeta();
      if (meta && meta.r5_demo_start_q && meta.r5_demo_goal_q) {
        return { start: meta.r5_demo_start_q, goal: meta.r5_demo_goal_q };
      }
    } catch (e) {
      /* ignore */
    }
    try {
      const dem = await api("/api/model/r5-demo");
      if (dem && dem.ok && dem.start_q && dem.goal_q) {
        return { start: dem.start_q, goal: dem.goal_q };
      }
    } catch (e) {
      // Old server without /api/model/r5-demo → 404 Not Found; fall through.
    }
    const sel = document.getElementById("profileSelect");
    const pid = (sel && sel.value) || (meta && meta.id) || "";
    if (pid === "elite_ec616") {
      return { start: EC616_R5_DEMO.start, goal: EC616_R5_DEMO.goal };
    }
    return {
      error: "当前构型无 R5 演示起终点（请先加载 elite_ec616）",
    };
  }
  if (demoBtn) {
    demoBtn.addEventListener("click", async function () {
      try {
        // Prefer catalog: switch to dual_wall + r5_demo pose pair.
        if (!sceneCatalog) {
          await refreshSceneCatalog({ silent: true });
        }
        const hasDual =
          sceneCatalog &&
          sceneCatalog.scenes &&
          sceneCatalog.scenes.some(function (s) {
            return s.id === "dual_wall";
          });
        if (hasDual) {
          await applyCatalogScene("dual_wall", { persist: true, silent: true });
          try {
            await applyCatalogPosePair("r5_demo");
            return;
          } catch (_) {
            /* fall through to legacy */
          }
        }
        const poses = await resolveR5DemoPoses();
        if (!poses.start || !poses.goal) {
          notify(
            poses.error || "当前构型无 R5 演示起终点（请先加载 elite_ec616）",
            "warn"
          );
          return;
        }
        let n = null;
        try {
          // Demo poses assume packaged wall scene; refresh override so path must detour.
          const sc = await api("/api/scene/reload-builtin?persist=true", {
            method: "POST",
            body: "{}",
          });
          await refreshModelScene();
          n = (sc.obstacles || []).length;
        } catch (e) {
          // Scene reload optional if endpoint/profile missing; still load joints.
          console.warn("reload-builtin failed", e);
        }
        activePosePairId = "r5_demo";
        renderPosePairChips();
        await afterLoadJoints(
          fmtQCsv(poses.start),
          fmtQCsv(poses.goal),
          "已载入 R5 绕障演示起终点"
        );
        // Known-good seed for dual-wall compare demo.
        setNumInput("seed", 7);
        notify(
          n != null
            ? "已载入对比演示起终点 · 障碍 " + n + " 个 · seed=7 · 可点「一键对比」"
            : "已载入对比演示起终点 · seed=7 · 可点「一键对比」",
          "ok"
        );
      } catch (e) {
        notify(String(e.message || e), "err");
      }
    });
  }
  if (teachBtn) {
    teachBtn.addEventListener("click", async function () {
      // Prefer current scene's teach pose pair when present.
      const sc = activeSceneMeta();
      const teach =
        sc &&
        (sc.pose_pairs || []).find(function (p) {
          return p.id === "teach";
        });
      if (teach && teach.start_q && teach.goal_q) {
        try {
          await applyCatalogPosePair("teach");
          return;
        } catch (_) {
          /* fall through */
        }
      }
      const meta = activeProfileMeta();
      if (!meta) return;
      activePosePairId = "teach";
      renderPosePairChips();
      await afterLoadJoints(
        fmtQCsv(meta.start_q || [0, 0, 0, 0, 0, 0]),
        fmtQCsv(meta.goal_q || [0, 0, 0, 0, 0, 0]),
        "已恢复示教起终点"
      );
      notify("已恢复构型示教起终点", "ok");
    });
  }
  const sceneBtn = document.getElementById("btnR5ReloadScene");
  if (sceneBtn) {
    sceneBtn.addEventListener("click", async function () {
      try {
        const hasDual =
          sceneCatalog &&
          sceneCatalog.scenes &&
          sceneCatalog.scenes.some(function (s) {
            return s.id === "dual_wall";
          });
        if (hasDual) {
          await applyCatalogScene("dual_wall", { persist: true });
          return;
        }
        const sc = await api("/api/scene/reload-builtin?persist=true", {
          method: "POST",
          body: "{}",
        });
        await refreshModelScene();
        const n = (sc.obstacles || []).length;
        notify("已恢复演示场景 · 障碍 " + n + " 个", "ok");
        setStatus("演示场景已加载（" + n + " 障碍）", "ok");
      } catch (e) {
        notify(String(e.message || e), "err");
      }
    });
  }

  function compareLayerMap() {
    return {
      baseline: !!(document.getElementById("cmpShowBaseline") && document.getElementById("cmpShowBaseline").checked),
      r5: !!(document.getElementById("cmpShowR5") && document.getElementById("cmpShowR5").checked),
      r5_r9: !!(document.getElementById("cmpShowR5R9") && document.getElementById("cmpShowR5R9").checked),
    };
  }

  function paintOptimizeCompare(data) {
    lastOptimizeCompare = data;
    const host = document.getElementById("optimizeCompareTable");
    if (!data || !data.variants) {
      if (host) host.textContent = "尚未对比。点「一键对比」。";
      if (window.ArmViz && ArmViz.clearOptimizeCompare) ArmViz.clearOptimizeCompare();
      return;
    }
    const layers = compareLayerMap();
    const drawList = data.variants.map(function (v) {
      let style = "dashed";
      let dashSize = 0.04;
      let gapSize = 0.025;
      if (v.id === "r5") {
        style = "dashed";
        dashSize = 0.05;
        gapSize = 0.018;
      }
      if (v.id === "r5_r9") {
        style = "solid";
      }
      return {
        id: v.id,
        color: v.color,
        ee: v.ee,
        visible: !!layers[v.id],
        style: style,
        dashSize: dashSize,
        gapSize: gapSize,
        showMarkers: v.id !== "r5_r9",
      };
    });
    if (window.ArmViz && ArmViz.setOptimizeCompare) {
      // Compare is its own layer — never hide/replace local path or MoveIt.
      ArmViz.setOptimizeCompare(drawList, { hideMainPath: false });
    }
    const act = data.activate || "";
    let html =
      '<table><thead><tr><th></th><th>方案</th><th>路点</th><th>长度</th><th>折角</th><th></th></tr></thead><tbody>';
    data.variants.forEach(function (v) {
      const ok = v.success ? "" : " (失败)";
      html +=
        '<tr class="' +
        (v.id === act ? "is-active" : "") +
        '" data-cmp-id="' +
        v.id +
        '">' +
        '<td><span class="cmp-swatch ' +
        (v.id === "baseline" ? "cmp-base" : v.id === "r5" ? "cmp-r5" : "cmp-r9") +
        '">●</span></td>' +
        "<td>" +
        (v.label || v.id) +
        ok +
        "</td>" +
        '<td class="mono">' +
        v.n_waypoints +
        "</td>" +
        '<td class="mono">' +
        Number(v.path_length || 0).toFixed(3) +
        "</td>" +
        '<td class="mono">' +
        Number(v.corner || 0).toFixed(3) +
        "</td>" +
        '<td><button type="button" class="btn ghost compact cmp-pick" data-activate="' +
        v.id +
        '">回放</button></td>' +
        "</tr>";
    });
    html += "</tbody></table>";
    html +=
      '<div class="muted" style="margin-top:6px">seed=' +
      (data.seed != null ? data.seed : "—") +
      " · " +
      (data.message || "") +
      "</div>";
    if (host) {
      host.classList.remove("muted");
      host.innerHTML = html;
      host.querySelectorAll(".cmp-pick").forEach(function (btn) {
        btn.addEventListener("click", async function () {
          const id = btn.getAttribute("data-activate");
          await rerunCompareActivate(id);
        });
      });
    }
  }

  async function rerunCompareActivate(activateId) {
    try {
      setPlanning(true);
      const poses = await resolveR5DemoPoses();
      const start = parseVec(document.getElementById("start").value);
      const goal = parseVec(document.getElementById("goal").value);
      const body = {
        start: start && start.length ? start : poses.start,
        goal: goal && goal.length ? goal : poses.goal,
        seed: numInput("seed", 7),
        algorithm: "bi_rrt",
        max_iterations: 15000,
        timeout_s: 60,
        activate: activateId || "r5_r9",
      };
      const data = await api("/api/plan/optimize-compare", {
        method: "POST",
        body: JSON.stringify(body),
      });
      paintOptimizeCompare(data);
      await refreshVizFromLast({ keepCamera: true });
      // Re-apply overlay after workspace refresh (which redraws main path).
      paintOptimizeCompare(data);
      notify("已切换回放方案：" + (activateId || ""), "ok");
    } catch (e) {
      notify(String(e.message || e), "err");
    } finally {
      setPlanning(false);
    }
  }

  const cmpBtn = document.getElementById("btnOptimizeCompare");
  if (cmpBtn) {
    cmpBtn.addEventListener("click", async function () {
      try {
        setPlanning(true);
        setStatus("R5/R9 对比规划中…", "");
        const poses = await resolveR5DemoPoses();
        if (!poses.start || !poses.goal) {
          notify(poses.error || "无演示起终点", "warn");
          return;
        }
        try {
          await api("/api/scene/reload-builtin?persist=true", {
            method: "POST",
            body: "{}",
          });
          await refreshModelScene();
        } catch (e) {
          console.warn("reload-builtin", e);
        }
        await afterLoadJoints(fmtQCsv(poses.start), fmtQCsv(poses.goal), "对比演示起终点");
        setNumInput("seed", 7);
        const data = await api("/api/plan/optimize-compare", {
          method: "POST",
          body: JSON.stringify({
            start: poses.start,
            goal: poses.goal,
            seed: 7,
            algorithm: "bi_rrt",
            max_iterations: 15000,
            timeout_s: 60,
            activate: "r5_r9",
          }),
        });
        await refreshVizFromLast({ fitCamera: true });
        paintOptimizeCompare(data);
        try {
          document.getElementById("tabViz") && document.getElementById("tabViz").click();
        } catch (_) {}
        if (typeof focusWorkflowStep === "function") {
          try {
            focusWorkflowStep("traj");
          } catch (_) {}
        }
        setWorkflowSteps(
          { scene: true, plan: true, traj: !!(data.active_trajectory && !data.active_trajectory.error) },
          "对比叠画已就绪 · 灰基线 / 青R5 / 琥珀R5+R9 · 可点行「回放」"
        );
        const rows = (data.variants || [])
          .map(function (v) {
            return (
              (v.id === "baseline" ? "基线" : v.id === "r5" ? "R5" : "R5+R9") +
              " " +
              v.n_waypoints +
              "点"
            );
          })
          .join(" · ");
        notify("对比完成 · " + rows, "ok");
        setStatus(data.message || "对比完成", "ok");
        refreshR5Report().catch(function () {});
        refreshR9Report().catch(function () {});
      } catch (e) {
        notify(String(e.message || e), "err");
        setStatus(String(e.message || e), "err");
      } finally {
        setPlanning(false);
      }
    });
  }
  const clearCmp = document.getElementById("btnClearCompare");
  if (clearCmp) {
    clearCmp.addEventListener("click", function () {
      lastOptimizeCompare = null;
      if (window.ArmViz && ArmViz.clearOptimizeCompare) ArmViz.clearOptimizeCompare();
      const host = document.getElementById("optimizeCompareTable");
      if (host) {
        host.classList.add("muted");
        host.textContent = "尚未对比。点「一键对比」。";
      }
      if (window.ArmViz && ArmViz.setRouteVisibility) {
        const pathCb = document.getElementById("showPathLine");
        ArmViz.setRouteVisibility({ path: !pathCb || pathCb.checked });
      }
      notify("已清除对比叠画", "ok");
    });
  }
  ["cmpShowBaseline", "cmpShowR5", "cmpShowR5R9"].forEach(function (id) {
    const el = document.getElementById(id);
    if (!el) return;
    el.addEventListener("change", function () {
      if (!lastOptimizeCompare) return;
      if (window.ArmViz && ArmViz.setOptimizeCompareVisibility) {
        ArmViz.setOptimizeCompareVisibility(compareLayerMap());
      } else {
        paintOptimizeCompare(lastOptimizeCompare);
      }
    });
  });
})();
document.getElementById("btnCancel").addEventListener("click", async function () {
  await api("/api/plan/cancel", { method: "POST", body: "{}" });
});
document.getElementById("btnCompare").addEventListener("click", async function () {
  setPlanning(true);
  document.getElementById("status").textContent = "对比中…";
  try {
    await syncEndpointsForPlan();
    const shared = collectPlanParams();
    delete shared.algorithm;
    const body = {
      algorithms: ["rrt", "bi_rrt", "apf_rrt"],
      start: parseVec(document.getElementById("start").value),
      goal: parseVec(document.getElementById("goal").value),
      params: shared,
    };
    const result = await api("/api/plan/compare", {
      method: "POST",
      body: JSON.stringify(body),
    });
    const ranking = result.ranking || [];
    const runs = result.runs || [];
    // Prefer best-ranked run (server also activates it).
    let active = null;
    if (ranking.length && runs.length) {
      active = runs.find(function (r) {
        return r.algorithm === ranking[0].algorithm;
      });
    }
    if (!active && runs.length) active = runs[0];
    const extra = {
      ranking: ranking,
      runs: runs,
      selectedAlgorithm: active ? active.algorithm : null,
    };
    lastCompareExtra = extra;
    document.getElementById("status").textContent = active
      ? "对比完成 · 当前 " + active.algorithm + "（可点击表格切换）"
      : "对比完成，无可用 run";
    if (active) {
      showResult(active, extra);
    } else {
      renderMetricsView(
        {
          success: false,
          algorithm: "compare",
          seed_used: null,
          metrics: { message: "对比完成，无可用 run" },
          warnings: [],
        },
        extra
      );
    }
    document.querySelector('.tab[data-tab="metrics"]').click();
  } catch (e) {
    document.getElementById("status").textContent = e.message || String(e);
  } finally {
    setPlanning(false);
  }
});
let _execEs = null;

function _setExecMonitorUi(running) {
  const stopBtn = document.getElementById("btnExecStop");
  const playBtn = document.getElementById("btnExecMockPlay");
  if (stopBtn) stopBtn.disabled = !running;
  if (playBtn) playBtn.disabled = !!running;
}

function _showExecMonitor(show) {
  const mon = document.getElementById("execMonitor");
  if (mon) mon.hidden = !show;
}

function _applyExecTick(tick) {
  if (!tick) return;
  const mon = document.getElementById("execMonitor");
  const pill = document.getElementById("execMonPill");
  const prog = document.getElementById("execMonProgress");
  const err = document.getElementById("execMonErr");
  const lag = document.getElementById("execMonLag");
  const bar = document.getElementById("execMonBar");
  if (mon) {
    mon.classList.remove("is-fault", "is-ok");
  }
  if (pill) {
    pill.className = "exec-pill " + (tick.behind_ok ? "follow" : "lag");
    pill.textContent = tick.behind_ok ? "跟随" : "滞后";
  }
  if (prog) {
    prog.textContent =
      (tick.cmd_i || 0) +
      "/" +
      (tick.n_cmd || 0) +
      " · t=" +
      (tick.t_nom != null ? Number(tick.t_nom).toFixed(2) : "—") +
      "s";
  }
  if (err) {
    err.textContent =
      "e_max " +
      (tick.e_q_max_deg != null ? Number(tick.e_q_max_deg).toFixed(2) : "—") +
      "°";
  }
  if (lag) {
    lag.textContent =
      "lag " + (tick.lag_s != null ? Number(tick.lag_s).toFixed(3) : "—") + "s";
  }
  if (bar) {
    bar.style.width =
      Math.max(0, Math.min(100, 100 * (tick.progress || 0))).toFixed(1) + "%";
  }
}

function _applyExecDone(report) {
  const mon = document.getElementById("execMonitor");
  const pill = document.getElementById("execMonPill");
  const rep = document.getElementById("execMonReport");
  const ok = !!(report && report.ok);
  if (mon) {
    mon.classList.toggle("is-ok", ok);
    mon.classList.toggle("is-fault", !ok);
  }
  if (pill) {
    pill.className = "exec-pill " + (ok ? "follow" : "fault");
    pill.textContent = ok ? "完成" : report && report.stop_reason ? report.stop_reason : "故障";
  }
  if (rep && report) {
    rep.textContent =
      "stop=" +
      (report.stop_reason || "—") +
      " · peak e_max=" +
      (report.peak_e_q_max_deg != null ? report.peak_e_q_max_deg : "—") +
      "° · over=" +
      (report.over_tick_ratio != null
        ? (100 * report.over_tick_ratio).toFixed(1) + "%"
        : "—") +
      " · elapsed=" +
      (report.elapsed_s != null ? report.elapsed_s + "s" : "—");
  }
  if (report && report.last_tick) _applyExecTick(report.last_tick);
  _setExecMonitorUi(false);
}

function _closeExecStream() {
  if (_execEs) {
    try {
      _execEs.close();
    } catch (e) {}
    _execEs = null;
  }
}

function _openExecStream() {
  _closeExecStream();
  const es = new EventSource("/api/execution/stream");
  _execEs = es;
  es.onmessage = function (ev) {
    let msg = null;
    try {
      msg = JSON.parse(ev.data);
    } catch (e) {
      return;
    }
    if (!msg || !msg.type) return;
    if (msg.type === "tick") _applyExecTick(msg.payload);
    else if (msg.type === "fault") {
      const mon = document.getElementById("execMonitor");
      const pill = document.getElementById("execMonPill");
      if (mon) mon.classList.add("is-fault");
      if (pill) {
        pill.className = "exec-pill fault";
        pill.textContent = (msg.payload && msg.payload.code) || "FAULT";
      }
    } else if (msg.type === "done") {
      _applyExecDone(msg.payload || {});
      _closeExecStream();
      const st = document.getElementById("status");
      if (st && msg.payload) {
        st.textContent =
          "监视结束 · " +
          (msg.payload.stop_reason || "") +
          (msg.payload.ok ? " · ok" : " · fault");
      }
    } else if (msg.type === "status" && msg.payload && msg.payload.tick) {
      _applyExecTick(msg.payload.tick);
    }
  };
  es.onerror = function () {
    /* browser will retry; close if session already done */
  };
}

async function exportExecutionContract() {
  const st = document.getElementById("status");
  const adapterId =
    (document.getElementById("execAdapterId") || {}).value || "cs66_servoj";
  const body = { adapter_id: adapterId, max_commands: 20000 };
  if (adapterId === "cs66_trajectory") {
    body.blend_radius = Number(
      (document.getElementById("execBlendRadius") || {}).value || 0.05
    );
    body.waypoint_stride = Number(
      (document.getElementById("execWaypointStride") || {}).value || 1
    );
  } else {
    body.servoj_time = Number(
      (document.getElementById("execServojTime") || {}).value || 0.008
    );
  }
  if (st) st.textContent = "导出执行契约…";
  try {
    const out = await api("/api/execution/export", {
      method: "POST",
      body: JSON.stringify(body),
    });
    const box = document.getElementById("execBox");
    if (box) box.textContent = JSON.stringify(out, null, 2);
    const host = document.getElementById("execSummary");
    if (host) {
      host.innerHTML =
        '<div class="metrics-banner ok"><span class="metrics-badge">拉模式</span>' +
        '<div class="metrics-banner-body"><div class="metrics-msg">已导出执行契约</div>' +
        '<div class="metrics-sub muted">nominal=' +
        (out.n_nominal || 0) +
        " · commands=" +
        (out.n_commands || 0) +
        " · 交卷 POST /api/execution/sessions/analyze</div></div></div>";
    }
    const raw = document.querySelector("#tab-exec details.exec-raw");
    if (raw) raw.open = true;
    await syncCanvasAfterDialect(out);
    if (st) {
      st.textContent =
        "契约已导出 · nominal " +
        (out.n_nominal || 0) +
        " · 已同步三维画布";
    }
    return out;
  } catch (e) {
    if (st) st.textContent = e.message || String(e);
    throw e;
  }
}

async function startExecMockPlay() {
  const st = document.getElementById("status");
  const adapterId =
    (document.getElementById("execAdapterId") || {}).value || "cs66_servoj";
  const body = {
    adapter_id: adapterId,
    dry_run: true,
    e_max_deg: 3,
    lag_max_s: 0.2,
    fault_debounce: 3,
    tick_hz: 50,
    mock_lag_s: 0,
  };
  if (adapterId === "cs66_trajectory") {
    body.blend_radius = Number(
      (document.getElementById("execBlendRadius") || {}).value || 0.05
    );
    body.waypoint_stride = Number(
      (document.getElementById("execWaypointStride") || {}).value || 1
    );
  } else {
    body.servoj_time = Number(
      (document.getElementById("execServojTime") || {}).value || 0.008
    );
  }
  _showExecMonitor(true);
  const rep = document.getElementById("execMonReport");
  if (rep) rep.textContent = "启动 Mock 试运行…";
  _setExecMonitorUi(true);
  if (st) st.textContent = "Mock 试运行启动中…";
  try {
    _openExecStream();
    const out = await api("/api/execution/play", {
      method: "POST",
      body: JSON.stringify(body),
    });
    if (st) {
      st.textContent =
        "Mock 试运行中 · " +
        ((out.status && out.status.session_id) || "") +
        "（开环 + 监视）";
    }
    const execTab = document.querySelector('.tab[data-tab="exec"]');
    if (execTab) execTab.click();
  } catch (e) {
    _setExecMonitorUi(false);
    _closeExecStream();
    if (st) st.textContent = e.message || String(e);
    if (rep) rep.textContent = e.message || String(e);
    throw e;
  }
}

async function stopExecSession() {
  const st = document.getElementById("status");
  try {
    await api("/api/execution/stop", {
      method: "POST",
      body: JSON.stringify({ reason: "USER_ABORT" }),
    });
    if (st) st.textContent = "已急停";
  } catch (e) {
    if (st) st.textContent = e.message || String(e);
  }
}

document.getElementById("btnVerifyTraj").addEventListener("click", verifyTrajectoryManual);
document.getElementById("btnAdapterPreview").addEventListener("click", function () {
  previewAdapterTranslation({ silent: false });
});
document.getElementById("btnExecRefresh").addEventListener("click", function () {
  previewAdapterTranslation({ silent: true });
});
document.getElementById("btnExecExport").addEventListener("click", function () {
  exportExecutionContract().catch(function () {});
});
document.getElementById("btnExecMockPlay").addEventListener("click", function () {
  startExecMockPlay().catch(function () {});
});
document.getElementById("btnExecStop").addEventListener("click", function () {
  stopExecSession();
});
(function () {
  const sel = document.getElementById("execAdapterId");
  if (sel) {
    sel.addEventListener("change", function () {
      syncExecAdapterFields();
    });
    syncExecAdapterFields();
  }
})();
document.getElementById("btnExport").addEventListener("click", async function () {
  try {
    const out = await api("/api/plan/export/png", {
      method: "POST",
      body: JSON.stringify({ views: ["workspace", "joints", "tree"] }),
    });
    document.getElementById("status").textContent = "已导出: " + JSON.stringify(out.files);
  } catch (e) {
    document.getElementById("status").textContent = e.message || String(e);
  }
});

async function afterLoadJoints(startQ, goalQ, msg) {
  document.getElementById("start").value = startQ;
  document.getElementById("goal").value = goalQ;
  jointSpaceAuthority = true;
  await syncPoseFromQ("start");
  await syncPoseFromQ("goal");
  renderJointScales();
  drawEndpointPosesLive();
  // New model/profile: allow one auto framing, then keep user orbit.
  if (ArmViz.resetViewLock) ArmViz.resetViewLock();
  await previewArmAtStart({ fitCamera: true });
  document.getElementById("status").textContent = msg;
}

let profileCatalog = [];
let profileLoading = false;
let sceneCatalog = null;
let activeSceneId = null;
let activePosePairId = null;
let sceneCatalogLoading = false;

function fmtQCsv(arr) {
  return (arr || [])
    .map(function (v) {
      return Number(v).toFixed(4);
    })
    .join(",");
}

function activeSceneMeta() {
  if (!sceneCatalog || !sceneCatalog.scenes) return null;
  return (
    sceneCatalog.scenes.find(function (s) {
      return s.id === activeSceneId;
    }) || null
  );
}

function renderPosePairChips() {
  const host = document.getElementById("posePairChips");
  const hint = document.getElementById("posePairSceneHint");
  const sc = activeSceneMeta();
  if (hint) {
    hint.textContent = sc ? "· " + (sc.label || sc.id) : "";
  }
  if (!host) return;
  const pairs = (sc && sc.pose_pairs) || [];
  if (!pairs.length) {
    host.innerHTML =
      '<p class="pose-pair-empty">当前场景暂无起终点快速配置。</p>';
    return;
  }
  host.innerHTML = pairs
    .map(function (pp) {
      const pressed = pp.id === activePosePairId ? "true" : "false";
      const cls =
        "btn ghost compact" + (pp.id === activePosePairId ? " active" : "");
      const title = pp.description || pp.label || pp.id;
      return (
        '<button type="button" class="' +
        cls +
        '" data-pose-pair="' +
        pp.id +
        '" aria-pressed="' +
        pressed +
        '" title="' +
        title.replace(/"/g, "&quot;") +
        '">' +
        (pp.label || pp.id) +
        "</button>"
      );
    })
    .join("");
}

function fillSceneSelect() {
  const sel = document.getElementById("sceneSelect");
  const desc = document.getElementById("sceneDesc");
  if (!sel) return;
  const scenes = (sceneCatalog && sceneCatalog.scenes) || [];
  const prev = activeSceneId || (sceneCatalog && sceneCatalog.active_scene_id);
  sel.innerHTML = "";
  if (!scenes.length) {
    const opt = document.createElement("option");
    opt.value = "";
    opt.textContent = "（无命名场景）";
    sel.appendChild(opt);
    if (desc) desc.textContent = "当前构型未提供 scenes/catalog.yaml。";
    renderPosePairChips();
    return;
  }
  scenes.forEach(function (s) {
    const opt = document.createElement("option");
    opt.value = s.id;
    opt.textContent = s.label || s.id;
    sel.appendChild(opt);
  });
  const pick =
    (prev && scenes.some(function (s) { return s.id === prev; }) && prev) ||
    (sceneCatalog && sceneCatalog.default_scene) ||
    scenes[0].id;
  activeSceneId = pick;
  sel.value = pick;
  const meta = activeSceneMeta();
  if (desc) {
    desc.textContent =
      (meta && meta.description) ||
      (meta ? "场景 " + (meta.label || meta.id) : "");
  }
  renderPosePairChips();
}

async function refreshSceneCatalog(opts) {
  opts = opts || {};
  try {
    const q = opts.profileId
      ? "?profile_id=" + encodeURIComponent(opts.profileId)
      : "";
    const data = await api("/api/scene/catalog" + q);
    sceneCatalog = data;
    if (data.active_scene_id) activeSceneId = data.active_scene_id;
    else if (data.default_scene) activeSceneId = data.default_scene;
    fillSceneSelect();
    return data;
  } catch (e) {
    sceneCatalog = null;
    fillSceneSelect();
    if (!opts.silent) {
      console.warn("scene catalog", e);
    }
    return null;
  }
}

async function applyCatalogScene(sceneId, opts) {
  opts = opts || {};
  if (!sceneId || sceneCatalogLoading) return null;
  sceneCatalogLoading = true;
  try {
    const sc = await api("/api/scene/catalog/apply", {
      method: "POST",
      body: JSON.stringify({
        scene_id: sceneId,
        persist: opts.persist !== false,
        apply_default_pose: !!opts.applyDefaultPose,
      }),
    });
    activeSceneId = sc.scene_id || sceneId;
    if (sceneCatalog && Array.isArray(sceneCatalog.scenes)) {
      sceneCatalog.active_scene_id = activeSceneId;
      // Keep pose_pairs in sync if server returned them.
      const idx = sceneCatalog.scenes.findIndex(function (s) {
        return s.id === activeSceneId;
      });
      if (idx >= 0 && sc.pose_pairs) {
        sceneCatalog.scenes[idx].pose_pairs = sc.pose_pairs;
        if (sc.default_pose_pair) {
          sceneCatalog.scenes[idx].default_pose_pair = sc.default_pose_pair;
        }
      }
    }
    fillSceneSelect();
    await refreshModelScene();
    const n = (sc.obstacles || []).length;
    if (!opts.silent) {
      notify(
        "已切换场景「" +
          (sc.scene_label || activeSceneId) +
          "」· 障碍 " +
          n +
          " 个",
        "ok"
      );
      setStatus(
        "场景「" + (sc.scene_label || activeSceneId) + "」已加载",
        "ok"
      );
    }
    if (opts.applyDefaultPose && sc.applied_pose_pair) {
      await applyPosePairResult(sc.applied_pose_pair, { silent: opts.silent });
    }
    return sc;
  } catch (e) {
    if (!opts.silent) notify(String(e.message || e), "err");
    throw e;
  } finally {
    sceneCatalogLoading = false;
  }
}

async function applyPosePairResult(pose, opts) {
  opts = opts || {};
  if (!pose || !pose.start_q || !pose.goal_q) return;
  activePosePairId = pose.pose_pair_id || pose.id || activePosePairId;
  renderPosePairChips();
  await afterLoadJoints(
    fmtQCsv(pose.start_q),
    fmtQCsv(pose.goal_q),
    "已载入「" + (pose.label || activePosePairId || "起终点") + "」"
  );
  if (pose.seed != null && isFinite(Number(pose.seed))) {
    setNumInput("seed", Number(pose.seed));
  }
  // Hard detour presets: keep raw BiRRT zigzags (R5 shortcut would flatten them).
  const wantRaw =
    pose.raw_path === true ||
    pose.path_optimize === false ||
    pose.path_optimize === 0 ||
    pose.path_optimize === "false";
  let rawNote = "";
  if (wantRaw) {
    const r5 = document.getElementById("r5Enable");
    if (r5 && r5.checked) {
      r5.checked = false;
      r5.dispatchEvent(new Event("change", { bubbles: true }));
      rawNote = " · 已关 R5 以保留折线路点";
    }
  }
  if (!opts.silent) {
    notify(
      "已载入起终点「" +
        (pose.label || activePosePairId) +
        "」" +
        (pose.seed != null ? " · seed=" + pose.seed : "") +
        rawNote,
      "ok"
    );
  }
}

async function applyCatalogPosePair(posePairId, opts) {
  opts = opts || {};
  if (!posePairId) return;
  try {
    const pose = await api("/api/scene/pose-pair", {
      method: "POST",
      body: JSON.stringify({
        pose_pair_id: posePairId,
        scene_id: activeSceneId || undefined,
      }),
    });
    await applyPosePairResult(pose, opts);
    return pose;
  } catch (e) {
    if (!opts.silent) notify(String(e.message || e), "err");
    throw e;
  }
}

async function loadProfileById(profileId, opts) {
  opts = opts || {};
  if (!profileId || profileLoading) return;
  profileLoading = true;
  const sel = document.getElementById("profileSelect");
  const meta = profileCatalog.find(function (p) {
    return p.id === profileId;
  });
  document.getElementById("status").textContent =
    "正在加载构型「" + ((meta && meta.label) || profileId) + "」…";
  try {
    const res = await api("/api/runtime/load-profile", {
      method: "POST",
      body: JSON.stringify({ id: profileId }),
    });
    const profile = (res && res.profile) || meta || { id: profileId };
    if (meta && meta.builtin != null && profile.builtin == null) {
      profile.builtin = meta.builtin;
    }
    if (meta && meta.label && !profile.label) profile.label = meta.label;
    // Keep catalog in sync so R5 demo button sees r5_demo_* after load.
    const idx = profileCatalog.findIndex(function (p) {
      return p.id === (profile.id || profileId);
    });
    if (idx >= 0) {
      profileCatalog[idx] = Object.assign({}, profileCatalog[idx], profile);
    } else {
      profileCatalog.push(profile);
    }
    sel.value = profile.id || profileId;
    setActiveProfileBadge(profile);
    await refreshProfileAdapterBinding(profile);
    activePosePairId = null;
    if (res && res.scenes_catalog) {
      sceneCatalog = res.scenes_catalog;
      activeSceneId =
        sceneCatalog.active_scene_id || sceneCatalog.default_scene || null;
      fillSceneSelect();
    } else {
      await refreshSceneCatalog({
        profileId: profile.id || profileId,
        silent: true,
      });
    }
    await refreshModelScene();
    await loadPlanDefaults();
    await refreshHealth();
    const acc = loadAcceptState();
    acc.model = true;
    saveAcceptState(acc);
    if (
      (profile.id === "elite_cs66" || profile.id === "elite_ec616") &&
      !opts.silent
    ) {
      document.querySelector('.tab[data-tab="viz"]').click();
    }
    await afterLoadJoints(
      fmtQCsv(profile.start_q || [0, 0, 0, 0, 0, 0]),
      fmtQCsv(profile.goal_q || [0, 0, 0, 0, 0, 0]),
      "已加载构型「" + (profile.label || profileId) + "」"
    );
  } catch (e) {
    document.getElementById("status").textContent =
      "构型加载失败: " + (e.message || String(e));
  } finally {
    profileLoading = false;
  }
}

async function initProfiles() {
  const sel = document.getElementById("profileSelect");
  sel.innerHTML = "";
  const data = await api("/api/runtime/profiles");
  profileCatalog = data.profiles || [];
  const builtins = profileCatalog.filter(function (p) {
    return !!p.builtin;
  });
  const users = profileCatalog.filter(function (p) {
    return !p.builtin;
  });
  function fillGroup(label, list) {
    if (!list.length) return;
    const g = document.createElement("optgroup");
    g.label = label;
    list.forEach(function (p) {
      const opt = document.createElement("option");
      opt.value = p.id;
      opt.textContent = p.label || p.id;
      g.appendChild(opt);
    });
    sel.appendChild(g);
  }
  fillGroup("内置构型", builtins);
  fillGroup("用户构型", users);
  if (!builtins.length && !users.length) {
    profileCatalog.forEach(function (p) {
      const opt = document.createElement("option");
      opt.value = p.id;
      opt.textContent = p.label || p.id;
      sel.appendChild(opt);
    });
  }
  const startupId =
    data.startup ||
    data.last ||
    data.default ||
    (profileCatalog[0] && profileCatalog[0].id) ||
    "elite_ec616";
  sel.value = startupId;
  sel.addEventListener("change", function () {
    loadProfileById(sel.value);
  });
  return startupId;
}
document.getElementById("btnExit").addEventListener("click", async function () {
  if (!confirm("确认安全退出？")) return;
  try {
    await api("/api/shutdown", { method: "POST", body: "{}" });
  } catch (_) {}
  document.getElementById("status").textContent = "退出已发出";
});

document.getElementById("playSpeed").addEventListener("input", function () {
  const v = Number(document.getElementById("playSpeed").value) || 1;
  document.getElementById("playSpeedLabel").textContent = v.toFixed(2) + "×";
  ArmViz.setPlaybackSpeed(v);
});
document.getElementById("btnPause").addEventListener("click", function () {
  paused = !paused;
  ArmViz.setPaused(paused);
  document.getElementById("btnPause").textContent = paused ? "继续" : "暂停";
});
document.getElementById("btnReplay").addEventListener("click", function () {
  if (ArmViz.restartPlayback) ArmViz.restartPlayback();
  paused = false;
  ArmViz.setPaused(false);
  document.getElementById("btnPause").textContent = "暂停";
});
function updatePlayProgressUi(info) {
  const bar = document.getElementById("playProgress");
  const lab = document.getElementById("playProgressLabel");
  if (!bar || !lab || !info) return;
  const pct = Math.max(0, Math.min(100, 100 * (info.progress || 0)));
  bar.value = pct;
  if (info.timed) {
    lab.textContent =
      (info.t || 0).toFixed(2) + "s / " + (info.duration || 0).toFixed(2) + "s";
  } else {
    lab.textContent = pct.toFixed(0) + "%";
  }
}
document.getElementById("drawMode").addEventListener("change", function () {
  ArmViz.setDrawMode(document.getElementById("drawMode").value);
});
document.getElementById("drawHeight").addEventListener("change", function () {
  ArmViz.setDrawHeight(document.getElementById("drawHeight").value);
});
document.getElementById("drawHeight").addEventListener("input", function () {
  ArmViz.setDrawHeight(document.getElementById("drawHeight").value);
});
["showPathLine", "showTrajLine", "showMoveitLayer", "showRobotLayer", "showSceneLayer"].forEach(function (id) {
  const el = document.getElementById(id);
  if (!el) return;
  el.addEventListener("change", syncVizRouteControls);
});
const playSourceEl = document.getElementById("playSource");
if (playSourceEl) {
  playSourceEl.addEventListener("change", syncVizRouteControls);
}

(function () {
  const btnSnap = document.getElementById("btnCanvasSnapshot");
  if (!btnSnap) return;
  btnSnap.addEventListener("click", function () {
    try {
      if (!window.ArmViz || !ArmViz.downloadSnapshot) {
        notify("画布未就绪", "warn", 2000);
        return;
      }
      const out = ArmViz.downloadSnapshot();
      if (!out || !out.ok) {
        notify("快照失败：无法读取画布", "err", 2400);
        return;
      }
      notify("已下载快照 " + (out.filename || "PNG"), "ok", 2200);
    } catch (e) {
      notify("快照失败: " + (e.message || String(e)), "err", 2600);
    }
  });
})();
document.getElementById("btnRecordOpen").addEventListener("click", function () {
  const panel = document.getElementById("recordPanel");
  panel.hidden = !panel.hidden;
  if (!panel.hidden) {
    const src = document.getElementById("playSource");
    const rs = document.getElementById("recordSource");
    if (src && rs) rs.value = src.value;
    // Keep recordSpeed product default (0.5×); do not mirror live play speed.
  }
});

function triggerBlobDownload(blob, fname) {
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = fname || "playback.mp4";
  document.body.appendChild(a);
  a.click();
  a.remove();
  URL.revokeObjectURL(url);
}

function videoDownloadName(kind) {
  const raw =
    (lastModel && (lastModel.name || lastModel.id)) ||
    (document.getElementById("profileSelect") || {}).value ||
    "arm";
  const safe = String(raw).replace(/[^\w\-]+/g, "_").replace(/^_+|_+$/g, "") || "arm";
  const d = new Date();
  const stamp =
    d.getFullYear().toString() +
    String(d.getMonth() + 1).padStart(2, "0") +
    String(d.getDate()).padStart(2, "0") +
    "_" +
    String(d.getHours()).padStart(2, "0") +
    String(d.getMinutes()).padStart(2, "0");
  return safe + "_" + stamp + "_" + (kind || "playback") + ".mp4";
}

async function encodeCanvasCapture(cap) {
  const b64Frames = [];
  for (let i = 0; i < cap.frames.length; i++) {
    const buf = await cap.frames[i].arrayBuffer();
    const bytes = new Uint8Array(buf);
    let bin = "";
    const chunk = 0x8000;
    for (let j = 0; j < bytes.length; j += chunk) {
      bin += String.fromCharCode.apply(
        null,
        bytes.subarray(j, Math.min(j + chunk, bytes.length))
      );
    }
    b64Frames.push(btoa(bin));
  }
  const res = await fetch("/api/plan/video/from_canvas", {
    method: "POST",
    credentials: "same-origin",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({
      fps: cap.fps || 24,
      job_id: "canvas",
      frames: b64Frames,
    }),
  });
  if (!res.ok) {
    let msg = res.statusText;
    try {
      const err = await res.json();
      msg = (err && err.message) || msg;
    } catch (_) {}
    throw new Error(msg);
  }
  return res;
}

async function downloadPlanVideo() {
  const cams = Array.from(
    document.querySelectorAll("#recordCameras input[type=checkbox]:checked")
  ).map(function (el) {
    return el.value;
  });
  if (!cams.length) {
    setStatus("请至少选择一个机位", "warn");
    return;
  }
  if (cams.length > 4) {
    setStatus("最多 4 个机位", "warn");
    return;
  }
  const body = {
    source: document.getElementById("recordSource").value || "trajectory",
    speed: Number(document.getElementById("recordSpeed").value) || 1,
    fps: 24,
    width: 1920,
    height: 1080,
    cameras: cams,
    layout: document.getElementById("recordLayout").value || "grid",
    show_path: !!(document.getElementById("showPathLine") && document.getElementById("showPathLine").checked),
    show_traj: !!(document.getElementById("showTrajLine") && document.getElementById("showTrajLine").checked),
    max_duration_s: 60,
  };
  const btn = document.getElementById("btnRecordStart");
  btn.disabled = true;
  setStatus("正在从画布抓取多机位帧…", "info");
  try {
    if (ArmViz.capturePlaybackFrames) {
      const srcEl = document.getElementById("recordSource");
      if (srcEl && ArmViz.setPlayMode) ArmViz.setPlayMode(srcEl.value);
      let cap = null;
      let lastErr = null;
      for (let attempt = 0; attempt < 2; attempt++) {
        try {
          if (attempt > 0) setStatus("画布抓取重试中…", "info");
          cap = await ArmViz.capturePlaybackFrames({
            cameras: cams,
            layout: body.layout,
            speed: body.speed,
            fps: body.fps,
            width: body.width,
            height: body.height,
            maxDurationS: body.max_duration_s,
          });
          if (cap && cap.frames && cap.frames.length) break;
          lastErr = new Error("画布未产出帧");
          cap = null;
        } catch (err) {
          lastErr = err;
          cap = null;
        }
      }
      if (cap && cap.frames && cap.frames.length) {
        setStatus("正在编码 " + cap.frames.length + " 帧画布录像…", "info");
        const res = await encodeCanvasCapture(cap);
        const outBlob = await res.blob();
        const fname = videoDownloadName("canvas");
        triggerBlobDownload(outBlob, fname);
        const dur = res.headers.get("X-Video-Duration-S") || "";
        setStatus(
          "已下载 " + fname + (dur ? "（约 " + Number(dur).toFixed(1) + "s）" : ""),
          "ok"
        );
        setWorkflowSteps({ export: true }, "录像已导出 · 可继续调整场景或重新规划");
        const stOk = loadAcceptState();
        stOk.video = true;
        saveAcceptState(stOk);
        persistRecordPrefs();
        return;
      }
      notify("画布抓取失败，改用服务端渲染…", "warn");
      if (lastErr) console.warn(lastErr);
    }
    setStatus("正在服务端渲染 STL 场景视频…", "info");
    const res = await fetch("/api/plan/last/video", {
      method: "POST",
      credentials: "same-origin",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
    if (!res.ok) {
      let msg = res.statusText;
      try {
        const err = await res.json();
        msg = (err && err.message) || msg;
      } catch (_) {}
      throw new Error(msg);
    }
    const blob = await res.blob();
    const fname = videoDownloadName(
      (res.headers.get("X-Video-Renderer") || "playback").replace(/[^\w\-]+/g, "_")
    );
    triggerBlobDownload(blob, fname);
    const dur = res.headers.get("X-Video-Duration-S") || "";
    setStatus(
      "已下载 " + fname + (dur ? "（约 " + Number(dur).toFixed(1) + "s）" : ""),
      "ok"
    );
    setWorkflowSteps({ export: true }, "录像已导出 · 可继续调整场景或重新规划");
    const st = loadAcceptState();
    st.video = true;
    saveAcceptState(st);
    persistRecordPrefs();
  } catch (e) {
    setStatus(e.message || String(e), "err");
  } finally {
    btn.disabled = false;
    setTaskProgress(false);
  }
}
document.getElementById("btnRecordStart").addEventListener("click", function () {
  setTaskProgress(true, "录像导出中…");
  downloadPlanVideo().catch(function () {});
});

/* ---- R8 MoveIt command panel (Linux Foxy bridge) ---- */
const R8_ACTIONS = ["launch", "sync", "pull_path", "status", "stop", "plan", "compare"];
const R8_CMD_IDS = {
  launch: "r8CmdLaunch",
  sync: "r8CmdSync",
  pull_path: "r8CmdPullPath",
  status: "r8CmdStatus",
  stop: "r8CmdStop",
  plan: "r8CmdPlan",
  compare: "r8CmdCompare",
};
const R8_CMD_TITLES = {
  launch: "启动命令",
  sync: "同步到 RViz · 命令",
  pull_path: "同步 RViz 结果 · 命令",
  status: "仅查询 · 命令",
  stop: "停止命令",
  plan: "规划命令",
  compare: "对照命令",
};
let r8CmdModalAction = null;

function getR8CommandText(action) {
  const ta = document.getElementById(R8_CMD_IDS[action] || "");
  return (ta && ta.value) || "";
}

function setR8CommandText(action, text) {
  const ta = document.getElementById(R8_CMD_IDS[action] || "");
  if (ta) ta.value = text || "";
  if (r8CmdModalAction === action) {
    const body = document.getElementById("r8CmdModalBody");
    if (body) body.value = text || "";
  }
}

function openR8CmdModal(action) {
  const modal = document.getElementById("r8CmdModal");
  if (!modal || !action) return;
  r8CmdModalAction = action;
  const title = document.getElementById("r8CmdModalTitle");
  if (title) title.textContent = R8_CMD_TITLES[action] || ("命令 · " + action);
  const body = document.getElementById("r8CmdModalBody");
  if (body) {
    body.value = getR8CommandText(action) || "（尚未预览，正在拉取…）";
  }
  modal.hidden = false;
  previewR8Command(action)
    .then(function (data) {
      if (r8CmdModalAction !== action) return;
      if (body) body.value = (data && data.command) || getR8CommandText(action) || "（空命令）";
    })
    .catch(function (e) {
      if (r8CmdModalAction !== action || !body) return;
      body.value = "# preview failed: " + (e.message || String(e));
    });
  const runBtn = document.getElementById("r8CmdRunFromModal");
  if (runBtn) {
    runBtn.textContent =
      action === "stop"
        ? "执行停止"
        : action === "status"
          ? "执行查询"
          : action === "pull_path"
            ? "执行拉取"
            : action === "sync"
              ? "执行同步"
              : "执行";
  }
  if (typeof trapFocus === "function") trapFocus(modal);
}

function closeR8CmdModal() {
  const modal = document.getElementById("r8CmdModal");
  if (modal) {
    modal.hidden = true;
    modal.onkeydown = null;
  }
  r8CmdModalAction = null;
  _focusTrap = null;
}

async function copyR8CmdModal() {
  const body = document.getElementById("r8CmdModalBody");
  const text = (body && body.value) || "";
  if (!text) {
    notify("没有可复制的命令", "warn", 1800);
    return;
  }
  try {
    if (navigator.clipboard && navigator.clipboard.writeText) {
      await navigator.clipboard.writeText(text);
    } else if (body) {
      body.focus();
      body.select();
      document.execCommand("copy");
    }
    notify("命令已复制", "ok", 1600);
  } catch (e) {
    notify("复制失败: " + (e.message || String(e)), "err", 2200);
  }
}

function collectR8Body(action) {
  const ws = (document.getElementById("r8Workspace") && document.getElementById("r8Workspace").value || "").trim();
  const body = {
    action: action || "plan",
    planning_time: Number(document.getElementById("r8PlanningTime").value) || 10,
    out_path: (document.getElementById("r8OutPath") && document.getElementById("r8OutPath").value) || "/tmp/ec616_r5_moveit.json",
    compare_out: (document.getElementById("r8CompareOut") && document.getElementById("r8CompareOut").value) || "/tmp/ec616_r8_compare.json",
    planner_base: (document.getElementById("r8PlannerBase") && document.getElementById("r8PlannerBase").value) || "http://127.0.0.1:7050",
    planner_id: (document.getElementById("r8PlannerId") && document.getElementById("r8PlannerId").value) || "RRTConnectkConfigDefault",
    use_rviz: !!(document.getElementById("r8UseRviz") && document.getElementById("r8UseRviz").checked),
    force_relaunch: !!(document.getElementById("r8ForceRelaunch") && document.getElementById("r8ForceRelaunch").checked),
    sync_scene: true,
  };
  if (ws) body.workspace = ws;
  // Keep MoveIt plan/compare/sync aligned with GUI joint start/goal + live canvas obstacles
  try {
    const start = parseVec(document.getElementById("start").value);
    const goal = parseVec(document.getElementById("goal").value);
    if (start && start.length) body.start = start;
    if (goal && goal.length) body.goal = goal;
  } catch (_) {}
  try {
    if (window.ArmViz && ArmViz.getObstacles) {
      body.obstacles = ArmViz.getObstacles().map(function (o) {
        return {
          id: o.id,
          type: o.type || "aabb",
          xyz: o.xyz || [0, 0, 0],
          rpy: o.rpy || [0, 0, 0],
          size: o.size,
          radius: o.radius,
          enabled: o.enabled !== false,
        };
      });
    }
  } catch (_) {}
  return body;
}

function setR8Log(text, kind) {
  const el = document.getElementById("r8Log");
  if (!el) return;
  el.textContent = text || "";
  el.classList.remove("is-ok", "is-err", "muted");
  if (kind === "ok") el.classList.add("is-ok");
  else if (kind === "err") el.classList.add("is-err");
  else el.classList.add("muted");
}

function setR8GateBanner(st) {
  const el = document.getElementById("r8GateBanner");
  if (!el) return;
  if (!st) {
    el.hidden = false;
    el.className = "r8-gate-banner warn";
    el.textContent = "无法查询 R8 状态 — 确认 Planner 已启动，然后点「刷新状态 / 命令」。";
    return;
  }
  const wsOk = !!st.workspace_ok;
  const svc = !!st.move_group_services;
  if (svc) {
    el.hidden = true;
    el.textContent = "";
    return;
  }
  el.hidden = false;
  el.className = "r8-gate-banner warn";
  if (!wsOk) {
    el.textContent =
      "未找到 ec616_moveit_ws（可在「工作空间」填写路径）。无工作空间时仅可「查询 / 查看命令」；启动与规划已禁用。";
  } else {
    const bits = [];
    if (st.launch_managed) bits.push("launch 托管中");
    if (st.rviz_running) bits.push("RViz 在跑");
    if (st.move_group_running) bits.push("move_group 进程在");
    el.textContent =
      "工作空间可用，但 move_group 服务未就绪。请先「启动」（可勾选打开 rviz）。" +
      (bits.length ? " 当前：" + bits.join(" · ") : "");
  }
}

function applyR8ActionGates(st) {
  const wsOk = !!(st && st.workspace_ok);
  const svc = !!(st && st.move_group_services);
  const needWs = ["launch", "sync", "plan", "compare", "pull_path"];
  const needSvc = ["sync", "plan", "compare", "pull_path"];
  document.querySelectorAll("[data-r8-run]").forEach(function (btn) {
    const act = btn.getAttribute("data-r8-run") || "";
    let disable = false;
    let why = "";
    if (act === "status" || act === "stop") {
      disable = false;
    } else if (needWs.indexOf(act) >= 0 && !wsOk) {
      disable = true;
      why = "需要可用的 ec616_moveit_ws";
    } else if (needSvc.indexOf(act) >= 0 && !svc) {
      disable = true;
      why = "请先「启动」move_group / RViz";
    }
    btn.disabled = disable;
    if (disable) btn.title = why;
    else btn.removeAttribute("title");
  });
  const btnPull = document.getElementById("btnR8PullPath");
  if (btnPull) {
    const dis = !wsOk || !svc;
    btnPull.disabled = dis;
    btnPull.title = dis
      ? (!wsOk ? "需要可用工作空间" : "请先启动并在 RViz 中 Plan")
      : "读取 RViz /display_planned_path 锁存并画到 MoveIt 图层（与下方「拉取」相同）";
  }
}

function setR8StatusPill(st) {
  const pill = document.getElementById("r8StatusPill");
  if (!pill) return;
  const wsOk = !!(st && st.workspace_ok);
  const svc = !!(st && st.move_group_services);
  pill.classList.remove("ok", "warn");
  if (svc) {
    pill.classList.add("ok");
    const extra = [];
    if (st.rviz_running) extra.push("RViz");
    if (st.launch_managed) extra.push("托管");
    pill.textContent = "move_group 就绪" + (extra.length ? " · " + extra.join("+") : "");
  } else if (wsOk) {
    pill.classList.add("warn");
    pill.textContent = st && st.move_group_running
      ? "进程在 · 服务未就绪"
      : "工作空间 OK · 未启动";
  } else {
    pill.classList.add("warn");
    pill.textContent = st ? "工作空间缺失" : "R8 不可用";
  }
  if (st && st.workspace) {
    const wsInput = document.getElementById("r8Workspace");
    if (wsInput && !wsInput.value) wsInput.placeholder = st.workspace;
  }
  setR8GateBanner(st);
  applyR8ActionGates(st);
}

async function refreshR8Status() {
  try {
    const st = await api("/api/r8/status");
    setR8StatusPill(st);
    return st;
  } catch (e) {
    setR8StatusPill(null);
    setR8Log("状态查询失败: " + (e.message || String(e)), "err");
    return null;
  }
}

async function previewR8Command(action) {
  const body = collectR8Body(action);
  const data = await api("/api/r8/preview", {
    method: "POST",
    body: JSON.stringify(body),
  });
  setR8CommandText(action, data.command || "");
  return data;
}

async function previewAllR8Commands() {
  const jobs = R8_ACTIONS.map(function (a) {
    return previewR8Command(a).catch(function (e) {
      setR8CommandText(a, "# preview failed: " + (e.message || String(e)));
    });
  });
  await Promise.all(jobs);
}

function clearR8VizOverlay() {
  if (window.ArmViz && ArmViz.clearMoveitPath) ArmViz.clearMoveitPath();
  if (window.ArmViz && ArmViz.clearOptimizeCompare) ArmViz.clearOptimizeCompare();
  syncVizRouteControls();
  const hint = document.getElementById("r8VizHint");
  if (hint) {
    hint.textContent =
      "图层：本地路径/本地轨迹/MoveIt 可单独开关。先在 RViz Plan，再点「同步 RViz 结果」。";
  }
}

async function showMoveitPathOnCanvas(path, meta) {
  meta = meta || {};
  if (!path || path.length < 2) return { shown: false, reason: "empty_path" };
  await ensureEc616ForR8Viz();
  const fk = await pathFkForR8(path);
  const ee = fk.ee || [];
  if (window.ArmViz && ArmViz.setMoveitPath) {
    ArmViz.setMoveitPath(ee, { color: meta.color != null ? meta.color : 0xc084fc });
  }
  const moveitCb = document.getElementById("showMoveitLayer");
  if (moveitCb) moveitCb.checked = true;
  syncVizRouteControls();
  const vizTab = document.querySelector('.tab[data-tab="viz"]');
  if (vizTab) vizTab.click();
  const hint = document.getElementById("r8VizHint");
  if (hint) {
    hint.textContent =
      "MoveIt 图层已更新 · " +
      ((ee && ee.length) || 0) +
      " 路点 EE（来源 " +
      (meta.source || "moveit") +
      "）";
  }
  return { shown: true, n: (ee && ee.length) || 0 };
}

async function ensureEc616ForR8Viz() {
  const name = (lastModel && lastModel.name) || "";
  if (String(name).toLowerCase().indexOf("ec616") >= 0) return;
  try {
    await api("/api/runtime/load-ec616", { method: "POST", body: "{}" });
    await loadProfileById("elite_ec616", { silent: true });
  } catch (_) {
    /* keep current model; path_fk will error if DOF mismatch */
  }
}

async function pathFkForR8(path) {
  return api("/api/model/path_fk", {
    method: "POST",
    body: JSON.stringify({ path: path }),
  });
}

async function showR8VizOnCanvas(viz) {
  if (!viz || !viz.ok) return { shown: false, reason: "no_viz" };
  const want = document.getElementById("r8ShowViz");
  if (want && !want.checked) return { shown: false, reason: "disabled" };
  await ensureEc616ForR8Viz();

  const layersIn = Array.isArray(viz.layers)
    ? viz.layers
    : viz.path && viz.path.length
      ? [
          {
            id: "r8_moveit",
            label: viz.label || "R8 MoveIt",
            path: viz.path,
            color: viz.color != null ? viz.color : 0xc084fc,
            style: "solid",
            layer: viz.layer || "moveit",
          },
        ]
      : [];
  if (!layersIn.length) return { shown: false, reason: "empty_path" };

  // Overlay only — never call showWorkspace here. Rewriting path_frames made
  //「本地路径」变成 MoveIt 线，对照效果消失。
  const drawList = [];
  let moveitEe = null;
  let moveitColor = 0xc084fc;
  let activateId = viz.activate || null;
  for (let i = 0; i < layersIn.length; i++) {
    const L = layersIn[i];
    if (!L || !L.path || L.path.length < 2) continue;
    const fk = await pathFkForR8(L.path);
    const id = L.id || "r8_" + i;
    const isMoveit =
      L.layer === "moveit" ||
      id === "r8_moveit" ||
      String(L.label || "").toLowerCase().indexOf("moveit") >= 0;
    if (isMoveit) {
      moveitEe = fk.ee || [];
      moveitColor = L.color != null ? L.color : 0xc084fc;
      if (!activateId) activateId = id;
      continue;
    }
    // Skip r8_arm when it came from plan/last — local path layer already shows it.
    if (id === "r8_arm" && (L.source === "plan/last" || viz.arm_from_last)) {
      continue;
    }
    drawList.push({
      id: id,
      color: L.color != null ? L.color : 0x3dd6c6,
      ee: fk.ee || [],
      visible: true,
      style: L.style || "dashed",
      dashSize: 0.045,
      gapSize: 0.02,
      showMarkers: true,
    });
    if (!activateId) activateId = id;
  }
  if (!drawList.length && !moveitEe) return { shown: false, reason: "fk_failed" };

  if (moveitEe && window.ArmViz && ArmViz.setMoveitPath) {
    ArmViz.setMoveitPath(moveitEe, { color: moveitColor });
    const moveitCb = document.getElementById("showMoveitLayer");
    if (moveitCb) moveitCb.checked = true;
  }
  if (drawList.length && window.ArmViz && ArmViz.setOptimizeCompare) {
    const pathCb = document.getElementById("showPathLine");
    ArmViz.setOptimizeCompare(
      drawList.map(function (d) {
        if (d.id === "r8_arm" && d.visible == null) {
          return Object.assign({}, d, { visible: !pathCb || pathCb.checked });
        }
        return d;
      }),
      { hideMainPath: false }
    );
  }
  syncVizRouteControls();
  const vizTab = document.querySelector('.tab[data-tab="viz"]');
  if (vizTab) vizTab.click();
  const hint = document.getElementById("r8VizHint");
  if (hint) {
    const bits = [];
    if (moveitEe) bits.push("MoveIt图层 " + moveitEe.length);
    drawList.forEach(function (d) {
      bits.push(d.id + " " + ((d.ee && d.ee.length) || 0));
    });
    bits.push("本地路径保留");
    hint.textContent = "已叠画：" + bits.join(" · ");
  }
  return {
    shown: true,
    layers: drawList.length + (moveitEe ? 1 : 0),
    activate: activateId,
  };
}

async function runR8Action(action) {
  const act = action || "plan";
  // Flush canvas obstacles into /api/scene before sync/plan so server + request agree.
  if (act === "sync" || act === "plan" || act === "compare" || act === "launch") {
    try {
      if (typeof persistObstaclesFromViz === "function") {
        await persistObstaclesFromViz();
      }
    } catch (_) {}
  }
  const body = collectR8Body(act);
  setTaskProgress(true, "R8 执行中 · " + act + "…");
  setR8Log("执行中: " + act + " …", "muted");
  try {
    await previewR8Command(act);
    const data = await api("/api/r8/run", {
      method: "POST",
      body: JSON.stringify(body),
    });
    if (data.command) setR8CommandText(act, data.command);
    const lines = [
      "action=" + data.action + "  ok=" + data.ok + "  rc=" + data.returncode +
        "  elapsed=" + (data.elapsed_s != null ? Number(data.elapsed_s).toFixed(2) + "s" : "—"),
      "— command —",
      data.command || "",
      "— stdout —",
      data.stdout || "(empty)",
    ];
    if (data.stderr) {
      lines.push("— stderr —", data.stderr);
    }
    if (data.viz) {
      lines.push("— viz —", JSON.stringify({
        source: data.viz.source,
        ok: data.viz.ok,
        n: data.viz.n_waypoints,
        layers: (data.viz.layers || []).map(function (L) {
          return { id: L.id, n: (L.path && L.path.length) || 0 };
        }),
      }, null, 2));
    }
    if (data.detail && data.detail.auto_sync) {
      lines.push(
        "— auto_sync —",
        JSON.stringify(data.detail.auto_sync, null, 2)
      );
    }
    setR8Log(lines.join("\n"), data.ok ? "ok" : "err");
    setStatus(data.ok ? "R8 " + act + " 完成" : "R8 " + act + " 失败", data.ok ? "ok" : "err");
    if (data.ok && act === "sync") {
      notify("已同步起点/终点/场景到 MoveIt · RViz", "ok", 2600);
    }
    if (data.ok && act === "launch" && data.detail && data.detail.auto_sync) {
      notify(
        data.detail.auto_sync.ok
          ? "RViz 已启动，并完成与前端同步"
          : "RViz 已启动，但自动同步失败 — 请点「同步到 RViz」",
        data.detail.auto_sync.ok ? "ok" : "warn",
        3200
      );
    }
    await refreshR8Status();
    if (data.ok && data.viz && (act === "plan" || act === "compare" || act === "pull_path")) {
      try {
        const painted = await showR8VizOnCanvas(data.viz);
        if (painted && painted.shown) {
          try {
            const stAcc = loadAcceptState();
            stAcc.r8 = true;
            saveAcceptState(stAcc);
          } catch (_) {}
          notify(
            act === "pull_path" ? "RViz 规划结果已画到 MoveIt 图层" : "R8 路径已叠到三维画布",
            "ok",
            2800
          );
        } else if (act === "pull_path") {
          notify("未拿到路径 — 请先在 RViz 点 Plan", "warn", 3200);
        }
      } catch (ve) {
        setR8Log(
          (document.getElementById("r8Log") && document.getElementById("r8Log").textContent || "") +
            "\n— viz error —\n" +
            (ve.message || String(ve)),
          "err"
        );
      }
    }
  } catch (e) {
    setR8Log("执行失败: " + (e.message || String(e)), "err");
    setStatus(e.message || String(e), "err");
  } finally {
    setTaskProgress(false);
  }
}


/* ---- R8 MotionPlanning settings modal (RViz-like) ---- */
const R8_MP_JOINT_NAMES = ["Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6"];

function setR8MpLog(text, kind) {
  const el = document.getElementById("r8MpLog");
  if (!el) return;
  el.textContent = text || "";
  el.classList.remove("is-ok", "is-err", "muted");
  if (kind === "ok") el.classList.add("is-ok");
  else if (kind === "err") el.classList.add("is-err");
  else el.classList.add("muted");
}


function r8MpJointLimits(i) {
  const lim = [
    [-6.28318530718, 6.28318530718],
    [-6.28318530718, 6.28318530718],
    [-2.722713633111, 2.722713633111],
    [-6.28318530718, 6.28318530718],
    [-6.28318530718, 6.28318530718],
    [-6.28318530718, 6.28318530718],
  ];
  return lim[i] || [-3.14, 3.14];
}

function ensureR8MpJointInputs() {
  ["r8MpStartJoints", "r8MpGoalJoints"].forEach(function (hostId) {
    const host = document.getElementById(hostId);
    if (!host) return;
    if (host.dataset.ready === "1") return;
    host.innerHTML = "";
    const prefix = hostId === "r8MpStartJoints" ? "r8MpStart" : "r8MpGoal";
    R8_MP_JOINT_NAMES.forEach(function (name, i) {
      const lim = r8MpJointLimits(i);
      const row = document.createElement("div");
      row.className = "r8-mp-joint-row";
      const lab = document.createElement("span");
      lab.className = "jname";
      lab.textContent = "J" + (i + 1);
      lab.title = name;
      const range = document.createElement("input");
      range.type = "range";
      range.id = prefix + "R" + i;
      range.min = String(lim[0]);
      range.max = String(lim[1]);
      range.step = "0.001";
      range.value = "0";
      const num = document.createElement("input");
      num.type = "number";
      num.id = prefix + i;
      num.className = "mono";
      num.step = "any";
      num.min = String(lim[0]);
      num.max = String(lim[1]);
      num.value = "0";
      function syncFromRange() {
        num.value = String(Number(range.value));
      }
      function syncFromNum() {
        let v = Number(num.value);
        if (!Number.isFinite(v)) v = 0;
        v = Math.max(lim[0], Math.min(lim[1], v));
        num.value = String(v);
        range.value = String(v);
      }
      range.addEventListener("input", syncFromRange);
      num.addEventListener("change", syncFromNum);
      row.appendChild(lab);
      row.appendChild(range);
      row.appendChild(num);
      host.appendChild(row);
    });
    host.dataset.ready = "1";
  });
}

function readR8MpJoints(prefix) {
  const out = [];
  for (let i = 0; i < 6; i++) {
    const el = document.getElementById(prefix + i);
    const v = el ? Number(el.value) : NaN;
    if (!Number.isFinite(v)) throw new Error(prefix + " " + R8_MP_JOINT_NAMES[i] + " 无效");
    out.push(v);
  }
  return out;
}

function writeR8MpJoints(prefix, arr) {
  const vals = Array.isArray(arr) ? arr : [];
  for (let i = 0; i < 6; i++) {
    const lim = r8MpJointLimits(i);
    let v = vals[i] != null && Number.isFinite(Number(vals[i])) ? Number(vals[i]) : 0;
    v = Math.max(lim[0], Math.min(lim[1], v));
    const num = document.getElementById(prefix + i);
    const range = document.getElementById(prefix + "R" + i);
    if (num) num.value = String(v);
    if (range) range.value = String(v);
  }
}

function randomizeR8MpJoints(prefix) {
  const vals = [];
  for (let i = 0; i < 6; i++) {
    const lim = r8MpJointLimits(i);
    vals.push(lim[0] + Math.random() * (lim[1] - lim[0]));
  }
  writeR8MpJoints(prefix, vals);
}

function importR8MpFromMain(which) {
  try {
    if (which === "start" || which === "both") {
      writeR8MpJoints("r8MpStart", parseVec(document.getElementById("start").value));
    }
    if (which === "goal" || which === "both") {
      writeR8MpJoints("r8MpGoal", parseVec(document.getElementById("goal").value));
    }
  } catch (e) {
    notify("导入失败: " + (e.message || String(e)), "warn", 2200);
  }
}

function exportR8MpToMain(which) {
  try {
    if (which === "start" || which === "both") {
      const startEl = document.getElementById("start");
      if (startEl) startEl.value = readR8MpJoints("r8MpStart").join(", ");
    }
    if (which === "goal" || which === "both") {
      const goalEl = document.getElementById("goal");
      if (goalEl) goalEl.value = readR8MpJoints("r8MpGoal").join(", ");
    }
    if (typeof validatePlanInputs === "function") validatePlanInputs();
  } catch (e) {
    notify("写回失败: " + (e.message || String(e)), "warn", 2200);
  }
}

function setR8MpTab(name) {
  const tab = name || "query";
  document.querySelectorAll("[data-r8-mp-tab]").forEach(function (btn) {
    const on = btn.getAttribute("data-r8-mp-tab") === tab;
    btn.classList.toggle("is-active", on);
    btn.setAttribute("aria-selected", on ? "true" : "false");
  });
  document.querySelectorAll("[data-r8-mp-pane]").forEach(function (pane) {
    const on = pane.getAttribute("data-r8-mp-pane") === tab;
    pane.classList.toggle("is-active", on);
    pane.hidden = !on;
  });
}

function syncR8MpMetaFromPanel() {
  const map = [
    ["r8MpPlanningTime", "r8PlanningTime"],
    ["r8MpPlannerId", "r8PlannerId"],
    ["r8MpWorkspace", "r8Workspace"],
    ["r8MpOutPath", "r8OutPath"],
    ["r8MpCompareOut", "r8CompareOut"],
    ["r8MpPlannerBase", "r8PlannerBase"],
    ["r8MpUseRviz", "r8UseRviz"],
    ["r8MpShowViz", "r8ShowViz"],
    ["r8MpForceRelaunch", "r8ForceRelaunch"],
  ];
  map.forEach(function (pair) {
    const a = document.getElementById(pair[0]);
    const b = document.getElementById(pair[1]);
    if (!a || !b) return;
    if (a.type === "checkbox") a.checked = !!b.checked;
    else if (a.tagName === "SELECT") {
      a.value = b.value;
      if (a.value !== b.value) {
        // keep modal default if panel value unknown
      }
    } else a.value = b.value;
  });
  const obsN =
    window.ArmViz && ArmViz.getObstacles
      ? ArmViz.getObstacles().filter(function (o) {
          return o && o.enabled !== false;
        }).length
      : 0;
  const hint = document.getElementById("r8MpSceneHint");
  if (hint) hint.textContent = "场景障碍（启用）: " + obsN;
}

function applyR8MpMetaToPanel() {
  const pairs = [
    ["r8MpPlanningTime", "r8PlanningTime"],
    ["r8MpPlannerId", "r8PlannerId"],
    ["r8MpWorkspace", "r8Workspace"],
    ["r8MpOutPath", "r8OutPath"],
    ["r8MpCompareOut", "r8CompareOut"],
    ["r8MpPlannerBase", "r8PlannerBase"],
    ["r8MpUseRviz", "r8UseRviz"],
    ["r8MpShowViz", "r8ShowViz"],
    ["r8MpForceRelaunch", "r8ForceRelaunch"],
  ];
  pairs.forEach(function (pair) {
    const a = document.getElementById(pair[0]);
    const b = document.getElementById(pair[1]);
    if (!a || !b) return;
    if (a.type === "checkbox") b.checked = !!a.checked;
    else b.value = a.value;
  });
}

function numEl(id, fallback) {
  const el = document.getElementById(id);
  const v = el ? Number(el.value) : NaN;
  return Number.isFinite(v) ? v : fallback;
}

function collectR8BodyFromMp(action) {
  ensureR8MpJointInputs();
  applyR8MpMetaToPanel();
  // Keep main start/goal aligned with what we actually send (modal already imported on open).
  try {
    exportR8MpToMain("both");
  } catch (_) {}
  const body = collectR8Body(action);
  const pt = document.getElementById("r8MpPlanningTime");
  const pid = document.getElementById("r8MpPlannerId");
  const ws = document.getElementById("r8MpWorkspace");
  const useRviz = document.getElementById("r8MpUseRviz");
  const syncScene = document.getElementById("r8MpSyncScene");
  const skipScene = document.getElementById("r8MpSkipScene");
  const outPath = document.getElementById("r8MpOutPath");
  const cmpOut = document.getElementById("r8MpCompareOut");
  const base = document.getElementById("r8MpPlannerBase");
  const force = document.getElementById("r8MpForceRelaunch");
  const timeout = document.getElementById("r8MpTimeout");
  if (pt) body.planning_time = Number(pt.value) || 10;
  if (pid) body.planner_id = pid.value || body.planner_id;
  if (ws && ws.value.trim()) body.workspace = ws.value.trim();
  if (useRviz) body.use_rviz = !!useRviz.checked;
  if (force) body.force_relaunch = !!force.checked;
  if (outPath && outPath.value.trim()) body.out_path = outPath.value.trim();
  if (cmpOut && cmpOut.value.trim()) body.compare_out = cmpOut.value.trim();
  if (base && base.value.trim()) body.planner_base = base.value.trim();
  if (timeout && Number(timeout.value) > 0) body.timeout_s = Number(timeout.value);
  body.sync_scene = (!syncScene || !!syncScene.checked) && !(skipScene && skipScene.checked);
  if (!body.sync_scene || (skipScene && skipScene.checked)) {
    delete body.obstacles;
  }
  body.start = readR8MpJoints("r8MpStart");
  body.goal = readR8MpJoints("r8MpGoal");
  const latch = document.getElementById("r8MpLatch");
  if (latch && latch.value.trim()) body.latched_path = latch.value.trim();
  body.motion_plan = {
    group_name: (document.getElementById("r8MpGroup") && document.getElementById("r8MpGroup").value) || "arm",
    pipeline: (document.getElementById("r8MpPipeline") && document.getElementById("r8MpPipeline").value) || "ompl",
    planner_id: body.planner_id,
    num_planning_attempts: Math.max(1, Math.round(numEl("r8MpAttempts", 4))),
    allowed_planning_time: body.planning_time,
    max_velocity_scaling_factor: Math.min(1, Math.max(0.01, numEl("r8MpVelScale", 1))),
    max_acceleration_scaling_factor: Math.min(1, Math.max(0.01, numEl("r8MpAccScale", 1))),
    goal_joint_tolerance: Math.max(1e-4, numEl("r8MpGoalTol", 0.01)),
    longest_valid_segment_fraction: Math.max(1e-4, numEl("r8MpLongestSeg", 0.005)),
    tip_link: (document.getElementById("r8MpTipLink") && document.getElementById("r8MpTipLink").value) || "Link6",
    goal_type: (document.getElementById("r8MpGoalType") && document.getElementById("r8MpGoalType").value) || "joint",
    approximate_ik: !!(document.getElementById("r8MpApproxIk") && document.getElementById("r8MpApproxIk").checked),
    allow_replanning: !!(document.getElementById("r8MpReplan") && document.getElementById("r8MpReplan").checked),
    skip_scene: !!(skipScene && skipScene.checked),
    workspace_parameters: {
      min_corner: {
        x: numEl("r8MpWsMinX", -1.5),
        y: numEl("r8MpWsMinY", -1.5),
        z: numEl("r8MpWsMinZ", -0.2),
      },
      max_corner: {
        x: numEl("r8MpWsMaxX", 1.5),
        y: numEl("r8MpWsMaxY", 1.5),
        z: numEl("r8MpWsMaxZ", 1.8),
      },
    },
  };
  return body;
}

function openR8MpModal() {
  ensureR8MpJointInputs();
  syncR8MpMetaFromPanel();
  importR8MpFromMain("both");
  setR8MpTab("query");
  setR8MpLog("已载入主栏起终点与参数。Query → Planning → 无头规划，或同步到 RViz。", "muted");
  const m = document.getElementById("r8MpModal");
  if (m) {
    m.hidden = false;
    if (typeof trapFocus === "function") trapFocus(m);
  }
  refreshR8Status().catch(function () {});
}

function closeR8MpModal() {
  const m = document.getElementById("r8MpModal");
  if (m) {
    m.hidden = true;
    m.onkeydown = null;
  }
  _focusTrap = null;
}

async function runR8FromMp(action, label) {
  const act = action || "plan";
  const showViz = document.getElementById("r8MpShowViz");
  // Align panel checkbox used by runR8Action paint path
  const panelShow = document.getElementById("r8ShowViz");
  if (panelShow && showViz) panelShow.checked = !!showViz.checked;
  let body;
  try {
    body = collectR8BodyFromMp(act);
  } catch (e) {
    setR8MpLog(String(e.message || e), "err");
    notify(String(e.message || e), "warn", 2400);
    return;
  }
  // Strip UI-only payload before API
  delete body._mp;
  setTaskProgress(true, (label || ("R8 " + act)) + "…");
  setR8MpLog("执行中: " + act + " …", "muted");
  setR8Log("执行中: " + act + " …", "muted");
  try {
    if (act === "sync" || act === "plan" || act === "launch" || act === "compare") {
      try {
        if (typeof persistObstaclesFromViz === "function") await persistObstaclesFromViz();
      } catch (_) {}
      // refresh obstacles after persist
      body = collectR8BodyFromMp(act);
      delete body._mp;
    }
    // Path B convenience: sync while move_group down → launch first (honor use_rviz)
    if (act === "sync") {
      try {
        const st = await api("/api/r8/status");
        if (st && st.workspace_ok && !st.move_group_services) {
          setR8MpLog("move_group 未就绪，先启动再同步…", "muted");
          const launchBody = Object.assign({}, body, { action: "launch" });
          const launched = await api("/api/r8/run", {
            method: "POST",
            body: JSON.stringify(launchBody),
          });
          if (!launched.ok) {
            setR8MpLog("启动失败，无法同步到 RViz:\n" + (launched.stderr || launched.stdout || ""), "err");
            setStatus("R8 launch 失败", "err");
            await refreshR8Status();
            return;
          }
        }
      } catch (_) {}
    }
    if (act !== "status" && act !== "stop" && act !== "pull_path") {
      try { await previewR8Command(act); } catch (_) {}
    }
    const data = await api("/api/r8/run", {
      method: "POST",
      body: JSON.stringify(body),
    });
    if (data.command) setR8CommandText(act, data.command);
    const lines = [
      "action=" + data.action + "  ok=" + data.ok + "  rc=" + data.returncode +
        "  elapsed=" + (data.elapsed_s != null ? Number(data.elapsed_s).toFixed(2) + "s" : "—"),
    ];
    if (data.stdout) lines.push("— stdout —", String(data.stdout).slice(0, 4000));
    if (data.stderr) lines.push("— stderr —", String(data.stderr).slice(0, 1500));
    if (data.viz) {
      lines.push(
        "— viz —",
        JSON.stringify(
          {
            source: data.viz.source,
            ok: data.viz.ok,
            n: data.viz.n_waypoints,
          },
          null,
          2
        )
      );
    }
    const kind = data.ok ? "ok" : "err";
    setR8MpLog(lines.join("\n"), kind);
    setR8Log(lines.join("\n"), kind);
    setStatus(data.ok ? "R8 " + act + " 完成" : "R8 " + act + " 失败", kind === "ok" ? "ok" : "err");
    if (data.ok && act === "sync") {
      notify("已同步 Query/场景到 MoveIt·RViz — 可在 RViz 点 Plan", "ok", 3200);
    }
    if (data.ok && act === "launch") {
      notify(body.use_rviz ? "已启动（含 RViz）" : "已启动无头 move_group", "ok", 2600);
    }
    await refreshR8Status();
    const paint = !showViz || showViz.checked;
    if (data.ok && paint && data.viz && (act === "plan" || act === "compare" || act === "pull_path")) {
      try {
        const painted = await showR8VizOnCanvas(data.viz);
        if (painted && painted.shown) {
          try {
            const stAcc = loadAcceptState();
            stAcc.r8 = true;
            saveAcceptState(stAcc);
          } catch (_) {}
          notify(
            act === "pull_path" ? "RViz 结果已同步回画布" : "无头规划路径已叠画",
            "ok",
            2800
          );
        } else if (act === "pull_path") {
          notify("未拿到路径 — 请先在 RViz MotionPlanning 点 Plan", "warn", 3400);
        }
      } catch (ve) {
        notify("叠画失败: " + (ve.message || String(ve)), "warn", 2800);
      }
    }
  } catch (e) {
    setR8MpLog("失败: " + (e.message || String(e)), "err");
    setR8Log("执行失败: " + (e.message || String(e)), "err");
    setStatus(e.message || String(e), "err");
  } finally {
    setTaskProgress(false);
  }
}

function wireR8Panel() {
  if (!document.getElementById("r8Panel")) return;
  const ids = [
    "r8PlanningTime",
    "r8PlannerId",
    "r8OutPath",
    "r8CompareOut",
    "r8PlannerBase",
    "r8Workspace",
    "r8UseRviz",
    "r8ForceRelaunch",
    "start",
    "goal",
  ];
  ids.forEach(function (id) {
    const el = document.getElementById(id);
    if (!el) return;
    el.addEventListener("change", function () {
      previewAllR8Commands().catch(function () {});
    });
    el.addEventListener("input", function () {
      previewAllR8Commands().catch(function () {});
    });
  });
  document.querySelectorAll("[data-r8-run]").forEach(function (btn) {
    btn.addEventListener("click", function () {
      const act = btn.getAttribute("data-r8-run");
      if (!act) return;
      runR8Action(act).catch(function () {});
    });
  });
  document.querySelectorAll("[data-r8-cmd]").forEach(function (btn) {
    btn.addEventListener("click", function () {
      const act = btn.getAttribute("data-r8-cmd");
      if (!act) return;
      openR8CmdModal(act);
    });
  });
  document.querySelectorAll("[data-r8-cmd-close]").forEach(function (el) {
    el.addEventListener("click", closeR8CmdModal);
  });
  const btnCopy = document.getElementById("r8CmdCopy");
  if (btnCopy) btnCopy.addEventListener("click", function () {
    copyR8CmdModal().catch(function () {});
  });
  const btnRunModal = document.getElementById("r8CmdRunFromModal");
  if (btnRunModal) {
    btnRunModal.addEventListener("click", function () {
      const act = r8CmdModalAction;
      if (!act) return;
      closeR8CmdModal();
      runR8Action(act).catch(function () {});
    });
  }
  const btnRef = document.getElementById("btnR8Refresh");
  if (btnRef) btnRef.addEventListener("click", function () {
    refreshR8Status()
      .then(function () { return previewAllR8Commands(); })
      .catch(function () {});
  });
  const btnPull = document.getElementById("btnR8PullPath");
  if (btnPull) {
    btnPull.addEventListener("click", function () {
      runR8Action("pull_path").catch(function () {});
    });
  }
  const btnOpenMp = document.getElementById("btnR8OpenMp");
  if (btnOpenMp) {
    btnOpenMp.addEventListener("click", function () {
      openR8MpModal();
    });
  }
  document.querySelectorAll("[data-r8-mp-close]").forEach(function (el) {
    el.addEventListener("click", closeR8MpModal);
  });
  document.querySelectorAll("[data-r8-mp-tab]").forEach(function (btn) {
    btn.addEventListener("click", function () {
      setR8MpTab(btn.getAttribute("data-r8-mp-tab"));
    });
  });
  const btnImpS = document.getElementById("btnR8MpImportStart");
  if (btnImpS) btnImpS.addEventListener("click", function () { importR8MpFromMain("start"); });
  const btnImpG = document.getElementById("btnR8MpImportGoal");
  if (btnImpG) btnImpG.addEventListener("click", function () { importR8MpFromMain("goal"); });
  const btnExpS = document.getElementById("btnR8MpExportStart");
  if (btnExpS) btnExpS.addEventListener("click", function () { exportR8MpToMain("start"); });
  const btnExpG = document.getElementById("btnR8MpExportGoal");
  if (btnExpG) btnExpG.addEventListener("click", function () { exportR8MpToMain("goal"); });
  const btnRandS = document.getElementById("btnR8MpRandStart");
  if (btnRandS) btnRandS.addEventListener("click", function () { randomizeR8MpJoints("r8MpStart"); });
  const btnRandG = document.getElementById("btnR8MpRandGoal");
  if (btnRandG) btnRandG.addEventListener("click", function () { randomizeR8MpJoints("r8MpGoal"); });
  const btnSwap = document.getElementById("btnR8MpSwapSG");
  if (btnSwap) btnSwap.addEventListener("click", function () {
    try {
      const s = readR8MpJoints("r8MpStart");
      const g = readR8MpJoints("r8MpGoal");
      writeR8MpJoints("r8MpStart", g);
      writeR8MpJoints("r8MpGoal", s);
    } catch (e) { notify(String(e.message || e), "warn", 2000); }
  });
  const btnStoG = document.getElementById("btnR8MpCopyStoG");
  if (btnStoG) btnStoG.addEventListener("click", function () {
    try { writeR8MpJoints("r8MpGoal", readR8MpJoints("r8MpStart")); } catch (e) { notify(String(e.message || e), "warn", 2000); }
  });
  const btnGtoS = document.getElementById("btnR8MpCopyGtoS");
  if (btnGtoS) btnGtoS.addEventListener("click", function () {
    try { writeR8MpJoints("r8MpStart", readR8MpJoints("r8MpGoal")); } catch (e) { notify(String(e.message || e), "warn", 2000); }
  });
  const btnMpPlan = document.getElementById("btnR8MpPlan");
  if (btnMpPlan) btnMpPlan.addEventListener("click", function () {
    runR8FromMp("plan", "无头规划").catch(function () {});
  });
  const btnMpSync = document.getElementById("btnR8MpSync");
  if (btnMpSync) btnMpSync.addEventListener("click", function () {
    runR8FromMp("sync", "同步到 RViz").catch(function () {});
  });
  const btnMpPull = document.getElementById("btnR8MpPull");
  if (btnMpPull) btnMpPull.addEventListener("click", function () {
    runR8FromMp("pull_path", "同步 RViz 结果").catch(function () {});
  });
  const btnMpLaunch = document.getElementById("btnR8MpLaunch");
  if (btnMpLaunch) btnMpLaunch.addEventListener("click", function () {
    runR8FromMp("launch", "启动 move_group").catch(function () {});
  });
  const btnMpStatus = document.getElementById("btnR8MpStatus");
  if (btnMpStatus) btnMpStatus.addEventListener("click", function () {
    runR8FromMp("status", "查询状态").catch(function () {});
  });
  const btnClear = document.getElementById("btnR8ClearViz");
  if (btnClear) btnClear.addEventListener("click", function () {
    clearR8VizOverlay();
    notify("已清除 MoveIt 图层", "info", 1600);
  });
}

(async function boot() {
  ArmViz.init(document.getElementById("vizHost"), document.getElementById("vizHint"));
  ArmViz.onObstaclesChange(async function () {
    renderObstacleList(ArmViz.getObstacles());
    await persistObstaclesFromViz();
  });
  ArmViz.onObstaclePick(function (id) {
    openObstacleEditor(id);
  });
  document.getElementById("obsEditType").addEventListener("change", syncObsEditTypeFields);
  document.getElementById("obsEditConfirm").addEventListener("click", confirmObstacleEditor);
  document.getElementById("obsEditDelete").addEventListener("click", function () {
    const id = document.getElementById("obsEditOrigId").value;
    if (!id) return;
    if (!confirm("删除障碍物「" + id + "」并保存？")) return;
    closeObstacleEditor();
    ArmViz.removeObstacle(id);
    document.getElementById("status").textContent = "已删除 " + id + " 并写回场景";
  });
  document.querySelectorAll("[data-obs-close]").forEach(function (el) {
    el.addEventListener("click", closeObstacleEditor);
  });
  document.addEventListener("keydown", function (ev) {
    const helpOpen = document.getElementById("helpModal") && !document.getElementById("helpModal").hidden;
    const obsOpen = document.getElementById("obsModal") && !document.getElementById("obsModal").hidden;
    const coachOpen = document.getElementById("coachModal") && !document.getElementById("coachModal").hidden;
    const acceptOpen = document.getElementById("acceptModal") && !document.getElementById("acceptModal").hidden;
    const r8MpOpen = document.getElementById("r8MpModal") && !document.getElementById("r8MpModal").hidden;
    const r8CmdOpen = document.getElementById("r8CmdModal") && !document.getElementById("r8CmdModal").hidden;
    if (ev.key === "Escape") {
      if (demoTour.active) {
        endDemoTour("已结束示教");
        return;
      }
      const pickerOpen =
        document.getElementById("tourPickerModal") &&
        !document.getElementById("tourPickerModal").hidden;
      if (pickerOpen) {
        closeTourPicker();
        return;
      }
      if (coachOpen) {
        closeCoachModal(true);
        return;
      }
      if (acceptOpen) {
        closeAcceptModal();
        return;
      }
      if (helpOpen) {
        closeHelpModal();
        return;
      }
      if (r8MpOpen) {
        closeR8MpModal();
        return;
      }
      if (r8CmdOpen) {
        closeR8CmdModal();
        return;
      }
      if (obsOpen) {
        closeObstacleEditor();
        return;
      }
    }
    if (ev.key === "?" && !ev.ctrlKey && !ev.metaKey && !isTypingTarget(ev.target)) {
      ev.preventDefault();
      openHelpModal();
      return;
    }
    if ((ev.ctrlKey || ev.metaKey) && ev.key === "Enter") {
      ev.preventDefault();
      if (!document.getElementById("btnRun").disabled) runPlan();
      return;
    }
    if ((ev.ctrlKey || ev.metaKey) && ev.shiftKey && (ev.key === "O" || ev.key === "o")) {
      ev.preventDefault();
      const cmp = document.getElementById("btnOptimizeCompare");
      if (cmp) cmp.click();
      return;
    }
    if (isTypingTarget(ev.target) || helpOpen || obsOpen) return;
    if (ev.code === "Space") {
      ev.preventDefault();
      const btn = document.getElementById("btnPause");
      if (btn) btn.click();
      return;
    }
    if (ev.key === "r" || ev.key === "R") {
      const btn = document.getElementById("btnReplay");
      if (btn) btn.click();
    }
  });
  const btnHelp = document.getElementById("btnHelp");
  if (btnHelp) btnHelp.addEventListener("click", openHelpModal);
  document.querySelectorAll("[data-help-close]").forEach(function (el) {
    el.addEventListener("click", closeHelpModal);
  });
  document.addEventListener("click", function (ev) {
    const t = ev.target && ev.target.closest ? ev.target.closest("[data-action]") : null;
    if (!t) return;
    const act = t.getAttribute("data-action");
    if (act === "run-plan" && !document.getElementById("btnRun").disabled) runPlan();
    if (act === "goto-viz") {
      focusWorkflowStep("traj");
    }
    if (act === "open-record") {
      openRecordPanel({ preset: "demo" });
    }
  });
  const btnSkipScene = document.getElementById("btnSkipScene");
  if (btnSkipScene) {
    btnSkipScene.addEventListener("click", skipSceneStep);
  }
  const btnDemo = document.getElementById("btnDemo");
  if (btnDemo) {
    btnDemo.addEventListener("click", function () {
      if (demoTour.active) {
        endDemoTour("已结束示教");
        return;
      }
      openTourPicker();
    });
  }
  document.querySelectorAll("[data-tour-picker-close]").forEach(function (el) {
    el.addEventListener("click", closeTourPicker);
  });
  const tourPickerList = document.getElementById("tourPickerList");
  if (tourPickerList) {
    tourPickerList.addEventListener("click", function (ev) {
      const btn = ev.target && ev.target.closest
        ? ev.target.closest("[data-tour-id]")
        : null;
      if (!btn) return;
      const id = btn.getAttribute("data-tour-id");
      runProductDemo(id).catch(function () {});
    });
  }
  const btnTourQuick = document.getElementById("btnTourPickerQuick");
  if (btnTourQuick) {
    btnTourQuick.addEventListener("click", function () {
      runProductDemo("quick_start").catch(function () {});
    });
  }
  const btnTopCmp = document.getElementById("btnTopOptimizeCompare");
  if (btnTopCmp) {
    btnTopCmp.addEventListener("click", function () {
      const panel = document.getElementById("r5r9Compare");
      if (panel) panel.open = true;
      const cmp = document.getElementById("btnOptimizeCompare");
      if (cmp) cmp.click();
      else notify("请滚到中栏底部，展开「R5/R9 三路叠画演示」", "warn");
    });
  }
  const btnDemoNext = document.getElementById("btnDemoNext");
  if (btnDemoNext) {
    btnDemoNext.addEventListener("click", function () {
      if (!demoTour.wait) return;
      const w = demoTour.wait;
      demoTour.wait = null;
      w(true);
    });
  }
  const btnDemoSkip = document.getElementById("btnDemoSkip");
  if (btnDemoSkip) {
    btnDemoSkip.addEventListener("click", function () {
      endDemoTour("已结束演示");
    });
  }
  const btnHelpDemo = document.getElementById("btnHelpDemo");
  if (btnHelpDemo) {
    btnHelpDemo.addEventListener("click", function () {
      closeHelpModal();
      openTourPicker();
    });
  }
  document.querySelectorAll("[data-record-preset]").forEach(function (btn) {
    btn.addEventListener("click", function () {
      applyRecordPreset(btn.getAttribute("data-record-preset"));
    });
  });
  document.querySelectorAll("[data-coach-skip]").forEach(function (el) {
    el.addEventListener("click", function () {
      closeCoachModal(true);
    });
  });
  const btnCoachPrev = document.getElementById("btnCoachPrev");
  const btnCoachNext = document.getElementById("btnCoachNext");
  if (btnCoachPrev) {
    btnCoachPrev.addEventListener("click", function () {
      if (coachIndex > 0) {
        coachIndex -= 1;
        renderCoachStep();
      }
    });
  }
  if (btnCoachNext) {
    btnCoachNext.addEventListener("click", function () {
      if (coachIndex >= COACH_STEPS.length - 1) {
        closeCoachModal(true);
        openTourPicker();
        return;
      }
      coachIndex += 1;
      renderCoachStep();
    });
  }
  ArmViz.setPlaybackSpeed(Number(document.getElementById("playSpeed").value) || 1);
  if (ArmViz.onPlaybackProgress) ArmViz.onPlaybackProgress(updatePlayProgressUi);
  ArmViz.setDrawHeight(document.getElementById("drawHeight").value);
  const toolUseMeshEl = document.getElementById("toolUseMesh");
  if (toolUseMeshEl) {
    toolUseMeshEl.addEventListener("change", function () {
      scheduleToolLiveUpdate();
    });
  }
  document.getElementById("toolEnabled").addEventListener("change", function () {
    syncToolFieldsVisible();
    applyToolSettings();
  });
  document.getElementById("toolType").addEventListener("change", function () {
    syncToolTypeFields();
    scheduleToolLiveUpdate();
  });
  document.getElementById("btnToolApply").addEventListener("click", function () {
    applyToolSettings();
  });
  [
    "toolName",
    "toolRadius",
    "toolX",
    "toolY",
    "toolZ",
    "toolRx",
    "toolRy",
    "toolRz",
    "toolSx",
    "toolSy",
    "toolSz",
  ].forEach(function (id) {
    const el = document.getElementById(id);
    if (!el) return;
    el.addEventListener("input", scheduleToolLiveUpdate);
    el.addEventListener("change", scheduleToolLiveUpdate);
  });
  await refreshHealth();
  wireSideCollapse();
  wireDisableNumberWheel();
  wireR8Panel();
  await loadAlgorithms();
  await loadPlannerBackend();
  let startupProfile = "elite_ec616";
  try {
    startupProfile = await initProfiles();
  } catch (e) {
    document.getElementById("status").textContent =
      "构型列表加载失败: " + (e.message || String(e));
  }
  // Restore last-used profile (falls back to default); scene user overrides reload with it.
  restoreUiPrefs();
  tickFooterClock();
  setInterval(tickFooterClock, 1000);
  // Load Elite EC616 (or last profile) BEFORE R8 command preview, so start/goal are not
  // still the HTML placeholders when collectR8Body runs.
  await loadProfileById(startupProfile || "elite_ec616", { silent: true });
  refreshR8Status().then(function () { return previewAllR8Commands(); }).catch(function () {});
  const stAcc = loadAcceptState();
  if (lastModel && lastModel.name) {
    stAcc.model = true;
    saveAcceptState(stAcc);
  }
  maybeShowFirstRunCoach();
})();

document.getElementById("btnTheme").addEventListener("click", function () {
  const cur = document.documentElement.getAttribute("data-theme") || "dark";
  applyTheme(cur === "light" ? "dark" : "light");
});
const btnAcceptTheme = document.getElementById("btnAcceptTheme");
if (btnAcceptTheme) {
  btnAcceptTheme.addEventListener("click", function () {
    const cur = document.documentElement.getAttribute("data-theme") || "dark";
    applyTheme(cur === "light" ? "dark" : "light");
  });
}
document.querySelectorAll(".workflow-step").forEach(function (el) {
  el.addEventListener("click", function () {
    focusWorkflowStep(el.getAttribute("data-step"));
  });
  el.setAttribute("role", "button");
  el.setAttribute("tabindex", "0");
  el.addEventListener("keydown", function (ev) {
    if (ev.key === "Enter" || ev.key === " ") {
      ev.preventDefault();
      focusWorkflowStep(el.getAttribute("data-step"));
    }
  });
});
document.getElementById("btnAccept").addEventListener("click", openAcceptModal);
document.querySelectorAll("[data-accept-close]").forEach(function (el) {
  el.addEventListener("click", closeAcceptModal);
});
document.getElementById("acceptList") &&
  document.getElementById("acceptList").addEventListener("change", function (ev) {
    const t = ev.target;
    if (!t || !t.getAttribute || !t.getAttribute("data-accept")) return;
    const st = loadAcceptState();
    st[t.getAttribute("data-accept")] = !!t.checked;
    saveAcceptState(st);
    renderAcceptList();
  });
document.getElementById("btnDemoPack").addEventListener("click", function () {
  downloadDemoPack().catch(function () {});
});
document.getElementById("btnTaskCancel").addEventListener("click", async function () {
  try {
    await api("/api/plan/cancel", { method: "POST", body: "{}" });
    setStatus("已请求取消", "warn");
  } catch (e) {
    setStatus(e.message || String(e), "err");
  }
});
document.getElementById("playSpeed").addEventListener("change", function () {
  savePrefs({ playSpeed: Number(document.getElementById("playSpeed").value) || 1 });
});
["recordSpeed"].forEach(function (id) {
  const el = document.getElementById(id);
  if (el) el.addEventListener("change", persistRecordPrefs);
});
document.querySelectorAll("#recordCameras input").forEach(function (el) {
  el.addEventListener("change", persistRecordPrefs);
});
["start", "goal"].forEach(function (id) {
  const el = document.getElementById(id);
  if (!el) return;
  el.addEventListener("change", function () {
    validatePlanInputs();
  });
});
