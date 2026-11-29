/* global api, ArmViz */

let syncLock = false;
let poseTimer = null;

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

function setPlanning(active) {
  document.getElementById("btnRun").disabled = active;
  document.getElementById("btnCancel").disabled = !active;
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
    setHealth(!!h.ok, h.model_loaded ? "ready" : "no model");
  } catch (_) {
    setHealth(false, "down");
  }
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
  chips.innerHTML = [
    chip("frame <strong>" + (scene.frame || "world") + "</strong>"),
    chip("碰撞 <strong>" + (scene.collision_mode || "-") + "</strong>"),
    chip("障碍 <strong>" + on + "</strong>/" + obs.length),
  ].join("");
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
  try {
    const model = await api("/api/model");
    document.getElementById("modelBox").textContent = JSON.stringify(model, null, 2);
    renderModelCard(model);
  } catch (_) {
    document.getElementById("modelBox").textContent = "未加载";
    renderModelCard(null);
  }
  try {
    const scene = await api("/api/scene");
    document.getElementById("sceneBox").textContent = JSON.stringify(scene, null, 2);
    renderSceneCard(scene);
    const vizObs = sceneObstaclesToViz(scene);
    renderObstacleList(vizObs);
    ArmViz.setObstacles(vizObs, false);
  } catch (_) {
    document.getElementById("sceneBox").textContent = "";
    renderSceneCard(null);
    renderObstacleList([]);
  }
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
    document.getElementById("status").textContent =
      (which === "start" ? "起点" : "终点") +
      " IK 未完全收敛 (residual=" +
      Number(res.residual).toFixed(4) +
      ")，已用近似关节角";
  }
  return res;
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
    ArmViz.showWorkspace(traj, {
      keepCamera: opts.fitCamera ? false : opts.keepCamera !== false,
      fitCamera: !!opts.fitCamera,
    });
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
  } catch (_) {
    await previewArmAtStart(opts);
  }
}

function syncVizRouteControls() {
  const pathCb = document.getElementById("showPathLine");
  const trajCb = document.getElementById("showTrajLine");
  const src = document.getElementById("playSource");
  if (ArmViz.setRouteVisibility) {
    ArmViz.setRouteVisibility({
      path: !pathCb || pathCb.checked,
      traj: !trajCb || trajCb.checked,
    });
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
      '<div class="metrics-empty muted">尚无结果 · 运行规划后在此查看摘要</div>';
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

  html += '<div class="metrics-grid">';
  html += metricCell("路径长度", fmtMetricNum(m.path_length, 4));
  html += metricCell("路点数", fmtMetricNum(m.n_waypoints));
  html += metricCell("树节点", fmtMetricNum(m.n_nodes));
  html += metricCell("迭代次数", fmtMetricNum(m.n_iterations));
  html += metricCell("耗时", fmtMetricNum(m.time_ms, 2) + " ms");
  html += metricCell("算法", result.algorithm || "—");
  html += "</div>";

  if (warns.length) {
    html += '<div class="metrics-warns"><div class="subhead">警告</div><ul>';
    warns.forEach(function (w) {
      html += "<li>" + w + "</li>";
    });
    html += "</ul></div>";
  }

  if (extra && extra.ranking && extra.ranking.length) {
    const selectedAlgo =
      (extra.selectedAlgorithm || (result && result.algorithm) || "").toString();
    html +=
      '<div class="metrics-compare"><div class="subhead">算法对比' +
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
    host.innerHTML = '<div class="metrics-empty muted">尚无时间轨迹</div>';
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
  } catch (_) {
    renderTrajectoryView(null);
    return null;
  }
}

function showResult(result, extra) {
  renderMetricsView(result, extra || null);
  const ok = !!(result && result.success && result.path && result.path.length);
  setPathTabEnabled(ok);
  document.getElementById("pathBox").textContent = ok
    ? (result.path || [])
        .map(function (p, i) {
          return i + ": [" + p.q.map(function (v) { return v.toFixed(4); }).join(", ") + "]";
        })
        .join("\n")
    : "规划未成功，无路径。";
  document.getElementById("status").textContent =
    (result.metrics && result.metrics.message) || "";
  refreshVizFromLast({ keepCamera: true });
  refreshTrajectoryView().then(function (traj) {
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
      if (traj.collision_verify && traj.collision_verify.ok === false) {
        const st = document.getElementById("status");
        const nHit =
          traj.collision_verify.collision_count != null
            ? traj.collision_verify.collision_count
            : ((traj.collision_verify.collisions &&
                traj.collision_verify.collisions.length) ||
              0);
        if (st) {
          st.textContent =
            (st.textContent ? st.textContent + " · " : "") +
            "轨迹碰撞复核未通过 · " +
            nHit +
            " 处（「三维」页上方列表可点选；「轨迹」页也有）";
        }
        const vizTab = document.querySelector('.tab[data-tab="viz"]');
        if (vizTab) vizTab.click();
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
  const fServo = document.getElementById("execFieldServojTime");
  const fBlend = document.getElementById("execFieldBlend");
  const fStride = document.getElementById("execFieldStride");
  if (fServo) fServo.hidden = isTraj;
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
    const sum = preview.summary || {};
    const n =
      sum.n_waypoints != null
        ? sum.n_waypoints
        : sum.n_servoj != null
          ? sum.n_servoj
          : 0;
    const opLabel =
      adapterId === "cs66_trajectory" ? "writeTrajectoryPoint" : "writeServoj";
    if (st) {
      st.textContent =
        "Adapter 预览 · " +
        adapterId +
        " · " +
        n +
        " 个 " +
        opLabel +
        "（不连真机）";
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
  setPlanning(true);
  document.getElementById("status").textContent = "规划中…";
  try {
    await pushTrajDefaults();
    // Pose → IK → joints, then plan in joint space
    await syncQFromPose("start");
    await syncQFromPose("goal");
    drawEndpointPosesLive();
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
  } catch (e) {
    document.getElementById("status").textContent = e.message || String(e);
  } finally {
    setPlanning(false);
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
        await syncQFromPose("start");
        await syncQFromPose("goal");
        renderJointScales();
        await previewArmAtStart({ keepCamera: true });
      } else {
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
    schedulePoseLiveUpdate(true);
  });
  el.addEventListener("change", function () {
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
    renderJointScales();
    schedulePoseLiveUpdate(false);
  });
  el.addEventListener("change", function () {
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
      ArmViz.resize();
      drawEndpointPosesLive();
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

document.getElementById("btnRun").addEventListener("click", runPlan);
document.getElementById("btnCancel").addEventListener("click", async function () {
  await api("/api/plan/cancel", { method: "POST", body: "{}" });
});
document.getElementById("btnCompare").addEventListener("click", async function () {
  setPlanning(true);
  document.getElementById("status").textContent = "对比中…";
  try {
    await syncQFromPose("start");
    await syncQFromPose("goal");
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
    if (st) {
      st.textContent =
        "契约已导出 · nominal " +
        (out.n_nominal || 0) +
        "（见原始 JSON）";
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

function fmtQCsv(arr) {
  return (arr || [])
    .map(function (v) {
      return Number(v).toFixed(4);
    })
    .join(",");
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
    sel.value = profile.id || profileId;
    await refreshModelScene();
    await loadPlanDefaults();
    await refreshHealth();
    if (profile.id === "elite_cs66" && !opts.silent) {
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
  profileCatalog.forEach(function (p) {
    const opt = document.createElement("option");
    opt.value = p.id;
    opt.textContent = p.label || p.id;
    sel.appendChild(opt);
  });
  const startupId =
    data.startup ||
    data.last ||
    data.default ||
    (profileCatalog[0] && profileCatalog[0].id) ||
    "demo_6r";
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
["showPathLine", "showTrajLine"].forEach(function (id) {
  const el = document.getElementById(id);
  if (!el) return;
  el.addEventListener("change", syncVizRouteControls);
});
const playSourceEl = document.getElementById("playSource");
if (playSourceEl) {
  playSourceEl.addEventListener("change", syncVizRouteControls);
}

document.getElementById("btnRecordOpen").addEventListener("click", function () {
  const panel = document.getElementById("recordPanel");
  panel.hidden = !panel.hidden;
  if (!panel.hidden) {
    const src = document.getElementById("playSource");
    const rs = document.getElementById("recordSource");
    if (src && rs) rs.value = src.value;
    const sp = document.getElementById("playSpeed");
    const rsp = document.getElementById("recordSpeed");
    if (sp && rsp) rsp.value = sp.value;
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

async function downloadPlanVideo() {
  const cams = Array.from(
    document.querySelectorAll("#recordCameras input[type=checkbox]:checked")
  ).map(function (el) {
    return el.value;
  });
  if (!cams.length) {
    document.getElementById("status").textContent = "请至少选择一个机位";
    return;
  }
  if (cams.length > 4) {
    document.getElementById("status").textContent = "最多 4 个机位";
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
  document.getElementById("status").textContent = "正在从画布抓取多机位帧…";
  try {
    // Prefer live Three.js canvas (WYSIWYG). Fall back to server mesh render.
    if (ArmViz.capturePlaybackFrames) {
      const srcEl = document.getElementById("recordSource");
      if (srcEl && ArmViz.setPlayMode) ArmViz.setPlayMode(srcEl.value);
      const cap = await ArmViz.capturePlaybackFrames({
        cameras: cams,
        layout: body.layout,
        speed: body.speed,
        fps: body.fps,
        width: body.width,
        height: body.height,
        maxDurationS: body.max_duration_s,
      });
      if (!cap.frames || !cap.frames.length) throw new Error("画布未产出帧");
      document.getElementById("status").textContent =
        "正在编码 " + cap.frames.length + " 帧画布录像…";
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
      const outBlob = await res.blob();
      triggerBlobDownload(outBlob, "canvas_playback.mp4");
      const dur = res.headers.get("X-Video-Duration-S") || "";
      document.getElementById("status").textContent =
        "已下载画布录像" + (dur ? "（约 " + Number(dur).toFixed(1) + "s）" : "");
      return;
    }
    document.getElementById("status").textContent = "正在服务端渲染 STL 场景视频…";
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
    const cd = res.headers.get("Content-Disposition") || "";
    let fname = "playback.mp4";
    const m = /filename[^;=\n]*=((['"]).*?\2|[^;\n]*)/.exec(cd);
    if (m && m[1]) fname = m[1].replace(/['"]/g, "");
    triggerBlobDownload(blob, fname);
    const dur = res.headers.get("X-Video-Duration-S") || "";
    document.getElementById("status").textContent =
      "已下载 " + fname + (dur ? "（约 " + Number(dur).toFixed(1) + "s）" : "");
  } catch (e) {
    document.getElementById("status").textContent = e.message || String(e);
  } finally {
    btn.disabled = false;
  }
}
document.getElementById("btnRecordStart").addEventListener("click", function () {
  downloadPlanVideo().catch(function () {});
});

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
    if (ev.key === "Escape" && !document.getElementById("obsModal").hidden) {
      closeObstacleEditor();
    }
  });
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
  await loadAlgorithms();
  await loadPlannerBackend();
  let startupProfile = "demo_6r";
  try {
    startupProfile = await initProfiles();
  } catch (e) {
    document.getElementById("status").textContent =
      "构型列表加载失败: " + (e.message || String(e));
  }
  // Restore last-used profile (falls back to default); scene user overrides reload with it.
  await loadProfileById(startupProfile || "demo_6r", { silent: true });
})();
