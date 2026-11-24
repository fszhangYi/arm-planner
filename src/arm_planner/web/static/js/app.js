function parseVec(text) {
  return text
    .split(",")
    .map(function (s) {
      return s.trim();
    })
    .filter(Boolean)
    .map(Number);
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

async function refreshModelScene() {
  try {
    const model = await api("/api/model");
    document.getElementById("modelBox").textContent = JSON.stringify(model, null, 2);
  } catch (_) {
    document.getElementById("modelBox").textContent = "未加载";
  }
  try {
    const scene = await api("/api/scene");
    document.getElementById("sceneBox").textContent = JSON.stringify(scene, null, 2);
  } catch (_) {
    document.getElementById("sceneBox").textContent = "";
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
}

async function previewCurrentPose() {
  try {
    const traj = await api("/api/model/preview_fk", {
      method: "POST",
      body: JSON.stringify({ q: parseVec(document.getElementById("start").value) }),
    });
    ArmViz.showTrajectory(traj);
  } catch (e) {
    document.getElementById("status").textContent = e.message || String(e);
  }
}

async function refreshVizFromLast() {
  try {
    const traj = await api("/api/plan/last/trajectory_fk");
    ArmViz.showTrajectory(traj);
  } catch (_) {
    await previewCurrentPose();
  }
}

function showResult(result) {
  document.getElementById("metricsBox").textContent = JSON.stringify(
    {
      success: result.success,
      algorithm: result.algorithm,
      seed_used: result.seed_used,
      metrics: result.metrics,
      warnings: result.warnings,
    },
    null,
    2
  );
  document.getElementById("pathBox").textContent = (result.path || [])
    .map(function (p, i) {
      return i + ": [" + p.q.map(function (v) { return v.toFixed(4); }).join(", ") + "]";
    })
    .join("\n");
  document.getElementById("status").textContent = result.metrics.message || "";
  refreshVizFromLast();
}

async function runPlan() {
  setPlanning(true);
  document.getElementById("status").textContent = "规划中…";
  try {
    const body = {
      start: parseVec(document.getElementById("start").value),
      goal: parseVec(document.getElementById("goal").value),
      params: {
        algorithm: document.getElementById("algorithm").value,
        seed: Number(document.getElementById("seed").value),
        max_iterations: Number(document.getElementById("maxIter").value),
      },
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

document.querySelectorAll(".tab").forEach(function (btn) {
  btn.addEventListener("click", function () {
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
    }
  });
});

document.getElementById("btnRun").addEventListener("click", runPlan);
document.getElementById("btnCancel").addEventListener("click", async function () {
  await api("/api/plan/cancel", { method: "POST", body: "{}" });
});
document.getElementById("btnCompare").addEventListener("click", async function () {
  setPlanning(true);
  document.getElementById("status").textContent = "对比中…";
  try {
    const body = {
      algorithms: ["rrt", "bi_rrt", "apf_rrt"],
      start: parseVec(document.getElementById("start").value),
      goal: parseVec(document.getElementById("goal").value),
      params: { seed: Number(document.getElementById("seed").value) },
    };
    const result = await api("/api/plan/compare", {
      method: "POST",
      body: JSON.stringify(body),
    });
    document.getElementById("metricsBox").textContent = JSON.stringify(result.ranking, null, 2);
    document.getElementById("status").textContent = "对比完成";
    if (result.runs && result.runs[0]) showResult(result.runs[0]);
  } catch (e) {
    document.getElementById("status").textContent = e.message || String(e);
  } finally {
    setPlanning(false);
  }
});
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
document.getElementById("btnLoadExamples").addEventListener("click", async function () {
  document.getElementById("status").textContent = "正在加载示例…";
  try {
    await api("/api/runtime/load-examples", { method: "POST", body: "{}" });
    document.getElementById("start").value = "0,0,0,0,0,0";
    document.getElementById("goal").value = "-0.6,0.3,0.2,-0.2,0.4,0.1";
    await refreshModelScene();
    await refreshHealth();
    await previewCurrentPose();
    document.getElementById("status").textContent = "示例已加载";
  } catch (e) {
    document.getElementById("status").textContent = "加载示例失败: " + (e.message || String(e));
  }
});
document.getElementById("btnLoadCs66").addEventListener("click", async function () {
  document.getElementById("status").textContent = "正在加载 CS66…";
  try {
    await api("/api/runtime/load-cs66", { method: "POST", body: "{}" });
    document.getElementById("start").value =
      "3.0423,-1.8483,1.8505,-2.7710,4.6625,0.0060";
    document.getElementById("goal").value =
      "3.0340,-2.0041,1.9962,-1.5091,4.7527,0.0061";
    await refreshModelScene();
    await refreshHealth();
    document.getElementById("status").textContent = "已加载 Elite CS66（sensors-arm URDF/MDH）";
    document.querySelector('.tab[data-tab="viz"]').click();
    await previewCurrentPose();
    try {
      const st = await api("/api/runtime/models-status");
      if (!st.mounted) {
        document.getElementById("status").textContent =
          "CS66 已加载，但未挂载 sensors-arm 网格目录（仅显示连杆近似）。设置 SENSORS_ARM_MODELS。";
      }
    } catch (_) {}
  } catch (e) {
    document.getElementById("status").textContent =
      "CS66 加载失败: " + (e.message || String(e)) +
      "（若为 Method Not Allowed，请关掉旧的 python/web 进程后重启）";
  }
});
document.getElementById("btnExit").addEventListener("click", async function () {
  if (!confirm("确认安全退出？")) return;
  try {
    await api("/api/shutdown", { method: "POST", body: "{}" });
  } catch (_) {}
  document.getElementById("status").textContent = "退出已发出";
});

(async function boot() {
  ArmViz.init(document.getElementById("vizHost"), document.getElementById("vizHint"));
  await refreshHealth();
  await loadAlgorithms();
  await refreshModelScene();
  try {
    await previewCurrentPose();
  } catch (_) {}
})();
