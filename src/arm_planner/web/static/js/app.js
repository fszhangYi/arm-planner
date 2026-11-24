import { initArmViz, showTrajectory, resize as resizeViz } from "./viz3d.js";

function parseVec(text) {
  return text
    .split(",")
    .map((s) => s.trim())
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
  (data.algorithms || []).forEach((name) => {
    const opt = document.createElement("option");
    opt.value = name;
    opt.textContent = name;
    sel.appendChild(opt);
  });
}

async function refreshVizFromLast() {
  try {
    const traj = await api("/api/plan/last/trajectory_fk");
    showTrajectory(traj);
  } catch (_) {
    /* no path yet */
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
    .map((p, i) => `${i}: [${p.q.map((v) => v.toFixed(4)).join(", ")}]`)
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

document.querySelectorAll(".tab").forEach((btn) => {
  btn.addEventListener("click", () => {
    document.querySelectorAll(".tab").forEach((b) => b.classList.remove("active"));
    document.querySelectorAll(".tab-pane").forEach((p) => p.classList.remove("active"));
    btn.classList.add("active");
    document.getElementById("tab-" + btn.dataset.tab).classList.add("active");
    if (btn.dataset.tab === "viz") {
      resizeViz();
    }
  });
});

document.getElementById("btnRun").addEventListener("click", runPlan);
document.getElementById("btnCancel").addEventListener("click", async () => {
  await api("/api/plan/cancel", { method: "POST", body: "{}" });
});
document.getElementById("btnCompare").addEventListener("click", async () => {
  setPlanning(true);
  document.getElementById("status").textContent = "对比中…";
  try {
    const body = {
      algorithms: ["rrt", "apf_rrt", "bi_rrt"],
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
document.getElementById("btnExport").addEventListener("click", async () => {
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
document.getElementById("btnLoadExamples").addEventListener("click", async () => {
  await api("/api/runtime/load-examples", { method: "POST", body: "{}" });
  await refreshModelScene();
  await refreshHealth();
});
document.getElementById("btnLoadCs66").addEventListener("click", async () => {
  await api("/api/runtime/load-cs66", { method: "POST", body: "{}" });
  // sensors-arm teach pose1 -> pose8 (rad)
  document.getElementById("start").value =
    "3.0423,-1.8483,1.8505,-2.7710,4.6625,0.0060";
  document.getElementById("goal").value =
    "3.0340,-2.0041,1.9962,-1.5091,4.7527,0.0061";
  await refreshModelScene();
  await refreshHealth();
  document.getElementById("status").textContent = "已加载 Elite CS66（sensors-arm MDH）";
});
document.getElementById("btnExit").addEventListener("click", async () => {
  if (!confirm("确认安全退出？")) return;
  try {
    await api("/api/shutdown", { method: "POST", body: "{}" });
  } catch (_) {
    /* process may die before response */
  }
  document.getElementById("status").textContent = "退出已发出";
});

(async function boot() {
  initArmViz(document.getElementById("vizHost"));
  await refreshHealth();
  await loadAlgorithms();
  await refreshModelScene();
})();
