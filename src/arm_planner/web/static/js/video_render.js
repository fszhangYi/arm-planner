/* global ArmViz */
/** Headless/GUI render page: load workspace_viz → capture Three.js frames → window.__ARM_VIDEO__. */
(function () {
  "use strict";

  window.__ARM_VIDEO_READY__ = false;
  window.__ARM_VIDEO_ERROR__ = null;
  window.__ARM_VIDEO__ = null;

  function qs() {
    const p = new URLSearchParams(location.search);
    const cameras = String(p.get("cameras") || "iso")
      .split(",")
      .map(function (s) {
        return s.trim();
      })
      .filter(Boolean);
    return {
      source: p.get("source") === "path" ? "path" : "trajectory",
      speed: Number(p.get("speed") || 1) || 1,
      fps: Number(p.get("fps") || 24) || 24,
      width: Number(p.get("width") || 1920) || 1920,
      height: Number(p.get("height") || 1080) || 1080,
      layout: p.get("layout") === "sequence" ? "sequence" : "grid",
      cameras: cameras.length ? cameras : ["iso"],
      show_path: p.get("show_path") !== "0",
      show_traj: p.get("show_traj") !== "0",
      max_duration_s: Number(p.get("max_duration_s") || 60) || 60,
    };
  }

  function setStatus(t) {
    const el = document.getElementById("status");
    if (el) el.textContent = t;
  }

  function blobToBase64(blob) {
    return new Promise(function (resolve, reject) {
      const reader = new FileReader();
      reader.onload = function () {
        const s = String(reader.result || "");
        const i = s.indexOf(",");
        resolve(i >= 0 ? s.slice(i + 1) : s);
      };
      reader.onerror = reject;
      reader.readAsDataURL(blob);
    });
  }

  async function main() {
    const opts = qs();
    setStatus("init ArmViz…");
    ArmViz.init(document.getElementById("vizHost"), document.getElementById("status"));

    setStatus("fetch workspace_viz + scene…");
    const res = await fetch("/api/plan/last/workspace_viz", {
      credentials: "same-origin",
      headers: { Accept: "application/json" },
    });
    if (!res.ok) {
      throw new Error("workspace_viz HTTP " + res.status);
    }
    const viz = await res.json();
    // Merge live scene obstacles (canvas source of truth) over viz snapshot
    try {
      const sr = await fetch("/api/scene", {
        credentials: "same-origin",
        headers: { Accept: "application/json" },
      });
      if (sr.ok) {
        const sc = await sr.json();
        const fromScene = sc.obstacles || [];
        const fromViz = viz.obstacles || [];
        const byId = {};
        fromViz.forEach(function (o) {
          if (o && o.id != null) byId[String(o.id)] = o;
        });
        fromScene.forEach(function (o) {
          if (o && o.id != null) byId[String(o.id)] = o;
        });
        const merged = Object.keys(byId).map(function (k) {
          return byId[k];
        });
        viz.obstacles = merged.length ? merged : fromScene.length ? fromScene : fromViz;
      }
    } catch (_) {}

    ArmViz.setRouteVisibility({ path: opts.show_path, traj: opts.show_traj });
    ArmViz.setPlayMode(opts.source);
    // Initial fit includes obstacles; recording pass zooms out further
    ArmViz.showWorkspace(viz, { fitCamera: true });
    if (viz.obstacles && viz.obstacles.length && ArmViz.setObstacles) {
      ArmViz.setObstacles(viz.obstacles, false);
    }

    setStatus("waiting URDF/meshes…");
    if (ArmViz.whenUrdfReady) await ArmViz.whenUrdfReady(15000);
    if (ArmViz.whenToolMeshReady) {
      setStatus("waiting tool STL…");
      await ArmViz.whenToolMeshReady(10000);
    }
    await new Promise(function (r) {
      setTimeout(r, 400);
    });
    await new Promise(function (r) {
      requestAnimationFrame(function () {
        requestAnimationFrame(r);
      });
    });

    // Refit after meshes+obstacles are actually in the scene
    if (ArmViz.fitCameraToCurrent) {
      try {
        ArmViz.fitCameraToCurrent();
      } catch (_) {}
    }

    setStatus(
      "capturing canvas frames… obstacles=" +
        ((viz.obstacles && viz.obstacles.length) || 0)
    );
    const cap = await ArmViz.capturePlaybackFrames({
      cameras: opts.cameras,
      layout: opts.layout,
      speed: opts.speed,
      fps: opts.fps,
      width: opts.width,
      height: opts.height,
      maxDurationS: opts.max_duration_s,
      padding: 1.08,
      supersample: opts.cameras && opts.cameras.length > 2 ? 1.25 : 1.5,
    });
    if (!cap.frames || !cap.frames.length) {
      throw new Error("no frames captured");
    }

    setStatus("encoding payload " + cap.frames.length + " frames…");
    const b64 = [];
    for (let i = 0; i < cap.frames.length; i++) {
      b64.push(await blobToBase64(cap.frames[i]));
    }
    window.__ARM_VIDEO__ = {
      ok: true,
      renderer: "canvas",
      fps: cap.fps,
      width: cap.width,
      height: cap.height,
      n_frames: b64.length,
      frames: b64,
      job_id: viz.job_id || null,
    };
    window.__ARM_VIDEO_READY__ = true;
    setStatus("capture ready · " + b64.length + " frames");
  }

  main().catch(function (err) {
    window.__ARM_VIDEO_ERROR__ = String((err && err.message) || err);
    window.__ARM_VIDEO_READY__ = true;
    window.__ARM_VIDEO__ = { ok: false, error: window.__ARM_VIDEO_ERROR__ };
    setStatus("ERROR: " + window.__ARM_VIDEO_ERROR__);
  });
})();
