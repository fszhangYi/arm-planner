/* global THREE, URDFLoader, STLLoader */
/** Workspace viewer: CS66 URDF mesh + playback + obstacle draw/visibility. */
(function (global) {
  "use strict";

  let renderer;
  let scene;
  let camera;
  let controls;
  let root;
  let stickGroup;
  let obstacleGroup;
  let collisionHitGroup;
  let highlightObstacleId = null;
  let pathGroup;
  let compareGroup;
  let trajLineGroup;
  let poseGroup;
  let draftGroup;
  let toolGroup;
  let toolMeshRoot = null; // flange-attached STL parts when tool use_mesh
  let toolMeshKey = "";
  let toolGeomCache = {}; // url -> THREE.BufferGeometry
  let toolMeshLoadToken = 0;
  let urdfRobot = null;
  let urdfMeta = {
    joint_names: ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"],
    joint_offset_rad: [0, 0, 0, 0, 0, 0],
    joint_signs: [1, 1, 1, 1, 1, 1],
    mirror_y: false,
  };
  let hostEl = null;
  let themeMode = "dark";
  let gridHelper = null;
  let frames = [];
  let pathFrames = [];
  let trajFrames = [];
  let frameIndex = 0;
  let playMode = "trajectory"; // trajectory | path
  let showPathLine = true;
  let showMoveitLayer = true;
  let showRobotLayer = true;
  let showSceneLayer = true;
  let moveitGroup = null;
  let showTrajLine = true;
  let playTime = 0;
  let lastAnimWall = 0;
  let trajDuration = 0;
  let lastTick = 0;
  let hintEl = null;
  let pendingUrdf = null;
  let loadToken = 0;
  let urdfReadyWaiters = [];
  // Last pose we want on the mesh (start preview / plan frame). Survives async URDF load
  // when preserveRoutes skips writing `frames` (otherwise mesh stays at URDF zero).
  let lastDisplayFrame = null;

  let playbackSpeed = 1;
  let playbackPaused = false;
  let drawMode = "orbit"; // orbit | sphere | aabb
  let drawHeight = 0.12;
  let cameraFitted = false;
  let userLockedView = false;
  let obstacleList = [];
  let onObstaclesChange = null;
  let onObstaclePick = null;
  let onPlaybackProgress = null;
  let drawing = false;
  let drawStart = null; // robot xyz
  let pickDown = null;
  let raycaster = null;
  let pointer = null;

  function robotToThree(x, y, z) {
    // Planning/DH frame → Three.js. Do NOT apply viz.mirror_y here:
    // that flag only corrects the URDF mesh (scale.y=-1) into this frame.
    return new THREE.Vector3(x, z, -y);
  }

  function threeToRobot(v) {
    return [v.x, -v.z, v.y];
  }

  function setHint(text) {
    if (hintEl) hintEl.textContent = text;
  }

  function setVizLoading(on, text) {
    const banner = document.getElementById("vizLoadBanner");
    const lab = document.getElementById("vizLoadText");
    if (lab && text) lab.textContent = text;
    if (banner) banner.hidden = !on;
    if (hostEl) hostEl.classList.toggle("is-loading", !!on);
  }

  function setVizEmpty(on) {
    const empty = document.getElementById("vizEmpty");
    if (empty) empty.hidden = !on;
  }

  function themeColors(mode) {
    if (mode === "light") {
      return { bg: 0xd7e2ef, gridMajor: 0x0f766e, gridMinor: 0xa8b8cc };
    }
    return { bg: 0x080c14, gridMajor: 0x3dd6c6, gridMinor: 0x1a2332 };
  }

  function setTheme(mode) {
    themeMode = mode === "light" ? "light" : "dark";
    const c = themeColors(themeMode);
    if (!scene) return;
    scene.background = new THREE.Color(c.bg);
    if (renderer && renderer.setClearColor) renderer.setClearColor(c.bg, 1);
    if (gridHelper && gridHelper.material) {
      const mats = Array.isArray(gridHelper.material)
        ? gridHelper.material
        : [gridHelper.material];
      if (mats[0] && mats[0].color) mats[0].color.setHex(c.gridMajor);
      if (mats[1] && mats[1].color) mats[1].color.setHex(c.gridMinor);
    }
  }

  function makeAxisLabel(text, colorHex, scale) {
    const c = document.createElement("canvas");
    c.width = 64;
    c.height = 64;
    const ctx = c.getContext("2d");
    ctx.clearRect(0, 0, 64, 64);
    ctx.font = "bold 42px sans-serif";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.lineWidth = 6;
    ctx.strokeStyle = "rgba(8,12,20,0.85)";
    ctx.strokeText(text, 32, 34);
    ctx.fillStyle = colorHex;
    ctx.fillText(text, 32, 34);
    const tex = new THREE.CanvasTexture(c);
    tex.needsUpdate = true;
    const spr = new THREE.Sprite(
      new THREE.SpriteMaterial({
        map: tex,
        transparent: true,
        depthTest: false,
        depthWrite: false,
      })
    );
    const s = scale == null ? 0.08 : scale;
    spr.scale.set(s, s, 1);
    return spr;
  }

  /** RGB axes + X/Y/Z labels in robot frame (matches UI xyz). */
  function makeLabeledAxes(length, labelScale) {
    const g = new THREE.Group();
    const len = length == null ? 0.35 : length;
    const axis = function (from, to, color) {
      const geom = new THREE.BufferGeometry().setFromPoints([from, to]);
      return new THREE.Line(
        geom,
        new THREE.LineBasicMaterial({ color: color, linewidth: 2 })
      );
    };
    const o = new THREE.Vector3(0, 0, 0);
    const xTip = robotToThree(len, 0, 0);
    const yTip = robotToThree(0, len, 0);
    const zTip = robotToThree(0, 0, len);
    g.add(axis(o, xTip, 0xff4444));
    g.add(axis(o, yTip, 0x44dd66));
    g.add(axis(o, zTip, 0x4488ff));
    const lx = makeAxisLabel("X", "#ff6b6b", labelScale);
    lx.position.copy(xTip).multiplyScalar(1.12);
    const ly = makeAxisLabel("Y", "#6ee7a8", labelScale);
    ly.position.copy(yTip).multiplyScalar(1.12);
    const lz = makeAxisLabel("Z", "#7dd3fc", labelScale);
    lz.position.copy(zTip).multiplyScalar(1.12);
    g.add(lx);
    g.add(ly);
    g.add(lz);
    return g;
  }

  function init(container, hint) {
    hostEl = container;
    hintEl = hint || null;
    const w = Math.max(320, container.clientWidth || 640);
    const h = Math.max(
      320,
      container.clientHeight || Math.floor(w * 0.75)
    );

    scene = new THREE.Scene();
    const bootTheme =
      (document.documentElement.getAttribute("data-theme") || "dark") === "light"
        ? "light"
        : "dark";
    themeMode = bootTheme;
    const bootColors = themeColors(bootTheme);
    scene.background = new THREE.Color(bootColors.bg);

    camera = new THREE.PerspectiveCamera(45, w / h, 0.01, 50);
    camera.position.set(1.2, 0.9, 1.4);

    // preserveDrawingBuffer: required for reliable canvas→video readback
    renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.setSize(w, h);
    if (renderer.setClearColor) renderer.setClearColor(bootColors.bg, 1);
    container.innerHTML = "";
    container.appendChild(renderer.domElement);

    scene.add(new THREE.AmbientLight(0xb0c4de, 0.85));
    const dir = new THREE.DirectionalLight(0xffffff, 0.95);
    dir.position.set(1.5, 2.2, 1.2);
    scene.add(dir);

    gridHelper = new THREE.GridHelper(2.4, 24, bootColors.gridMajor, bootColors.gridMinor);
    (Array.isArray(gridHelper.material) ? gridHelper.material : [gridHelper.material]).forEach(
      function (m) {
        if (!m) return;
        m.transparent = true;
        m.opacity = 0.35;
      }
    );
    scene.add(gridHelper);
    scene.add(makeLabeledAxes(0.35, 0.09));

    root = new THREE.Group();
    scene.add(root);
    stickGroup = new THREE.Group();
    stickGroup.name = "layer:robot_stick";
    obstacleGroup = new THREE.Group();
    obstacleGroup.name = "layer:scene";
    collisionHitGroup = new THREE.Group();
    pathGroup = new THREE.Group();
    pathGroup.name = "layer:local_path";
    compareGroup = new THREE.Group();
    compareGroup.name = "optimizeCompare";
    moveitGroup = new THREE.Group();
    moveitGroup.name = "layer:moveit";
    trajLineGroup = new THREE.Group();
    trajLineGroup.name = "layer:local_traj";
    poseGroup = new THREE.Group();
    draftGroup = new THREE.Group();
    draftGroup.name = "layer:scene_draft";
    toolGroup = new THREE.Group();
    toolGroup.name = "layer:robot_tool";
    root.add(obstacleGroup);
    root.add(draftGroup);
    root.add(collisionHitGroup);
    root.add(pathGroup);
    root.add(trajLineGroup);
    root.add(moveitGroup);
    root.add(compareGroup);
    root.add(stickGroup);
    root.add(poseGroup);
    root.add(toolGroup);

    controls = new THREE.OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.target.set(0.25, 0.35, 0.0);
    // Once the user orbits/zooms, never auto-reset the view.
    controls.addEventListener("start", function () {
      userLockedView = true;
      cameraFitted = true;
    });

    raycaster = new THREE.Raycaster();
    pointer = new THREE.Vector2();
    bindDrawEvents(renderer.domElement);

    window.addEventListener("resize", resize);
    if (typeof ResizeObserver !== "undefined") {
      const ro = new ResizeObserver(function () {
        resize();
      });
      ro.observe(container);
    }
    // Defer once so flex layout has settled
    setTimeout(resize, 0);
    animate(0);
    setHint("三维就绪：加载 EC616 / 构型后显示机械臂；点「规划」后显示路径");
  }

  function resize() {
    if (!hostEl || !renderer || !camera) return;
    const w = Math.max(320, hostEl.clientWidth || 640);
    // Fill the host box (flex layout), not a fixed width aspect ratio
    const h = Math.max(320, hostEl.clientHeight || Math.floor(w * 0.75));
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    renderer.setSize(w, h, false);
  }

  function disposeObject(obj) {
    obj.traverse(function (c) {
      if (c.geometry) c.geometry.dispose();
      if (c.material) {
        if (Array.isArray(c.material)) c.material.forEach(function (m) { m.dispose(); });
        else c.material.dispose();
      }
    });
  }

  function clearGroup(g) {
    while (g.children.length) {
      const c = g.children.pop();
      disposeObject(c);
    }
  }

  function cylinderBetween(a, b, radius, color) {
    const dir = new THREE.Vector3().subVectors(b, a);
    const len = dir.length();
    if (len < 1e-6) return null;
    const geom = new THREE.CylinderGeometry(radius, radius, len, 12);
    const mesh = new THREE.Mesh(
      geom,
      new THREE.MeshStandardMaterial({ color: color, metalness: 0.25, roughness: 0.45 })
    );
    const mid = new THREE.Vector3().addVectors(a, b).multiplyScalar(0.5);
    mesh.position.copy(mid);
    mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.clone().normalize());
    return mesh;
  }

  function drawStick(links) {
    clearGroup(stickGroup);
    if (!links || links.length < 2) return;
    const pts = links.map(function (p) {
      return robotToThree(p[0], p[1], p[2]);
    });
    for (let i = 0; i < pts.length - 1; i++) {
      const mesh = cylinderBetween(pts[i], pts[i + 1], 0.028, i % 2 ? 0x8b9bb4 : 0x3dd6c6);
      if (mesh) stickGroup.add(mesh);
    }
    pts.forEach(function (p, i) {
      const sph = new THREE.Mesh(
        new THREE.SphereGeometry(i === pts.length - 1 ? 0.032 : 0.022, 14, 12),
        new THREE.MeshStandardMaterial({
          color: i === pts.length - 1 ? 0xf0b429 : 0xe7ecf3,
        })
      );
      sph.position.copy(p);
      stickGroup.add(sph);
    });
  }

  function makeObstacleMesh(obs, draft) {
    const xyz = obs.xyz || [0, 0, 0];
    const pos = robotToThree(xyz[0], xyz[1], xyz[2]);
    let mesh;
    const isHit =
      highlightObstacleId && obs.id && String(obs.id) === String(highlightObstacleId);
    const opacity = draft
      ? 0.25
      : obs.enabled === false
        ? 0.12
        : isHit
          ? 0.78
          : 0.55;
    const color = draft
      ? 0x93c5fd
      : isHit
        ? 0xf87171
        : obs.type === "sphere"
          ? 0x3dd6c6
          : 0xf0b429;
    if (obs.type === "sphere") {
      mesh = new THREE.Mesh(
        new THREE.SphereGeometry(Math.max(obs.radius || 0.05, 0.01), 18, 14),
        new THREE.MeshStandardMaterial({
          color: color,
          transparent: true,
          opacity: opacity,
          depthWrite: false,
          emissive: isHit ? 0x7f1d1d : 0x000000,
          emissiveIntensity: isHit ? 0.45 : 0,
        })
      );
    } else {
      const size = obs.size || [0.1, 0.1, 0.1];
      mesh = new THREE.Mesh(
        new THREE.BoxGeometry(
          Math.max(size[0], 0.01),
          Math.max(size[2], 0.01),
          Math.max(size[1], 0.01)
        ),
        new THREE.MeshStandardMaterial({
          color: color,
          transparent: true,
          opacity: opacity,
          depthWrite: false,
          emissive: isHit ? 0x7f1d1d : 0x000000,
          emissiveIntensity: isHit ? 0.45 : 0,
        })
      );
    }
    mesh.position.copy(pos);
    mesh.userData.obstacleId = obs.id || null;
    mesh.visible = draft ? true : obs.enabled !== false;
    if (isHit) {
      const edges = new THREE.LineSegments(
        new THREE.EdgesGeometry(mesh.geometry),
        new THREE.LineBasicMaterial({ color: 0xfecaca })
      );
      mesh.add(edges);
    }
    return mesh;
  }

  function redrawObstacles() {
    clearGroup(obstacleGroup);
    obstacleList.forEach(function (obs) {
      obstacleGroup.add(makeObstacleMesh(obs, false));
    });
    _applySceneLayerVisible();
  }

  function clearCollisionHit() {
    highlightObstacleId = null;
    if (collisionHitGroup) clearGroup(collisionHitGroup);
    redrawObstacles();
    const hint = document.getElementById("vizCollisionHint");
    if (hint) {
      hint.hidden = true;
      hint.textContent = "";
    }
  }

  function showCollisionHit(info) {
    if (!collisionHitGroup) return;
    clearGroup(collisionHitGroup);
    const hit = info || {};
    highlightObstacleId = hit.obstacleId || null;
    redrawObstacles();

    // Pose already applied by caller via applyFrame / preview; mark EE and optional segment.
    const ee = hit.ee;
    if (ee && ee.length >= 3) {
      const p = robotToThree(ee[0], ee[1], ee[2]);
      const marker = new THREE.Mesh(
        new THREE.SphereGeometry(0.028, 16, 12),
        new THREE.MeshStandardMaterial({
          color: 0xf87171,
          emissive: 0xb91c1c,
          emissiveIntensity: 0.5,
        })
      );
      marker.position.copy(p);
      collisionHitGroup.add(marker);
      const ring = new THREE.Mesh(
        new THREE.RingGeometry(0.04, 0.055, 32),
        new THREE.MeshBasicMaterial({
          color: 0xfecaca,
          side: THREE.DoubleSide,
          transparent: true,
          opacity: 0.9,
        })
      );
      ring.position.copy(p);
      ring.lookAt(camera.position);
      collisionHitGroup.add(ring);
    }
    if (hit.eeA && hit.eeB) {
      const a = robotToThree(hit.eeA[0], hit.eeA[1], hit.eeA[2]);
      const b = robotToThree(hit.eeB[0], hit.eeB[1], hit.eeB[2]);
      collisionHitGroup.add(
        new THREE.Line(
          new THREE.BufferGeometry().setFromPoints([a, b]),
          new THREE.LineBasicMaterial({ color: 0xf87171 })
        )
      );
    }

    const hint = document.getElementById("vizCollisionHint");
    if (hint) {
      const lines = [];
      if (hit.label) lines.push(hit.label);
      if (hit.reason) lines.push(hit.reason);
      if (hit.obstacleId) lines.push("高亮障碍：" + hit.obstacleId);
      if (hit.hitType === "tool") lines.push("紫色长方体=工具碰撞包络（非连杆网格）");
      if (hit.hitType === "self") lines.push("自碰：检查连杆相对位置");
      hint.textContent = lines.filter(Boolean).join("\n");
      hint.hidden = !lines.length;
    }
    if (ee && ee.length >= 3) {
      fitCamera([[ee[0], ee[1], ee[2]]]);
    }
  }

  function setObstacles(obstacles, emit) {
    obstacleList = (obstacles || []).map(function (o) {
      return {
        id: o.id,
        type: o.type || "aabb",
        xyz: o.xyz || (o.pose && o.pose.xyz) || [0, 0, 0],
        rpy: o.rpy || (o.pose && o.pose.rpy) || [0, 0, 0],
        radius: o.radius,
        size: o.size,
        enabled: o.enabled !== false,
      };
    });
    redrawObstacles();
    if (emit !== false && typeof onObstaclesChange === "function") {
      onObstaclesChange(getObstacles());
    }
  }

  function getObstacles() {
    return obstacleList.map(function (o) {
      return {
        id: o.id,
        type: o.type,
        xyz: o.xyz.slice(),
        rpy: (o.rpy || [0, 0, 0]).slice(),
        radius: o.radius,
        size: o.size ? o.size.slice() : null,
        enabled: o.enabled !== false,
      };
    });
  }

  function setObstacleEnabled(id, enabled) {
    const hit = obstacleList.find(function (o) {
      return o.id === id;
    });
    if (!hit) return;
    hit.enabled = !!enabled;
    redrawObstacles();
    if (typeof onObstaclesChange === "function") onObstaclesChange(getObstacles());
  }

  function removeObstacle(id) {
    const before = obstacleList.length;
    obstacleList = obstacleList.filter(function (o) {
      return o.id !== id;
    });
    if (obstacleList.length === before) return false;
    redrawObstacles();
    if (typeof onObstaclesChange === "function") onObstaclesChange(getObstacles());
    setHint("已删除障碍物 " + id + " 并写回场景");
    return true;
  }

  function clearObstacles() {
    if (!obstacleList.length) return false;
    obstacleList = [];
    redrawObstacles();
    if (typeof onObstaclesChange === "function") onObstaclesChange(getObstacles());
    setHint("已清空障碍物并写回场景");
    return true;
  }

  function getObstacle(id) {
    const hit = obstacleList.find(function (o) {
      return o.id === id;
    });
    return hit ? getObstacles().find(function (o) { return o.id === id; }) : null;
  }

  function updateObstacle(origId, patch) {
    const idx = obstacleList.findIndex(function (o) {
      return o.id === origId;
    });
    if (idx < 0) return { ok: false, error: "障碍物不存在" };
    const nextId = String((patch && patch.id) || origId).trim();
    if (!nextId) return { ok: false, error: "id 不能为空" };
    if (nextId !== origId) {
      const clash = obstacleList.some(function (o, i) {
        return i !== idx && o.id === nextId;
      });
      if (clash) return { ok: false, error: "id 已存在: " + nextId };
    }
    const type = (patch && patch.type) || obstacleList[idx].type || "aabb";
    const xyz = (patch && patch.xyz) || obstacleList[idx].xyz;
    const rpy = (patch && patch.rpy) || obstacleList[idx].rpy || [0, 0, 0];
    if (!xyz || xyz.length < 3 || xyz.some(function (v) { return !isFinite(v); })) {
      return { ok: false, error: "xyz 无效" };
    }
    const updated = {
      id: nextId,
      type: type === "sphere" ? "sphere" : "aabb",
      xyz: [Number(xyz[0]), Number(xyz[1]), Number(xyz[2])],
      rpy: [Number(rpy[0]) || 0, Number(rpy[1]) || 0, Number(rpy[2]) || 0],
      radius: null,
      size: null,
      enabled: patch && patch.enabled != null ? !!patch.enabled : obstacleList[idx].enabled !== false,
    };
    if (updated.type === "sphere") {
      const r = Number(patch && patch.radius != null ? patch.radius : obstacleList[idx].radius);
      if (!isFinite(r) || r <= 0) return { ok: false, error: "radius 必须 > 0" };
      updated.radius = r;
    } else {
      const size = (patch && patch.size) || obstacleList[idx].size || [0.1, 0.1, 0.1];
      if (!size || size.length < 3 || size.some(function (v) { return !isFinite(v) || Number(v) <= 0; })) {
        return { ok: false, error: "size 无效" };
      }
      updated.size = [Number(size[0]), Number(size[1]), Number(size[2])];
    }
    obstacleList[idx] = updated;
    redrawObstacles();
    if (typeof onObstaclesChange === "function") onObstaclesChange(getObstacles());
    setHint("已更新障碍物 " + updated.id + " 并写回场景");
    return { ok: true, obstacle: updated };
  }

  function pickObstacleAt(clientX, clientY) {
    if (!renderer || !camera || !obstacleGroup) return null;
    const rect = renderer.domElement.getBoundingClientRect();
    pointer.x = ((clientX - rect.left) / rect.width) * 2 - 1;
    pointer.y = -((clientY - rect.top) / rect.height) * 2 + 1;
    raycaster.setFromCamera(pointer, camera);
    const hits = raycaster.intersectObjects(obstacleGroup.children, true);
    if (!hits.length) return null;
    let obj = hits[0].object;
    while (obj && !(obj.userData && obj.userData.obstacleId) && obj.parent) {
      obj = obj.parent;
    }
    return obj && obj.userData ? obj.userData.obstacleId : null;
  }

  function toolMaterial(mode) {
    const meshMode = mode === "mesh";
    return new THREE.MeshStandardMaterial({
      color: meshMode ? 0x38bdf8 : 0xe879f9,
      transparent: true,
      opacity: meshMode ? 0.55 : 0.48,
      depthWrite: false,
      metalness: 0.12,
      roughness: 0.4,
      side: THREE.DoubleSide,
    });
  }

  function addToolEdges(mesh, mode) {
    if (!mesh || !mesh.geometry) return;
    const edges = new THREE.LineSegments(
      new THREE.EdgesGeometry(mesh.geometry, 25),
      new THREE.LineBasicMaterial({
        color: mode === "mesh" ? 0x7dd3fc : 0xf5d0fe,
        transparent: true,
        opacity: 0.85,
      })
    );
    mesh.add(edges);
  }

  /** 4×4: planning/DH pose → Three.js (Mrt only; mirror_y is URDF-side). */
  function robotPoseMatrix(xyz, R) {
    const Mrt = new THREE.Matrix4().set(
      1, 0, 0, 0,
      0, 0, 1, 0,
      0, -1, 0, 0,
      0, 0, 0, 1
    );
    const Rm = new THREE.Matrix4().set(
      R[0][0], R[0][1], R[0][2], 0,
      R[1][0], R[1][1], R[1][2], 0,
      R[2][0], R[2][1], R[2][2], 0,
      0, 0, 0, 1
    );
    const Tm = new THREE.Matrix4().makeTranslation(xyz[0], xyz[1], xyz[2]);
    return new THREE.Matrix4().copy(Mrt).multiply(Tm).multiply(Rm);
  }

  function applyUrdfMirrorScale() {
    if (!urdfRobot) return;
    if (urdfMeta.mirror_y) urdfRobot.scale.set(1, -1, 1);
    else urdfRobot.scale.set(1, 1, 1);
    urdfRobot.updateMatrixWorld(true);
  }

  function findUrdfLink(names) {
    if (!urdfRobot) return null;
    const want = (names || []).map(function (n) {
      return String(n || "").toLowerCase();
    });
    let found = null;
    urdfRobot.traverse(function (obj) {
      if (found) return;
      const n = String(obj.name || "").toLowerCase();
      if (want.indexOf(n) >= 0) found = obj;
    });
    return found;
  }

  function clearToolMeshes() {
    if (toolMeshRoot && toolGroup) {
      toolGroup.remove(toolMeshRoot);
      disposeObject(toolMeshRoot);
    }
    toolMeshRoot = null;
    toolMeshKey = "";
  }

  function ensureToolStlGeoms(meshList, onReady) {
    const LoaderCtor =
      typeof STLLoader !== "undefined"
        ? STLLoader
        : THREE.STLLoader
          ? THREE.STLLoader
          : null;
    if (!LoaderCtor) {
      onReady(new Error("STLLoader unavailable"));
      return;
    }
    const urls = (meshList || [])
      .map(function (m) {
        return m && m.url ? String(m.url) : "";
      })
      .filter(Boolean);
    if (!urls.length) {
      onReady(new Error("no tool mesh urls"));
      return;
    }
    const pending = [];
    urls.forEach(function (url) {
      if (toolGeomCache[url]) return;
      pending.push(url);
    });
    if (!pending.length) {
      onReady(null);
      return;
    }
    const loader = new LoaderCtor();
    let left = pending.length;
    let failed = 0;
    pending.forEach(function (url) {
      loader.load(
        url,
        function (geom) {
          geom.computeVertexNormals();
          toolGeomCache[url] = geom;
          left -= 1;
          if (left <= 0) onReady(failed ? new Error("partial tool mesh load") : null);
        },
        undefined,
        function () {
          failed += 1;
          left -= 1;
          if (left <= 0) onReady(new Error("tool mesh load failed"));
        }
      );
    });
  }

  function buildToolMeshRoot(meshList) {
    const rootMesh = new THREE.Group();
    rootMesh.name = "toolMeshRoot";
    const mat = toolMaterial("mesh");
    (meshList || []).forEach(function (item) {
      const url = item && item.url ? String(item.url) : "";
      const geom = toolGeomCache[url];
      if (!geom) return;
      const mesh = new THREE.Mesh(geom, mat.clone());
      mesh.castShadow = false;
      mesh.receiveShadow = false;
      addToolEdges(mesh, "mesh");
      rootMesh.add(mesh);
    });
    return rootMesh;
  }

  function placeToolMeshRoot(xyz, R) {
    if (!toolMeshRoot) return;
    toolMeshRoot.matrixAutoUpdate = false;
    // Prefer URDF EOAT link so collision STL seats on the visible wrist.
    // mirror_y lives on the URDF root only; DH poses stay in planning frame.
    const eoat = findUrdfLink([
      "gripper_centor_link",
      "gripper_center_link",
      "efg_c65_link",
      "ft_kwr75_link",
      "Link6",
      "link6",
    ]);
    if (eoat) {
      eoat.updateWorldMatrix(true, false);
      const parent = toolMeshRoot.parent || toolGroup;
      if (parent) parent.updateWorldMatrix(true, false);
      const inv = new THREE.Matrix4();
      if (parent) inv.copy(parent.matrixWorld).invert();
      toolMeshRoot.matrix.copy(inv.multiply(eoat.matrixWorld));
      toolMeshRoot.updateMatrixWorld(true);
      return;
    }
    if (!xyz || !R) return;
    toolMeshRoot.matrix.copy(robotPoseMatrix(xyz, R));
    toolMeshRoot.updateMatrixWorld(true);
  }

  function drawToolMeshes(viz) {
    if (!toolGroup || !viz || !viz.meshes || !viz.meshes.length) return false;
    clearGroup(toolGroup);
    const key = (viz.meshes || [])
      .map(function (m) {
        return m.url || m.file || "";
      })
      .join("|");
    if (toolMeshRoot && toolMeshKey === key) {
      toolGroup.add(toolMeshRoot);
      placeToolMeshRoot(viz.xyz, viz.R);
      return true;
    }
    const token = ++toolMeshLoadToken;
    ensureToolStlGeoms(viz.meshes, function (err) {
      if (token !== toolMeshLoadToken) return;
      clearToolMeshes();
      if (err && !(viz.meshes || []).some(function (m) {
        return !!toolGeomCache[m.url];
      })) {
        // Absolute failure → keep empty; caller may fall back next frame via OBB.
        return;
      }
      toolMeshRoot = buildToolMeshRoot(viz.meshes);
      toolMeshKey = key;
      if (!toolMeshRoot.children.length) return;
      clearGroup(toolGroup);
      toolGroup.add(toolMeshRoot);
      placeToolMeshRoot(viz.xyz, viz.R);
    });
    // While loading, show nothing (avoid cyan AABB flash). Reuse cached group if same key mid-load.
    if (toolMeshRoot && toolMeshKey === key) {
      toolGroup.add(toolMeshRoot);
      placeToolMeshRoot(viz.xyz, viz.R);
    }
    return true;
  }

  function setUrdfEoatVisible(visible) {
    // When multi-part tool STLs (EFG fingers/tips) are drawn, hide URDF's
    // stub gripper body so fingertips are not covered by EFG-C65.v3 only-body mesh.
    if (!urdfRobot) return;
    const hideNames = {
      gripper_centor_link: 1,
      gripper_center_link: 1,
      ft_kwr75_link: 1,
      efg_c65_link: 1,
    };
    urdfRobot.traverse(function (obj) {
      const n = String(obj.name || "").toLowerCase();
      if (hideNames[n] || hideNames[String(obj.name || "")]) {
        obj.visible = !!visible;
      }
    });
  }

  function drawToolViz(viz, spheresFallback) {
    if (!toolGroup) return;
    if (!viz || !viz.enabled) {
      clearGroup(toolGroup);
      clearToolMeshes();
      setUrdfEoatVisible(true);
      return;
    }
    if (viz.shape === "meshes" && viz.mode === "mesh" && viz.meshes && viz.meshes.length) {
      setUrdfEoatVisible(false);
      drawToolMeshes(viz);
      return;
    }
    setUrdfEoatVisible(true);
    clearToolMeshes();
    clearGroup(toolGroup);
    const mode = "obb";
    const mat = toolMaterial(mode);
    // OBB envelope proxy (use_mesh off).
    if (viz && viz.shape === "box" && viz.xyz && viz.size && viz.R) {
      const sx = Math.max(Number(viz.size[0]) || 0.05, 0.01);
      const sy = Math.max(Number(viz.size[1]) || 0.05, 0.01);
      const sz = Math.max(Number(viz.size[2]) || 0.05, 0.01);
      const mesh = new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), mat);
      mesh.matrixAutoUpdate = false;
      mesh.matrix.copy(robotPoseMatrix(viz.xyz, viz.R));
      addToolEdges(mesh, mode);
      toolGroup.add(mesh);
      return;
    }
    if (viz && viz.p0 && viz.p1) {
      const a = robotToThree(viz.p0[0], viz.p0[1], viz.p0[2]);
      const b = robotToThree(viz.p1[0], viz.p1[1], viz.p1[2]);
      const mesh = cylinderBetween(a, b, Math.max(viz.radius || 0.04, 0.008), 0xe879f9);
      if (mesh) {
        mesh.material = mat;
        addToolEdges(mesh, mode);
        toolGroup.add(mesh);
      }
      return;
    }
    const s0 = (spheresFallback && spheresFallback[0]) || null;
    if (s0 && s0.xyz) {
      const c = robotToThree(s0.xyz[0], s0.xyz[1], s0.xyz[2]);
      const h = Math.max((s0.radius || 0.05) * 1.6, 0.06);
      const up = new THREE.Vector3(0, 1, 0);
      const a = c.clone().addScaledVector(up, -0.5 * h);
      const b = c.clone().addScaledVector(up, 0.5 * h);
      const mesh = cylinderBetween(a, b, Math.max((s0.radius || 0.04) * 0.45, 0.008), 0xe879f9);
      if (mesh) {
        mesh.material = mat;
        addToolEdges(mesh, mode);
        toolGroup.add(mesh);
      }
    }
  }

  function _eePoints(frameList) {
    return (frameList || [])
      .filter(function (f) {
        return f && f.ee;
      })
      .map(function (f) {
        return robotToThree(f.ee[0], f.ee[1], f.ee[2]);
      });
  }

  function drawPathPreview(frameList) {
    // Local-path layer: always replace previous local path (never touch traj/moveit).
    clearGroup(pathGroup);
    pathGroup.visible = showPathLine;
    const pts = _eePoints(frameList);
    if (pts.length < 1) return;
    if (pts.length >= 2) {
      const geom = new THREE.BufferGeometry().setFromPoints(pts);
      const mat = new THREE.LineDashedMaterial({
        color: 0x3dd6c6,
        dashSize: 0.04,
        gapSize: 0.025,
        linewidth: 2,
      });
      const line = new THREE.Line(geom, mat);
      line.computeLineDistances();
      pathGroup.add(line);
    }
    // Waypoint markers — geometric path nodes
    pts.forEach(function (p, i) {
      const r = i === 0 || i === pts.length - 1 ? 0.018 : 0.012;
      const sph = new THREE.Mesh(
        new THREE.SphereGeometry(r, 12, 10),
        new THREE.MeshStandardMaterial({
          color: i === 0 ? 0x4ade80 : i === pts.length - 1 ? 0x60a5fa : 0x3dd6c6,
          transparent: true,
          opacity: 0.92,
        })
      );
      sph.position.copy(p);
      pathGroup.add(sph);
    });
  }

  function clearOptimizeCompare() {
    if (!compareGroup) return;
    clearGroup(compareGroup);
  }

  /**
   * Overlay EE polylines for R5/R9 compare.
   * variants: [{ id, color, ee: [[x,y,z],...], visible?, showMarkers? }]
   * Replaces compare-layer content only — does not clear/hide local path/traj/MoveIt.
   */
  function setOptimizeCompare(variants, opts) {
    opts = opts || {};
    if (!compareGroup) return;
    clearGroup(compareGroup);
    const list = variants || [];
    list.forEach(function (v, vi) {
      if (!v) return;
      const ee = v.ee || [];
      const pts = ee
        .filter(function (p) {
          return p && p.length >= 3;
        })
        .map(function (p) {
          return robotToThree(p[0], p[1], p[2]);
        });
      if (pts.length < 2) return;
      const id = String(v.id || vi);
      const g = new THREE.Group();
      g.name = "compare:" + id;
      // r8_arm follows「本地路径」checkbox unless caller sets visible explicitly.
      if (v.visible != null) {
        g.visible = !!v.visible;
      } else if (id === "r8_arm") {
        g.visible = showPathLine;
      } else {
        g.visible = true;
      }
      const color = v.color != null ? Number(v.color) : 0x94a3b8;
      const geom = new THREE.BufferGeometry().setFromPoints(pts);
      let line;
      if (v.style === "solid") {
        line = new THREE.Line(
          geom,
          new THREE.LineBasicMaterial({ color: color, transparent: true, opacity: 0.95 })
        );
      } else {
        const mat = new THREE.LineDashedMaterial({
          color: color,
          dashSize: v.dashSize != null ? v.dashSize : 0.035,
          gapSize: v.gapSize != null ? v.gapSize : 0.02,
          transparent: true,
          opacity: 0.9,
        });
        line = new THREE.Line(geom, mat);
        line.computeLineDistances();
      }
      g.add(line);
      if (v.showMarkers !== false) {
        const step = Math.max(1, Math.floor(pts.length / 12));
        pts.forEach(function (p, i) {
          if (i !== 0 && i !== pts.length - 1 && i % step !== 0) return;
          const r = i === 0 || i === pts.length - 1 ? 0.014 : 0.008;
          const sph = new THREE.Mesh(
            new THREE.SphereGeometry(r, 10, 8),
            new THREE.MeshStandardMaterial({
              color: color,
              transparent: true,
              opacity: 0.85,
            })
          );
          sph.position.copy(p);
          g.add(sph);
        });
      }
      compareGroup.add(g);
    });
    compareGroup.visible = true;
    // hideMainPath is deprecated: compare must not hide/overwrite other layers.
    // Re-assert local path visibility from its own checkbox flag.
    if (pathGroup) pathGroup.visible = showPathLine;
  }

  function setOptimizeCompareVisibility(map) {
    if (!compareGroup || !map) return;
    compareGroup.children.forEach(function (ch) {
      const n = String(ch.name || "");
      if (n.indexOf("compare:") !== 0) return;
      const id = n.slice("compare:".length);
      if (Object.prototype.hasOwnProperty.call(map, id)) ch.visible = !!map[id];
    });
  }

  function clearMoveitPath() {
    if (!moveitGroup) return;
    clearGroup(moveitGroup);
  }

  /**
   * Draw MoveIt / RViz planned path on its own canvas layer.
   * Replaces MoveIt-layer content only — never clears local path/traj/compare.
   * ee: [[x,y,z], ...] in planning frame.
   */
  function setMoveitPath(ee, opts) {
    opts = opts || {};
    if (!moveitGroup) return;
    clearGroup(moveitGroup);
    const pts = (ee || [])
      .filter(function (p) {
        return p && p.length >= 3;
      })
      .map(function (p) {
        return robotToThree(p[0], p[1], p[2]);
      });
    if (pts.length < 2) {
      moveitGroup.visible = showMoveitLayer;
      return;
    }
    const color = opts.color != null ? Number(opts.color) : 0xc084fc;
    const geom = new THREE.BufferGeometry().setFromPoints(pts);
    const line = new THREE.Line(
      geom,
      new THREE.LineBasicMaterial({ color: color, transparent: true, opacity: 0.95 })
    );
    moveitGroup.add(line);
    const step = Math.max(1, Math.floor(pts.length / 16));
    pts.forEach(function (p, i) {
      if (i !== 0 && i !== pts.length - 1 && i % step !== 0) return;
      const r = i === 0 || i === pts.length - 1 ? 0.015 : 0.009;
      const sph = new THREE.Mesh(
        new THREE.SphereGeometry(r, 10, 8),
        new THREE.MeshStandardMaterial({
          color: color,
          transparent: true,
          opacity: 0.9,
        })
      );
      sph.position.copy(p);
      moveitGroup.add(sph);
    });
    // Always honor current MoveIt layer checkbox (do not force-show).
    moveitGroup.visible = showMoveitLayer;
  }

  function _applyRobotLayerVisible() {
    // Mesh and stick are mutually exclusive; never leave stick on under a loaded URDF.
    if (urdfRobot) {
      urdfRobot.visible = showRobotLayer;
      if (stickGroup) stickGroup.visible = false;
    } else if (stickGroup) {
      stickGroup.visible = showRobotLayer;
    }
    if (toolGroup) toolGroup.visible = showRobotLayer;
  }

  function _applySceneLayerVisible() {
    if (obstacleGroup) obstacleGroup.visible = showSceneLayer;
    if (draftGroup) draftGroup.visible = showSceneLayer;
    // Start/goal markers + collision callouts belong with the scene layer.
    if (poseGroup) poseGroup.visible = showSceneLayer;
    if (collisionHitGroup) collisionHitGroup.visible = showSceneLayer;
  }

  function setLayerVisibility(opts) {
    opts = opts || {};
    if (opts.local_path != null || opts.path != null) {
      showPathLine = !!(opts.local_path != null ? opts.local_path : opts.path);
      if (pathGroup) pathGroup.visible = showPathLine;
      // R8 arm-planner compare overlay rides with「本地路径」.
      if (compareGroup) {
        compareGroup.children.forEach(function (ch) {
          const n = String(ch.name || "");
          if (n === "compare:r8_arm" || n.indexOf("compare:r8_arm") === 0) {
            ch.visible = showPathLine;
          }
        });
      }
    }
    if (opts.local_traj != null || opts.traj != null) {
      showTrajLine = !!(opts.local_traj != null ? opts.local_traj : opts.traj);
      if (trajLineGroup) trajLineGroup.visible = showTrajLine;
    }
    if (opts.moveit != null) {
      showMoveitLayer = !!opts.moveit;
      if (moveitGroup) moveitGroup.visible = showMoveitLayer;
    }
    if (opts.robot != null) {
      showRobotLayer = !!opts.robot;
      _applyRobotLayerVisible();
    }
    if (opts.scene != null) {
      showSceneLayer = !!opts.scene;
      _applySceneLayerVisible();
    }
  }

  function drawTrajPreview(frameList) {
    // Local-traj layer: always replace previous local traj (never touch path/moveit).
    clearGroup(trajLineGroup);
    trajLineGroup.visible = showTrajLine;
    const pts = _eePoints(frameList);
    if (pts.length < 2) return;
    trajLineGroup.add(
      new THREE.Line(
        new THREE.BufferGeometry().setFromPoints(pts),
        new THREE.LineBasicMaterial({ color: 0xf0b429 })
      )
    );
  }

  function applyFrame(fr) {
    if (!fr) return;
    if (urdfRobot) paintUrdfJoints(fr.q);
    else drawStick(fr.links);
    drawToolViz(fr.tool_viz, fr.tool_spheres);
  }

  function findFrameByTime(list, t) {
    if (!list || !list.length) return null;
    if (t <= 0) return list[0];
    for (let i = 0; i < list.length; i++) {
      const ti = list[i].t != null ? Number(list[i].t) : i;
      if (ti >= t) return list[i];
    }
    return list[list.length - 1];
  }

  function redrawRouteLines() {
    drawPathPreview(pathFrames);
    drawTrajPreview(trajFrames.length ? trajFrames : []);
    pathGroup.visible = showPathLine;
    trajLineGroup.visible = showTrajLine;
  }

  function fitCamera(links, opts) {
    opts = opts || {};
    // padding: larger → arm smaller in frame (recording uses ~1.35)
    const pad = opts.padding != null ? Number(opts.padding) : 0.55;
    const includeObstacles = opts.includeObstacles !== false;
    const includeRoutes = !!opts.includeRoutes;
    const box = new THREE.Box3();
    let has = false;
    (links || []).forEach(function (p) {
      box.expandByPoint(robotToThree(p[0], p[1], p[2]));
      has = true;
    });
    if (urdfRobot) {
      box.expandByObject(urdfRobot);
      has = true;
    }
    if (toolGroup && toolGroup.children.length) {
      box.expandByObject(toolGroup);
      has = true;
    }
    if (includeObstacles && obstacleGroup && obstacleGroup.children.length) {
      box.expandByObject(obstacleGroup);
      has = true;
    }
    // Explicit obstacle AABBs (in case meshes not yet in group)
    if (includeObstacles && obstacleList && obstacleList.length) {
      obstacleList.forEach(function (obs) {
        if (obs && obs.enabled === false) return;
        const xyz = obs.xyz || [0, 0, 0];
        const p = robotToThree(xyz[0], xyz[1], xyz[2]);
        box.expandByPoint(p);
        if (obs.type === "sphere") {
          const r = Math.max(Number(obs.radius) || 0.05, 0.01);
          box.expandByPoint(p.clone().add(new THREE.Vector3(r, r, r)));
          box.expandByPoint(p.clone().add(new THREE.Vector3(-r, -r, -r)));
        } else {
          const size = obs.size || [0.1, 0.1, 0.1];
          const hx = 0.5 * Math.max(Number(size[0]) || 0.1, 0.01);
          const hy = 0.5 * Math.max(Number(size[1]) || 0.1, 0.01);
          const hz = 0.5 * Math.max(Number(size[2]) || 0.1, 0.01);
          // robot (x,y,z) → three (x,z,-y)
          box.expandByPoint(robotToThree(xyz[0] + hx, xyz[1] + hy, xyz[2] + hz));
          box.expandByPoint(robotToThree(xyz[0] - hx, xyz[1] - hy, xyz[2] - hz));
        }
        has = true;
      });
    }
    if (includeRoutes) {
      if (pathGroup && pathGroup.children.length) {
        box.expandByObject(pathGroup);
        has = true;
      }
      if (trajLineGroup && trajLineGroup.children.length) {
        box.expandByObject(trajLineGroup);
        has = true;
      }
    }
    if (!has || box.isEmpty()) return;
    const size = new THREE.Vector3();
    const center = new THREE.Vector3();
    box.getSize(size);
    box.getCenter(center);
    const radius = Math.max(size.length() * Math.max(pad, 0.35), 0.85);
    controls.target.copy(center);
    // Slightly farther / higher so workspace + obstacles stay in frame
    camera.position.set(
      center.x + radius * 1.2,
      center.y + radius * 0.95,
      center.z + radius * 1.2
    );
    camera.near = Math.max(0.01, radius / 100);
    camera.far = Math.max(50, radius * 25);
    camera.updateProjectionMatrix();
    controls.update();
    cameraFitted = true;
  }

  function resetViewLock() {
    userLockedView = false;
    cameraFitted = false;
  }

  /** Kept for API compat; does not move camera once the user owns the view. */
  function ensureToolInView() {
    return;
  }

  function resolveUrdfJoint(name) {
    if (!urdfRobot || !urdfRobot.joints || !name) return null;
    if (urdfRobot.joints[name]) return urdfRobot.joints[name];
    const keys = Object.keys(urdfRobot.joints);
    const low = String(name).toLowerCase();
    for (let i = 0; i < keys.length; i++) {
      if (String(keys[i]).toLowerCase() === low) return urdfRobot.joints[keys[i]];
    }
    return null;
  }

  function paintUrdfJoints(q) {
    if (!urdfRobot || !urdfRobot.joints || !q) return 0;
    const names = urdfMeta.joint_names || [];
    const offs = urdfMeta.joint_offset_rad || [];
    const signs = urdfMeta.joint_signs || [];
    let n = 0;
    for (let i = 0; i < Math.min(6, q.length, names.length); i++) {
      const joint = resolveUrdfJoint(names[i]);
      if (!joint || typeof joint.setJointValue !== "function") continue;
      if (joint.limit && Number(joint.limit.lower) === 0 && Number(joint.limit.upper) === 0) {
        const soft = (363 * Math.PI) / 180;
        joint.limit.lower = -soft;
        joint.limit.upper = soft;
      }
      // sensors-arm Cell A: q_urdf = sign * (q_machine - offset)
      const off = offs[i] == null ? 0 : Number(offs[i]);
      const sign = signs[i] == null ? 1 : Number(signs[i]);
      joint.setJointValue(sign * (Number(q[i]) - off));
      n += 1;
    }
    urdfRobot.updateMatrixWorld(true);
    return n;
  }

  function clearUrdf() {
    if (urdfRobot) {
      scene.remove(urdfRobot);
      disposeObject(urdfRobot);
      urdfRobot = null;
    }
  }

  function notifyUrdfReady() {
    const waiters = urdfReadyWaiters.slice();
    urdfReadyWaiters = [];
    waiters.forEach(function (fn) {
      try {
        fn();
      } catch (_) {}
    });
  }

  function whenUrdfReady(timeoutMs) {
    timeoutMs = timeoutMs == null ? 12000 : timeoutMs;
    if (urdfRobot) return Promise.resolve(true);
    if (!pendingUrdf) return Promise.resolve(false);
    return new Promise(function (resolve) {
      let done = false;
      const finish = function (ok) {
        if (done) return;
        done = true;
        resolve(!!ok);
      };
      urdfReadyWaiters.push(function () {
        finish(true);
      });
      setTimeout(function () {
        finish(!!urdfRobot);
      }, timeoutMs);
    });
  }

  function whenToolMeshReady(timeoutMs) {
    timeoutMs = timeoutMs == null ? 8000 : timeoutMs;
    return new Promise(function (resolve) {
      const t0 = Date.now();
      (function tick() {
        if (toolMeshRoot && toolMeshRoot.children && toolMeshRoot.children.length) {
          resolve(true);
          return;
        }
        if (Date.now() - t0 >= timeoutMs) {
          resolve(!!(toolMeshRoot && toolMeshRoot.children && toolMeshRoot.children.length));
          return;
        }
        setTimeout(tick, 120);
      })();
    });
  }

  function loadUrdf(url) {
    if (!url) return;
    if (typeof URDFLoader === "undefined") {
      setHint("URDFLoader 未加载，使用连杆近似显示");
      notifyUrdfReady();
      return;
    }
    if (pendingUrdf === url && urdfRobot) {
      applyUrdfMirrorScale();
      notifyUrdfReady();
      return;
    }
    pendingUrdf = url;
    const token = ++loadToken;
    setHint("加载 URDF: " + url + " …");
    setVizLoading(true, "正在加载网格模型…");
    setVizEmpty(false);
    const loader = new URDFLoader();
    const pathOnly = String(url).split("?")[0];
    loader.workingPath = pathOnly.replace(/[^/]+$/, "");
    loader.load(
      url,
      function (robot) {
        if (token !== loadToken) return;
        clearUrdf();
        robot.rotation.x = -Math.PI / 2;
        urdfRobot = robot;
        applyUrdfMirrorScale();
        robot.traverse(function (obj) {
          if (obj.isMesh) {
            obj.castShadow = false;
            obj.receiveShadow = false;
            if (obj.material) {
              const mats = Array.isArray(obj.material) ? obj.material : [obj.material];
              mats.forEach(function (m) {
                if (m && m.color) m.metalness = 0.15;
              });
            }
          }
        });
        scene.add(urdfRobot);
        stickGroup.visible = false;
        _applyRobotLayerVisible();
        setVizLoading(false);
        setVizEmpty(false);
        setHint("已加载网格 " + pathOnly + " · 拖拽旋转 / 滚轮缩放");
        notifyUrdfReady();
        // Prefer last explicit display pose (e.g. start_q preview with preserveRoutes).
        // Falling back to playback `frames` alone left the mesh at URDF zeros after load.
        const paintFr =
          lastDisplayFrame ||
          (frames.length ? frames[frameIndex] || frames[0] : null);
        if (paintFr) {
          applyFrame(paintFr);
          if (!userLockedView && !cameraFitted && paintFr.links) {
            fitCamera(paintFr.links);
          }
        }
      },
      undefined,
      function (err) {
        if (token !== loadToken) return;
        setVizLoading(false);
        setVizEmpty(false);
        setHint("URDF 失败，改用连杆显示: " + (err && err.message ? err.message : err));
        stickGroup.visible = showRobotLayer;
        _applyRobotLayerVisible();
        notifyUrdfReady();
      }
    );
  }

  function makePoseMarker(pose, color, kind) {
    // kind: "start" → solid sphere; "goal" → octahedron (diamond). No canvas text.
    const g = new THREE.Group();
    const xyz = (pose && pose.xyz) || [0, 0, 0];
    const rpy = (pose && pose.rpy) || [0, 0, 0];
    const pos = robotToThree(xyz[0], xyz[1], xyz[2]);
    g.position.copy(pos);

    const e = new THREE.Euler(rpy[0], rpy[1], rpy[2], "XYZ");
    const qRobot = new THREE.Quaternion().setFromEuler(e);
    const qMap = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -Math.PI / 2);
    g.quaternion.copy(qMap).multiply(qRobot);

    // Pose-local AxesHelper (RGB=XYZ in marker frame) + letter labels.
    const axisLen = 0.12;
    g.add(new THREE.AxesHelper(axisLen));
    const labX = makeAxisLabel("X", "#ff6b6b", 0.045);
    labX.position.set(axisLen * 1.15, 0, 0);
    const labY = makeAxisLabel("Y", "#6ee7a8", 0.045);
    labY.position.set(0, axisLen * 1.15, 0);
    const labZ = makeAxisLabel("Z", "#7dd3fc", 0.045);
    labZ.position.set(0, 0, axisLen * 1.15);
    g.add(labX);
    g.add(labY);
    g.add(labZ);
    const mat = new THREE.MeshStandardMaterial({
      color: color,
      emissive: color,
      emissiveIntensity: 0.28,
      metalness: 0.1,
      roughness: 0.35,
    });
    let body;
    if (kind === "goal") {
      body = new THREE.Mesh(new THREE.OctahedronGeometry(0.034, 0), mat);
    } else {
      body = new THREE.Mesh(new THREE.SphereGeometry(0.028, 18, 14), mat);
    }
    g.add(body);
    // Thin ring in local XY for extra distinction (goal only).
    if (kind === "goal") {
      const ring = new THREE.Mesh(
        new THREE.TorusGeometry(0.048, 0.004, 8, 28),
        new THREE.MeshStandardMaterial({
          color: color,
          emissive: color,
          emissiveIntensity: 0.15,
          transparent: true,
          opacity: 0.85,
        })
      );
      ring.rotation.x = Math.PI / 2;
      g.add(ring);
    }
    return g;
  }

  function setEndpointPoses(startPose, goalPose) {
    if (!poseGroup) return;
    clearGroup(poseGroup);
    if (startPose && startPose.xyz) {
      poseGroup.add(makePoseMarker(startPose, 0x4ade80, "start"));
    }
    if (goalPose && goalPose.xyz) {
      poseGroup.add(makePoseMarker(goalPose, 0x60a5fa, "goal"));
    }
  }

  function hitDrawPlane(clientX, clientY) {
    if (!renderer || !camera) return null;
    const rect = renderer.domElement.getBoundingClientRect();
    pointer.x = ((clientX - rect.left) / rect.width) * 2 - 1;
    pointer.y = -((clientY - rect.top) / rect.height) * 2 + 1;
    raycaster.setFromCamera(pointer, camera);
    const plane = new THREE.Plane(new THREE.Vector3(0, 1, 0), -drawHeight);
    const hit = new THREE.Vector3();
    if (!raycaster.ray.intersectPlane(plane, hit)) return null;
    return threeToRobot(hit);
  }

  function clearDraft() {
    clearGroup(draftGroup);
  }

  function showDraft(obs) {
    clearDraft();
    if (!obs) return;
    draftGroup.add(makeObstacleMesh(obs, true));
  }

  function uniqueObstacleId(prefix) {
    const base = prefix || "obs";
    let n = 1;
    const ids = {};
    obstacleList.forEach(function (o) {
      ids[o.id] = true;
    });
    while (ids[base + "_" + n]) n += 1;
    return base + "_" + n;
  }

  function commitObstacle(obs) {
    obstacleList.push(obs);
    redrawObstacles();
    clearDraft();
    if (typeof onObstaclesChange === "function") onObstaclesChange(getObstacles());
    setHint("已添加障碍物 " + obs.id + " · 可在弹窗中改参数");
    if (typeof onObstaclePick === "function") onObstaclePick(obs.id);
  }

  function bindDrawEvents(el) {
    el.addEventListener("pointerdown", function (ev) {
      if (ev.button !== 0) return;
      if (drawMode === "orbit") {
        pickDown = { x: ev.clientX, y: ev.clientY };
        return;
      }
      const xyz = hitDrawPlane(ev.clientX, ev.clientY);
      if (!xyz) return;
      drawing = true;
      drawStart = xyz;
      controls.enabled = false;
      el.setPointerCapture(ev.pointerId);
      showDraft({
        id: "draft",
        type: drawMode,
        xyz: xyz,
        enabled: true,
        radius: 0.04,
        size: [0.08, 0.08, 0.08],
      });
      ev.preventDefault();
    });
    el.addEventListener("pointermove", function (ev) {
      if (!drawing || !drawStart) return;
      const xyz = hitDrawPlane(ev.clientX, ev.clientY);
      if (!xyz) return;
      const dx = xyz[0] - drawStart[0];
      const dy = xyz[1] - drawStart[1];
      if (drawMode === "sphere") {
        const r = Math.max(0.03, Math.sqrt(dx * dx + dy * dy));
        showDraft({
          id: "draft",
          type: "sphere",
          xyz: drawStart.slice(),
          radius: r,
          enabled: true,
        });
      } else {
        const sx = Math.max(0.06, Math.abs(dx) * 2);
        const sy = Math.max(0.06, Math.abs(dy) * 2);
        const sz = Math.max(0.06, drawHeight);
        showDraft({
          id: "draft",
          type: "aabb",
          xyz: [
            drawStart[0] + dx * 0.5,
            drawStart[1] + dy * 0.5,
            drawHeight * 0.5,
          ],
          size: [sx, sy, sz],
          enabled: true,
        });
      }
      ev.preventDefault();
    });
    el.addEventListener("pointerup", function (ev) {
      if (drawMode === "orbit" && pickDown) {
        const dx = ev.clientX - pickDown.x;
        const dy = ev.clientY - pickDown.y;
        pickDown = null;
        if (dx * dx + dy * dy < 36 && typeof onObstaclePick === "function") {
          const id = pickObstacleAt(ev.clientX, ev.clientY);
          if (id) onObstaclePick(id);
        }
        return;
      }
      if (!drawing) return;
      drawing = false;
      controls.enabled = drawMode === "orbit";
      try {
        el.releasePointerCapture(ev.pointerId);
      } catch (_) {}
      clearDraft();
      if (!drawStart) return;
      const xyz = hitDrawPlane(ev.clientX, ev.clientY) || drawStart;
      const dx = xyz[0] - drawStart[0];
      const dy = xyz[1] - drawStart[1];
      if (drawMode === "sphere") {
        const r = Math.max(0.03, Math.sqrt(dx * dx + dy * dy) || 0.05);
        commitObstacle({
          id: uniqueObstacleId("sphere"),
          type: "sphere",
          xyz: [drawStart[0], drawStart[1], drawHeight],
          rpy: [0, 0, 0],
          radius: r,
          size: null,
          enabled: true,
        });
      } else if (drawMode === "aabb") {
        const sx = Math.max(0.06, Math.abs(dx) * 2 || 0.1);
        const sy = Math.max(0.06, Math.abs(dy) * 2 || 0.1);
        const sz = Math.max(0.06, drawHeight);
        commitObstacle({
          id: uniqueObstacleId("box"),
          type: "aabb",
          xyz: [
            drawStart[0] + dx * 0.5,
            drawStart[1] + dy * 0.5,
            sz * 0.5,
          ],
          rpy: [0, 0, 0],
          radius: null,
          size: [sx, sy, sz],
          enabled: true,
        });
      }
      drawStart = null;
      ev.preventDefault();
    });
  }

  function setDrawMode(mode) {
    drawMode = mode || "orbit";
    drawing = false;
    drawStart = null;
    clearDraft();
    if (controls) controls.enabled = drawMode === "orbit";
    if (drawMode === "orbit") {
      setHint("拖拽旋转 · 滚轮缩放 · 可调播放速度");
    } else if (drawMode === "sphere") {
      setHint("球障碍：在高度平面上按下并拖出半径后松手");
    } else {
      setHint("盒障碍：在高度平面上拖出底面尺寸后松手");
    }
  }

  function setDrawHeight(h) {
    drawHeight = Math.max(0.01, Number(h) || 0.12);
  }

  function setPlaybackSpeed(speed) {
    playbackSpeed = Math.max(0.1, Math.min(8, Number(speed) || 1));
  }

  function setPaused(paused) {
    playbackPaused = !!paused;
  }

  function restartPlayback() {
    frameIndex = 0;
    playTime = 0;
    lastTick = 0;
    lastAnimWall = 0;
    if (frames[0]) applyFrame(frames[0]);
    emitPlaybackProgress();
  }

  function getPlaybackProgress() {
    const timed =
      playMode === "trajectory" &&
      trajFrames.length > 1 &&
      trajFrames[0].t != null;
    let progress = 0;
    let t = 0;
    let duration = 0;
    if (timed) {
      duration = trajDuration > 1e-9 ? trajDuration : Number(trajFrames[trajFrames.length - 1].t) || 0;
      t = playTime;
      progress = duration > 1e-9 ? Math.min(1, Math.max(0, playTime / duration)) : 0;
    } else if (frames.length > 1) {
      duration = frames.length;
      t = frameIndex;
      progress = frameIndex / (frames.length - 1);
    } else if (frames.length === 1) {
      progress = 1;
      duration = 1;
    }
    return {
      progress: progress,
      t: t,
      duration: duration,
      paused: playbackPaused,
      source: playMode,
      nFrames: frames.length,
      timed: timed,
    };
  }

  function emitPlaybackProgress() {
    if (typeof onPlaybackProgress === "function") {
      try {
        onPlaybackProgress(getPlaybackProgress());
      } catch (_) {}
    }
  }

  function showTrajectory(data, opts) {
    // Legacy single-list API — treat as path preview + play source.
    opts = opts || {};
    const list = (data && data.frames) || [];
    showWorkspace({
      path_frames: list,
      traj_frames: [],
      frames: list,
      obstacles: data && data.obstacles,
      urdf: data && data.urdf,
      start_pose: data && data.start_pose,
      goal_pose: data && data.goal_pose,
      tool: data && data.tool,
    }, opts);
  }

  function showWorkspace(data, opts) {
    opts = opts || {};
    // Layer isolation:
    // - preserveRoutes: pose/meta only (do not touch local path/traj)
    // - else: replace local path + local traj together (same「本地」结果相互覆盖)
    // - never clear/replace MoveIt or compare layers here
    const preserveRoutes = !!opts.preserveRoutes;
    const previewFrames =
      (data && data.path_frames) ||
      (data && data.frames) ||
      (data && data.traj_frames) ||
      [];

    if (!preserveRoutes) {
      pathFrames = (data && data.path_frames) || [];
      trajFrames = (data && data.traj_frames) || [];
      if (!pathFrames.length && data && data.frames) pathFrames = data.frames;
      // Playback source: timed trajectory when available.
      if (playMode === "trajectory" && trajFrames.length) {
        frames = trajFrames;
      } else if (pathFrames.length) {
        frames = pathFrames;
      } else {
        frames = trajFrames;
      }
      frameIndex = 0;
      playTime = 0;
      lastAnimWall = 0;
      trajDuration = 0;
      if (data && data.trajectory && data.trajectory.duration != null) {
        trajDuration = Number(data.trajectory.duration) || 0;
      } else if (trajFrames.length && trajFrames[trajFrames.length - 1].t != null) {
        trajDuration = Number(trajFrames[trajFrames.length - 1].t) || 0;
      }
    }

    if (data && data.obstacles) setObstacles(data.obstacles, false);
    if (!preserveRoutes) redrawRouteLines();
    // Re-assert each layer's own visibility — do not force-hide other layers.
    if (pathGroup) pathGroup.visible = showPathLine;
    if (trajLineGroup) trajLineGroup.visible = showTrajLine;
    if (moveitGroup) moveitGroup.visible = showMoveitLayer;

    if (data) {
      urdfMeta = {
        joint_names:
          data.joint_names && data.joint_names.length
            ? data.joint_names
            : ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"],
        joint_offset_rad: data.joint_offset_rad || [0, 0, 0, 0, 0, 0],
        joint_signs: data.joint_signs || [1, 1, 1, 1, 1, 1],
        mirror_y: !!data.mirror_y,
      };
      applyUrdfMirrorScale();
    }

    const poseFrame = preserveRoutes
      ? previewFrames[0] || null
      : frames.length
        ? frames[0]
        : null;

    if (poseFrame) {
      lastDisplayFrame = poseFrame;
      applyFrame(poseFrame);
      // Keep already-loaded STL/URDF when caller omits / leaves `urdf` undefined
      // (R8 MoveIt overlay used to wipe meshes by redrawing without urdf).
      // Only explicit null/"" clears mesh and falls back to stick figure.
      if (data && data.urdf) {
        loadUrdf(data.urdf);
      } else if (data && (data.urdf === null || data.urdf === "")) {
        clearUrdf();
        pendingUrdf = null;
      }
      if (urdfRobot && poseFrame.q) {
        paintUrdfJoints(poseFrame.q);
      }
      _applyRobotLayerVisible();
      const forceFit = !!opts.fitCamera;
      const keep =
        !forceFit &&
        (opts.keepCamera === true || userLockedView || cameraFitted);
      if (!keep) {
        fitCamera(poseFrame.links, {
          includeObstacles: true,
          includeRoutes: true,
          padding: opts.fitPadding != null ? opts.fitPadding : 0.7,
        });
      }

      if (!preserveRoutes) {
        const nPath = pathFrames.length;
        const nTraj = trajFrames.length;
        if (nTraj > 0) {
          setHint(
            "路径 " +
              nPath +
              " 路点（青虚线）· 轨迹 " +
              nTraj +
              " 采样（琥珀实线）· 播放跟真实轨迹时间"
          );
        } else if (nPath > 0) {
          setHint("路径 " + nPath + " 路点 · 尚无时间轨迹");
        }
      }
    } else if (!preserveRoutes) {
      drawToolViz(null, []);
      _applyRobotLayerVisible();
    } else {
      _applyRobotLayerVisible();
    }
    _applySceneLayerVisible();
    if (data && (data.start_pose || data.goal_pose)) {
      setEndpointPoses(data.start_pose, data.goal_pose);
      _applySceneLayerVisible();
    }
  }

  function setPlayMode(mode) {
    playMode = mode === "path" ? "path" : "trajectory";
    if (playMode === "trajectory" && trajFrames.length) frames = trajFrames;
    else if (pathFrames.length) frames = pathFrames;
    else frames = trajFrames;
    frameIndex = 0;
    playTime = 0;
    if (frames[0]) applyFrame(frames[0]);
  }

  function setRouteVisibility(opts) {
    opts = opts || {};
    if (opts.path != null) showPathLine = !!opts.path;
    if (opts.traj != null) showTrajLine = !!opts.traj;
    if (opts.moveit != null) showMoveitLayer = !!opts.moveit;
    if (opts.robot != null) showRobotLayer = !!opts.robot;
    if (opts.scene != null) showSceneLayer = !!opts.scene;
    redrawRouteLines();
    if (pathGroup) pathGroup.visible = showPathLine;
    if (trajLineGroup) trajLineGroup.visible = showTrajLine;
    if (moveitGroup) moveitGroup.visible = showMoveitLayer;
    if (compareGroup) {
      compareGroup.children.forEach(function (ch) {
        const n = String(ch.name || "");
        if (n === "compare:r8_arm" || n.indexOf("compare:r8_arm") === 0) {
          ch.visible = showPathLine;
        }
      });
    }
    _applyRobotLayerVisible();
    _applySceneLayerVisible();
  }

  function frameIntervalMs() {
    return 70 / playbackSpeed;
  }

  function animate(t) {
    requestAnimationFrame(animate);
    const wallDt = lastAnimWall ? (t - lastAnimWall) / 1000 : 0;
    lastAnimWall = t;

    if (!playbackPaused && frames.length > 1) {
      const timed =
        playMode === "trajectory" &&
        trajFrames.length > 1 &&
        trajFrames[0].t != null;
      if (timed) {
        const dur = trajDuration > 1e-9 ? trajDuration : trajFrames[trajFrames.length - 1].t || 1;
        playTime += wallDt * playbackSpeed;
        if (playTime > dur) playTime = playTime % dur;
        const fr = findFrameByTime(trajFrames, playTime);
        if (fr) applyFrame(fr);
      } else if (t - lastTick > frameIntervalMs()) {
        lastTick = t;
        frameIndex = (frameIndex + 1) % frames.length;
        applyFrame(frames[frameIndex]);
      }
      emitPlaybackProgress();
    }
    if (controls) controls.update();
    if (renderer && scene && camera) renderer.render(scene, camera);
  }

  const CAM_PRESETS = {
    // Relative to the fitted canvas view (offset azim deg / elev deg / dist scale)
    iso: { dAzim: 0, dElev: 0, distScale: 1 },
    front: { dAzim: -90, dElev: -8, distScale: 1.05 },
    side: { dAzim: 90, dElev: -8, distScale: 1.05 },
    top: { dAzim: 0, dElev: 55, distScale: 1.15 },
    rear: { dAzim: 180, dElev: -8, distScale: 1.05 },
  };

  function setCameraFromBase(base, cam, target) {
    if (!camera || !controls || !base) return;
    const t = target || base.target.clone();
    const dAzim = ((cam.dAzim != null ? cam.dAzim : 0) * Math.PI) / 180;
    const dElev = ((cam.dElev != null ? cam.dElev : 0) * Math.PI) / 180;
    const scale = cam.distScale != null ? cam.distScale : 1;
    let elev = base.elev + dElev;
    // keep away from poles
    const lim = Math.PI / 2 - 0.08;
    if (elev > lim) elev = lim;
    if (elev < -lim) elev = -lim;
    const azim = base.azim + dAzim;
    const dist = Math.max(0.2, base.dist * scale);
    camera.position.set(
      t.x + dist * Math.cos(elev) * Math.sin(azim),
      t.y + dist * Math.sin(elev),
      t.z + dist * Math.cos(elev) * Math.cos(azim)
    );
    controls.target.copy(t);
    camera.lookAt(t);
    controls.update();
  }

  function snapshotCameraBase() {
    if (!camera || !controls) return null;
    const t = controls.target.clone();
    const offset = camera.position.clone().sub(t);
    const dist = Math.max(offset.length(), 0.2);
    const elev = Math.asin(Math.max(-1, Math.min(1, offset.y / dist)));
    const azim = Math.atan2(offset.x, offset.z);
    return { target: t, dist: dist, elev: elev, azim: azim };
  }

  /**
   * Offline multi-cam capture of the live Three.js canvas (true WYSIWYG).
   * Returns Promise<{frames: Blob[], width, height, fps}> JPEG blobs for encode API.
   */
  function capturePlaybackFrames(opts) {
    opts = opts || {};
    return new Promise(function (resolve, reject) {
      if (!renderer || !camera || !frames.length) {
        reject(new Error("画布未就绪或无播放帧"));
        return;
      }
      const camIds = (opts.cameras && opts.cameras.length ? opts.cameras : ["iso"]).slice(0, 4);
      const cams = camIds.map(function (id) {
        if (typeof id === "string") return { id: id, ...(CAM_PRESETS[id] || CAM_PRESETS.iso) };
        return Object.assign({ id: "cam" }, CAM_PRESETS.iso, id);
      });
      const fps = Math.max(1, Number(opts.fps) || 24);
      const speed = Math.max(0.05, Number(opts.speed) || 1);
      const layout = opts.layout === "sequence" ? "sequence" : "grid";
      const wasPaused = playbackPaused;
      setPaused(true);

      const savedPos = camera.position.clone();
      const savedTarget = controls.target.clone();

      // Build sample list (mirrors server sampling)
      const timed =
        playMode === "trajectory" &&
        trajFrames.length > 1 &&
        trajFrames[0].t != null;
      const srcFrames = frames;
      let samples = [];
      if (timed) {
        const dur = trajDuration > 1e-9 ? trajDuration : Number(trajFrames[trajFrames.length - 1].t) || 1;
        const wall = dur / speed;
        const n = Math.max(2, Math.min(Math.floor((opts.maxDurationS || 60) * fps), Math.floor(wall * fps) + 1));
        for (let i = 0; i < n; i++) {
          const t = (dur * i) / (n - 1);
          samples.push(findFrameByTime(trajFrames, t) || srcFrames[0]);
        }
      } else {
        const step = Math.max(1, Math.round(speed));
        for (let i = 0; i < srcFrames.length; i += step) samples.push(srcFrames[i]);
        if (samples[samples.length - 1] !== srcFrames[srcFrames.length - 1]) {
          samples.push(srcFrames[srcFrames.length - 1]);
        }
      }
      if (!samples.length) samples = [srcFrames[0]];

      const rows = cams.length <= 1 ? 1 : cams.length === 2 ? 1 : 2;
      const cols = cams.length <= 1 ? 1 : cams.length === 2 ? 2 : 2;
      // Higher default output + supersample for sharper panels
      const outTargetW = Math.max(960, Number(opts.width) || 1920);
      const outTargetH = Math.max(540, Number(opts.height) || 1080);
      const pw = Math.max(480, Math.floor(outTargetW / cols));
      const ph = Math.max(360, Math.floor(outTargetH / rows));
      const outW = layout === "grid" ? pw * cols : pw;
      const outH = layout === "grid" ? ph * rows : ph;
      // 1.5× supersample: sharper than 1×, much faster than 2× for multicam
      const ss = Math.max(1, Math.min(2, Number(opts.supersample) || 1.5));
      const canvas2d = document.createElement("canvas");
      canvas2d.width = outW;
      canvas2d.height = outH;
      const ctx = canvas2d.getContext("2d");
      ctx.imageSmoothingEnabled = true;
      ctx.imageSmoothingQuality = "high";
      const frameBlobs = [];

      const savedBg = scene.background ? scene.background.clone() : null;
      const savedPR = renderer.getPixelRatio ? renderer.getPixelRatio() : 1;
      const savedClear = renderer.getClearColor
        ? renderer.getClearColor(new THREE.Color())
        : null;
      const boostLights = [];
      const matBackup = [];
      // Mid capture exposure (~halfway between prior dark ~116 and bright ~149)
      const captureBg = 0x526882;
      scene.background = new THREE.Color(captureBg);
      if (renderer.setClearColor) renderer.setClearColor(captureBg, 1);
      renderer.setPixelRatio(Math.min(2, Math.max(savedPR, 1.75)));
      const hemi = new THREE.HemisphereLight(0xffffff, 0x64748b, 1.0);
      const fill = new THREE.DirectionalLight(0xffffff, 0.9);
      fill.position.set(-1.4, 1.6, -1.0);
      const key2 = new THREE.DirectionalLight(0xfffaf0, 0.8);
      key2.position.set(0.6, 2.4, 1.8);
      const amb2 = new THREE.AmbientLight(0xffffff, 0.55);
      [hemi, fill, key2, amb2].forEach(function (L) {
        scene.add(L);
        boostLights.push(L);
      });
      // Lift mesh materials so grey STL is readable on video players
      scene.traverse(function (obj) {
        if (!obj.isMesh || !obj.material) return;
        const mats = Array.isArray(obj.material) ? obj.material : [obj.material];
        mats.forEach(function (m) {
          if (!m) return;
          matBackup.push({
            m: m,
            color: m.color ? m.color.clone() : null,
            emissive: m.emissive ? m.emissive.clone() : null,
            emissiveIntensity: m.emissiveIntensity,
            metalness: m.metalness,
            roughness: m.roughness,
          });
          if (m.color) m.color.offsetHSL(0, 0, 0.07);
          if (m.emissive) {
            m.emissive.setHex(0x1a2030);
            if (m.emissiveIntensity != null) m.emissiveIntensity = Math.max(m.emissiveIntensity || 0, 0.22);
          }
          if (m.metalness != null) m.metalness = Math.min(m.metalness, 0.25);
          if (m.roughness != null) m.roughness = Math.max(m.roughness || 0.4, 0.55);
          m.needsUpdate = true;
        });
      });

      function readPanel() {
        renderer.setSize(pw * ss, ph * ss, false);
        camera.aspect = pw / ph;
        camera.updateProjectionMatrix();
        if (controls) controls.update();
        renderer.render(scene, camera);
        return renderer.domElement;
      }

      function finish() {
        boostLights.forEach(function (L) {
          scene.remove(L);
          if (L.dispose) L.dispose();
        });
        matBackup.forEach(function (b) {
          if (b.color && b.m.color) b.m.color.copy(b.color);
          if (b.emissive && b.m.emissive) b.m.emissive.copy(b.emissive);
          if (b.emissiveIntensity != null) b.m.emissiveIntensity = b.emissiveIntensity;
          if (b.metalness != null) b.m.metalness = b.metalness;
          if (b.roughness != null) b.m.roughness = b.roughness;
          b.m.needsUpdate = true;
        });
        if (savedBg) scene.background = savedBg;
        else setTheme(themeMode);
        if (savedClear && renderer.setClearColor) renderer.setClearColor(savedClear, 1);
        else if (renderer.setClearColor) {
          renderer.setClearColor(themeColors(themeMode).bg, 1);
        }
        renderer.setPixelRatio(savedPR);
        camera.position.copy(savedPos);
        controls.target.copy(savedTarget);
        resize();
        setPaused(wasPaused);
        resolve({ frames: frameBlobs, width: outW, height: outH, fps: fps });
      }

      // Fit once — pull back so arm is smaller and obstacles stay visible.
      if (samples[0] && samples[0].links) {
        try {
          fitCamera(samples[0].links, {
            // Keep obstacles in frame but don't shrink the arm into a speck
            padding: opts.padding != null ? opts.padding : 1.05,
            includeObstacles: true,
            includeRoutes: true,
          });
        } catch (_) {}
      }
      const camBase = snapshotCameraBase();

      function blobFromComposite(drawFn, then) {
        drawFn();
        // PNG keeps edges/meshes sharper than JPEG for encode→MP4
        canvas2d.toBlob(
          function (blob) {
            if (blob) frameBlobs.push(blob);
            then();
          },
          "image/png"
        );
      }

      const panelBg = "#526882";

      if (layout === "sequence") {
        let ci = 0;
        function nextCam() {
          if (ci >= cams.length) {
            finish();
            return;
          }
          const cam = cams[ci];
          let si = 0;
          function nextSample() {
            if (si >= samples.length) {
              ci += 1;
              setTimeout(nextCam, 0);
              return;
            }
            applyFrame(samples[si]);
            requestAnimationFrame(function () {
              blobFromComposite(
                function () {
                  setCameraFromBase(camBase, cam, camBase && camBase.target);
                  ctx.fillStyle = panelBg;
                  ctx.fillRect(0, 0, outW, outH);
                  ctx.drawImage(readPanel(), 0, 0, pw, ph);
                },
                function () {
                  si += 1;
                  setTimeout(nextSample, 0);
                }
              );
            });
          }
          nextSample();
        }
        nextCam();
      } else {
        let fi = 0;
        function nextFrame() {
          if (fi >= samples.length) {
            finish();
            return;
          }
          applyFrame(samples[fi]);
          requestAnimationFrame(function () {
            blobFromComposite(
              function () {
                ctx.fillStyle = panelBg;
                ctx.fillRect(0, 0, outW, outH);
                cams.forEach(function (cam, ci) {
                  setCameraFromBase(camBase, cam, camBase && camBase.target);
                  const panel = readPanel();
                  const r = Math.floor(ci / cols);
                  const c = ci % cols;
                  ctx.drawImage(panel, c * pw, r * ph, pw, ph);
                });
              },
              function () {
                fi += 1;
                setTimeout(nextFrame, 0);
              }
            );
          });
        }
        nextFrame();
      }
    });
  }

  /**
   * Capture the current live canvas view as a PNG Blob (WYSIWYG).
   * Returns null if the renderer is not ready.
   */
  function captureSnapshotBlob(opts) {
    opts = opts || {};
    if (!renderer || !scene || camera == null) return null;
    if (controls) controls.update();
    renderer.render(scene, camera);
    const mime = opts.mime || "image/png";
    const quality = opts.quality != null ? opts.quality : undefined;
    try {
      const dataUrl = renderer.domElement.toDataURL(mime, quality);
      if (!dataUrl || dataUrl === "data:,") return null;
      const comma = dataUrl.indexOf(",");
      const b64 = comma >= 0 ? dataUrl.slice(comma + 1) : "";
      const bin = atob(b64);
      const bytes = new Uint8Array(bin.length);
      for (let i = 0; i < bin.length; i++) bytes[i] = bin.charCodeAt(i);
      return new Blob([bytes], { type: mime });
    } catch (e) {
      console.warn("captureSnapshotBlob failed", e);
      return null;
    }
  }

  /** Trigger a browser download of the current canvas as PNG. */
  function downloadSnapshot(filename) {
    const blob = captureSnapshotBlob({ mime: "image/png" });
    if (!blob) return { ok: false, reason: "capture_failed" };
    const stamp = new Date();
    const pad = function (n) {
      return n < 10 ? "0" + n : String(n);
    };
    const name =
      filename ||
      "arm-planner-canvas-" +
        stamp.getFullYear() +
        pad(stamp.getMonth() + 1) +
        pad(stamp.getDate()) +
        "-" +
        pad(stamp.getHours()) +
        pad(stamp.getMinutes()) +
        pad(stamp.getSeconds()) +
        ".png";
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = name;
    a.rel = "noopener";
    document.body.appendChild(a);
    a.click();
    a.remove();
    setTimeout(function () {
      URL.revokeObjectURL(url);
    }, 2000);
    return { ok: true, filename: name, bytes: blob.size };
  }

  global.ArmViz = {
    init: init,
    resize: resize,
    setTheme: setTheme,
    setVizEmpty: setVizEmpty,
    setVizLoading: setVizLoading,
    showTrajectory: showTrajectory,
    showWorkspace: showWorkspace,
    showCollisionHit: showCollisionHit,
    clearCollisionHit: clearCollisionHit,
    applyFrame: applyFrame,
    setPlayMode: setPlayMode,
    setRouteVisibility: setRouteVisibility,
    setLayerVisibility: setLayerVisibility,
    setOptimizeCompare: setOptimizeCompare,
    clearOptimizeCompare: clearOptimizeCompare,
    setOptimizeCompareVisibility: setOptimizeCompareVisibility,
    setMoveitPath: setMoveitPath,
    clearMoveitPath: clearMoveitPath,
    setEndpointPoses: setEndpointPoses,
    loadUrdf: loadUrdf,
    setPlaybackSpeed: setPlaybackSpeed,
    setPaused: setPaused,
    restartPlayback: restartPlayback,
    getPlaybackProgress: getPlaybackProgress,
    capturePlaybackFrames: capturePlaybackFrames,
    captureSnapshotBlob: captureSnapshotBlob,
    downloadSnapshot: downloadSnapshot,
    whenUrdfReady: whenUrdfReady,
    whenToolMeshReady: whenToolMeshReady,
    setDrawMode: setDrawMode,
    setDrawHeight: setDrawHeight,
    setObstacles: setObstacles,
    getObstacles: getObstacles,
    setObstacleEnabled: setObstacleEnabled,
    removeObstacle: removeObstacle,
    clearObstacles: clearObstacles,
    getObstacle: getObstacle,
    updateObstacle: updateObstacle,
    ensureToolInView: ensureToolInView,
    resetViewLock: resetViewLock,
    fitCameraToCurrent: function (opts) {
      const fr = frames[frameIndex] || frames[0];
      fitCamera(fr && fr.links, opts);
    },
    onObstaclesChange: function (fn) {
      onObstaclesChange = fn;
    },
    onObstaclePick: function (fn) {
      onObstaclePick = fn;
    },
    onPlaybackProgress: function (fn) {
      onPlaybackProgress = fn;
    },
  };
})(window);
