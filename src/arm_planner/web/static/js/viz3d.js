/* global THREE, URDFLoader */
/** Workspace viewer: CS66 URDF mesh (sensors-arm) + cylinder fallback. */
(function (global) {
  "use strict";

  let renderer;
  let scene;
  let camera;
  let controls;
  let root;
  let stickGroup;
  let obstacleGroup;
  let pathGroup;
  let urdfRobot = null;
  let hostEl = null;
  let frames = [];
  let frameIndex = 0;
  let lastTick = 0;
  let hintEl = null;
  let pendingUrdf = null;
  let loadToken = 0;

  function robotToThree(x, y, z) {
    // Same mapping as sensors-arm viz
    return new THREE.Vector3(x, z, -y);
  }

  function setHint(text) {
    if (hintEl) hintEl.textContent = text;
  }

  function init(container, hint) {
    hostEl = container;
    hintEl = hint || null;
    const w = Math.max(320, container.clientWidth || 640);
    const h = Math.max(380, Math.floor(w * 0.62));

    scene = new THREE.Scene();
    scene.background = new THREE.Color(0x080c14);

    camera = new THREE.PerspectiveCamera(45, w / h, 0.01, 50);
    camera.position.set(1.2, 0.9, 1.4);

    renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.setSize(w, h);
    container.innerHTML = "";
    container.appendChild(renderer.domElement);

    scene.add(new THREE.AmbientLight(0xb0c4de, 0.85));
    const dir = new THREE.DirectionalLight(0xffffff, 0.95);
    dir.position.set(1.5, 2.2, 1.2);
    scene.add(dir);

    const grid = new THREE.GridHelper(2.4, 24, 0x3dd6c6, 0x1a2332);
    grid.material.transparent = true;
    grid.material.opacity = 0.35;
    scene.add(grid);
    scene.add(new THREE.AxesHelper(0.35));

    root = new THREE.Group();
    scene.add(root);
    stickGroup = new THREE.Group();
    obstacleGroup = new THREE.Group();
    pathGroup = new THREE.Group();
    root.add(obstacleGroup);
    root.add(pathGroup);
    root.add(stickGroup);

    controls = new THREE.OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.target.set(0.25, 0.35, 0.0);

    window.addEventListener("resize", resize);
    animate(0);
    setHint("三维就绪：加载 CS66 或运行规划后显示机械臂");
  }

  function resize() {
    if (!hostEl || !renderer || !camera) return;
    const w = Math.max(320, hostEl.clientWidth || 640);
    const h = Math.max(380, Math.floor(w * 0.62));
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    renderer.setSize(w, h);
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

  function drawObstacles(obstacles) {
    clearGroup(obstacleGroup);
    (obstacles || []).forEach(function (obs) {
      const xyz = obs.xyz || [0, 0, 0];
      const pos = robotToThree(xyz[0], xyz[1], xyz[2]);
      let mesh;
      if (obs.type === "sphere") {
        mesh = new THREE.Mesh(
          new THREE.SphereGeometry(obs.radius || 0.05, 18, 14),
          new THREE.MeshStandardMaterial({
            color: 0x3dd6c6,
            transparent: true,
            opacity: 0.35,
          })
        );
      } else {
        const size = obs.size || [0.1, 0.1, 0.1];
        mesh = new THREE.Mesh(
          new THREE.BoxGeometry(size[0], size[2], size[1]),
          new THREE.MeshStandardMaterial({
            color: 0xf0b429,
            transparent: true,
            opacity: 0.4,
          })
        );
      }
      mesh.position.copy(pos);
      obstacleGroup.add(mesh);
    });
  }

  function drawPath(frameList) {
    clearGroup(pathGroup);
    const pts = (frameList || []).map(function (f) {
      return robotToThree(f.ee[0], f.ee[1], f.ee[2]);
    });
    if (pts.length < 2) return;
    pathGroup.add(
      new THREE.Line(
        new THREE.BufferGeometry().setFromPoints(pts),
        new THREE.LineBasicMaterial({ color: 0x3dd6c6 })
      )
    );
  }

  function fitCamera(links) {
    if (!links || !links.length) return;
    const box = new THREE.Box3();
    links.forEach(function (p) {
      box.expandByPoint(robotToThree(p[0], p[1], p[2]));
    });
    if (urdfRobot) box.expandByObject(urdfRobot);
    const size = new THREE.Vector3();
    const center = new THREE.Vector3();
    box.getSize(size);
    box.getCenter(center);
    const radius = Math.max(size.length() * 0.55, 0.6);
    controls.target.copy(center);
    camera.position.set(center.x + radius, center.y + radius * 0.75, center.z + radius);
    camera.near = Math.max(0.01, radius / 100);
    camera.far = Math.max(50, radius * 20);
    camera.updateProjectionMatrix();
    controls.update();
  }

  function paintUrdfJoints(q) {
    if (!urdfRobot || !urdfRobot.joints || !q) return 0;
    const names = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"];
    let n = 0;
    for (let i = 0; i < Math.min(6, q.length, names.length); i++) {
      const joint = urdfRobot.joints[names[i]];
      if (!joint || typeof joint.setJointValue !== "function") continue;
      if (joint.limit && Number(joint.limit.lower) === 0 && Number(joint.limit.upper) === 0) {
        const soft = (363 * Math.PI) / 180;
        joint.limit.lower = -soft;
        joint.limit.upper = soft;
      }
      joint.setJointValue(Number(q[i]));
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

  function loadUrdf(url) {
    if (!url) return;
    if (typeof URDFLoader === "undefined") {
      setHint("URDFLoader 未加载，使用连杆近似显示");
      return;
    }
    if (pendingUrdf === url && urdfRobot) return;
    pendingUrdf = url;
    const token = ++loadToken;
    setHint("加载 URDF: " + url + " …");
    const loader = new URDFLoader();
    const pathOnly = String(url).split("?")[0];
    loader.workingPath = pathOnly.replace(/[^/]+$/, "");
    loader.load(
      url,
      function (robot) {
        if (token !== loadToken) return;
        clearUrdf();
        robot.rotation.x = -Math.PI / 2; // Z-up → Y-up (sensors-arm)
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
        urdfRobot = robot;
        scene.add(urdfRobot);
        stickGroup.visible = false;
        setHint("已加载网格 " + pathOnly + " · 拖拽旋转 / 滚轮缩放");
        if (frames.length) {
          paintUrdfJoints(frames[0].q);
          fitCamera(frames[0].links);
        }
      },
      undefined,
      function (err) {
        if (token !== loadToken) return;
        setHint("URDF 失败，改用连杆显示: " + (err && err.message ? err.message : err));
        stickGroup.visible = true;
      }
    );
  }

  function showTrajectory(data) {
    frames = (data && data.frames) || [];
    frameIndex = 0;
    drawObstacles(data && data.obstacles);
    drawPath(frames);
    if (frames.length) {
      drawStick(frames[0].links);
      if (data.urdf) loadUrdf(data.urdf);
      else {
        stickGroup.visible = true;
        clearUrdf();
        pendingUrdf = null;
      }
      if (urdfRobot) {
        paintUrdfJoints(frames[0].q);
        stickGroup.visible = false;
      } else {
        stickGroup.visible = true;
      }
      fitCamera(frames[0].links);
    }
  }

  function animate(t) {
    requestAnimationFrame(animate);
    if (frames.length > 1 && t - lastTick > 70) {
      lastTick = t;
      frameIndex = (frameIndex + 1) % frames.length;
      const fr = frames[frameIndex];
      if (urdfRobot) paintUrdfJoints(fr.q);
      else drawStick(fr.links);
    }
    if (controls) controls.update();
    if (renderer && scene && camera) renderer.render(scene, camera);
  }

  global.ArmViz = {
    init: init,
    resize: resize,
    showTrajectory: showTrajectory,
    loadUrdf: loadUrdf,
  };
})(window);
