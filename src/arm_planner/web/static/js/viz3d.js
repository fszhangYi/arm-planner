import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

/** Three.js workspace: arm FK polyline, EE path, obstacles. */

let renderer;
let scene;
let camera;
let controls;
let root;
let armGroup;
let hostEl;
let frames = [];
let frameIndex = 0;
let animId = 0;
let lastTick = 0;

function vec3(arr) {
  // Robot (x,y,z) -> Three (x,z,-y): Z-up stage
  return new THREE.Vector3(arr[0], arr[2], -(arr[1] || 0));
}

export function initArmViz(container) {
  hostEl = container;
  const w = container.clientWidth || 640;
  const h = Math.max(380, Math.floor(w * 0.62));

  scene = new THREE.Scene();
  scene.background = new THREE.Color(0x080c14);

  camera = new THREE.PerspectiveCamera(45, w / h, 0.01, 40);
  camera.position.set(1.0, 0.75, 1.15);

  renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.setSize(w, h);
  container.innerHTML = "";
  container.appendChild(renderer.domElement);

  scene.add(new THREE.AmbientLight(0xb0c4de, 0.8));
  const dir = new THREE.DirectionalLight(0xffffff, 0.9);
  dir.position.set(1.4, 2.0, 1.1);
  scene.add(dir);

  const grid = new THREE.GridHelper(2.0, 20, 0x3dd6c6, 0x1a2332);
  grid.material.opacity = 0.35;
  grid.material.transparent = true;
  scene.add(grid);
  scene.add(new THREE.AxesHelper(0.3));

  root = new THREE.Group();
  scene.add(root);
  armGroup = new THREE.Group();
  root.add(armGroup);

  controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.target.set(0.25, 0.12, 0.0);

  window.addEventListener("resize", resize);
  loop(0);
}

export function resize() {
  if (!hostEl || !renderer || !camera) return;
  const w = hostEl.clientWidth || 640;
  const h = Math.max(380, Math.floor(w * 0.62));
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
  renderer.setSize(w, h);
}

function disposeObject(obj) {
  obj.traverse((c) => {
    if (c.geometry) c.geometry.dispose();
    if (c.material) {
      if (Array.isArray(c.material)) c.material.forEach((m) => m.dispose());
      else c.material.dispose();
    }
  });
}

function clearChildren(group) {
  while (group.children.length) {
    const c = group.children.pop();
    disposeObject(c);
  }
}

function drawObstacles(obstacles) {
  (obstacles || []).forEach((obs) => {
    const pos = vec3(obs.xyz || [0, 0, 0]);
    let mesh;
    if (obs.type === "sphere") {
      mesh = new THREE.Mesh(
        new THREE.SphereGeometry(obs.radius || 0.05, 20, 16),
        new THREE.MeshStandardMaterial({
          color: 0x3dd6c6,
          transparent: true,
          opacity: 0.35,
          roughness: 0.55,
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
          roughness: 0.65,
        })
      );
    }
    mesh.position.copy(pos);
    root.add(mesh);
  });
}

function drawPath(frameList) {
  const pts = (frameList || []).map((f) => vec3(f.ee));
  if (pts.length < 2) return;
  root.add(
    new THREE.Line(
      new THREE.BufferGeometry().setFromPoints(pts),
      new THREE.LineBasicMaterial({ color: 0x3dd6c6 })
    )
  );
  const start = new THREE.Mesh(
    new THREE.SphereGeometry(0.018, 12, 10),
    new THREE.MeshStandardMaterial({ color: 0x4ade80 })
  );
  start.position.copy(pts[0]);
  root.add(start);
  const end = new THREE.Mesh(
    new THREE.SphereGeometry(0.018, 12, 10),
    new THREE.MeshStandardMaterial({ color: 0xf0b429 })
  );
  end.position.copy(pts[pts.length - 1]);
  root.add(end);
}

function setArmPose(links) {
  clearChildren(armGroup);
  if (!links || links.length < 2) return;
  const pts = links.map((p) => vec3(p));
  armGroup.add(
    new THREE.Line(
      new THREE.BufferGeometry().setFromPoints(pts),
      new THREE.LineBasicMaterial({ color: 0xe7ecf3 })
    )
  );
  pts.forEach((p, i) => {
    const sph = new THREE.Mesh(
      new THREE.SphereGeometry(i === pts.length - 1 ? 0.02 : 0.013, 12, 10),
      new THREE.MeshStandardMaterial({
        color: i === pts.length - 1 ? 0xf0b429 : 0x3dd6c6,
      })
    );
    sph.position.copy(p);
    armGroup.add(sph);
  });
}

export function showTrajectory(data) {
  if (!root) return;
  clearChildren(root);
  armGroup = new THREE.Group();
  root.add(armGroup);
  frames = data.frames || [];
  frameIndex = 0;
  drawObstacles(data.obstacles || []);
  drawPath(frames);
  if (frames.length) setArmPose(frames[0].links);
}

function loop(t) {
  animId = requestAnimationFrame(loop);
  if (frames.length > 1 && t - lastTick > 70) {
    lastTick = t;
    frameIndex = (frameIndex + 1) % frames.length;
    setArmPose(frames[frameIndex].links);
  }
  if (controls) controls.update();
  if (renderer && scene && camera) renderer.render(scene, camera);
}

// unused but keeps linters calm if tree-shaken
void animId;
