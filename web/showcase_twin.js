// Interactive 3D Unitree R1 digital twin for the public Azure Static Web App showcase (web/index.html).
import * as THREE from "https://cdn.jsdelivr.net/npm/three@0.187.0/build/three.webgpu.js";
import { GLTFLoader } from "https://cdn.jsdelivr.net/npm/three@0.187.0/examples/jsm/loaders/GLTFLoader.js";
import { DRACOLoader } from "https://cdn.jsdelivr.net/npm/three@0.187.0/examples/jsm/libs/draco/gltf/DRACOLoader.js";
import { OrbitControls } from "https://cdn.jsdelivr.net/npm/three@0.187.0/examples/jsm/controls/OrbitControls.js";
import { RoomEnvironment } from "https://cdn.jsdelivr.net/npm/three@0.187.0/examples/jsm/environments/RoomEnvironment.js";

const DRACO_PATH = "https://cdn.jsdelivr.net/npm/three@0.187.0/examples/jsm/libs/draco/gltf/";
const DEG = Math.PI / 180;

async function boot() {
  const canvas = document.getElementById("showcase-twin-canvas");
  const statusEl = document.getElementById("showcase-twin-status");
  const yawInput = document.getElementById("showcase-yaw");
  const armInput = document.getElementById("showcase-arm");
  const yawOut = document.getElementById("showcase-yaw-val");
  const armOut = document.getElementById("showcase-arm-val");
  if (!canvas || !statusEl) return;

  let manual = false;
  const syncOutputs = (yaw, arm) => {
    if (yawOut) yawOut.textContent = `${Math.round(yaw)}°`;
    if (armOut) armOut.textContent = `${Math.round(arm)}°`;
  };
  const onInput = () => {
    manual = true;
    syncOutputs(Number(yawInput?.value ?? 0), Number(armInput?.value ?? 0));
  };
  yawInput?.addEventListener("input", onInput);
  armInput?.addEventListener("input", onInput);

  try {
    const renderer = new THREE.WebGPURenderer({ canvas, antialias: true });
    await renderer.init();
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    const backend = renderer.backend?.isWebGPUBackend ? "WebGPU" : "WebGL2";

    const scene = new THREE.Scene();
    scene.background = new THREE.Color("#0b0f17");
    const pmrem = new THREE.PMREMGenerator(renderer);
    scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
    scene.environmentIntensity = 0.65;
    pmrem.dispose();

    const camera = new THREE.PerspectiveCamera(45, 1, 0.02, 40);
    camera.position.set(1.5, 1.25, 1.5);
    const controls = new OrbitControls(camera, canvas);
    controls.enableDamping = true;
    controls.target.set(-0.08, 0.78, 0);

    scene.add(new THREE.HemisphereLight("#cfe3ff", "#1a2030", 1.1));
    const sun = new THREE.DirectionalLight("#ffffff", 2.0);
    sun.position.set(2.5, 4, 2);
    scene.add(sun);
    scene.add(new THREE.GridHelper(8, 32, "#2c3954", "#1d2638"));

    const zUp = new THREE.Group();
    zUp.rotation.x = -Math.PI / 2;
    scene.add(zUp);

    const draco = new DRACOLoader().setDecoderPath(DRACO_PATH);
    const loader = new GLTFLoader().setDRACOLoader(draco);
    const [manifest, gltf] = await Promise.all([
      fetch("twin/twin_manifest.json").then((r) => r.json()),
      loader.loadAsync("twin/r1_stand.glb"),
    ]);
    zUp.add(gltf.scene);

    const bodies = new Map();
    for (const b of manifest.bodies) {
      const node = gltf.scene.getObjectByName(b.name);
      if (node) bodies.set(b.name, { node, q0: node.quaternion.clone(), joint: b.joint });
    }
    const joints = manifest.joints;
    const angles = joints.map((j) => j.defaultDeg);

    const applyPose = () => {
      const tmp = new THREE.Quaternion();
      const axis = new THREE.Vector3();
      for (const b of bodies.values()) {
        if (b.joint == null) continue;
        const j = joints[b.joint];
        axis.set(...j.axis);
        tmp.setFromAxisAngle(axis, angles[b.joint] * DEG);
        b.node.quaternion.copy(b.q0).multiply(tmp);
      }
    };
    applyPose();

    const fit = () => {
      const w = Math.max(1, canvas.clientWidth);
      const h = Math.max(1, canvas.clientHeight);
      renderer.setSize(w, h, false);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
    };
    new ResizeObserver(fit).observe(canvas);
    fit();

    statusEl.textContent = `${backend} · Draco glTF · kinematic preview`;

    const headIdx = joints.findIndex((j) => j.name === "head_yaw_joint");
    const armIdx = joints.findIndex((j) => j.name === "right_shoulder_pitch_joint");
    const clock = new THREE.Clock();
    let t = 0;

    renderer.setAnimationLoop(() => {
      const dt = Math.min(0.05, clock.getDelta());
      t += dt;
      const targetYaw = manual ? Number(yawInput?.value ?? 0) : Math.sin(t * 1.1) * 18;
      const targetArm = manual ? Number(armInput?.value ?? 0) : Math.sin(t * 0.7) * 12;
      if (!manual) syncOutputs(targetYaw, targetArm);
      if (headIdx >= 0) angles[headIdx] += (targetYaw - angles[headIdx]) * Math.min(1, dt * 8);
      if (armIdx >= 0) angles[armIdx] += (targetArm - angles[armIdx]) * Math.min(1, dt * 8);
      applyPose();
      controls.update();
      renderer.render(scene, camera);
    });
  } catch (e) {
    statusEl.textContent = `Interactive 3D unavailable: ${e?.message ?? e}`;
  }
}

boot();
