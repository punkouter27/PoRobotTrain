// Live 3D R1 stand twin for the Blazor control UI.
// three.js WebGPURenderer (falls back to WebGL2 automatically) + TSL node materials, Draco glTF exported from the
// compiled MuJoCo model, Rapier pose checks.
// It only *displays* poses that MuJoCo / the robot produced (and checks proposed ones); it never simulates.
// Walk mode (opts.mode = "walk", Level 2 sandbox, docs/service_api.md §3): no stand, the floating base follows the
// pelvis pose the service's headless MuJoCo reports, the course (boxes, checkpoint rings) is drawn from its geometry
// and the camera follows the robot.
import * as THREE from "three/webgpu";
import { abs, color, dot, float, mix, normalView, positionViewDirection, pow, sin, time, uniform } from "three/tsl";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
import { DRACOLoader } from "three/addons/loaders/DRACOLoader.js";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { RoomEnvironment } from "three/addons/environments/RoomEnvironment.js";
import * as fk from "./fk.js";

// Frame gaps (ms, _frame): a still robot is redrawn every IDLE_MS, a still robot with a pulsing status colour every
// PULSE_MS; anything moving is drawn every frame, at most every SOFTWARE_MS on a software rasteriser.
const IDLE_MS = 100;
const PULSE_MS = 50;
const SOFTWARE_MS = 33;
const DRACO_PATH = new URL("../../lib/three@0.187.0/examples/jsm/libs/draco/gltf/", import.meta.url).href;
const LOOKAT_MJ = [-0.04, 0.0, 0.88];
// same presets as the server PNG renderer (RobotControl/behaviours/robot_view.py): azimuth, elevation, distance
const CAMERA_PRESETS = {
  iso: [136, -12, 2.68],
  front: [180, -8, 2.55],
  side: [90, -8, 2.6],
  back: [25, -12, 2.68],
  head: [158, -4, 0.98],
  full: [136, -12, 2.9],
  chase: [-30, -24, 5.2],
  supine: [125, -36, 2.35],
  field: [138, -16, 3.1],
};
const ENV_LOOKAT = {
  stand: LOOKAT_MJ,
  head: [0.0, 0.0, 1.24],
  full: [-0.04, 0.0, 0.86],
  supine: [0.0, 0.0, 0.16],
  field: [0.0, 0.0, 0.68],
};
const SYNC_TWINS = new Set();
const WALK_IDLE_PELVIS = [0, 0, 0.73]; // standing pelvis height on the ground scene, shown until the sandbox reports a pose
const SUPINE_PELVIS = [0, 0, 0.14]; // lying flat on back on the padded mat
const SUPINE_QUAT = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), -Math.PI / 2);
// Status palette, shared with the joint panel (JointTelemetryPanel.razor)
const C = {
  amber: new THREE.Color("#ffbd42"),
  red: new THREE.Color("#ff5c57"),
  heat: new THREE.Color("#ff7a1a"),
  error: new THREE.Color("#b18cff"),
  hit: new THREE.Color("#ff2d55"),
  ghostSim: new THREE.Color("#3dc7f2"),
  ghostPreview: new THREE.Color("#ffe066"),
};

const mjToThree = (p) => new THREE.Vector3(p[0], p[2], -p[1]);

// Auto-focus (owner, 2026-12-08: "zoom in on the area where the behaviour is being performed"): the camera eases onto the
// bodies that move, keeping the user's viewing direction, and eases back to the preset view once the robot is still.
const FOCUS_MOVING_MPS = 0.02; // a body counts as moving above this speed (m/s); live-reading noise stays far below it
const FOCUS_DECAY_S = 1.5; // how long a body stays "active" after it stops
const FOCUS_RETURN_S = 2.5; // still this long -> back to the preset view
const FOCUS_EASE_S = 0.6; // camera easing time constant
const FOCUS_MIN_DIST = 0.75; // closest zoom (m)
const FOCUS_USER_HOLD_MS = 10000; // after the user orbits or zooms, leave the camera alone this long

function limitStatus(j, q) {
  const span = Math.max(1, j.maxDeg - j.minDeg);
  const nv = Math.min(1, Math.max(0, (q - j.minDeg) / span));
  const margin = Math.min(nv, 1 - nv);
  const degMargin = Math.min(q - j.minDeg, j.maxDeg - q);
  if (margin < 0.03 && degMargin < 4) return { level: 2, degMargin };
  if (margin < 0.07 && degMargin < 8) return { level: 1, degMargin };
  return { level: 0, degMargin };
}

/** True when WebGL2 runs on a software rasteriser (no GPU): SwiftShader, llvmpipe, Microsoft Basic Render Driver. */
function softwareGpu() {
  try {
    const gl = document.createElement("canvas").getContext("webgl2");
    if (!gl) return false;
    const dbg = gl.getExtension("WEBGL_debug_renderer_info");
    const name = String(gl.getParameter(dbg ? dbg.UNMASKED_RENDERER_WEBGL : gl.RENDERER));
    gl.getExtension("WEBGL_lose_context")?.loseContext();
    return /swiftshader|llvmpipe|softpipe|basic render|software/i.test(name);
  } catch {
    return false;
  }
}

class Twin {
  constructor(canvas, opts) {
    this.canvas = canvas;
    this.base = opts.base ?? "twin/";
    this.mode = opts.mode === "walk" ? "walk" : "stand";
    this.environment = this._normEnv(opts.environment ?? (this.mode === "walk" ? "field" : "stand"));
    this.syncEnabled = opts?.syncCameras !== false && opts?.syncCameras !== "false";
    this.walk = null; // walk mode: { rootPos, rootQuat, angles target, geometry key, ... }
    this._rootPosTarget = null; // field / supine root pose streamed from MuJoCo telemetry
    this._rootQuatTarget = null;
    this.state = {};
    this.angles = null; // displayed (smoothed) angles
    this.target = null;
    this.ghostTarget = null;
    this.ghostOn = true;
    this.overlayMode = "status"; // #6: "status" | "thermal" | "torque" | "error"
    this.focusJoint = -1;
    this.studioIblOn = true;
    this.comTrailPts = [];
    this.feedback = { self: [], stand: [] };
    // THREE.Clock is deprecated (three r18x): Timer needs an update() each frame, see the render loop
    this.clock = THREE.Timer ? new THREE.Timer() : new THREE.Clock();
  }

  async init() {
    // A software rasteriser (SwiftShader in headless Chromium, llvmpipe, Microsoft Basic Render) gets a light profile:
    // no MSAA, no shadow map, no PMREM studio light, pixel ratio 1. With the full profile the 3D view kept the browser's
    // shared GPU process busy for tens of seconds (~2 fps): API polls behind it timed out, other tabs stalled and
    // Chromium could not produce a frame for a screenshot (E2E /motions "Unable to capture screenshot").
    this.softwareGpu = softwareGpu();
    const r = new THREE.WebGPURenderer({ canvas: this.canvas, antialias: !this.softwareGpu });
    await r.init();
    r.setPixelRatio(this.softwareGpu ? 1 : Math.min(window.devicePixelRatio || 1, 2));
    r.shadowMap.enabled = !this.softwareGpu;
    r.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer = r;
    this.backend = r.backend?.isWebGPUBackend ? "webgpu" : "webgl2";

    const scene = (this.scene = new THREE.Scene());
    scene.background = new THREE.Color("#0b0f17");
    scene.fog = this.mode === "walk" ? new THREE.Fog("#0b0f17", 12, 34) : new THREE.Fog("#0b0f17", 6, 14);
    this.camera = new THREE.PerspectiveCamera(45, 1, 0.02, 50);
    this.controls = new OrbitControls(this.camera, this.canvas);
    this.controls.enableDamping = true;
    this.controls.target.copy(mjToThree(LOOKAT_MJ));
    this._userCamAt = -Infinity;
    this._userCamActive = false;
    this._syncing = false;
    SYNC_TWINS.add(this);
    this.controls.addEventListener("start", () => {
      this._userCamActive = true;
      this._userCamAt = performance.now();
    });
    this.controls.addEventListener("change", () => {
      if (this._userCamActive && this.syncEnabled && !this._syncing) {
        this._broadcastCamera();
      }
    });
    this.controls.addEventListener("end", () => {
      this._userCamActive = false;
      this._userCamAt = performance.now();
    });

    scene.add(new THREE.HemisphereLight("#cfe3ff", "#1a2030", 1.1));
    const sun = new THREE.DirectionalLight("#ffffff", 2.2);
    sun.position.set(2.5, 4, 2);
    sun.castShadow = true;
    sun.shadow.mapSize.set(1024, 1024);
    Object.assign(sun.shadow.camera, { left: -1.5, right: 1.5, top: 2.5, bottom: -0.5, near: 0.5, far: 10 });
    scene.add(sun);
    scene.add(sun.target);
    this.sun = sun;
    // #3 Studio IBL via PMREM + RoomEnvironment (zero external network download)
    try {
      if (this.softwareGpu) throw new Error("software rasteriser: hemisphere + sun light only");
      const pmrem = new THREE.PMREMGenerator(r);
      this._envTex = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
      scene.environment = this._envTex;
      scene.environmentIntensity = 0.65;
      pmrem.dispose();
    } catch (e) {
      if (!this.softwareGpu) console.warn("[twin] PMREM studio IBL unavailable", e);
    }

    // #3 Procedural PBR workshop rubber-mat floor texture
    const floorSize = this.mode === "walk" ? 80 : 30;
    const floorTex = this._makeWorkshopFloorTexture();
    const floor = new THREE.Mesh(
      new THREE.PlaneGeometry(floorSize, floorSize),
      new THREE.MeshStandardNodeMaterial({ color: "#1a2234", map: floorTex, roughness: 0.88, metalness: 0.08 })
    );
    floor.rotation.x = -Math.PI / 2;
    floor.receiveShadow = true;
    scene.add(floor);
    this.workshopFloor = floor;
    const grid = this.mode === "walk" ? new THREE.GridHelper(40, 80, "#2c3954", "#1d2638") : new THREE.GridHelper(12, 48, "#2c3954", "#1d2638");
    grid.position.y = 0.001;
    scene.add(grid);
    this.workshopGrid = grid;

    this.zUp = new THREE.Group();
    this.zUp.rotation.x = -Math.PI / 2; // MuJoCo z-up -> three.js y-up
    scene.add(this.zUp);

    const [manifest, gltf] = await Promise.all([
      fetch(this.base + "twin_manifest.json").then((x) => {
        if (!x.ok) throw new Error(`twin_manifest.json HTTP ${x.status}`);
        return x.json();
      }),
      this._loadGlb(this.base + "r1_stand.glb"),
    ]);
    this.manifest = manifest;
    this.model = fk.buildModel(manifest);
    this.fkSelfTest = fk.selfTest(this.model);
    this.joints = manifest.joints;

    this.robot = this._prepareRobot(gltf.scene);
    this.zUp.add(this.robot.root);
    this.ghost = this._makeGhost(gltf.scene);
    this.zUp.add(this.ghost.root);
    const pelvisNode = this.robot.bodies.get("pelvis")?.node;
    this._standPelvisPos = pelvisNode ? pelvisNode.position.clone() : new THREE.Vector3(0, 0, 1.0);
    this._standPelvisQuat = pelvisNode ? pelvisNode.quaternion.clone() : new THREE.Quaternion();
    this._buildStand(manifest.stand);
    this._buildSupineEnv();
    this._buildFieldEnv();

    this.angles = this.joints.map((j) => j.defaultDeg);
    this._applyPose(this.robot, this.angles);
    if (this.mode === "walk") {
      this.setEnvironment("field", false);
      this.setCamera("chase");
    } else {
      this.setEnvironment(this.environment, true);
    }

    this._resize = new ResizeObserver(() => this._fit());
    this._resize.observe(this.canvas.parentElement ?? this.canvas);
    this._fit();

    // optional subsystems load in the background; the robot view does not wait for them
    this.extras = this._loadExtras();
    r.setAnimationLoop(() => this._frame());
    return this.info();
  }

  async _loadExtras() {
    const out = {};
    const tasks = [import("./collide.js").then((m) => m.createChecker(this.model)).then((c) => (this.checker = c))];
    const names = ["rapier"];
    (await Promise.allSettled(tasks)).forEach((r, i) => {
      out[names[i]] = r.status === "fulfilled" ? "ok" : String(r.reason?.message ?? r.reason);
      if (r.status === "rejected") console.warn(`[twin] ${names[i]} unavailable`, r.reason);
    });
    this.extrasStatus = out;
    return out;
  }

  _loadGlb(url) {
    const draco = new DRACOLoader().setDecoderPath(DRACO_PATH);
    const loader = new GLTFLoader().setDRACOLoader(draco);
    return loader.loadAsync(url);
  }

  _makeWorkshopFloorTexture() {
    const c = document.createElement("canvas");
    c.width = c.height = 256;
    const ctx = c.getContext("2d");
    ctx.fillStyle = "#182030";
    ctx.fillRect(0, 0, 256, 256);
    // Subtle workshop rubber-mat dimples + tile seam
    ctx.fillStyle = "#1e283c";
    for (let y = 8; y < 256; y += 16) {
      for (let x = 8; x < 256; x += 16) {
        ctx.beginPath();
        ctx.arc(x, y, 2.2, 0, Math.PI * 2);
        ctx.fill();
      }
    }
    ctx.strokeStyle = "#26334d";
    ctx.lineWidth = 2;
    ctx.strokeRect(1, 1, 254, 254);
    const tex = new THREE.CanvasTexture(c);
    tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
    tex.repeat.set(this.mode === "walk" ? 32 : 12, this.mode === "walk" ? 32 : 12);
    return tex;
  }

  _makeFieldFloorTexture() {
    const c = document.createElement("canvas");
    c.width = c.height = 256;
    const ctx = c.getContext("2d");
    // Open-field outdoor arena turf/grid (lightweight procedural texture)
    ctx.fillStyle = "#182b24";
    ctx.fillRect(0, 0, 256, 256);
    ctx.fillStyle = "#1d342b";
    ctx.fillRect(0, 0, 128, 128);
    ctx.fillRect(128, 128, 128, 128);
    ctx.strokeStyle = "rgba(116, 176, 148, 0.22)";
    ctx.lineWidth = 2;
    ctx.strokeRect(1, 1, 254, 254);
    ctx.strokeStyle = "rgba(116, 176, 148, 0.1)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(128, 0); ctx.lineTo(128, 256);
    ctx.moveTo(0, 128); ctx.lineTo(256, 128);
    ctx.stroke();
    const tex = new THREE.CanvasTexture(c);
    tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
    tex.repeat.set(40, 40);
    return tex;
  }

  _normEnv(env) {
    if (env === "lying" || env === "supine") return "supine";
    if (env === "field" || env === "ground" || env === "open") return "field";
    return "stand";
  }

  _buildSupineEnv() {
    const g = (this.supineGroup = new THREE.Group());
    g.visible = false;
    // Padded recovery / sweep mat on the workshop floor (in MuJoCo z-up coords)
    const mat = new THREE.Mesh(
      new THREE.BoxGeometry(2.3, 1.3, 0.028),
      new THREE.MeshStandardNodeMaterial({ color: "#213047", roughness: 0.92, metalness: 0.04 })
    );
    mat.position.set(0, 0, 0.014);
    mat.receiveShadow = true;
    g.add(mat);
    const border = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(-1.12, -0.62, 0.03),
        new THREE.Vector3(1.12, -0.62, 0.03),
        new THREE.Vector3(1.12, 0.62, 0.03),
        new THREE.Vector3(-1.12, 0.62, 0.03),
        new THREE.Vector3(-1.12, -0.62, 0.03),
      ]),
      new THREE.LineBasicNodeMaterial({ color: "#4f7ec9" })
    );
    g.add(border);
    this.zUp.add(g);
  }

  _buildFieldEnv() {
    const g = (this.fieldGroup = new THREE.Group());
    g.visible = false;
    const ground = new THREE.Mesh(
      new THREE.PlaneGeometry(80, 80),
      new THREE.MeshStandardNodeMaterial({ color: "#c4dfd2", map: this._makeFieldFloorTexture(), roughness: 0.95, metalness: 0.02 })
    );
    ground.receiveShadow = true;
    g.add(ground);
    // Concentric arena distance rings (2 m, 5 m, 10 m) for depth & stride reference
    for (const [r, op] of [[2, 0.34], [5, 0.24], [10, 0.16]]) {
      const ring = new THREE.Mesh(
        new THREE.RingGeometry(r - 0.025, r + 0.025, 64),
        new THREE.MeshBasicNodeMaterial({ color: "#7cc9a8", transparent: true, opacity: op, side: THREE.DoubleSide })
      );
      ring.position.z = 0.004;
      g.add(ring);
    }
    // Subtle perimeter marker posts around the 10 m open field
    const postGeo = new THREE.CylinderGeometry(0.035, 0.035, 0.45, 10).rotateX(Math.PI / 2);
    const postMat = new THREE.MeshStandardNodeMaterial({ color: "#3b566e", roughness: 0.65, metalness: 0.25 });
    for (let i = 0; i < 8; i++) {
      const a = (i / 8) * Math.PI * 2;
      const post = new THREE.Mesh(postGeo, postMat);
      post.position.set(Math.cos(a) * 10, Math.sin(a) * 10, 0.225);
      g.add(post);
    }
    this.zUp.add(g);
  }

  _resetEnvPelvis(env = this.environment) {
    for (const rig of [this.robot, this.ghost]) {
      const pelvis = rig?.bodies?.get("pelvis")?.node;
      if (!pelvis) continue;
      if (env === "supine") {
        pelvis.position.set(...SUPINE_PELVIS);
        pelvis.quaternion.copy(SUPINE_QUAT);
      } else if (env === "field") {
        pelvis.position.set(...WALK_IDLE_PELVIS);
        pelvis.quaternion.copy(this._standPelvisQuat ?? new THREE.Quaternion());
      } else {
        pelvis.position.copy(this._standPelvisPos ?? new THREE.Vector3(0, 0, 1.0));
        pelvis.quaternion.copy(this._standPelvisQuat ?? new THREE.Quaternion());
      }
    }
  }

  /** Switch between the 3 virtual environments: "stand" (on the stand), "supine" (lying on back), "field" (open field). */
  setEnvironment(env, moveCamera = true) {
    const next = this._normEnv(env);
    this.environment = next;
    this._rootPosTarget = null;
    this._rootQuatTarget = null;
    this._bodyPrev?.clear();
    this._bodyAct?.clear();
    this._focusSeenAt = -Infinity;
    if (this.standGroup) this.standGroup.visible = next === "stand" && this.mode !== "walk";
    if (this.supineGroup) this.supineGroup.visible = next === "supine";
    if (this.fieldGroup) this.fieldGroup.visible = next === "field";
    if (this.workshopFloor) this.workshopFloor.visible = next !== "field";
    if (this.workshopGrid) this.workshopGrid.visible = next !== "field";

    if (next === "field") {
      this.scene.background = new THREE.Color("#112033");
      this.scene.fog = new THREE.Fog("#112033", 14, 44);
    } else {
      this.scene.background = new THREE.Color("#0b0f17");
      this.scene.fog = new THREE.Fog("#0b0f17", 6, 15);
    }

    if (!this.walk) {
      this._resetEnvPelvis(next);
    }

    if (moveCamera && this.mode !== "walk") {
      this.setCamera(next === "supine" ? "supine" : next === "field" ? "field" : "iso");
    }
    this._dirty = true;
  }

  _makePropTexture(kind) {
    const c = document.createElement("canvas");
    c.width = c.height = 128;
    const ctx = c.getContext("2d");
    if (kind === "box") {
      // Stylized wooden crate slats (#15)
      ctx.fillStyle = "#b87333";
      ctx.fillRect(0, 0, 128, 128);
      ctx.strokeStyle = "#6e4016";
      ctx.lineWidth = 6;
      ctx.strokeRect(4, 4, 120, 120);
      ctx.beginPath();
      ctx.moveTo(8, 8); ctx.lineTo(120, 120);
      ctx.moveTo(120, 8); ctx.lineTo(8, 120);
      ctx.stroke();
    } else {
      // Stylized soccer / lab target ball panels (#15)
      ctx.fillStyle = "#eef1f7";
      ctx.fillRect(0, 0, 128, 128);
      ctx.fillStyle = "#1f2937";
      for (let y = 16; y < 128; y += 32) {
        for (let x = 16; x < 128; x += 32) {
          ctx.beginPath();
          ctx.arc(x + ((y / 32) % 2) * 16, y, 9, 0, Math.PI * 2);
          ctx.fill();
        }
      }
    }
    return new THREE.CanvasTexture(c);
  }

  _statusMaterial(src) {
    const base = src.color?.clone() ?? new THREE.Color("#c8ccd4");
    const uStatus = uniform(new THREE.Color(0, 0, 0));
    const uAmt = uniform(0);
    const uFocus = uniform(0);
    const m = new THREE.MeshStandardNodeMaterial({ metalness: src.metalness ?? 0.35, roughness: src.roughness ?? 0.45 });
    const rim = pow(float(1).sub(abs(dot(normalView, positionViewDirection))), 2.5);
    const pulse = sin(time.mul(5)).mul(0.2).add(0.8);
    m.colorNode = mix(color(base), uStatus, uAmt.mul(0.68));
    const focusGlow = color("#3dc7f2").mul(uFocus).mul(rim.mul(1.8).add(0.15));
    m.emissiveNode = uStatus.mul(uAmt).mul(rim.mul(1.5).add(0.28)).mul(pulse).add(focusGlow);
    return { m, uStatus, uAmt, uFocus };
  }

  _prepareRobot(root) {
    const bodies = new Map();
    for (const b of this.manifest.bodies) {
      const node = root.getObjectByName(b.name);
      if (!node) throw new Error(`glb is missing body node ${b.name}`);
      const status = { uStatus: null, uAmt: null, mats: [] };
      node.children.forEach((child) => {
        child.traverse((o) => {
          if (!o.isMesh) return;
          const s = this._statusMaterial(o.material);
          o.material = s.m;
          o.castShadow = true;
          status.mats.push(s);
        });
      });
      bodies.set(b.name, { node, q0: node.quaternion.clone(), joint: b.joint, status });
    }
    return { root, bodies };
  }

  _makeGhost(src) {
    const root = src.clone(true);
    const uColor = uniform(C.ghostSim.clone());
    const m = new THREE.MeshBasicNodeMaterial({ transparent: true, depthWrite: false });
    const rim = pow(float(1).sub(abs(dot(normalView, positionViewDirection))), 2.0);
    m.colorNode = uColor;
    m.opacityNode = rim.mul(0.75).add(0.08);
    root.traverse((o) => {
      if (o.isMesh) {
        o.material = m;
        o.castShadow = false;
        o.renderOrder = 2;
      }
    });
    const bodies = new Map();
    for (const b of this.manifest.bodies) {
      const node = root.getObjectByName(b.name);
      bodies.set(b.name, { node, q0: node.quaternion.clone(), joint: b.joint });
    }
    root.visible = false;
    return { root, bodies, uColor };
  }

  _buildStand(stand) {
    this.standGroup = new THREE.Group();
    this.standGroup.visible = this.mode !== "walk";
    this.zUp.add(this.standGroup);
    const mat = new THREE.MeshStandardNodeMaterial({ color: "#5b6273", metalness: 0.6, roughness: 0.4 });
    // the hook and the plate it latches onto on the back pack are yellow in the MJCF: show them, so the attachment
    // point (the back, not the head) reads at a glance
    const hookMat = new THREE.MeshStandardNodeMaterial({ color: "#e0b030", metalness: 0.3, roughness: 0.5 });
    const isHook = (s) => Array.isArray(s.rgba) && s.rgba[0] > s.rgba[2] + 0.3;
    for (const s of stand) {
      let g = null;
      if (s.type === "box") g = new THREE.BoxGeometry(2 * s.size[0], 2 * s.size[1], 2 * s.size[2]);
      else if (s.type === "capsule") g = new THREE.CapsuleGeometry(s.size[0], 2 * s.size[1], 4, 12).rotateX(Math.PI / 2);
      else if (s.type === "cylinder") g = new THREE.CylinderGeometry(s.size[0], s.size[0], 2 * s.size[1], 16).rotateX(Math.PI / 2);
      else if (s.type === "sphere") g = new THREE.SphereGeometry(s.size[0], 16, 12);
      if (!g) continue;
      const mesh = new THREE.Mesh(g, isHook(s) ? hookMat : mat);
      mesh.position.set(...s.pos);
      mesh.quaternion.set(...s.quat);
      mesh.castShadow = true;
      this.standGroup.add(mesh);
    }
  }

  _applyPose(rig, qDeg) {
    const tmp = new THREE.Quaternion();
    const axis = new THREE.Vector3();
    for (const b of rig.bodies.values()) {
      if (b.joint == null) continue;
      const j = this.joints[b.joint];
      axis.set(...j.axis);
      tmp.setFromAxisAngle(axis, (qDeg[b.joint] ?? j.defaultDeg) * fk.DEG);
      b.node.quaternion.copy(b.q0).multiply(tmp);
    }
  }

  _fit() {
    const el = this.canvas.parentElement ?? this.canvas;
    const w = Math.max(1, el.clientWidth);
    const h = Math.max(1, el.clientHeight);
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this._dirty = true; // a resize clears the drawing buffer: draw the next frame
  }

  _jointWorld(i, rig = this.robot) {
    const body = this.joints[i]?.body;
    const b = body && rig.bodies.get(body);
    return b ? b.node.getWorldPosition(new THREE.Vector3()) : null;
  }

  /**
   * One animation-loop tick. While something moves (joints easing toward a new target, the camera, walk mode)
   * every frame is drawn; a still robot is redrawn every IDLE_MS (PULSE_MS while a status colour pulses).
   * Drawing a static scene 60 times a second kept the browser's GPU process busy for nothing (see init()).
   */
  _frame() {
    this.clock.update?.();
    const dt = Math.min(0.1, this.clock.getDelta());
    let maxVel = 0;
    if (this.walk) {
      this._walkFrame(dt);
    } else if (this.target) {
      const k = 1 - Math.exp(-dt / 0.12); // poll is ~350 ms; ease so motion reads as continuous
      this.angles = this.angles.map((a, i) => {
        if (this.target[i] == null) return a;
        const next = a + (this.target[i] - a) * k;
        maxVel = Math.max(maxVel, Math.abs(next - a) / Math.max(dt, 0.005));
        return next;
      });
      this._applyPose(this.robot, this.angles);
      if (this.environment !== "stand" && this._rootPosTarget && this._rootQuatTarget) {
        const pelvis = this.robot?.bodies?.get("pelvis")?.node;
        if (pelvis) {
          const prevPos = pelvis.position.clone();
          pelvis.position.lerp(this._rootPosTarget, k);
          pelvis.quaternion.slerp(this._rootQuatTarget, k);
          const posVel = pelvis.position.distanceTo(prevPos) / Math.max(dt, 0.005);
          if (posVel > 0.002 || pelvis.quaternion.angleTo(this._rootQuatTarget) > 0.003) {
            maxVel = Math.max(maxVel, posVel * 100 + 1);
          }
          const gPelvis = this.ghost?.bodies?.get("pelvis")?.node;
          if (gPelvis && this.ghost?.root?.visible) {
            gPelvis.position.copy(pelvis.position);
            gPelvis.quaternion.copy(pelvis.quaternion);
          }
        }
      }
    }
    if (!this.walk) this._autoFocus(dt);
    const camMoved = this.controls.update();
    const now = performance.now();
    const live =
      this._dirty ||
      camMoved ||
      maxVel > 0.05 ||
      !!this.walk;
    const gap = live ? (this.softwareGpu ? SOFTWARE_MS : 0) : this._pulsing ? PULSE_MS : IDLE_MS;
    if (now - (this._drawnAt ?? 0) < gap) return;
    this._dirty = false;
    this._drawnAt = now;
    this.renderer.render(this.scene, this.camera);
  }

  // ------------------------------------------------------------------ auto-focus on the moving bodies
  _autoFocus(dt) {
    if (!this.robot || !this._home || dt <= 0) return;
    const now = performance.now();
    this._bodyPrev ??= new Map();
    this._bodyAct ??= new Map();
    const decay = Math.exp(-dt / FOCUS_DECAY_S);
    const box = new THREE.Box3();
    const wp = new THREE.Vector3();
    let any = false;
    for (const [name, b] of this.robot.bodies) {
      b.node.getWorldPosition(wp);
      const prev = this._bodyPrev.get(name);
      const speed = prev ? wp.distanceTo(prev) / dt : 0;
      if (prev) prev.copy(wp);
      else this._bodyPrev.set(name, wp.clone());
      const act = Math.max((this._bodyAct.get(name) ?? 0) * decay, speed);
      this._bodyAct.set(name, act);
      if (act > FOCUS_MOVING_MPS) {
        any = true;
        box.expandByPoint(wp);
        // the joint that drives this body sits at its parent: include it so a swinging forearm keeps its elbow in view
        const parent = b.node.parent;
        if (parent && parent !== this.robot.root && parent.isObject3D) box.expandByPoint(parent.getWorldPosition(new THREE.Vector3()));
      }
    }
    if (any) this._focusSeenAt = now;
    if (this._userCamActive || now - this._userCamAt < FOCUS_USER_HOLD_MS) return;

    let look, dist;
    if (any) {
      look = box.getCenter(new THREE.Vector3());
      const radius = Math.max(0.18, box.getSize(new THREE.Vector3()).length() / 2 + 0.15);
      const half = (this.camera.fov * Math.PI) / 360;
      dist = Math.min(this._home.dist, Math.max(FOCUS_MIN_DIST, (radius / Math.sin(half)) * 1.05));
    } else if (now - (this._focusSeenAt ?? -Infinity) > FOCUS_RETURN_S * 1000) {
      look = this._home.look;
      dist = this._home.dist;
    } else {
      return; // a short pause in the motion: hold the current framing
    }
    const target = this.controls.target;
    const dir = this.camera.position.clone().sub(target);
    const curDist = dir.length();
    if (target.distanceTo(look) < 0.002 && Math.abs(curDist - dist) < 0.002) return;
    const k = 1 - Math.exp(-dt / FOCUS_EASE_S);
    target.lerp(look, k);
    const nextDist = curDist + (dist - curDist) * k;
    this.camera.position.copy(target).add(dir.normalize().multiplyScalar(nextDist));
    this._dirty = true;
  }

  // ------------------------------------------------------------------ walk mode (Level 2 sandbox)
  _walkFrame(dt) {
    const w = this.walk;
    const k = 1 - Math.exp(-dt / 0.05); // state arrives at ~20 Hz; short ease hides the poll steps
    if (w.target) {
      this.angles = this.angles.map((a, i) => (w.target[i] == null ? a : a + (w.target[i] - a) * k));
      this._applyPose(this.robot, this.angles);
    }
    const pelvis = this.robot.bodies.get("pelvis")?.node;
    if (pelvis && w.rootPos) {
      if (!w.shown) {
        pelvis.position.copy(w.rootPos);
        pelvis.quaternion.copy(w.rootQuat);
        w.shown = true;
      } else {
        pelvis.position.lerp(w.rootPos, k);
        pelvis.quaternion.slerp(w.rootQuat, k);
      }
      // follow camera: keep the user's orbit offset, move the target with the pelvis (in three.js y-up world)
      const p = this.zUp.localToWorld(pelvis.position.clone());
      p.y = Math.max(0.6, p.y - 0.1);
      const delta = p.clone().sub(this.controls.target);
      this.controls.target.add(delta);
      this.camera.position.add(delta);
      this.sun.position.set(p.x + 2.5, 4, p.z + 2);
      this.sun.target.position.copy(p);
    }
    if (this.course) {
      const t = performance.now() / 1000;
      this.course.rings.forEach((r, i) => {
        const next = i === w.nextIndex;
        r.material.opacity = next ? 0.75 + 0.25 * Math.sin(t * 5) : i < w.nextIndex && w.running ? 0.25 : 0.45;
        r.scale.setScalar(next ? 1 + 0.06 * Math.sin(t * 5) : 1);
        r.userData.beacon.visible = next;
      });
    }
  }

  _buildCourse(geometry) {
    if (this.course) {
      this.zUp.remove(this.course.group);
      this.course.group.traverse((o) => {
        o.geometry?.dispose();
        o.material?.dispose?.();
      });
      this.course = null;
    }
    if (!geometry) return;
    const group = new THREE.Group();
    for (const b of geometry.boxes ?? []) {
      const [r, g, bl] = b.rgba ?? [0.4, 0.45, 0.55, 1];
      const mesh = new THREE.Mesh(
        new THREE.BoxGeometry(2 * b.size[0], 2 * b.size[1], 2 * b.size[2]),
        new THREE.MeshStandardNodeMaterial({ color: new THREE.Color(r, g, bl), roughness: 0.8, metalness: 0.1 })
      );
      mesh.position.set(...b.pos);
      if (b.quat) mesh.quaternion.set(b.quat[1], b.quat[2], b.quat[3], b.quat[0]); // MuJoCo wxyz -> three xyzw
      mesh.castShadow = mesh.receiveShadow = true;
      mesh.name = b.name ?? "box";
      group.add(mesh);
    }
    const radius = geometry.checkpoint_radius ?? 0.5;
    const rings = (geometry.checkpoints ?? []).map((c) => {
      // torus lies in its local XY plane, which is the MuJoCo ground plane inside the z-up group
      const ring = new THREE.Mesh(
        new THREE.TorusGeometry(radius, 0.035, 8, 48),
        new THREE.MeshBasicNodeMaterial({ color: "#6366f1", transparent: true, opacity: 0.45, depthWrite: false })
      );
      ring.position.set(c[0], c[1], (c[2] ?? 0) + 0.03);
      const beacon = new THREE.Mesh(
        new THREE.CylinderGeometry(0.02, 0.02, 1.6, 8).rotateX(Math.PI / 2),
        new THREE.MeshBasicNodeMaterial({ color: "#ffe066", transparent: true, opacity: 0.8 })
      );
      beacon.position.set(c[0], c[1], (c[2] ?? 0) + 0.8);
      beacon.visible = false;
      ring.userData.beacon = beacon;
      group.add(ring, beacon);
      return ring;
    });
    this.zUp.add(group);
    this.course = { group, rings };
  }

  /**
   * Walk sandbox state from GET /walk/state: base {pos, quat (wxyz)}, q (26 rad, joint-map order), geometry,
   * checkpoint {index, total}. Display only.
   */
  setWalk(state) {
    if (this.mode !== "walk" || !state) return;
    const w = (this.walk ??= { shown: false, nextIndex: -1, geoKey: null });
    const geoKey = state.geometry ? JSON.stringify(state.geometry) : null;
    if (geoKey !== w.geoKey) {
      w.geoKey = geoKey;
      this._buildCourse(state.geometry);
    }
    if (Array.isArray(state.q) && state.q.length >= this.joints.length) w.target = state.q.map((v) => v / fk.DEG);
    if (state.base?.pos && state.base?.quat) {
      const [qw, qx, qy, qz] = state.base.quat;
      w.rootPos = new THREE.Vector3(...state.base.pos);
      w.rootQuat = new THREE.Quaternion(qx, qy, qz, qw).normalize();
    }
    w.nextIndex = state.checkpoint ? state.checkpoint.index : -1;
    w.running = !!state.running;
    try {
      this._syncProps(state.props);
      this._syncPhysics(state.physics);
    } catch (e) {
      console.warn("[twin] walk overlay", e); // display only; the robot keeps drawing
    }
  }

  /** #9 thrown objects: one mesh per prop id (ball: size [r]; box: half sizes), MuJoCo world, quat wxyz. */
  _syncProps(props) {
    const map = (this.propMeshes ??= new Map());
    const seen = new Set();
    for (const p of Array.isArray(props) ? props : []) {
      if (!Array.isArray(p?.pos)) continue;
      const key = `${p.id}:${p.kind}`;
      seen.add(key);
      let mesh = map.get(key);
      if (!mesh) {
        const s = p.size ?? [];
        const geo = p.kind === "box"
          ? new THREE.BoxGeometry(2 * (s[0] ?? 0.125), 2 * (s[1] ?? s[0] ?? 0.125), 2 * (s[2] ?? s[0] ?? 0.125))
          : new THREE.SphereGeometry(s[0] ?? 0.1, 20, 14);
        this._propTex ??= { box: this._makePropTexture("box"), ball: this._makePropTexture("ball") };
        mesh = new THREE.Mesh(
          geo,
          new THREE.MeshStandardNodeMaterial({
            map: p.kind === "box" ? this._propTex.box : this._propTex.ball,
            roughness: p.kind === "box" ? 0.78 : 0.42,
            metalness: 0.05,
          })
        );
        mesh.castShadow = true;
        this.zUp.add(mesh);
        map.set(key, mesh);
      }
      mesh.position.set(...p.pos);
      if (Array.isArray(p.quat) && p.quat.length === 4) mesh.quaternion.set(p.quat[1], p.quat[2], p.quat[3], p.quat[0]);
    }
    for (const [key, mesh] of map) {
      if (seen.has(key)) continue;
      this.zUp.remove(mesh);
      mesh.geometry.dispose();
      mesh.material.dispose();
      map.delete(key);
    }
  }

  /** #2 physics overlay (toggle setPhysicsOverlay): CoM, capture point, support polygon, contact force arrows. */
  _syncPhysics(ph) {
    if (!this.physicsGroup) {
      const g = (this.physicsGroup = new THREE.Group());
      g.visible = !!this.physicsOn;
      const dot = (col, r) => new THREE.Mesh(new THREE.SphereGeometry(r, 16, 10), new THREE.MeshBasicNodeMaterial({ color: col, depthTest: false, transparent: true }));
      this.phCom = dot("#ffe066", 0.04);
      this.phComFloor = dot("#ffe066", 0.025);
      this.phCp = dot("#ff5c57", 0.035);
      const lines = (col) => {
        const l = new THREE.LineSegments(new THREE.BufferGeometry(), new THREE.LineBasicNodeMaterial({ color: col, depthTest: false, transparent: true }));
        l.frustumCulled = false;
        l.renderOrder = 5;
        return l;
      };
      this.phSupport = lines("#52d984");
      this.phForces = lines("#3dc7f2");
      this.phTrail = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicNodeMaterial({ color: "#ffe066", transparent: true, opacity: 0.65 }));
      this.phTrail.frustumCulled = false;
      this.phTrail.renderOrder = 4;
      for (const o of [this.phCom, this.phComFloor, this.phCp]) o.renderOrder = 5;
      g.add(this.phCom, this.phComFloor, this.phCp, this.phSupport, this.phForces, this.phTrail);
      this.zUp.add(g);
    }
    const set = (line, pts) => line.geometry.setAttribute("position", new THREE.Float32BufferAttribute(pts, 3));
    const com = ph?.com;
    this.phCom.visible = this.phComFloor.visible = Array.isArray(com);
    if (Array.isArray(com)) {
      this.phCom.position.set(...com);
      this.phComFloor.position.set(com[0], com[1], 0.01);
      // #7 CoM momentum trail (last 90 samples)
      this.comTrailPts.push(com[0], com[1], com[2]);
      if (this.comTrailPts.length > 270) this.comTrailPts.splice(0, 3);
      set(this.phTrail, this.comTrailPts);
    }
    const cp = ph?.capture_point;
    this.phCp.visible = Array.isArray(cp);
    if (Array.isArray(cp)) this.phCp.position.set(cp[0], cp[1], 0.012);
    const hull = Array.isArray(ph?.support) ? ph.support : [];
    const seg = [];
    for (let i = 0; i < hull.length && hull.length > 1; i++) {
      const a = hull[i], b = hull[(i + 1) % hull.length];
      seg.push(a[0], a[1], 0.01, b[0], b[1], 0.01);
    }
    set(this.phSupport, seg);
    const f = [];
    const contacts = Array.isArray(ph?.contacts) ? ph.contacts : [];
    for (const c of contacts) {
      if (!Array.isArray(c?.pos) || !Array.isArray(c?.force)) continue;
      const k = 0.0015; // m per N: the robot's weight (~250 N) draws about 0.4 m
      f.push(...c.pos, c.pos[0] + k * c.force[0], c.pos[1] + k * c.force[1], c.pos[2] + k * c.force[2]);
    }
    set(this.phForces, f);
  }

  setPhysicsOverlay(on) {
    this.physicsOn = !!on;
    if (this.physicsGroup) this.physicsGroup.visible = this.physicsOn;
  }

  walkJson(json) {
    this.setWalk(JSON.parse(json));
  }

  // ------------------------------------------------------------------ API used from Blazor
  _broadcastCamera() {
    for (const other of SYNC_TWINS) {
      if (other === this || !other.syncEnabled || other.environment !== this.environment || !other.camera || !other.controls) continue;
      other._syncing = true;
      try {
        other.camera.position.copy(this.camera.position);
        other.controls.target.copy(this.controls.target);
        other._userCamAt = performance.now();
        other.controls.update();
        other._dirty = true;
      } finally {
        other._syncing = false;
      }
    }
  }

  setCameraSync(on) {
    this.syncEnabled = !!on;
  }

  setCamera(name, broadcast = false) {
    const p = CAMERA_PRESETS[name] ?? CAMERA_PRESETS.iso;
    let lookThree;
    let elDeg = p[1];
    if (name === "head" && this.robot) {
      this.zUp?.updateMatrixWorld(true);
      const headNode = this.robot.bodies.get("head_yaw_link")?.node ?? this.robot.bodies.get("head_pitch_link")?.node;
      if (headNode) {
        lookThree = headNode.getWorldPosition(new THREE.Vector3());
        if (this.environment === "supine") elDeg = -32;
      }
    }
    if (!lookThree) {
      const look = ENV_LOOKAT[name] ?? ENV_LOOKAT[this.environment] ?? LOOKAT_MJ;
      lookThree = mjToThree(look);
    }
    const az = p[0] * fk.DEG;
    const el = elDeg * fk.DEG;
    const fwdThree = mjToThree([Math.cos(el) * Math.cos(az), Math.cos(el) * Math.sin(az), Math.sin(el)]);
    this.camera.position.copy(lookThree).sub(fwdThree.multiplyScalar(p[2]));
    this.controls.target.copy(lookThree);
    this._home = { look: lookThree.clone(), dist: p[2] }; // where auto-focus returns when the robot is still
    this._userCamAt = -Infinity;
    this.controls.update();
    this._dirty = true;
    if (broadcast && this.syncEnabled && !this._syncing) {
      this._broadcastCamera();
    }
  }

  resetNeutral() {
    if (!this.joints || !this.robot) return;
    this._rootPosTarget = null;
    this._rootQuatTarget = null;
    this._bodyPrev?.clear();
    this._bodyAct?.clear();
    this._focusSeenAt = -Infinity;
    if (!this.walk) this._resetEnvPelvis();
    this.angles = this.joints.map((j) => j.defaultDeg);
    this.target = [...this.angles];
    this._applyPose(this.robot, this.angles);
    this._dirty = true;
  }

  setGhost(on) {
    this.ghostOn = !!on;
    this._refreshGhost();
  }

  /** #6: "status" | "thermal" | "torque" | "error" */
  setOverlayMode(mode) {
    this.overlayMode = ["status", "thermal", "torque", "error"].includes(mode) ? mode : "status";
    if (this.angles) this._refreshStatus(this.angles);
  }

  /** #9: Highlight the joint currently focused in the UI slider or Ask bar. */
  setFocusJoint(index) {
    this.focusJoint = Number.isInteger(index) ? index : -1;
    if (this.angles) this._refreshStatus(this.angles);
  }

  /** #3: Toggle Studio PMREM IBL reflections. */
  setStudioLighting(on) {
    this.studioIblOn = !!on;
    this.scene.environment = this.studioIblOn ? this._envTex ?? null : null;
  }

  info() {
    return {
      backend: this.backend,
      fkOk: this.fkSelfTest?.ok ?? false,
      fkMaxPosMm: (this.fkSelfTest?.maxPosM ?? NaN) * 1000,
      extras: this.extrasStatus ?? null,
      glbBytes: this.manifest?.glb?.bytes ?? 0,
      draco: this.manifest?.glb?.draco ?? false,
      softwareGpu: !!this.softwareGpu,
    };
  }

  async ready() {
    await this.extras;
    return this.info();
  }

  /**
   * state: { actual: number[26]|null, sim: number[26]|null, temps: number[26]|null, mode: 'real'|'virtual',
   *          preview: { index, deg }|null, job: string|null, results: {job: {ok}}, primaryJoint: string|null }
   * Returns feedback for the proposed (preview) pose: { self: [...], stand: [...], limit }.
   */
  update(state) {
    this.state = state ?? {};
    const actual = this.state.actual && this.state.actual.length >= this.joints.length ? this.state.actual : null;
    this.target = actual ?? this.joints.map((j) => j.defaultDeg);
    if (!actual && this.angles) this.target = [...this.angles];
    const cur = actual ?? this.angles;

    // Streamed MuJoCo root pose (field / supine only; keep stand mode pinned to the stand)
    const base = this.state.base;
    if (
      this.mode !== "walk" &&
      this.environment !== "stand" &&
      Array.isArray(base?.pos) &&
      base.pos.length === 3 &&
      Array.isArray(base?.quat) &&
      base.quat.length === 4
    ) {
      const [qw, qx, qy, qz] = base.quat;
      this._rootPosTarget = new THREE.Vector3(base.pos[0], base.pos[1], base.pos[2]);
      this._rootQuatTarget = new THREE.Quaternion(qx, qy, qz, qw).normalize();
    } else if (this.environment === "stand" || !actual) {
      this._rootPosTarget = null;
      this._rootQuatTarget = null;
    }

    // proposed pose while a slider is dragged
    let preview = null;
    let feedback = { self: [], stand: [], limit: 0, checked: false };
    if (this.state.preview && Number.isInteger(this.state.preview.index)) {
      preview = [...cur];
      preview[this.state.preview.index] = this.state.preview.deg;
      if (this.checker) {
        const res = this.checker.check(preview);
        const toPoint = (h) => ({ ...h, point: undefined });
        feedback = { self: res.self.map(toPoint), stand: res.stand.map(toPoint), checked: true };
        this._hitBodies = new Set([...res.self.flatMap((h) => [h.a, h.b]), ...res.stand.map((h) => h.a)]);
      }
      const j = this.joints[this.state.preview.index];
      const ls = limitStatus(j, this.state.preview.deg);
      feedback.limit = ls.degMargin < 15 ? 1 - Math.max(0, ls.degMargin) / 15 : 0;
    } else {
      this._hitBodies = null;
    }
    this.previewPose = preview;
    this.feedback = feedback;
    this._refreshGhost();
    this._refreshStatus(cur);
    return feedback;
  }

  _refreshGhost() {
    const g = this.ghost;
    if (!g) return;
    if (this.previewPose) {
      g.uColor.value.copy(C.ghostPreview);
      this._applyPose(g, this.previewPose);
      g.root.visible = true;
      return;
    }
    const sim = this.state.sim;
    const showSim = this.ghostOn && this.state.mode === "real" && sim && sim.length >= this.joints.length;
    if (showSim) {
      g.uColor.value.copy(C.ghostSim);
      this._applyPose(g, sim);
    }
    g.root.visible = !!showSim;
  }

  _heatmapColor(u) {
    const t = Math.min(1, Math.max(0, u));
    const c = new THREE.Color();
    if (t < 0.33) c.set("#1d4ed8").lerp(new THREE.Color("#22c55e"), t / 0.33);
    else if (t < 0.66) c.set("#22c55e").lerp(new THREE.Color("#f59e0b"), (t - 0.33) / 0.33);
    else c.set("#f59e0b").lerp(new THREE.Color("#ef4444"), (t - 0.66) / 0.34);
    return c;
  }

  _refreshStatus(cur) {
    const temps = this.state.temps;
    const sim = this.state.mode === "real" ? this.state.sim : null;
    let pulsing = false;
    for (const [name, b] of this.robot.bodies) {
      let col = null;
      let amt = 0;
      const focused = b.joint != null && b.joint === this.focusJoint ? 1 : 0;
      if (this._hitBodies?.has(name)) {
        col = C.hit;
        amt = 1;
      } else if (b.joint != null) {
        const j = this.joints[b.joint];
        const q = cur[b.joint];
        const ls = limitStatus(j, q);
        const t = temps?.[b.joint];
        const err = sim && Number.isFinite(sim[b.joint]) ? Math.abs(sim[b.joint] - q) : 0;
        if (this.overlayMode === "thermal") {
          const u = t != null ? (t - 25) / 50 : 0.1;
          col = this._heatmapColor(u);
          amt = 0.78;
        } else if (this.overlayMode === "torque") {
          const span = Math.max(1, j.maxDeg - j.minDeg);
          const load = Math.abs(q - j.defaultDeg) / (span * 0.5);
          col = this._heatmapColor(load);
          amt = 0.72;
        } else if (this.overlayMode === "error") {
          col = this._heatmapColor(err / 6);
          amt = err > 0.2 ? 0.75 : 0.18;
        } else {
          if (ls.level === 2) [col, amt] = [C.red, 0.9];
          else if (t != null && t >= 55) [col, amt] = [C.heat, Math.min(1, 0.4 + (t - 55) / 20)];
          else if (err > 2) [col, amt] = [C.error, Math.min(1, 0.3 + (err - 2) / 6)];
          else if (ls.level === 1) [col, amt] = [C.amber, 0.55];
        }
      }
      for (const s of b.status.mats) {
        if (col) s.uStatus.value.copy(col);
        s.uAmt.value = amt;
        s.uFocus.value = focused;
      }
      pulsing ||= amt > 0;
    }
    this._pulsing = pulsing; // a status colour pulses (sin(time) in _statusMaterial): redraw it every PULSE_MS
    this._dirty = true;
  }

  diagnostics() {
    return {
      ...this.info(),
      rapierPairs: this.checker?.pairs.length ?? 0,
    };
  }

  // JSON-string entry points for Blazor (source-generated, trim-safe serialisation on the .NET side)
  updateJson(json) {
    return JSON.stringify(this.update(JSON.parse(json)));
  }

  infoJson() {
    return JSON.stringify(this.info());
  }

  async readyJson() {
    return JSON.stringify(await this.ready());
  }

  dispose() {
    SYNC_TWINS.delete(this);
    this.renderer?.setAnimationLoop(null);
    this._resize?.disconnect();
    this.checker?.dispose?.();
    this.checker = null;
    this._envTex?.dispose?.();
    this._envTex = null;
    this.scene?.traverse((o) => {
      if (o.geometry) o.geometry.dispose?.();
      const mats = Array.isArray(o.material) ? o.material : o.material ? [o.material] : [];
      for (const m of mats) {
        m.map?.dispose?.();
        m.dispose?.();
      }
    });
    this.controls?.dispose();
    this.renderer?.dispose();
  }
}

export async function create(canvas, opts) {
  const t = new Twin(canvas, opts ?? {});
  await t.init();
  if (new URLSearchParams(location.search).has("twindebug")) globalThis.__poTwin = t; // test/debug hook only
  return t;
}
