// Live 3D R1 stand twin for the Blazor control UI.
// three.js WebGPURenderer (falls back to WebGL2 automatically) + TSL node materials, Draco glTF exported from the
// compiled MuJoCo model, Rapier pose checks.
// It only *displays* poses that MuJoCo / the robot produced (and checks proposed ones); it never simulates.
// Walk mode (opts.mode = "walk", Level 2 sandbox, docs/service_api.md §3): no stand, the floating base follows the
// pelvis pose the service's headless MuJoCo reports, the course (boxes, checkpoint rings) is drawn from its geometry
// and the camera follows the robot.
import * as THREE from "three/webgpu";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
import { DRACOLoader } from "three/addons/loaders/DRACOLoader.js";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { RoomEnvironment } from "three/addons/environments/RoomEnvironment.js";
import * as fk from "./fk.js";
import {
  DRACO_PATH,
  IDLE_MS,
  LOOKAT_MJ,
  PULSE_MS,
  SOFTWARE_MS,
  SUPINE_PELVIS,
  SUPINE_QUAT,
  WALK_IDLE_PELVIS,
  limitStatus,
  mjToThree,
  softwareGpu,
} from "./constants.js";
import {
  buildFieldEnv,
  buildStand,
  buildSupineEnv,
  makeWorkshopFloorTexture,
  normEnv,
} from "./environments.js";
import { makeGhost, prepareRobot, refreshGhost, refreshStatus } from "./materials.js";
import { SYNC_TWINS, autoFocus, broadcastCamera, setCamera } from "./camera.js";
import { buildCourse, syncPhysics, syncProps, walkFrame } from "./walk.js";

class Twin {
  constructor(canvas, opts) {
    this.canvas = canvas;
    this.base = opts.base ?? "twin/";
    this.mode = opts.mode === "walk" ? "walk" : "stand";
    this.environment = normEnv(opts.environment ?? (this.mode === "walk" ? "field" : "stand"));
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
        broadcastCamera(this);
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
    const floorTex = makeWorkshopFloorTexture(this.mode === "walk");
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

    this.robot = prepareRobot(gltf.scene, manifest);
    this.zUp.add(this.robot.root);
    this.ghost = makeGhost(gltf.scene, manifest);
    this.zUp.add(this.ghost.root);
    const pelvisNode = this.robot.bodies.get("pelvis")?.node;
    this._standPelvisPos = pelvisNode ? pelvisNode.position.clone() : new THREE.Vector3(0, 0, 1.0);
    this._standPelvisQuat = pelvisNode ? pelvisNode.quaternion.clone() : new THREE.Quaternion();
    this.standGroup = buildStand(manifest.stand, this.mode !== "walk");
    this.zUp.add(this.standGroup);
    this.supineGroup = buildSupineEnv();
    this.zUp.add(this.supineGroup);
    this.fieldGroup = buildFieldEnv();
    this.zUp.add(this.fieldGroup);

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
    const next = normEnv(env);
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
      walkFrame(this, dt);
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
    if (!this.walk) autoFocus(this, dt);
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
      buildCourse(this, state.geometry);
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
      syncProps(this, state.props);
      syncPhysics(this, state.physics);
    } catch (e) {
      console.warn("[twin] walk overlay", e); // display only; the robot keeps drawing
    }
  }

  setPhysicsOverlay(on) {
    this.physicsOn = !!on;
    if (this.physicsGroup) this.physicsGroup.visible = this.physicsOn;
  }

  walkJson(json) {
    this.setWalk(JSON.parse(json));
  }

  // ------------------------------------------------------------------ API used from Blazor
  setCameraSync(on) {
    this.syncEnabled = !!on;
  }

  setCamera(name, broadcast = false) {
    setCamera(this, name, broadcast);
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
    refreshGhost(this);
  }

  /** #6: "status" | "thermal" | "torque" | "error" */
  setOverlayMode(mode) {
    this.overlayMode = ["status", "thermal", "torque", "error"].includes(mode) ? mode : "status";
    if (this.angles) refreshStatus(this, this.angles);
  }

  /** #9: Highlight the joint currently focused in the UI slider or Ask bar. */
  setFocusJoint(index) {
    this.focusJoint = Number.isInteger(index) ? index : -1;
    if (this.angles) refreshStatus(this, this.angles);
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
    refreshGhost(this);
    refreshStatus(this, cur);
    return feedback;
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
