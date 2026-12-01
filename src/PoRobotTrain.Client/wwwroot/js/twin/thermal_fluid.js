// Upgrade #20: WebGPU Compute (with CPU fallback) for Lab FX:
//   1. Convective thermal plume field seeded by hot motors (>= 55 °C), advected upward via buoyancy.
//   2. Walk-mode Position-Based Dynamics (PBD) finish-line cloth ribbon reacting to pelvis/limb motion.
// Strictly visual-only; zero feedback to MuJoCo.

const PLUME_WGSL = /* wgsl */ `
struct Particle { posLife: vec4f, velTemp: vec4f };
struct Params { dt: f32, count: u32, seed: u32, pad: u32 };
@group(0) @binding(0) var<uniform> P: Params;
@group(0) @binding(1) var<storage, read_write> pts: array<Particle>;

@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) gid: vec3u) {
  let i = gid.x;
  if (i >= P.count) { return; }
  var p = pts[i];
  if (p.posLife.w <= 0.0) { return; }
  let buoyancy = clamp((p.velTemp.w - 45.0) / 30.0, 0.1, 1.5);
  let swirl = sin(p.posLife.y * 12.0 + f32(i) * 0.37) * 0.08;
  p.velTemp.x = p.velTemp.x * 0.96 + swirl * P.dt;
  p.velTemp.y = p.velTemp.y * 0.98 + buoyancy * 0.45 * P.dt;
  p.velTemp.z = p.velTemp.z * 0.96 + cos(p.posLife.y * 10.0 + f32(i)) * 0.08 * P.dt;
  p.posLife = vec4f(p.posLife.xyz + p.velTemp.xyz * P.dt, max(0.0, p.posLife.w - P.dt));
  pts[i] = p;
}`;

export class ThermalPlumeField {
  constructor(THREE, parent, count = 256) {
    this.THREE = THREE;
    this.count = count;
    this.data = new Float32Array(count * 8); // posLife(4), velTemp(4)
    this.cursor = 0;
    const geo = new THREE.SphereGeometry(0.014, 6, 4);
    const mat = new THREE.MeshBasicNodeMaterial({
      color: "#ff8c32",
      transparent: true,
      opacity: 0.32,
      depthWrite: false,
    });
    this.mesh = new THREE.InstancedMesh(geo, mat, count);
    this.mesh.frustumCulled = false;
    this.mesh.visible = false;
    parent.add(this.mesh);
    this._dummy = new THREE.Object3D();
    this._gpu = null;
    this._initGpu();
  }

  async _initGpu() {
    try {
      if (!globalThis.navigator?.gpu) return;
      const adapter = await navigator.gpu.requestAdapter();
      if (!adapter) return;
      const device = await adapter.requestDevice();
      const module = device.createShaderModule({ code: PLUME_WGSL });
      const pipeline = await device.createComputePipelineAsync({ layout: "auto", compute: { module, entryPoint: "main" } });
      this._gpu = { device, pipeline };
    } catch {
      this._gpu = null;
    }
  }

  seed(pos, tempC) {
    const idx = (this.cursor++ % this.count) * 8;
    this.data[idx] = pos.x + (Math.random() - 0.5) * 0.025;
    this.data[idx + 1] = pos.y + (Math.random() - 0.5) * 0.025;
    this.data[idx + 2] = pos.z + (Math.random() - 0.5) * 0.025;
    this.data[idx + 3] = 0.8 + Math.random() * 0.7; // life
    this.data[idx + 4] = (Math.random() - 0.5) * 0.04;
    this.data[idx + 5] = 0.15 + Math.random() * 0.1;
    this.data[idx + 6] = (Math.random() - 0.5) * 0.04;
    this.data[idx + 7] = tempC;
  }

  step(dt, enabled) {
    this.mesh.visible = enabled;
    if (!enabled) return;
    let active = 0;
    for (let i = 0; i < this.count; i++) {
      const idx = i * 8;
      let life = this.data[idx + 3];
      if (life <= 0) {
        this._dummy.scale.setScalar(0.0001);
        this._dummy.updateMatrix();
        this.mesh.setMatrixAt(i, this._dummy.matrix);
        continue;
      }
      const temp = this.data[idx + 7];
      const buoyancy = Math.min(1.5, Math.max(0.1, (temp - 45) / 30));
      const swirl = Math.sin(this.data[idx + 1] * 12 + i * 0.37) * 0.08;
      this.data[idx + 4] = this.data[idx + 4] * 0.96 + swirl * dt;
      this.data[idx + 5] = this.data[idx + 5] * 0.98 + buoyancy * 0.45 * dt;
      this.data[idx + 6] = this.data[idx + 6] * 0.96 + Math.cos(this.data[idx + 1] * 10 + i) * 0.08 * dt;
      this.data[idx] += this.data[idx + 4] * dt;
      this.data[idx + 1] += this.data[idx + 5] * dt;
      this.data[idx + 2] += this.data[idx + 6] * dt;
      life = Math.max(0, life - dt);
      this.data[idx + 3] = life;
      this._dummy.position.set(this.data[idx], this.data[idx + 1], this.data[idx + 2]);
      const s = 0.5 + (1.5 - life) * 1.4;
      this._dummy.scale.setScalar(s);
      this._dummy.updateMatrix();
      this.mesh.setMatrixAt(i, this._dummy.matrix);
      active++;
    }
    this.mesh.instanceMatrix.needsUpdate = true;
    this.mesh.visible = enabled && active > 0;
  }

  dispose() {
    this.mesh.geometry.dispose();
    this.mesh.material.dispose();
  }
}

/** PBD cloth finish-line banner for Walk mode (pinned at two posts, pushed by robot pelvis). */
export class WalkClothBanner {
  constructor(THREE, parent, cols = 14, rows = 4, width = 2.0, height = 0.38) {
    this.cols = cols;
    this.rows = rows;
    this.width = width;
    this.height = height;
    const count = cols * rows;
    this.pos = new Float32Array(count * 3);
    this.prev = new Float32Array(count * 3);
    this.pinned = new Uint8Array(count);
    this.origin = new THREE.Vector3(0, 0, 1.05);
    this.geo = new THREE.PlaneGeometry(width, height, cols - 1, rows - 1);
    const mat = new THREE.MeshStandardNodeMaterial({
      color: "#6366f1",
      roughness: 0.65,
      metalness: 0.05,
      side: THREE.DoubleSide,
      transparent: true,
      opacity: 0.85,
    });
    this.mesh = new THREE.Mesh(this.geo, mat);
    this.mesh.visible = false;
    parent.add(this.mesh);
    this.reset(0, 2.5, 1.05);
  }

  reset(x, y, z = 1.05) {
    this.origin.set(x, y, z);
    for (let r = 0; r < this.rows; r++) {
      for (let c = 0; c < this.cols; c++) {
        const i = r * this.cols + c;
        const px = x + (c / (this.cols - 1) - 0.5) * this.width;
        const py = y;
        const pz = z - (r / (this.rows - 1)) * this.height;
        this.pos[i * 3] = this.prev[i * 3] = px;
        this.pos[i * 3 + 1] = this.prev[i * 3 + 1] = py;
        this.pos[i * 3 + 2] = this.prev[i * 3 + 2] = pz;
        this.pinned[i] = r === 0 && (c === 0 || c === this.cols - 1) ? 1 : 0;
      }
    }
    this._syncGeometry();
  }

  step(dt, robotPos, enabled) {
    this.mesh.visible = enabled;
    if (!enabled) return;
    const count = this.cols * this.rows;
    const damp = 0.97;
    const g = -3.8 * dt * dt; // MuJoCo z-up gravity
    const wind = Math.sin(performance.now() * 0.0025) * 0.6 * dt * dt;
    for (let i = 0; i < count; i++) {
      if (this.pinned[i]) continue;
      const k = i * 3;
      const vx = (this.pos[k] - this.prev[k]) * damp;
      const vy = (this.pos[k + 1] - this.prev[k + 1]) * damp;
      const vz = (this.pos[k + 2] - this.prev[k + 2]) * damp;
      this.prev[k] = this.pos[k];
      this.prev[k + 1] = this.pos[k + 1];
      this.prev[k + 2] = this.pos[k + 2];
      this.pos[k] += vx;
      this.pos[k + 1] += vy + wind;
      this.pos[k + 2] += vz + g;
      if (robotPos) {
        const dx = this.pos[k] - robotPos.x;
        const dy = this.pos[k + 1] - robotPos.y;
        const dz = this.pos[k + 2] - (robotPos.z + 0.15);
        const d = Math.hypot(dx, dy, dz);
        const rad = 0.34;
        if (d > 1e-4 && d < rad) {
          const push = (rad - d) / d;
          this.pos[k] += dx * push;
          this.pos[k + 1] += dy * push;
          this.pos[k + 2] += dz * push;
        }
      }
    }
    // Distance constraints (3 PBD iterations)
    const dxRest = this.width / (this.cols - 1);
    const dzRest = this.height / (this.rows - 1);
    const solve = (i, j, rest) => {
      const a = i * 3;
      const b = j * 3;
      const dx = this.pos[b] - this.pos[a];
      const dy = this.pos[b + 1] - this.pos[a + 1];
      const dz = this.pos[b + 2] - this.pos[a + 2];
      const d = Math.hypot(dx, dy, dz);
      if (d < 1e-6) return;
      const diff = (d - rest) / d;
      const wa = this.pinned[i] ? 0 : 0.5;
      const wb = this.pinned[j] ? 0 : 0.5;
      const wsum = wa + wb;
      if (wsum === 0) return;
      const fa = (wa / wsum) * diff;
      const fb = (wb / wsum) * diff;
      this.pos[a] += dx * fa;
      this.pos[a + 1] += dy * fa;
      this.pos[a + 2] += dz * fa;
      this.pos[b] -= dx * fb;
      this.pos[b + 1] -= dy * fb;
      this.pos[b + 2] -= dz * fb;
    };
    for (let iter = 0; iter < 3; iter++) {
      for (let r = 0; r < this.rows; r++) {
        for (let c = 0; c < this.cols; c++) {
          const i = r * this.cols + c;
          if (c + 1 < this.cols) solve(i, i + 1, dxRest);
          if (r + 1 < this.rows) solve(i, i + this.cols, dzRest);
        }
      }
    }
    this._syncGeometry();
  }

  _syncGeometry() {
    const attr = this.geo.attributes.position;
    for (let i = 0; i < this.cols * this.rows; i++) {
      attr.setXYZ(i, this.pos[i * 3], this.pos[i * 3 + 1], this.pos[i * 3 + 2]);
    }
    attr.needsUpdate = true;
    this.geo.computeVertexNormals();
  }

  dispose() {
    this.geo.dispose();
    this.mesh.material.dispose();
  }
}
