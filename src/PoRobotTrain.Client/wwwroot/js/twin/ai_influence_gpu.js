// Enhancement #4 (WebGPU + CPU fallback): Spatial Influence Maps
// 64x64 RGBA32F ping-pong WGSL compute shader (10 Hz diffusion/decay, 50 Hz bilinear gradient sampling).

const WGSL_DIFFUSE_SHADER = /* wgsl */ `
struct Params {
  width: u32,
  height: u32,
  diffusion: f32,
  decay: f32,
};

@group(0) @binding(0) var<uniform> params: Params;
@group(0) @binding(1) var<storage, read> srcGrid: array<vec4<f32>>;
@group(0) @binding(2) var<storage, read_write> dstGrid: array<vec4<f32>>;

@compute @workgroup_size(8, 8)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
  if (gid.x >= params.width || gid.y >= params.height) {
    return;
  }
  let x = gid.x;
  let y = gid.y;
  let w = params.width;
  let h = params.height;
  let idx = y * w + x;

  let up = srcGrid[select(y - 1u, 0u, y == 0u) * w + x];
  let dn = srcGrid[min(y + 1u, h - 1u) * w + x];
  let lt = srcGrid[y * w + select(x - 1u, 0u, x == 0u)];
  let rt = srcGrid[y * w + min(x + 1u, w - 1u)];
  let c = srcGrid[idx];

  let avg = 0.25 * (up + dn + lt + rt);
  dstGrid[idx] = (c + params.diffusion * (avg - c)) * params.decay;
}
`;

export class SpatialInfluenceGpuField {
  constructor(width = 64, height = 64, cellSizeMeters = 0.25) {
    this.width = width;
    this.height = height;
    this.cellSize = cellSizeMeters;
    this.originX = -(width * cellSizeMeters * 0.5);
    this.originY = -(height * cellSizeMeters * 0.5);
    this.front = new Float32Array(width * height * 4);
    this.back = new Float32Array(width * height * 4);
    this.gpuReady = false;
    this._device = null;
    this._pipeline = null;
    this._bufA = null;
    this._bufB = null;
    this._paramBuf = null;
  }

  async initWebGpu() {
    if (typeof navigator === "undefined" || !navigator.gpu) {
      return false;
    }
    try {
      const adapter = await navigator.gpu.requestAdapter();
      if (!adapter) return false;
      this._device = await adapter.requestDevice();
      const module = this._device.createShaderModule({ code: WGSL_DIFFUSE_SHADER });
      this._pipeline = this._device.createComputePipeline({
        layout: "auto",
        compute: { module, entryPoint: "main" }
      });
      const byteLength = this.front.byteLength;
      this._bufA = this._device.createBuffer({
        size: byteLength,
        usage: GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_DST | GPUBufferUsage.COPY_SRC
      });
      this._bufB = this._device.createBuffer({
        size: byteLength,
        usage: GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_DST | GPUBufferUsage.COPY_SRC
      });
      this._paramBuf = this._device.createBuffer({
        size: 16,
        usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST
      });
      this.gpuReady = true;
      return true;
    } catch {
      this.gpuReady = false;
      return false;
    }
  }

  stampGaussian(layer, worldX, worldY, intensity, radiusMeters) {
    const cx = (worldX - this.originX) / this.cellSize;
    const cy = (worldY - this.originY) / this.cellSize;
    const rad = Math.max(1, radiusMeters / this.cellSize);
    const inv = 1 / (2 * rad * rad * 0.35);
    const minX = Math.max(0, Math.floor(cx - rad));
    const maxX = Math.min(this.width - 1, Math.ceil(cx + rad));
    const minY = Math.max(0, Math.floor(cy - rad));
    const maxY = Math.min(this.height - 1, Math.ceil(cy + rad));

    for (let y = minY; y <= maxY; y++) {
      const dy = y - cy;
      for (let x = minX; x <= maxX; x++) {
        const dx = x - cx;
        const val = intensity * Math.exp(-(dx * dx + dy * dy) * inv);
        const idx = (y * this.width + x) * 4 + layer;
        this.front[idx] = Math.max(-1, Math.min(1, this.front[idx] + val));
      }
    }
  }

  diffuseAndDecayCpu(diffusion = 0.18, decay = 0.94) {
    const w = this.width;
    const h = this.height;
    for (let y = 0; y < h; y++) {
      const yUp = Math.max(0, y - 1);
      const yDn = Math.min(h - 1, y + 1);
      for (let x = 0; x < w; x++) {
        const xLt = Math.max(0, x - 1);
        const xRt = Math.min(w - 1, x + 1);
        const c = (y * w + x) * 4;
        const u = (yUp * w + x) * 4;
        const d = (yDn * w + x) * 4;
        const l = (y * w + xLt) * 4;
        const r = (y * w + xRt) * 4;
        for (let k = 0; k < 4; k++) {
          const avg = 0.25 * (this.front[u + k] + this.front[d + k] + this.front[l + k] + this.front[r + k]);
          this.back[c + k] = (this.front[c + k] + diffusion * (avg - this.front[c + k])) * decay;
        }
      }
    }
    const tmp = this.front;
    this.front = this.back;
    this.back = tmp;
  }

  sampleBilinear(layer, worldX, worldY) {
    const gx = Math.max(0, Math.min(this.width - 1.001, (worldX - this.originX) / this.cellSize));
    const gy = Math.max(0, Math.min(this.height - 1.001, (worldY - this.originY) / this.cellSize));
    const x0 = Math.floor(gx);
    const y0 = Math.floor(gy);
    const x1 = Math.min(this.width - 1, x0 + 1);
    const y1 = Math.min(this.height - 1, y0 + 1);
    const fx = gx - x0;
    const fy = gy - y0;
    const v00 = this.front[(y0 * this.width + x0) * 4 + layer];
    const v10 = this.front[(y0 * this.width + x1) * 4 + layer];
    const v01 = this.front[(y1 * this.width + x0) * 4 + layer];
    const v11 = this.front[(y1 * this.width + x1) * 4 + layer];
    return (v00 + fx * (v10 - v00)) * (1 - fy) + (v01 + fx * (v11 - v01)) * fy;
  }
}
