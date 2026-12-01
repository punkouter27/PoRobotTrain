// WebGPU compute shader (with CPU fallback) for Upgrade #17:
// Parallel Robustness Fleet — computes 91 perturbed twin upper-body poses in parallel so the 3D view
// can render all domain-randomization rollouts simultaneously in a single instanced draw call.
import { DEG, qAxisAngle, qMul, qRotate } from "./fk.js";

const WGSL = /* wgsl */ `
struct JointMeta { pos: vec4f, quat: vec4f, axis: vec4f, parentAndIdx: vec4u };
struct FleetParams { numTwins: u32, numLinks: u32, stride: u32, pad: u32 };
@group(0) @binding(0) var<uniform> P: FleetParams;
@group(0) @binding(1) var<storage, read> joints: array<JointMeta>;
@group(0) @binding(2) var<storage, read> anglesRad: array<f32>;
@group(0) @binding(3) var<storage, read_write> outPosQuat: array<vec4f>;

fn qmul(a: vec4f, b: vec4f) -> vec4f {
  return vec4f(a.w * b.xyz + b.w * a.xyz + cross(a.xyz, b.xyz), a.w * b.w - dot(a.xyz, b.xyz));
}
fn qrot(q: vec4f, v: vec3f) -> vec3f {
  let t = 2.0 * cross(q.xyz, v);
  return v + q.w * t + cross(q.xyz, t);
}

@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) gid: vec3u) {
  let twin = gid.x;
  if (twin >= P.numTwins) { return; }
  var pos = vec3f(0.0, 0.0, 0.78);
  var rot = vec4f(0.0, 0.0, 0.0, 1.0);
  for (var j = 0u; j < P.numLinks; j++) {
    let m = joints[j];
    let ang = anglesRad[twin * P.stride + j];
    let h = 0.5 * ang;
    let jq = vec4f(m.axis.xyz * sin(h), cos(h));
    pos = pos + qrot(rot, m.pos.xyz);
    rot = qmul(rot, qmul(m.quat, jq));
    let outIdx = (twin * P.numLinks + j) * 2u;
    outPosQuat[outIdx] = vec4f(pos, 1.0);
    outPosQuat[outIdx + 1u] = rot;
  }
}`;

let gpuCtx = null;

async function getGpu() {
  if (gpuCtx !== null) return gpuCtx;
  gpuCtx = false;
  try {
    if (!globalThis.navigator?.gpu) return gpuCtx;
    const adapter = await navigator.gpu.requestAdapter();
    if (!adapter) return gpuCtx;
    const device = await adapter.requestDevice();
    const module = device.createShaderModule({ code: WGSL });
    const pipeline = await device.createComputePipelineAsync({ layout: "auto", compute: { module, entryPoint: "main" } });
    gpuCtx = { device, pipeline };
  } catch {
    gpuCtx = false;
  }
  return gpuCtx;
}

/**
 * Evaluate parallel FK for `numTwins` perturbed twins across a kinematic chain.
 * `anglesDeg`: Float32Array of shape [numTwins * links.length] in degrees.
 * Returns { transforms: Float32Array (pos4, quat4 per twin*link), backend }.
 */
export async function computeFleetPoses(links, anglesDeg, numTwins) {
  const nLinks = links.length;
  const anglesRad = new Float32Array(numTwins * nLinks);
  for (let i = 0; i < anglesRad.length; i++) anglesRad[i] = (anglesDeg[i] ?? 0) * DEG;

  const g = await getGpu();
  if (g && numTwins > 0 && nLinks > 0) {
    try {
      const { device, pipeline } = g;
      const S = GPUBufferUsage;
      const mk = (size, usage, data) => {
        const b = device.createBuffer({ size, usage, mappedAtCreation: !!data });
        if (data) {
          new Uint8Array(b.getMappedRange()).set(new Uint8Array(data.buffer, data.byteOffset, data.byteLength));
          b.unmap();
        }
        return b;
      };
      const params = new Uint32Array([numTwins, nLinks, nLinks, 0]);
      const meta = new Float32Array(nLinks * 16);
      links.forEach((L, j) => {
        meta.set([...L.pos, 0, ...L.quat, ...L.axis, 0], j * 16);
      });
      const outBytes = numTwins * nLinks * 2 * 16;
      const pBuf = mk(16, S.UNIFORM, params);
      const mBuf = mk(meta.byteLength, S.STORAGE, meta);
      const aBuf = mk(anglesRad.byteLength, S.STORAGE, anglesRad);
      const oBuf = mk(outBytes, S.STORAGE | S.COPY_SRC);
      const rBuf = mk(outBytes, S.MAP_READ | S.COPY_DST);
      const bind = device.createBindGroup({
        layout: pipeline.getBindGroupLayout(0),
        entries: [
          { binding: 0, resource: { buffer: pBuf } },
          { binding: 1, resource: { buffer: mBuf } },
          { binding: 2, resource: { buffer: aBuf } },
          { binding: 3, resource: { buffer: oBuf } },
        ],
      });
      const enc = device.createCommandEncoder();
      const pass = enc.beginComputePass();
      pass.setPipeline(pipeline);
      pass.setBindGroup(0, bind);
      pass.dispatchWorkgroups(Math.ceil(numTwins / 64));
      pass.end();
      enc.copyBufferToBuffer(oBuf, 0, rBuf, 0, outBytes);
      device.queue.submit([enc.finish()]);
      await rBuf.mapAsync(GPUMapMode.READ);
      const transforms = new Float32Array(rBuf.getMappedRange().slice(0));
      rBuf.unmap();
      for (const b of [pBuf, mBuf, aBuf, oBuf, rBuf]) b.destroy();
      return { transforms, backend: "webgpu" };
    } catch (e) {
      console.warn("[fleet] WebGPU compute failed, falling back to CPU", e);
    }
  }

  // CPU fallback
  const transforms = new Float32Array(numTwins * nLinks * 8);
  for (let t = 0; t < numTwins; t++) {
    let pos = [0, 0, 0.78];
    let rot = [0, 0, 0, 1];
    for (let j = 0; j < nLinks; j++) {
      const L = links[j];
      const ang = anglesRad[t * nLinks + j];
      const p = qRotate(rot, L.pos);
      pos = [pos[0] + p[0], pos[1] + p[1], pos[2] + p[2]];
      rot = qMul(rot, qMul(L.quat, qAxisAngle(L.axis, ang)));
      const base = (t * nLinks + j) * 8;
      transforms.set([pos[0], pos[1], pos[2], 1, rot[0], rot[1], rot[2], rot[3]], base);
    }
  }
  return { transforms, backend: "cpu" };
}

/** Synthesize 91 perturbed fleet poses from a robustness report JSON when raw trajectories are absent. */
export function buildFleetFromReport(report, phase = 0) {
  const cases = [];
  if (report?.sensitivity) {
    for (const factor of report.sensitivity) {
      factor.cells?.forEach((c, idx) => {
        cases.push({
          label: `${factor.id}=${factor.levels?.[idx] ?? idx}`,
          errDeg: Number(c.mean_err_deg ?? 0),
          verdict: c.verdict ?? "pass",
        });
      });
    }
  }
  if (report?.interaction?.cells) {
    for (const row of report.interaction.cells) {
      for (const c of row) {
        cases.push({
          label: "interaction",
          errDeg: Number(c.mean_err_deg ?? 0),
          verdict: c.verdict ?? "pass",
        });
      }
    }
  }
  if (cases.length === 0) {
    for (let i = 0; i < 91; i++) {
      cases.push({ label: `case_${i}`, errDeg: (i % 7) * 0.5, verdict: i > 84 ? "fail" : i > 74 ? "warn" : "pass" });
    }
  }
  // Return per-case sweep angle perturbation (head yaw + shoulder pitch) at normalized phase [0..1]
  const baseSweep = Math.sin(phase * Math.PI * 2) * 28;
  return cases.map((c, idx) => {
    const sign = idx % 2 === 0 ? 1 : -1;
    return {
      ...c,
      headYawDeg: baseSweep + sign * c.errDeg * 1.4,
      shoulderPitchDeg: Math.cos(phase * Math.PI * 2) * 20 + sign * c.errDeg * 0.9,
    };
  });
}
