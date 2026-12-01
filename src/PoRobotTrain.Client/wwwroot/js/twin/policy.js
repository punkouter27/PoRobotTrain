// ONNX Runtime Web:
//   - Upgrade #2: Supports both legacy Level 0 (23 -> 7) and UNITE 131 -> 28 policies (with external
//     observation normalisation per RULES.md R9), and tries WebGPU execution provider before WASM.
//   - Used by /diag parity checks and the interactive public showcase playground; never drives the real robot.
const ORT_DIST = new URL("../../lib/onnxruntime-web@1.31.1/dist/", import.meta.url).href;

async function sha256Hex(buf) {
  const h = await crypto.subtle.digest("SHA-256", buf);
  return [...new Uint8Array(h)].map((b) => b.toString(16).padStart(2, "0")).join("");
}

/** External obs normalisation for UNITE 131/28 policies (R9: no normalisation baked into the ONNX graph). */
export function normalizeUniteObs(obs, normalizer) {
  if (!normalizer || !Array.isArray(normalizer.mean) || !Array.isArray(normalizer.std)) return obs;
  const out = new Float32Array(obs.length);
  const clip = normalizer.clip ?? 10.0;
  for (let i = 0; i < obs.length; i++) {
    const std = Math.max(1e-6, normalizer.std[i] ?? 1.0);
    const v = (obs[i] - (normalizer.mean[i] ?? 0.0)) / std;
    out[i] = Math.max(-clip, Math.min(clip, v));
  }
  return out;
}

async function createSession(ort, bytes, preferWebGpu = true) {
  if (preferWebGpu && globalThis.navigator?.gpu) {
    try {
      const s = await ort.InferenceSession.create(bytes, { executionProviders: ["webgpu", "wasm"] });
      return { session: s, ep: "webgpu" };
    } catch {
      // fall through to deterministic WASM
    }
  }
  const s = await ort.InferenceSession.create(bytes, { executionProviders: ["wasm"] });
  return { session: s, ep: "wasm" };
}

/** Run a single interactive policy step (used by showcase playground & UNITE 131/28 inspection). */
export async function createLiveRunner(onnxUrl, { normalizer = null, preferWebGpu = true } = {}) {
  const ort = await import("onnxruntime-web");
  ort.env.wasm.wasmPaths = ORT_DIST;
  ort.env.wasm.numThreads = 1;
  const bytes = await fetch(onnxUrl).then((r) => {
    if (!r.ok) throw new Error(`ONNX HTTP ${r.status}`);
    return r.arrayBuffer();
  });
  const { session, ep } = await createSession(ort, bytes, preferWebGpu);
  const inputName = session.inputNames[0];
  const outputName = session.outputNames[0];
  return {
    ep,
    inputName,
    outputName,
    async step(obsFloat32) {
      const x = normalizer ? normalizeUniteObs(obsFloat32, normalizer) : obsFloat32;
      const out = await session.run({ [inputName]: new ort.Tensor("float32", x, [1, x.length]) });
      return out[outputName].data;
    },
    release: () => session.release?.(),
  };
}

export async function runParity(base = "twin/") {
  const t0 = performance.now();
  const ort = await import("onnxruntime-web");
  ort.env.wasm.wasmPaths = ORT_DIST;
  ort.env.wasm.numThreads = 1; // deterministic single-threaded WASM fallback

  const [manifest, golden, bytes] = await Promise.all([
    fetch(base + "twin_manifest.json").then((r) => r.json()),
    fetch(base + "policy_golden.json").then((r) => r.json()),
    fetch(base + "policy.onnx").then((r) => {
      if (!r.ok) throw new Error(`policy.onnx HTTP ${r.status}`);
      return r.arrayBuffer();
    }),
  ]);
  const sha = await sha256Hex(bytes);
  const shaOk = sha === manifest.policy.sha256 && sha === manifest.policy.sourceSha256;

  const { session, ep } = await createSession(ort, bytes, true);
  const n = golden.obs.length;
  const normalizer = golden.normalizer ?? manifest.policy?.normalizer ?? null;
  const flat = new Float32Array(n * golden.obsDim);
  for (let i = 0; i < n; i++) {
    const row = Float32Array.from(golden.obs[i]);
    flat.set(normalizer ? normalizeUniteObs(row, normalizer) : row, i * golden.obsDim);
  }
  const out = await session.run({ [golden.input]: new ort.Tensor("float32", flat, [n, golden.obsDim]) });
  const act = out[golden.output].data;
  let maxAbs = 0;
  for (let i = 0; i < n; i++) {
    for (let k = 0; k < golden.actDim; k++) {
      maxAbs = Math.max(maxAbs, Math.abs(act[i * golden.actDim + k] - golden.actions[i][k]));
    }
  }

  // single-observation latency, the shape the 50 Hz loop uses (20 ms budget per step)
  const one = new ort.Tensor("float32", flat.slice(0, golden.obsDim), [1, golden.obsDim]);
  for (let i = 0; i < 5; i++) await session.run({ [golden.input]: one });
  const reps = 50;
  const t1 = performance.now();
  for (let i = 0; i < reps; i++) await session.run({ [golden.input]: one });
  const msPerStep = (performance.now() - t1) / reps;
  await session.release?.();

  const parityOk = maxAbs <= golden.tolerance;
  return {
    ok: parityOk && shaOk,
    parityOk,
    shaOk,
    sha256: sha,
    maxAbsDiff: maxAbs,
    tolerance: golden.tolerance,
    samples: n,
    obsDim: golden.obsDim,
    actDim: golden.actDim,
    unite: golden.obsDim === 131 && golden.actDim === 28,
    msPerStep,
    totalMs: performance.now() - t0,
    backend: `onnxruntime-web ${ep}`,
  };
}
