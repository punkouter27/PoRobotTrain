// Upgrade #19: Opt-in local WebGPU Small Language Model (SmolLM2-360M-Instruct) via Transformers.js
// Grounds operator troubleshooting answers in live status/health/robustness JSON.
// Strictly suggest-only: never triggers or bypasses real-robot gates.
import { loadTransformers } from "./transformers.js";

const SLM_MODEL = "HuggingFaceTB/SmolLM2-360M-Instruct";

let generator = null;
let loading = null;

export function isLoaded() {
  return generator !== null;
}

export async function loadSlm(onProgress) {
  if (generator) return generator;
  loading ??= (async () => {
    const tf = await loadTransformers();
    generator = await tf.pipeline("text-generation", SLM_MODEL, {
      dtype: "q4f16",
      device: navigator.gpu ? "webgpu" : "wasm",
      progress_callback: (p) => onProgress?.(p),
    });
    return generator;
  })();
  try {
    return await loading;
  } catch (e) {
    loading = null;
    throw e;
  }
}

export async function askLocalSlmJson(question, contextJson = "{}") {
  const gen = await loadSlm();
  const prompt = [
    {
      role: "system",
      content:
        "You are the local PoRobotTrain Unitree R1 assistant. Answer concisely (max 2 sentences) using ONLY the provided telemetry JSON. Never claim to start or move the real robot; only suggest safe actions.",
    },
    {
      role: "user",
      content: `Telemetry: ${contextJson.slice(0, 1200)}\nQuestion: ${question}`,
    },
  ];
  const out = await gen(prompt, { max_new_tokens: 96, temperature: 0.2, do_sample: false });
  const generated = out?.[0]?.generated_text;
  const reply = Array.isArray(generated)
    ? generated[generated.length - 1]?.content ?? ""
    : String(generated ?? "").trim();
  return JSON.stringify({
    ok: true,
    kind: "answer",
    note: reply.trim() || "No local model response.",
    say: reply.trim().slice(0, 180),
    model: SLM_MODEL,
  });
}
