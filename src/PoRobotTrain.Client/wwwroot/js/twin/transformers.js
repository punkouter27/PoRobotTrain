// One place that loads Transformers.js (self-hosted) and points its bundled ONNX Runtime at the matching self-hosted
// WASM build; without wasmPaths it would fetch the runtime from cdn.jsdelivr.net. Models still come from huggingface.co.
const ORT_WASM = new URL("../../lib/onnxruntime-web@1.31.0-dev.20260914-8d85527a0/dist/", import.meta.url).href;

let tf = null;

export async function loadTransformers() {
  if (!tf) {
    tf = await import("@huggingface/transformers");
    tf.env.allowLocalModels = false;
    tf.env.backends.onnx.wasm.wasmPaths = ORT_WASM;
  }
  return tf;
}
