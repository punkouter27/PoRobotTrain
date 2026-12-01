// Upgrade #12: Local Neural TTS via Transformers.js (ONNX SpeechT5 / Kokoro quantized)
// with automatic fallback to browser speechSynthesis and Tone.js bus ducking (Upgrade #4).
import * as audio from "./audio.js";

const TTS_MODEL = "Xenova/speecht5_tts";
const SPEAKER_URL = "https://huggingface.co/datasets/Xenova/transformers.js-docs/resolve/main/speaker_embeddings.bin";

let synthPipeline = null;
let speakerEmb = null;
let loading = null;
let neuralEnabled = false;
let audioCtx = null;

export function isNeuralEnabled() {
  return neuralEnabled;
}

export function setNeuralEnabled(on) {
  neuralEnabled = !!on;
  return neuralEnabled;
}

export async function loadNeural(onProgress) {
  if (synthPipeline) return synthPipeline;
  loading ??= (async () => {
    const tf = await import("@huggingface/transformers");
    tf.env.allowLocalModels = false;
    const pipe = await tf.pipeline("text-to-speech", TTS_MODEL, {
      dtype: "q8",
      progress_callback: (p) => onProgress?.(p),
    });
    const buf = await fetch(SPEAKER_URL).then((r) => r.arrayBuffer());
    speakerEmb = new Float32Array(buf);
    synthPipeline = pipe;
    return pipe;
  })();
  try {
    return await loading;
  } catch (e) {
    loading = null;
    throw e;
  }
}

/** Play PCM audio buffer via Web Audio with Tone.js telemetry ducking. */
async function playPcm(samples, sampleRate) {
  audioCtx ??= new (globalThis.AudioContext || globalThis.webkitAudioContext)();
  if (audioCtx.state === "suspended") await audioCtx.resume();
  const buf = audioCtx.createBuffer(1, samples.length, sampleRate);
  buf.getChannelData(0).set(samples);
  const src = audioCtx.createBufferSource();
  src.buffer = buf;
  src.connect(audioCtx.destination);
  audio.duck(true);
  return new Promise((resolve) => {
    src.onended = () => {
      audio.duck(false);
      resolve();
    };
    src.start();
  });
}

/** Speak text using local neural TTS when enabled & loaded, otherwise fallback to OS speechSynthesis. */
export async function speakText(text, { muted = false, onProgress = null } = {}) {
  if (muted || !text) return { engine: "muted" };
  if (neuralEnabled) {
    try {
      const pipe = await loadNeural(onProgress);
      const out = await pipe(text, { speaker_embeddings: speakerEmb });
      await playPcm(out.audio, out.sampling_rate || 16000);
      return { engine: "neural-onnx" };
    } catch (e) {
      console.warn("[tts] Neural TTS failed, falling back to speechSynthesis", e);
    }
  }
  if ("speechSynthesis" in globalThis) {
    return new Promise((resolve) => {
      speechSynthesis.cancel();
      const u = new SpeechSynthesisUtterance(text);
      u.lang = "en-US";
      u.rate = 1.05;
      u.onstart = () => audio.duck(true);
      u.onend = u.onerror = () => {
        audio.duck(false);
        resolve({ engine: "webspeech" });
      };
      speechSynthesis.speak(u);
    });
  }
  return { engine: "none" };
}
