// Upgrade #16: Browser Webcam / Head-Cam Vision + Face/Pose Estimation (simulation-only).
// Uses browser FaceDetector when available or lightweight optical/centroid tracking + optional
// Transformers.js DETR object detection (WebGPU/WASM) to suggest head yaw/pitch targets for TeachPosePanel
// or Level 3 walk-follow velocity commands. Never bypasses real-robot safety gates.
let stream = null;
let video = null;
let canvas = null;
let ctx = null;
let timer = null;
let detector = null;
let prevFrame = null;

export async function startWebcamFollow(dotnet, { intervalMs = 180, useDetr = false } = {}) {
  stopWebcamFollow();
  if (!navigator.mediaDevices?.getUserMedia) {
    throw new Error("Webcam unavailable in this browser.");
  }
  stream = await navigator.mediaDevices.getUserMedia({ video: { width: 320, height: 240, facingMode: "user" }, audio: false });
  video = document.createElement("video");
  video.srcObject = stream;
  video.muted = true;
  await video.play();
  canvas = document.createElement("canvas");
  canvas.width = 160;
  canvas.height = 120;
  ctx = canvas.getContext("2d", { willReadFrequently: true });

  if (useDetr) {
    try {
      const tf = await import("@huggingface/transformers");
      tf.env.allowLocalModels = false;
      detector = await tf.pipeline("object-detection", "Xenova/detr-resnet-50", {
        dtype: "q8",
        device: navigator.gpu ? "webgpu" : "wasm",
      });
    } catch (e) {
      console.warn("[vision] DETR unavailable, using fast motion/face centroid tracker", e);
      detector = null;
    }
  } else if ("FaceDetector" in globalThis) {
    try {
      detector = new globalThis.FaceDetector({ fastMode: true, maxDetectedFaces: 1 });
    } catch {
      detector = null;
    }
  }

  prevFrame = null;
  let busy = false;
  timer = setInterval(async () => {
    if (busy || !video || video.readyState < 2) return;
    busy = true;
    try {
      const pose = await estimateHeadTarget();
      if (pose) {
        await dotnet.invokeMethodAsync("OnVisionTarget", pose.yawDeg, pose.pitchDeg, pose.confidence, pose.source);
      }
    } catch {
      // ignore transient frame errors
    } finally {
      busy = false;
    }
  }, intervalMs);
  return { ok: true, mode: detector ? (typeof detector === "function" ? "detr" : "facedetector") : "motion-centroid" };
}

async function estimateHeadTarget() {
  ctx.drawImage(video, 0, 0, canvas.width, canvas.height);
  if (detector && typeof detector.detect === "function") {
    const faces = await detector.detect(canvas);
    if (faces?.length) {
      const b = faces[0].boundingBox;
      const nx = ((b.x + b.width * 0.5) / canvas.width - 0.5) * 2; // -1..1
      const ny = ((b.y + b.height * 0.5) / canvas.height - 0.5) * 2;
      return {
        yawDeg: Math.max(-35, Math.min(35, Math.round(-nx * 35))),
        pitchDeg: Math.max(-20, Math.min(20, Math.round(ny * 20))),
        confidence: 0.9,
        source: "FaceDetector",
      };
    }
  }
  if (detector && typeof detector === "function") {
    const url = canvas.toDataURL("image/jpeg", 0.7);
    const objs = await detector(url, { threshold: 0.65 });
    const person = objs?.find((o) => o.label === "person") ?? objs?.[0];
    if (person?.box) {
      const b = person.box;
      const nx = (((b.xmin + b.xmax) * 0.5) / canvas.width - 0.5) * 2;
      const ny = (((b.ymin + b.ymax) * 0.5) / canvas.height - 0.5) * 2;
      return {
        yawDeg: Math.max(-35, Math.min(35, Math.round(-nx * 35))),
        pitchDeg: Math.max(-20, Math.min(20, Math.round(ny * 20))),
        confidence: +(person.score ?? 0.7).toFixed(2),
        source: `DETR:${person.label}`,
      };
    }
  }
  // Zero-download motion-centroid fallback (works completely offline)
  const img = ctx.getImageData(0, 0, canvas.width, canvas.height).data;
  if (!prevFrame) {
    prevFrame = new Uint8ClampedArray(img);
    return null;
  }
  let sx = 0, sy = 0, sw = 0;
  for (let y = 0; y < canvas.height; y += 2) {
    for (let x = 0; x < canvas.width; x += 2) {
      const k = (y * canvas.width + x) * 4;
      const diff = Math.abs(img[k] - prevFrame[k]) + Math.abs(img[k + 1] - prevFrame[k + 1]) + Math.abs(img[k + 2] - prevFrame[k + 2]);
      if (diff > 55) {
        sx += x * diff;
        sy += y * diff;
        sw += diff;
      }
    }
  }
  prevFrame.set(img);
  if (sw < 15000) return null;
  const nx = (sx / sw / canvas.width - 0.5) * 2;
  const ny = (sy / sw / canvas.height - 0.5) * 2;
  return {
    yawDeg: Math.max(-30, Math.min(30, Math.round(-nx * 30))),
    pitchDeg: Math.max(-18, Math.min(18, Math.round(ny * 18))),
    confidence: Math.min(1, +(sw / 120000).toFixed(2)),
    source: "motion-centroid",
  };
}

export function stopWebcamFollow() {
  if (timer) clearInterval(timer);
  timer = null;
  if (stream) stream.getTracks().forEach((t) => t.stop());
  stream = null;
  video = null;
  prevFrame = null;
}
