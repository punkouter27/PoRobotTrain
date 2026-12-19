// Shared constants, coordinate helpers, and GPU/limit checks for the 3D R1 twin.
import * as THREE from "three/webgpu";

// Frame gaps (ms, _frame): a still robot is redrawn every IDLE_MS, a still robot with a pulsing status colour every
// PULSE_MS; anything moving is drawn every frame, at most every SOFTWARE_MS on a software rasteriser.
export const IDLE_MS = 100;
export const PULSE_MS = 50;
export const SOFTWARE_MS = 33;

export const DRACO_PATH = new URL("../../lib/three@0.187.0/examples/jsm/libs/draco/gltf/", import.meta.url).href;
export const LOOKAT_MJ = [-0.04, 0.0, 0.88];

// same presets as the server PNG renderer (RobotControl/behaviours/robot_view.py): azimuth, elevation, distance
export const CAMERA_PRESETS = {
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

export const ENV_LOOKAT = {
  stand: LOOKAT_MJ,
  head: [0.0, 0.0, 1.24],
  full: [-0.04, 0.0, 0.86],
  supine: [0.0, 0.0, 0.16],
  field: [0.0, 0.0, 0.68],
};

export const WALK_IDLE_PELVIS = [0, 0, 0.73]; // standing pelvis height on the ground scene, shown until the sandbox reports a pose
export const SUPINE_PELVIS = [0, 0, 0.14]; // lying flat on back on the padded mat
export const SUPINE_QUAT = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), -Math.PI / 2);

// Status palette, shared with the joint panel (JointTelemetryPanel.razor)
export const C = {
  amber: new THREE.Color("#ffbd42"),
  red: new THREE.Color("#ff5c57"),
  heat: new THREE.Color("#ff7a1a"),
  error: new THREE.Color("#b18cff"),
  hit: new THREE.Color("#ff2d55"),
  ghostSim: new THREE.Color("#3dc7f2"),
  ghostPreview: new THREE.Color("#ffe066"),
};

// Auto-focus (owner, 2026-12-08: "zoom in on the area where the behaviour is being performed"): the camera eases onto the
// bodies that move, keeping the user's viewing direction, and eases back to the preset view once the robot is still.
export const FOCUS_MOVING_MPS = 0.02; // a body counts as moving above this speed (m/s); live-reading noise stays far below it
export const FOCUS_DECAY_S = 1.5; // how long a body stays "active" after it stops
export const FOCUS_RETURN_S = 2.5; // still this long -> back to the preset view
export const FOCUS_EASE_S = 0.6; // camera easing time constant
export const FOCUS_MIN_DIST = 0.75; // closest zoom (m)
export const FOCUS_USER_HOLD_MS = 10000; // after the user orbits or zooms, leave the camera alone this long

export const mjToThree = (p) => new THREE.Vector3(p[0], p[2], -p[1]);

export function limitStatus(j, q) {
  const span = Math.max(1, j.maxDeg - j.minDeg);
  const nv = Math.min(1, Math.max(0, (q - j.minDeg) / span));
  const margin = Math.min(nv, 1 - nv);
  const degMargin = Math.min(q - j.minDeg, j.maxDeg - q);
  if (margin < 0.03 && degMargin < 4) return { level: 2, degMargin };
  if (margin < 0.07 && degMargin < 8) return { level: 1, degMargin };
  return { level: 0, degMargin };
}

/** True when WebGL2 runs on a software rasteriser (no GPU): SwiftShader, llvmpipe, Microsoft Basic Render Driver. */
export function softwareGpu() {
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
