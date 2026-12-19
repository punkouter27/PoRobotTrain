// Camera presets, multi-twin camera sync, and moving-body auto-focus.
import * as THREE from "three/webgpu";
import * as fk from "./fk.js";
import {
  CAMERA_PRESETS,
  ENV_LOOKAT,
  FOCUS_DECAY_S,
  FOCUS_EASE_S,
  FOCUS_MIN_DIST,
  FOCUS_MOVING_MPS,
  FOCUS_RETURN_S,
  FOCUS_USER_HOLD_MS,
  LOOKAT_MJ,
  mjToThree,
} from "./constants.js";

export const SYNC_TWINS = new Set();

export function broadcastCamera(twin) {
  for (const other of SYNC_TWINS) {
    if (other === twin || !other.syncEnabled || other.environment !== twin.environment || !other.camera || !other.controls) continue;
    other._syncing = true;
    try {
      other.camera.position.copy(twin.camera.position);
      other.controls.target.copy(twin.controls.target);
      other._userCamAt = performance.now();
      other.controls.update();
      other._dirty = true;
    } finally {
      other._syncing = false;
    }
  }
}

export function setCamera(twin, name, broadcast = false) {
  const p = CAMERA_PRESETS[name] ?? CAMERA_PRESETS.iso;
  let lookThree;
  let elDeg = p[1];
  if (name === "head" && twin.robot) {
    twin.zUp?.updateMatrixWorld(true);
    const headNode = twin.robot.bodies.get("head_yaw_link")?.node ?? twin.robot.bodies.get("head_pitch_link")?.node;
    if (headNode) {
      lookThree = headNode.getWorldPosition(new THREE.Vector3());
      if (twin.environment === "supine") elDeg = -32;
    }
  }
  if (!lookThree) {
    const look = ENV_LOOKAT[name] ?? ENV_LOOKAT[twin.environment] ?? LOOKAT_MJ;
    lookThree = mjToThree(look);
  }
  const az = p[0] * fk.DEG;
  const el = elDeg * fk.DEG;
  const fwdThree = mjToThree([Math.cos(el) * Math.cos(az), Math.cos(el) * Math.sin(az), Math.sin(el)]);
  twin.camera.position.copy(lookThree).sub(fwdThree.multiplyScalar(p[2]));
  twin.controls.target.copy(lookThree);
  twin._home = { look: lookThree.clone(), dist: p[2] }; // where auto-focus returns when the robot is still
  twin._userCamAt = -Infinity;
  twin.controls.update();
  twin._dirty = true;
  if (broadcast && twin.syncEnabled && !twin._syncing) {
    broadcastCamera(twin);
  }
}

export function autoFocus(twin, dt) {
  if (!twin.robot || !twin._home || dt <= 0) return;
  const now = performance.now();
  twin._bodyPrev ??= new Map();
  twin._bodyAct ??= new Map();
  const decay = Math.exp(-dt / FOCUS_DECAY_S);
  const box = new THREE.Box3();
  const wp = new THREE.Vector3();
  let any = false;
  for (const [name, b] of twin.robot.bodies) {
    b.node.getWorldPosition(wp);
    const prev = twin._bodyPrev.get(name);
    const speed = prev ? wp.distanceTo(prev) / dt : 0;
    if (prev) prev.copy(wp);
    else twin._bodyPrev.set(name, wp.clone());
    const act = Math.max((twin._bodyAct.get(name) ?? 0) * decay, speed);
    twin._bodyAct.set(name, act);
    if (act > FOCUS_MOVING_MPS) {
      any = true;
      box.expandByPoint(wp);
      // the joint that drives this body sits at its parent: include it so a swinging forearm keeps its elbow in view
      const parent = b.node.parent;
      if (parent && parent !== twin.robot.root && parent.isObject3D) box.expandByPoint(parent.getWorldPosition(new THREE.Vector3()));
    }
  }
  if (any) twin._focusSeenAt = now;
  if (twin._userCamActive || now - twin._userCamAt < FOCUS_USER_HOLD_MS) return;

  let look, dist;
  if (any) {
    look = box.getCenter(new THREE.Vector3());
    const radius = Math.max(0.18, box.getSize(new THREE.Vector3()).length() / 2 + 0.15);
    const half = (twin.camera.fov * Math.PI) / 360;
    dist = Math.min(twin._home.dist, Math.max(FOCUS_MIN_DIST, (radius / Math.sin(half)) * 1.05));
  } else if (now - (twin._focusSeenAt ?? -Infinity) > FOCUS_RETURN_S * 1000) {
    look = twin._home.look;
    dist = twin._home.dist;
  } else {
    return; // a short pause in the motion: hold the current framing
  }
  const target = twin.controls.target;
  const dir = twin.camera.position.clone().sub(target);
  const curDist = dir.length();
  if (target.distanceTo(look) < 0.002 && Math.abs(curDist - dist) < 0.002) return;
  const k = 1 - Math.exp(-dt / FOCUS_EASE_S);
  target.lerp(look, k);
  const nextDist = curDist + (dist - curDist) * k;
  twin.camera.position.copy(target).add(dir.normalize().multiplyScalar(nextDist));
  twin._dirty = true;
}
