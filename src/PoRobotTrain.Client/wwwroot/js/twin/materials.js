// TSL node materials, ghost rig, and per-joint status/heatmap overlays for the 3D R1 twin.
import * as THREE from "three/webgpu";
import { abs, color, dot, float, mix, normalView, positionViewDirection, pow, sin, time, uniform } from "three/tsl";
import { C, limitStatus } from "./constants.js";

export function statusMaterial(src) {
  const base = src.color?.clone() ?? new THREE.Color("#c8ccd4");
  const uStatus = uniform(new THREE.Color(0, 0, 0));
  const uAmt = uniform(0);
  const uFocus = uniform(0);
  const m = new THREE.MeshStandardNodeMaterial({ metalness: src.metalness ?? 0.35, roughness: src.roughness ?? 0.45 });
  const rim = pow(float(1).sub(abs(dot(normalView, positionViewDirection))), 2.5);
  const pulse = sin(time.mul(5)).mul(0.2).add(0.8);
  m.colorNode = mix(color(base), uStatus, uAmt.mul(0.68));
  const focusGlow = color("#3dc7f2").mul(uFocus).mul(rim.mul(1.8).add(0.15));
  m.emissiveNode = uStatus.mul(uAmt).mul(rim.mul(1.5).add(0.28)).mul(pulse).add(focusGlow);
  return { m, uStatus, uAmt, uFocus };
}

export function prepareRobot(root, manifest) {
  const bodies = new Map();
  for (const b of manifest.bodies) {
    const node = root.getObjectByName(b.name);
    if (!node) throw new Error(`glb is missing body node ${b.name}`);
    const status = { uStatus: null, uAmt: null, mats: [] };
    node.children.forEach((child) => {
      child.traverse((o) => {
        if (!o.isMesh) return;
        const s = statusMaterial(o.material);
        o.material = s.m;
        o.castShadow = true;
        status.mats.push(s);
      });
    });
    bodies.set(b.name, { node, q0: node.quaternion.clone(), joint: b.joint, status });
  }
  return { root, bodies };
}

export function makeGhost(src, manifest) {
  const root = src.clone(true);
  const uColor = uniform(C.ghostSim.clone());
  const m = new THREE.MeshBasicNodeMaterial({ transparent: true, depthWrite: false });
  const rim = pow(float(1).sub(abs(dot(normalView, positionViewDirection))), 2.0);
  m.colorNode = uColor;
  m.opacityNode = rim.mul(0.75).add(0.08);
  root.traverse((o) => {
    if (o.isMesh) {
      o.material = m;
      o.castShadow = false;
      o.renderOrder = 2;
    }
  });
  const bodies = new Map();
  for (const b of manifest.bodies) {
    const node = root.getObjectByName(b.name);
    bodies.set(b.name, { node, q0: node.quaternion.clone(), joint: b.joint });
  }
  root.visible = false;
  return { root, bodies, uColor };
}

export function heatmapColor(u) {
  const t = Math.min(1, Math.max(0, u));
  const c = new THREE.Color();
  if (t < 0.33) c.set("#1d4ed8").lerp(new THREE.Color("#22c55e"), t / 0.33);
  else if (t < 0.66) c.set("#22c55e").lerp(new THREE.Color("#f59e0b"), (t - 0.33) / 0.33);
  else c.set("#f59e0b").lerp(new THREE.Color("#ef4444"), (t - 0.66) / 0.34);
  return c;
}

export function refreshGhost(twin) {
  const g = twin.ghost;
  if (!g) return;
  if (twin.previewPose) {
    g.uColor.value.copy(C.ghostPreview);
    twin._applyPose(g, twin.previewPose);
    g.root.visible = true;
    return;
  }
  const sim = twin.state.sim;
  const showSim = twin.ghostOn && twin.state.mode === "real" && sim && sim.length >= twin.joints.length;
  if (showSim) {
    g.uColor.value.copy(C.ghostSim);
    twin._applyPose(g, sim);
  }
  g.root.visible = !!showSim;
}

export function refreshStatus(twin, cur) {
  const temps = twin.state.temps;
  const sim = twin.state.mode === "real" ? twin.state.sim : null;
  let pulsing = false;
  for (const [name, b] of twin.robot.bodies) {
    let col = null;
    let amt = 0;
    const focused = b.joint != null && b.joint === twin.focusJoint ? 1 : 0;
    if (twin._hitBodies?.has(name)) {
      col = C.hit;
      amt = 1;
    } else if (b.joint != null) {
      const j = twin.joints[b.joint];
      const q = cur[b.joint];
      const ls = limitStatus(j, q);
      const t = temps?.[b.joint];
      const err = sim && Number.isFinite(sim[b.joint]) ? Math.abs(sim[b.joint] - q) : 0;
      if (twin.overlayMode === "thermal") {
        const u = t != null ? (t - 25) / 50 : 0.1;
        col = heatmapColor(u);
        amt = 0.78;
      } else if (twin.overlayMode === "torque") {
        const span = Math.max(1, j.maxDeg - j.minDeg);
        const load = Math.abs(q - j.defaultDeg) / (span * 0.5);
        col = heatmapColor(load);
        amt = 0.72;
      } else if (twin.overlayMode === "error") {
        col = heatmapColor(err / 6);
        amt = err > 0.2 ? 0.75 : 0.18;
      } else {
        if (ls.level === 2) [col, amt] = [C.red, 0.9];
        else if (t != null && t >= 55) [col, amt] = [C.heat, Math.min(1, 0.4 + (t - 55) / 20)];
        else if (err > 2) [col, amt] = [C.error, Math.min(1, 0.3 + (err - 2) / 6)];
        else if (ls.level === 1) [col, amt] = [C.amber, 0.55];
      }
    }
    for (const s of b.status.mats) {
      if (col) s.uStatus.value.copy(col);
      s.uAmt.value = amt;
      s.uFocus.value = focused;
    }
    pulsing ||= amt > 0;
  }
  twin._pulsing = pulsing; // a status colour pulses (sin(time) in statusMaterial): redraw it every PULSE_MS
  twin._dirty = true;
}
