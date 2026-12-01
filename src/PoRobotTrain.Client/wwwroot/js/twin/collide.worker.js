// Rapier (WASM) Web Worker: runs static pose checks, continuous swept-timeline collision checks,
// and visual-only umbilical cable / stand tether chain physics off the main UI thread.
// MuJoCo still owns robot physics; everything here is display/warning-only.
// Module workers do not see the page importmap: import the self-hosted build by path.
import RAPIER from "../../lib/@dimforge/rapier3d-compat@0.21.0/dist/rapier.mjs";
import { buildModel, compose, forward, qMul } from "./fk.js";

const Y_TO_Z = [Math.SQRT1_2, 0, 0, Math.SQRT1_2];
const needsAxisFix = (t) => t === "capsule" || t === "cylinder";
const vec = (p) => ({ x: p[0], y: p[1], z: p[2] });
const rot = (q) => ({ x: q[0], y: q[1], z: q[2], w: q[3] });

function makeShape(R, c) {
  switch (c.type) {
    case "sphere":
      return R.Ball ? new R.Ball(c.size[0]) : null;
    case "capsule":
      return new R.Capsule(c.size[1], c.size[0]);
    case "cylinder":
      return new R.Cylinder(c.size[1], c.size[0]);
    case "box":
      return new R.Cuboid(c.size[0], c.size[1], c.size[2]);
    default:
      return null;
  }
}

class WorkerPoseChecker {
  constructor(R, manifest) {
    this.R = R;
    this.model = buildModel(manifest);
    this.robot = manifest.colliders
      .map((c, i) => ({ ...c, id: i, shape: makeShape(R, c) }))
      .filter((c) => c.shape);
    this.stand = manifest.stand.map((c, i) => ({ ...c, id: i, shape: makeShape(R, c) })).filter((c) => c.shape);
    const parentOf = new Map(this.model.bodies.map((b) => [b.name, b.parent]));
    this.pairs = [];
    for (let i = 0; i < this.robot.length; i++) {
      for (let j = i + 1; j < this.robot.length; j++) {
        const a = this.robot[i];
        const b = this.robot[j];
        if (a.body === b.body || parentOf.get(a.body) === b.body || parentOf.get(b.body) === a.body) continue;
        if (!((a.contype & b.conaffinity) || (b.contype & a.conaffinity))) continue;
        this.pairs.push([a, b]);
      }
    }
    const home = forward(this.model, null);
    this.byDesign = new Set();
    for (const hit of this._selfHits(home, 0)) this.byDesign.add(hit.key);
    this.standBaseline = new Map();
    for (const h of this._standHits(home, 0.05)) this.standBaseline.set(h.key, h.distanceM);

    // #18 Visual-only Rapier umbilical cable (16-segment chain from stand hook to torso backpack)
    this._initCable(R);
  }

  _initCable(R) {
    this.cableLinks = 16;
    this.cableWorld = new R.World({ x: 0, y: 0, z: -9.81 }); // MuJoCo z-up gravity
    this.cableBodies = [];
    const anchorTop = [-0.22, 0.0, 1.38];
    const anchorBot = [-0.14, 0.0, 0.96];
    const segLen = 0.042;
    for (let i = 0; i < this.cableLinks; i++) {
      const t = i / (this.cableLinks - 1);
      const px = anchorTop[0] + (anchorBot[0] - anchorTop[0]) * t - Math.sin(t * Math.PI) * 0.08;
      const py = 0;
      const pz = anchorTop[2] + (anchorBot[2] - anchorTop[2]) * t;
      const isEnd = i === 0 || i === this.cableLinks - 1;
      const desc = isEnd ? R.RigidBodyDesc.kinematicPositionBased() : R.RigidBodyDesc.dynamic().setLinearDamping(3.5).setAngularDamping(2.0);
      desc.setTranslation(px, py, pz);
      const body = this.cableWorld.createRigidBody(desc);
      this.cableWorld.createCollider(R.ColliderDesc.ball(0.011).setDensity(0.5), body);
      this.cableBodies.push(body);
      if (i > 0) {
        const joint = R.JointData.spherical({ x: 0, y: 0, z: -segLen * 0.5 }, { x: 0, y: 0, z: segLen * 0.5 });
        this.cableWorld.createImpulseJoint(joint, this.cableBodies[i - 1], body, true);
      }
    }
  }

  stepCable(qDeg, dt = 1 / 60) {
    const fk = forward(this.model, qDeg);
    const torso = fk.get("torso_link") ?? fk.get("pelvis");
    if (torso) {
      const back = compose(torso, { pos: [-0.12, 0, 0.14], quat: [0, 0, 0, 1] });
      this.cableBodies[this.cableLinks - 1].setNextKinematicTranslation(vec(back.pos));
    }
    this.cableWorld.timestep = Math.min(0.033, Math.max(0.004, dt));
    this.cableWorld.step();
    const pts = [];
    let snag = false;
    let minClearance = 1.0;
    const armBodies = this.robot.filter((c) => /shoulder|elbow|wrist|arm|hand/i.test(c.body));
    for (let i = 0; i < this.cableLinks; i++) {
      const p = this.cableBodies[i].translation();
      pts.push([p.x, p.y, p.z]);
      if (i > 1 && i < this.cableLinks - 2) {
        for (const c of armBodies) {
          const bp = fk.get(c.body);
          if (!bp) continue;
          const dx = bp.pos[0] - p.x;
          const dy = bp.pos[1] - p.y;
          const dz = bp.pos[2] - p.z;
          const d = Math.hypot(dx, dy, dz) - (c.size?.[0] ?? 0.04) - 0.015;
          if (d < minClearance) minClearance = d;
          if (d < 0.035) snag = true;
        }
      }
    }
    return { points: pts, snag, minClearanceM: Math.max(0, minClearance) };
  }

  _world(c, bodyPose) {
    const w = compose(bodyPose, { pos: c.pos, quat: c.quat });
    return { pos: w.pos, quat: needsAxisFix(c.type) ? qMul(w.quat, Y_TO_Z) : w.quat };
  }

  _standHits(fk, clearanceM) {
    const hits = [];
    for (const c of this.robot) {
      const pc = this._world(c, fk.get(c.body));
      for (const s of this.stand) {
        const ps = { pos: s.pos, quat: needsAxisFix(s.type) ? qMul(s.quat, Y_TO_Z) : s.quat };
        const ct = c.shape.contactShape(vec(pc.pos), rot(pc.quat), s.shape, vec(ps.pos), rot(ps.quat), clearanceM);
        if (ct && ct.distance < clearanceM) {
          hits.push({
            key: `${c.id}:s${s.id}`,
            a: c.body,
            b: "stand",
            distanceM: ct.distance,
            point: [ct.point1.x, ct.point1.y, ct.point1.z],
          });
        }
      }
    }
    return hits;
  }

  _selfHits(fk, margin) {
    const hits = [];
    const cache = new Map();
    const pose = (c) => {
      if (!cache.has(c.id)) cache.set(c.id, this._world(c, fk.get(c.body)));
      return cache.get(c.id);
    };
    for (const [a, b] of this.pairs) {
      const pa = pose(a);
      const pb = pose(b);
      const ct = a.shape.contactShape(vec(pa.pos), rot(pa.quat), b.shape, vec(pb.pos), rot(pb.quat), margin);
      if (ct && ct.distance < margin) {
        hits.push({
          key: `${a.id}:${b.id}`,
          a: a.body,
          b: b.body,
          distanceM: ct.distance,
          point: [ct.point1.x, ct.point1.y, ct.point1.z],
        });
      }
    }
    return hits;
  }

  check(qDeg, clearanceM = 0.02) {
    const fk = forward(this.model, qDeg);
    const self = this._selfHits(fk, 0).filter((h) => !this.byDesign.has(h.key));
    const stand = this._standHits(fk, clearanceM).filter((h) => {
      const base = this.standBaseline.get(h.key);
      return base === undefined || h.distanceM < base - 0.005;
    });
    return { self, stand };
  }

  checkTimeline(keyframes, stepsPerSegment = 8, clearanceM = 0.02) {
    if (!Array.isArray(keyframes) || keyframes.length === 0) return { ok: true, breaches: [], samples: 0 };
    const breaches = [];
    let samples = 0;
    const nJoints = this.model.joints.length;
    const def = this.model.joints.map((j) => j.defaultDeg);
    const toPose = (kf) => {
      if (Array.isArray(kf.angles)) return kf.angles;
      const q = def.slice();
      if (kf.joints && typeof kf.joints === "object") {
        this.model.joints.forEach((j, idx) => {
          if (kf.joints[j.name] != null) q[idx] = Number(kf.joints[j.name]);
        });
      }
      return q;
    };
    for (let i = 0; i < keyframes.length; i++) {
      const a = toPose(keyframes[i]);
      const tA = Number(keyframes[i].t ?? keyframes[i].time ?? i);
      const next = keyframes[i + 1];
      const steps = next ? Math.max(1, stepsPerSegment) : 1;
      const b = next ? toPose(next) : a;
      const tB = next ? Number(next.t ?? next.time ?? i + 1) : tA;
      for (let s = 0; s < steps; s++) {
        const u = next ? s / steps : 0;
        const q = new Array(nJoints);
        for (let k = 0; k < nJoints; k++) q[k] = a[k] + (b[k] - a[k]) * u;
        const r = this.check(q, clearanceM);
        samples++;
        if (r.self.length || r.stand.length) {
          const hit = r.self[0] ?? r.stand[0];
          breaches.push({
            segment: i,
            timeS: +(tA + (tB - tA) * u).toFixed(3),
            kind: r.self.length ? "self" : "stand",
            a: hit.a,
            b: hit.b,
            distanceM: hit.distanceM,
            point: hit.point,
          });
          break; // one breach per segment is enough to flag the timeline
        }
      }
    }
    return { ok: breaches.length === 0, breaches, samples };
  }
}

let checker = null;
let ready = null;

self.onmessage = async (ev) => {
  const { id, type, payload } = ev.data ?? {};
  try {
    ready ??= RAPIER.init().then(() => RAPIER);
    const R = await ready;
    if (type === "init") {
      checker = new WorkerPoseChecker(R, payload.manifest);
      self.postMessage({ id, ok: true, result: { pairs: checker.pairs.length, cableLinks: checker.cableLinks } });
    } else if (type === "check") {
      if (!checker) throw new Error("worker not initialized");
      self.postMessage({ id, ok: true, result: checker.check(payload.qDeg, payload.clearanceM) });
    } else if (type === "checkTimeline") {
      if (!checker) throw new Error("worker not initialized");
      self.postMessage({
        id,
        ok: true,
        result: checker.checkTimeline(payload.keyframes, payload.stepsPerSegment, payload.clearanceM),
      });
    } else if (type === "stepCable") {
      if (!checker) throw new Error("worker not initialized");
      self.postMessage({ id, ok: true, result: checker.stepCable(payload.qDeg, payload.dt) });
    } else {
      throw new Error(`unknown worker command: ${type}`);
    }
  } catch (e) {
    self.postMessage({ id, ok: false, error: String(e?.message ?? e) });
  }
};
