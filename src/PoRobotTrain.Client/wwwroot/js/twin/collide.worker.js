// Rapier (WASM) Web Worker: runs static pose contact checks off the main UI thread.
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
      self.postMessage({ id, ok: true, result: { pairs: checker.pairs.length } });
    } else if (type === "check") {
      if (!checker) throw new Error("worker not initialized");
      self.postMessage({ id, ok: true, result: checker.check(payload.qDeg, payload.clearanceM) });
    } else {
      throw new Error(`unknown worker command: ${type}`);
    }
  } catch (e) {
    self.postMessage({ id, ok: false, error: String(e?.message ?? e) });
  }
};
