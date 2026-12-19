// Level 2 sandbox walk mode: course geometry, thrown props, physics overlays, and follow camera.
import * as THREE from "three/webgpu";
import { makePropTexture } from "./environments.js";

export function walkFrame(twin, dt) {
  const w = twin.walk;
  const k = 1 - Math.exp(-dt / 0.05); // state arrives at ~20 Hz; short ease hides the poll steps
  if (w.target) {
    twin.angles = twin.angles.map((a, i) => (w.target[i] == null ? a : a + (w.target[i] - a) * k));
    twin._applyPose(twin.robot, twin.angles);
  }
  const pelvis = twin.robot.bodies.get("pelvis")?.node;
  if (pelvis && w.rootPos) {
    if (!w.shown) {
      pelvis.position.copy(w.rootPos);
      pelvis.quaternion.copy(w.rootQuat);
      w.shown = true;
    } else {
      pelvis.position.lerp(w.rootPos, k);
      pelvis.quaternion.slerp(w.rootQuat, k);
    }
    // follow camera: keep the user's orbit offset, move the target with the pelvis (in three.js y-up world)
    const p = twin.zUp.localToWorld(pelvis.position.clone());
    p.y = Math.max(0.6, p.y - 0.1);
    const delta = p.clone().sub(twin.controls.target);
    twin.controls.target.add(delta);
    twin.camera.position.add(delta);
    twin.sun.position.set(p.x + 2.5, 4, p.z + 2);
    twin.sun.target.position.copy(p);
  }
  if (twin.course) {
    const t = performance.now() / 1000;
    twin.course.rings.forEach((r, i) => {
      const next = i === w.nextIndex;
      r.material.opacity = next ? 0.75 + 0.25 * Math.sin(t * 5) : i < w.nextIndex && w.running ? 0.25 : 0.45;
      r.scale.setScalar(next ? 1 + 0.06 * Math.sin(t * 5) : 1);
      r.userData.beacon.visible = next;
    });
  }
}

export function buildCourse(twin, geometry) {
  if (twin.course) {
    twin.zUp.remove(twin.course.group);
    twin.course.group.traverse((o) => {
      o.geometry?.dispose();
      o.material?.dispose?.();
    });
    twin.course = null;
  }
  if (!geometry) return;
  const group = new THREE.Group();
  for (const b of geometry.boxes ?? []) {
    const [r, g, bl] = b.rgba ?? [0.4, 0.45, 0.55, 1];
    const mesh = new THREE.Mesh(
      new THREE.BoxGeometry(2 * b.size[0], 2 * b.size[1], 2 * b.size[2]),
      new THREE.MeshStandardNodeMaterial({ color: new THREE.Color(r, g, bl), roughness: 0.8, metalness: 0.1 })
    );
    mesh.position.set(...b.pos);
    if (b.quat) mesh.quaternion.set(b.quat[1], b.quat[2], b.quat[3], b.quat[0]); // MuJoCo wxyz -> three xyzw
    mesh.castShadow = mesh.receiveShadow = true;
    mesh.name = b.name ?? "box";
    group.add(mesh);
  }
  const radius = geometry.checkpoint_radius ?? 0.5;
  const rings = (geometry.checkpoints ?? []).map((c) => {
    // torus lies in its local XY plane, which is the MuJoCo ground plane inside the z-up group
    const ring = new THREE.Mesh(
      new THREE.TorusGeometry(radius, 0.035, 8, 48),
      new THREE.MeshBasicNodeMaterial({ color: "#6366f1", transparent: true, opacity: 0.45, depthWrite: false })
    );
    ring.position.set(c[0], c[1], (c[2] ?? 0) + 0.03);
    const beacon = new THREE.Mesh(
      new THREE.CylinderGeometry(0.02, 0.02, 1.6, 8).rotateX(Math.PI / 2),
      new THREE.MeshBasicNodeMaterial({ color: "#ffe066", transparent: true, opacity: 0.8 })
    );
    beacon.position.set(c[0], c[1], (c[2] ?? 0) + 0.8);
    beacon.visible = false;
    ring.userData.beacon = beacon;
    group.add(ring, beacon);
    return ring;
  });
  twin.zUp.add(group);
  twin.course = { group, rings };
}

/** #9 thrown objects: one mesh per prop id (ball: size [r]; box: half sizes), MuJoCo world, quat wxyz. */
export function syncProps(twin, props) {
  const map = (twin.propMeshes ??= new Map());
  const seen = new Set();
  for (const p of Array.isArray(props) ? props : []) {
    if (!Array.isArray(p?.pos)) continue;
    const key = `${p.id}:${p.kind}`;
    seen.add(key);
    let mesh = map.get(key);
    if (!mesh) {
      const s = p.size ?? [];
      const geo = p.kind === "box"
        ? new THREE.BoxGeometry(2 * (s[0] ?? 0.125), 2 * (s[1] ?? s[0] ?? 0.125), 2 * (s[2] ?? s[0] ?? 0.125))
        : new THREE.SphereGeometry(s[0] ?? 0.1, 20, 14);
      twin._propTex ??= { box: makePropTexture("box"), ball: makePropTexture("ball") };
      mesh = new THREE.Mesh(
        geo,
        new THREE.MeshStandardNodeMaterial({
          map: p.kind === "box" ? twin._propTex.box : twin._propTex.ball,
          roughness: p.kind === "box" ? 0.78 : 0.42,
          metalness: 0.05,
        })
      );
      mesh.castShadow = true;
      twin.zUp.add(mesh);
      map.set(key, mesh);
    }
    mesh.position.set(...p.pos);
    if (Array.isArray(p.quat) && p.quat.length === 4) mesh.quaternion.set(p.quat[1], p.quat[2], p.quat[3], p.quat[0]);
  }
  for (const [key, mesh] of map) {
    if (seen.has(key)) continue;
    twin.zUp.remove(mesh);
    mesh.geometry.dispose();
    mesh.material.dispose();
    map.delete(key);
  }
}

/** #2 physics overlay (toggle setPhysicsOverlay): CoM, capture point, support polygon, contact force arrows. */
export function syncPhysics(twin, ph) {
  if (!twin.physicsGroup) {
    const g = (twin.physicsGroup = new THREE.Group());
    g.visible = !!twin.physicsOn;
    const dot = (col, r) => new THREE.Mesh(new THREE.SphereGeometry(r, 16, 10), new THREE.MeshBasicNodeMaterial({ color: col, depthTest: false, transparent: true }));
    twin.phCom = dot("#ffe066", 0.04);
    twin.phComFloor = dot("#ffe066", 0.025);
    twin.phCp = dot("#ff5c57", 0.035);
    const lines = (col) => {
      const l = new THREE.LineSegments(new THREE.BufferGeometry(), new THREE.LineBasicNodeMaterial({ color: col, depthTest: false, transparent: true }));
      l.frustumCulled = false;
      l.renderOrder = 5;
      return l;
    };
    twin.phSupport = lines("#52d984");
    twin.phForces = lines("#3dc7f2");
    twin.phTrail = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicNodeMaterial({ color: "#ffe066", transparent: true, opacity: 0.65 }));
    twin.phTrail.frustumCulled = false;
    twin.phTrail.renderOrder = 4;
    for (const o of [twin.phCom, twin.phComFloor, twin.phCp]) o.renderOrder = 5;
    g.add(twin.phCom, twin.phComFloor, twin.phCp, twin.phSupport, twin.phForces, twin.phTrail);
    twin.zUp.add(g);
  }
  const set = (line, pts) => line.geometry.setAttribute("position", new THREE.Float32BufferAttribute(pts, 3));
  const com = ph?.com;
  twin.phCom.visible = twin.phComFloor.visible = Array.isArray(com);
  if (Array.isArray(com)) {
    twin.phCom.position.set(...com);
    twin.phComFloor.position.set(com[0], com[1], 0.01);
    // #7 CoM momentum trail (last 90 samples)
    twin.comTrailPts.push(com[0], com[1], com[2]);
    if (twin.comTrailPts.length > 270) twin.comTrailPts.splice(0, 3);
    set(twin.phTrail, twin.comTrailPts);
  }
  const cp = ph?.capture_point;
  twin.phCp.visible = Array.isArray(cp);
  if (Array.isArray(cp)) twin.phCp.position.set(cp[0], cp[1], 0.012);
  const hull = Array.isArray(ph?.support) ? ph.support : [];
  const seg = [];
  for (let i = 0; i < hull.length && hull.length > 1; i++) {
    const a = hull[i], b = hull[(i + 1) % hull.length];
    seg.push(a[0], a[1], 0.01, b[0], b[1], 0.01);
  }
  set(twin.phSupport, seg);
  const f = [];
  const contacts = Array.isArray(ph?.contacts) ? ph.contacts : [];
  for (const c of contacts) {
    if (!Array.isArray(c?.pos) || !Array.isArray(c?.force)) continue;
    const k = 0.0015; // m per N: the robot's weight (~250 N) draws about 0.4 m
    f.push(...c.pos, c.pos[0] + k * c.force[0], c.pos[1] + k * c.force[1], c.pos[2] + k * c.force[2]);
  }
  set(twin.phForces, f);
}
