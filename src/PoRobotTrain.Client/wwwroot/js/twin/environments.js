// Procedural textures and virtual environment builders (stand, supine mat, open field).
import * as THREE from "three/webgpu";

export function normEnv(env) {
  if (env === "lying" || env === "supine") return "supine";
  if (env === "field" || env === "ground" || env === "open") return "field";
  return "stand";
}

export function makeWorkshopFloorTexture(isWalk) {
  const c = document.createElement("canvas");
  c.width = c.height = 256;
  const ctx = c.getContext("2d");
  ctx.fillStyle = "#182030";
  ctx.fillRect(0, 0, 256, 256);
  // Subtle workshop rubber-mat dimples + tile seam
  ctx.fillStyle = "#1e283c";
  for (let y = 8; y < 256; y += 16) {
    for (let x = 8; x < 256; x += 16) {
      ctx.beginPath();
      ctx.arc(x, y, 2.2, 0, Math.PI * 2);
      ctx.fill();
    }
  }
  ctx.strokeStyle = "#26334d";
  ctx.lineWidth = 2;
  ctx.strokeRect(1, 1, 254, 254);
  const tex = new THREE.CanvasTexture(c);
  tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(isWalk ? 32 : 12, isWalk ? 32 : 12);
  return tex;
}

export function makeFieldFloorTexture() {
  const c = document.createElement("canvas");
  c.width = c.height = 256;
  const ctx = c.getContext("2d");
  // Open-field outdoor arena turf/grid (lightweight procedural texture)
  ctx.fillStyle = "#182b24";
  ctx.fillRect(0, 0, 256, 256);
  ctx.fillStyle = "#1d342b";
  ctx.fillRect(0, 0, 128, 128);
  ctx.fillRect(128, 128, 128, 128);
  ctx.strokeStyle = "rgba(116, 176, 148, 0.22)";
  ctx.lineWidth = 2;
  ctx.strokeRect(1, 1, 254, 254);
  ctx.strokeStyle = "rgba(116, 176, 148, 0.1)";
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(128, 0); ctx.lineTo(128, 256);
  ctx.moveTo(0, 128); ctx.lineTo(256, 128);
  ctx.stroke();
  const tex = new THREE.CanvasTexture(c);
  tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(40, 40);
  return tex;
}

export function makePropTexture(kind) {
  const c = document.createElement("canvas");
  c.width = c.height = 128;
  const ctx = c.getContext("2d");
  if (kind === "box") {
    // Stylized wooden crate slats (#15)
    ctx.fillStyle = "#b87333";
    ctx.fillRect(0, 0, 128, 128);
    ctx.strokeStyle = "#6e4016";
    ctx.lineWidth = 6;
    ctx.strokeRect(4, 4, 120, 120);
    ctx.beginPath();
    ctx.moveTo(8, 8); ctx.lineTo(120, 120);
    ctx.moveTo(120, 8); ctx.lineTo(8, 120);
    ctx.stroke();
  } else {
    // Stylized soccer / lab target ball panels (#15)
    ctx.fillStyle = "#eef1f7";
    ctx.fillRect(0, 0, 128, 128);
    ctx.fillStyle = "#1f2937";
    for (let y = 16; y < 128; y += 32) {
      for (let x = 16; x < 128; x += 32) {
        ctx.beginPath();
        ctx.arc(x + ((y / 32) % 2) * 16, y, 9, 0, Math.PI * 2);
        ctx.fill();
      }
    }
  }
  return new THREE.CanvasTexture(c);
}

export function buildSupineEnv() {
  const g = new THREE.Group();
  g.visible = false;
  // Padded recovery / sweep mat on the workshop floor (in MuJoCo z-up coords)
  const mat = new THREE.Mesh(
    new THREE.BoxGeometry(2.3, 1.3, 0.028),
    new THREE.MeshStandardNodeMaterial({ color: "#213047", roughness: 0.92, metalness: 0.04 })
  );
  mat.position.set(0, 0, 0.014);
  mat.receiveShadow = true;
  g.add(mat);
  const border = new THREE.Line(
    new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(-1.12, -0.62, 0.03),
      new THREE.Vector3(1.12, -0.62, 0.03),
      new THREE.Vector3(1.12, 0.62, 0.03),
      new THREE.Vector3(-1.12, 0.62, 0.03),
      new THREE.Vector3(-1.12, -0.62, 0.03),
    ]),
    new THREE.LineBasicNodeMaterial({ color: "#4f7ec9" })
  );
  g.add(border);
  return g;
}

export function buildFieldEnv() {
  const g = new THREE.Group();
  g.visible = false;
  const ground = new THREE.Mesh(
    new THREE.PlaneGeometry(80, 80),
    new THREE.MeshStandardNodeMaterial({ color: "#c4dfd2", map: makeFieldFloorTexture(), roughness: 0.95, metalness: 0.02 })
  );
  ground.receiveShadow = true;
  g.add(ground);
  // Concentric arena distance rings (2 m, 5 m, 10 m) for depth & stride reference
  for (const [r, op] of [[2, 0.34], [5, 0.24], [10, 0.16]]) {
    const ring = new THREE.Mesh(
      new THREE.RingGeometry(r - 0.025, r + 0.025, 64),
      new THREE.MeshBasicNodeMaterial({ color: "#7cc9a8", transparent: true, opacity: op, side: THREE.DoubleSide })
    );
    ring.position.z = 0.004;
    g.add(ring);
  }
  // Subtle perimeter marker posts around the 10 m open field
  const postGeo = new THREE.CylinderGeometry(0.035, 0.035, 0.45, 10).rotateX(Math.PI / 2);
  const postMat = new THREE.MeshStandardNodeMaterial({ color: "#3b566e", roughness: 0.65, metalness: 0.25 });
  for (let i = 0; i < 8; i++) {
    const a = (i / 8) * Math.PI * 2;
    const post = new THREE.Mesh(postGeo, postMat);
    post.position.set(Math.cos(a) * 10, Math.sin(a) * 10, 0.225);
    g.add(post);
  }
  return g;
}

export function buildStand(stand, visible) {
  const group = new THREE.Group();
  group.visible = visible;
  const mat = new THREE.MeshStandardNodeMaterial({ color: "#5b6273", metalness: 0.6, roughness: 0.4 });
  // the hook and the plate it latches onto on the back pack are yellow in the MJCF: show them, so the attachment
  // point (the back, not the head) reads at a glance
  const hookMat = new THREE.MeshStandardNodeMaterial({ color: "#e0b030", metalness: 0.3, roughness: 0.5 });
  const isHook = (s) => Array.isArray(s.rgba) && s.rgba[0] > s.rgba[2] + 0.3;
  for (const s of stand) {
    let g = null;
    if (s.type === "box") g = new THREE.BoxGeometry(2 * s.size[0], 2 * s.size[1], 2 * s.size[2]);
    else if (s.type === "capsule") g = new THREE.CapsuleGeometry(s.size[0], 2 * s.size[1], 4, 12).rotateX(Math.PI / 2);
    else if (s.type === "cylinder") g = new THREE.CylinderGeometry(s.size[0], s.size[0], 2 * s.size[1], 16).rotateX(Math.PI / 2);
    else if (s.type === "sphere") g = new THREE.SphereGeometry(s.size[0], 16, 12);
    if (!g) continue;
    const mesh = new THREE.Mesh(g, isHook(s) ? hookMat : mat);
    mesh.position.set(...s.pos);
    mesh.quaternion.set(...s.quat);
    mesh.castShadow = true;
    group.add(mesh);
  }
  return group;
}
