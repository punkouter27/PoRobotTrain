import { attribute as e, mix as t, texture as n, uv as r, vec2 as i } from "three/tsl";
//#region src/events/constants.ts
var a = "SYSTEM_UPDATE", o = "PARTICLE_CREATED", s = "PARTICLE_UPDATE", c = "PARTICLE_DEAD", l = "BaseRenderer", u = class {
	constructor(e = l) {
		this.type = e;
	}
	init(e) {
		var t = this;
		this.system = e, this.system.eventDispatcher.addEventListener(a, function(e) {
			t.onSystemUpdate.call(t, e);
		}), this.system.eventDispatcher.addEventListener(o, function(e) {
			t.onParticleCreated.call(t, e);
		}), this.system.eventDispatcher.addEventListener(s, function(e) {
			t.onParticleUpdate.call(t, e);
		}), this.system.eventDispatcher.addEventListener(c, function(e) {
			t.onParticleDead.call(t, e);
		});
	}
	remove(e) {
		this.system = null;
	}
	onParticleCreated(e) {}
	onParticleUpdate(e) {}
	onParticleDead(e) {}
	onSystemUpdate(e) {}
};
//#endregion
//#region node_modules/potpack/index.mjs
function d(e) {
	let t = 0, n = 0;
	for (let r of e) t += r.w * r.h, n = Math.max(n, r.w);
	e.sort((e, t) => t.h - e.h);
	let r = [{
		x: 0,
		y: 0,
		w: Math.max(Math.ceil(Math.sqrt(t / .95)), n),
		h: Infinity
	}], i = 0, a = 0;
	for (let t of e) for (let e = r.length - 1; e >= 0; e--) {
		let n = r[e];
		if (!(t.w > n.w || t.h > n.h)) {
			if (t.x = n.x, t.y = n.y, a = Math.max(a, t.y + t.h), i = Math.max(i, t.x + t.w), t.w === n.w && t.h === n.h) {
				let t = r.pop();
				e < r.length && (r[e] = t);
			} else t.h === n.h ? (n.x += t.w, n.w -= t.w) : t.w === n.w ? (n.y += t.h, n.h -= t.h) : (r.push({
				x: n.x + t.w,
				y: n.y,
				w: n.w - t.w,
				h: t.h
			}), n.y += t.h, n.h -= t.h);
			break;
		}
	}
	return {
		w: i,
		h: a,
		fill: t / (i * a) || 0
	};
}
//#endregion
//#region \0@oxc-project+runtime@0.139.0/helpers/esm/typeof.js
function f(e) {
	"@babel/helpers - typeof";
	return f = typeof Symbol == "function" && typeof Symbol.iterator == "symbol" ? function(e) {
		return typeof e;
	} : function(e) {
		return e && typeof Symbol == "function" && e.constructor === Symbol && e !== Symbol.prototype ? "symbol" : typeof e;
	}, f(e);
}
//#endregion
//#region \0@oxc-project+runtime@0.139.0/helpers/esm/toPrimitive.js
function p(e, t) {
	if (f(e) != "object" || !e) return e;
	var n = e[Symbol.toPrimitive];
	if (n !== void 0) {
		var r = n.call(e, t || "default");
		if (f(r) != "object") return r;
		throw TypeError("@@toPrimitive must return a primitive value.");
	}
	return (t === "string" ? String : Number)(e);
}
//#endregion
//#region \0@oxc-project+runtime@0.139.0/helpers/esm/toPropertyKey.js
function m(e) {
	var t = p(e, "string");
	return f(t) == "symbol" ? t : t + "";
}
//#endregion
//#region \0@oxc-project+runtime@0.139.0/helpers/esm/defineProperty.js
function h(e, t, n) {
	return (t = m(t)) in e ? Object.defineProperty(e, t, {
		value: n,
		enumerable: !0,
		configurable: !0,
		writable: !0
	}) : e[t] = n, e;
}
//#endregion
//#region src/webgpu/GPURenderer/TextureAtlas.ts
var g = class {
	constructor(e) {
		h(this, "three", void 0), h(this, "canvas", void 0), h(this, "ctx", void 0), h(this, "atlasTexture", void 0), h(this, "atlasIndex", void 0), h(this, "indexData", void 0), h(this, "entries", void 0), h(this, "textureToId", void 0), h(this, "needsRebuild", void 0), this.three = e, this.canvas = document.createElement("canvas"), this.canvas.width = this.canvas.height = 256, this.ctx = this.canvas.getContext("2d"), this.atlasTexture = this.makeAtlasTexture(), this.indexData = new Float32Array(256 * 4), this.atlasIndex = new e.DataTexture(this.indexData, 256, 1, e.RGBAFormat, e.FloatType), this.atlasIndex.magFilter = this.atlasIndex.minFilter = e.NearestFilter, this.atlasIndex.needsUpdate = !0, this.entries = [], this.textureToId = /* @__PURE__ */ new Map(), this.needsRebuild = !1;
	}
	makeAtlasTexture() {
		let e = new this.three.CanvasTexture(this.canvas);
		return e.flipY = !1, e.colorSpace = this.three.SRGBColorSpace, e;
	}
	register(e) {
		let t = this.textureToId.get(e);
		if (t !== void 0) return t;
		let n = this.entries.length;
		return this.textureToId.set(e, n), this.entries.push({
			texture: e,
			w: 0,
			h: 0,
			x: 0,
			y: 0
		}), this.needsRebuild = !0, n;
	}
	update() {
		if (!this.needsRebuild) return !1;
		for (let e of this.entries) {
			let t = e.texture.image;
			if (!t || !t.width) return !1;
		}
		for (let e of this.entries) {
			let t = e.texture.image;
			e.w = t.width, e.h = t.height;
		}
		let e = d(this.entries);
		(this.canvas.width !== e.w || this.canvas.height !== e.h) && (this.canvas.width = e.w, this.canvas.height = e.h), this.ctx.clearRect(0, 0, e.w, e.h);
		for (let t of this.entries) {
			this.ctx.drawImage(t.texture.image, t.x, t.y, t.w, t.h);
			let n = this.textureToId.get(t.texture) * 4;
			this.indexData[n + 0] = t.x / e.w, this.indexData[n + 1] = t.y / e.h, this.indexData[n + 2] = (t.x + t.w) / e.w, this.indexData[n + 3] = (t.y + t.h) / e.h;
		}
		return this.atlasIndex.needsUpdate = !0, this.atlasTexture.dispose(), this.atlasTexture = this.makeAtlasTexture(), this.needsRebuild = !1, !0;
	}
	destroy() {
		this.atlasTexture.dispose(), this.atlasIndex.dispose(), this.entries = [], this.textureToId.clear();
	}
}, _ = class extends u {
	constructor(t, n, r = {}) {
		super("WebGPUGPURenderer"), h(this, "three", void 0), h(this, "container", void 0), h(this, "maxParticles", void 0), h(this, "mesh", void 0), h(this, "material", void 0), h(this, "geometry", void 0), h(this, "atlas", void 0), h(this, "aOffset", void 0), h(this, "aColor", void 0), h(this, "aAlpha", void 0), h(this, "aScale", void 0), h(this, "aRotation", void 0), h(this, "aTexID", void 0), h(this, "idToIndex", void 0), h(this, "freeSlots", void 0), h(this, "highWater", void 0), h(this, "dirty", void 0);
		let i = r.maxParticles ?? 1e4;
		this.three = n, this.container = t, this.maxParticles = i, this.idToIndex = /* @__PURE__ */ new Map(), this.freeSlots = [];
		for (let e = i - 1; e >= 0; e--) this.freeSlots.push(e);
		this.highWater = 0, this.dirty = !1;
		let a = (e) => new n.InstancedBufferAttribute(new Float32Array(i * e), e);
		this.aOffset = a(3), this.aColor = a(3), this.aAlpha = a(1), this.aScale = a(1), this.aRotation = a(1), this.aTexID = a(1);
		let o = new n.PlaneGeometry(1, 1), s = new n.InstancedBufferGeometry();
		s.index = o.index, s.setAttribute("position", o.attributes.position), s.setAttribute("uv", o.attributes.uv), s.setAttribute("aOffset", this.aOffset), s.setAttribute("aColor", this.aColor), s.setAttribute("aAlpha", this.aAlpha), s.setAttribute("aScale", this.aScale), s.setAttribute("aRotation", this.aRotation), s.setAttribute("aTexID", this.aTexID), s.instanceCount = 0, this.geometry = s, this.atlas = new g(n);
		let c = new n.SpriteNodeMaterial({
			transparent: !0,
			depthWrite: !1,
			blending: n.AdditiveBlending
		});
		c.positionNode = e("aOffset"), c.scaleNode = e("aScale"), c.rotationNode = e("aRotation"), c.opacityNode = e("aAlpha"), this.material = c, this.buildColorNode(), this.mesh = new n.Mesh(s, c), this.mesh.frustumCulled = !1, t.add(this.mesh);
	}
	buildColorNode() {
		let a = i(e("aTexID").add(.5).div(256), .5), o = n(this.atlas.atlasIndex, a), s = t(o.xy, o.zw, r());
		this.material.colorNode = n(this.atlas.atlasTexture, s).mul(e("aColor")), this.material.needsUpdate = !0;
	}
	slot(e) {
		let t = this.idToIndex.get(e.id);
		if (t !== void 0) return t;
		let n = this.freeSlots.pop();
		return this.idToIndex.set(e.id, n), this.highWater = Math.max(this.highWater, n + 1), this.geometry.instanceCount = this.highWater, n;
	}
	write(e) {
		let t = this.slot(e), { position: n, color: r } = e;
		this.aOffset.array[t * 3 + 0] = n.x, this.aOffset.array[t * 3 + 1] = n.y, this.aOffset.array[t * 3 + 2] = n.z, this.aColor.array[t * 3 + 0] = r.r, this.aColor.array[t * 3 + 1] = r.g, this.aColor.array[t * 3 + 2] = r.b, this.aAlpha.array[t] = e.alpha, this.aScale.array[t] = e.scale * e.radius, this.aRotation.array[t] = e.rotation.z;
		let i = e.body;
		i && i instanceof this.three.Sprite && i.material.map && (this.aTexID.array[t] = this.atlas.register(i.material.map)), this.dirty = !0;
	}
	onParticleCreated(e) {
		this.write(e);
	}
	onParticleUpdate(e) {
		this.write(e);
	}
	onParticleDead(e) {
		let t = this.idToIndex.get(e.id);
		t !== void 0 && (this.aScale.array[t] = 0, this.idToIndex.delete(e.id), this.freeSlots.push(t), this.dirty = !0);
	}
	onSystemUpdate() {
		if (this.atlas.update() && this.buildColorNode(), this.dirty) {
			for (let e of [
				this.aOffset,
				this.aColor,
				this.aAlpha,
				this.aScale,
				this.aRotation,
				this.aTexID
			]) e.needsUpdate = !0;
			this.dirty = !1;
		}
	}
	destroy() {
		this.container.remove(this.mesh), this.geometry.dispose(), this.material.dispose(), this.atlas.destroy();
	}
};
//#endregion
export { _ as GPURenderer };

//# sourceMappingURL=three-nebula-webgpu.mjs.map