// three-nebula particles rendered by its WebGPU/TSL GPURenderer (one instanced draw call).
// Only state-driven effects, nothing decorative:
//   * heat haze rising from motors reported hot by the physical robot (temps_c), rate scales with temperature;
//   * a short spark burst where the Rapier pose check finds a contact for a proposed pose;
//   * a red burst at the primary joint when a job ends in a safety stop / failure.
import System, { Alpha, Color, Emitter, Force, Life, Mass, Position, RadialVelocity, Radius, Rate, Scale, Span, SphereZone, Vector3D } from "three-nebula";
import { GPURenderer } from "three-nebula/webgpu";

export class TwinParticles {
  constructor(THREE, container) {
    this.system = new System();
    this.renderer = new GPURenderer(container, THREE, { maxParticles: 8000 });
    this.system.addRenderer(this.renderer);
    this.haze = new Map(); // joint index -> emitter
    this._lastSlip = 0;
  }

  _emitter(rate, life, radius, colorA, colorB, speed, upForce) {
    const e = new Emitter();
    e.setRate(rate)
      .addInitializers([
        new Mass(1),
        new Life(life[0], life[1]),
        new Radius(radius[0], radius[1]),
        new Position(new SphereZone(0, 0, 0, 0.012)),
        new RadialVelocity(speed, new Vector3D(0, 1, 0), 35),
      ])
      .addBehaviours([new Alpha(0.85, 0), new Scale(1, 2.2), new Color(colorA, colorB), new Force(0, upForce, 0)]);
    return e;
  }

  /** temps: per policy-index °C (or null); positions: per policy-index three.js world position (Vector3). */
  setHeat(temps, positions, warnC = 55) {
    const hot = new Set();
    if (temps) {
      temps.forEach((t, i) => {
        if (t == null || t < warnC || !positions[i]) return;
        hot.add(i);
        const k = Math.min(1, (t - warnC) / 20);
        let e = this.haze.get(i);
        if (!e) {
          e = this._emitter(new Rate(new Span(1, 2), new Span(0.08, 0.14)), [0.8, 1.4], [0.018, 0.03], "#ffb347", "#ff3b30", 0.08, 0.6);
          e.emit();
          this.system.addEmitter(e);
          this.haze.set(i, e);
        }
        const level = Math.round(3 * k);
        if (e._level !== level) {
          e.setRate(new Rate(new Span(1, 1 + level), new Span(0.05, 0.12)));
          e._level = level;
        }
        e.setPosition(positions[i]);
      });
    }
    for (const [i, e] of this.haze) {
      if (!hot.has(i)) {
        e.stopEmit();
        this.system.removeEmitter(e);
        this.haze.delete(i);
      }
    }
  }

  _burst(pos, colorA, colorB, count, speed) {
    const e = this._emitter(new Rate(new Span(count, count), new Span(0.01)), [0.3, 0.6], [0.008, 0.016], colorA, colorB, speed, -1.5);
    e.setPosition(pos);
    e.emit(1);
    this.system.addEmitter(e);
    setTimeout(() => this.system.removeEmitter(e), 1200);
  }

  sparks(pos) {
    this._burst(pos, "#fff3b0", "#ff6a00", 24, 0.6);
  }

  fault(pos) {
    this._burst(pos, "#ff5c57", "#7a0000", 60, 0.9);
  }

  /** Upgrade #7: Walk-mode footstep impact dust puff scaled by vertical contact force (N). */
  footImpact(pos, forceN = 150) {
    const k = Math.min(1, Math.max(0.2, forceN / 300));
    const count = Math.round(8 + 14 * k);
    const e = this._emitter(
      new Rate(new Span(count, count), new Span(0.01)),
      [0.25, 0.55],
      [0.015, 0.032],
      "#9aa3b5",
      "#3a455c",
      0.22 + 0.25 * k,
      0.15
    );
    e.setPosition(pos);
    e.emit(1);
    this.system.addEmitter(e);
    setTimeout(() => this.system.removeEmitter(e), 900);
  }

  /** Upgrade #7: Walk-mode foot-slip amber sparks when horizontal ground slip exceeds threshold. */
  footSlip(pos, slipVel = 0.2) {
    const now = performance.now();
    if (now - this._lastSlip < 120) return;
    this._lastSlip = now;
    const count = Math.min(28, Math.max(8, Math.round(slipVel * 40)));
    this._burst(pos, "#ffbd42", "#ff6a00", count, 0.45 + Math.min(0.6, slipVel));
  }

  tick(dt) {
    this.system.tick(dt);
  }

  dispose() {
    this.system.destroy();
  }
}
