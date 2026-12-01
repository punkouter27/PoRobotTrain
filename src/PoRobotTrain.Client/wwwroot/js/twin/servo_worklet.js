// Upgrade #10: AudioWorkletProcessor for procedural brushless servo / actuator whine.
// Driven by live joint angular velocity (velNorm: 0..1) and load (torqueNorm: 0..1).
class ServoWhineProcessor extends AudioWorkletProcessor {
  static get parameterDescriptors() {
    return [
      { name: "velocity", defaultValue: 0, minValue: 0, maxValue: 1, automationRate: "k-rate" },
      { name: "torque", defaultValue: 0, minValue: 0, maxValue: 1, automationRate: "k-rate" },
    ];
  }

  constructor() {
    super();
    this.phase1 = 0;
    this.phase2 = 0;
    this.lp = 0;
  }

  process(_inputs, outputs, parameters) {
    const out = outputs[0]?.[0];
    if (!out) return true;
    const vel = parameters.velocity[0];
    const trq = parameters.torque[0];
    const active = vel > 0.015 ? Math.min(1, vel) : 0;
    const f1 = 180 + vel * 640; // primary brushless PWM harmonic
    const f2 = f1 * 2.015;      // subtle gear-mesh overtone
    const gain = active * (0.04 + 0.08 * trq);
    const twoPi = Math.PI * 2;
    for (let i = 0; i < out.length; i++) {
      this.phase1 = (this.phase1 + (twoPi * f1) / sampleRate) % twoPi;
      this.phase2 = (this.phase2 + (twoPi * f2) / sampleRate) % twoPi;
      const noise = (Math.random() * 2 - 1) * 0.15;
      this.lp += 0.08 * (noise - this.lp);
      const s = Math.sin(this.phase1) * 0.65 + Math.sin(this.phase2) * 0.25 + this.lp * (0.2 + trq * 0.4);
      out[i] = s * gain;
    }
    return true;
  }
}

registerProcessor("po-servo-whine", ServoWhineProcessor);
