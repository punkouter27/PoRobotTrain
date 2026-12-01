// Procedural audio cues with Tone.js (Web Audio): no sound files, nothing to download beyond the library.
// Upgrades #4 & #10:
//   - 4-bus dynamic mixer (safetyBus, telemetryBus, walkBus, uiBus) -> master Limiter(-1 dB)
//   - Voice/safety ducking (`duck(active)`) so TTS replies stay intelligible over telemetry/walk audio
//   - Pooled PolySynth for slider limit ticks (zero per-tick synth allocation)
//   - AudioWorklet procedural brushless servo whine driven by live joint velocity/torque
//   - Spatialized procedural Walk-mode footstep impacts
let Tone = null;
let enabled = false;
let master = null;
let buses = null;
let tickSynth = null;
let servoNode = null;
let poweredLoop = null;
let lastTick = 0;
let lastStep = 0;
const lastCue = new Map();

async function load() {
  Tone ??= (await import("tone")).default; // lib/tone@15.1.22/tone.mjs wraps the UMD build
  return Tone;
}

async function initGraph(T) {
  if (buses) return;
  master = new T.Limiter(-1).toDestination();
  buses = {
    safety: new T.Channel({ volume: -4 }).connect(master),
    telemetry: new T.Channel({ volume: -9 }).connect(master),
    walk: new T.Channel({ volume: -8 }).connect(master),
    ui: new T.Channel({ volume: -10 }).connect(master),
  };
  tickSynth = new T.PolySynth(T.Synth, {
    oscillator: { type: "triangle" },
    envelope: { attack: 0.001, decay: 0.04, sustain: 0, release: 0.03 },
  }).connect(buses.telemetry);

  // #10 Register AudioWorklet for procedural servo whine
  try {
    const rawCtx = T.getContext().rawContext;
    if (rawCtx?.audioWorklet) {
      await rawCtx.audioWorklet.addModule(new URL("./servo_worklet.js", import.meta.url).href);
      servoNode = new AudioWorkletNode(rawCtx, "po-servo-whine");
      const rawDest = buses.telemetry.input?.input ?? buses.telemetry.input ?? rawCtx.destination;
      servoNode.connect(rawDest);
    }
  } catch (e) {
    console.warn("[audio] servo AudioWorklet unavailable", e);
  }
}

export async function setEnabled(on) {
  const T = await load();
  if (on) {
    await T.start();
    await initGraph(T);
  } else {
    setPowered(false);
    setServoLoad(0, 0);
  }
  enabled = on;
  return enabled;
}

export const isEnabled = () => enabled;

/** #4 Duck non-safety buses (-12 dB) while voice/TTS is speaking. */
export function duck(active) {
  if (!buses || !Tone) return;
  const now = Tone.now();
  buses.telemetry.volume.rampTo(active ? -21 : -9, 0.15, now);
  buses.walk.volume.rampTo(active ? -20 : -8, 0.15, now);
}

/** #10 Drive AudioWorklet servo whine from live velocity (0..1) and load (0..1). */
export function setServoLoad(velNorm = 0, torqueNorm = 0) {
  if (!servoNode) return;
  const v = enabled ? Math.min(1, Math.max(0, velNorm)) : 0;
  const t = enabled ? Math.min(1, Math.max(0, torqueNorm)) : 0;
  servoNode.parameters.get("velocity")?.setValueAtTime(v, servoNode.context.currentTime);
  servoNode.parameters.get("torque")?.setValueAtTime(t, servoNode.context.currentTime);
}

/** Listener follows the 3D camera (positions in three.js world units, y up). */
export function setListener(pos, forward, up) {
  if (!enabled || !Tone) return;
  const l = Tone.getListener();
  const set = (p, v) => (p.value !== undefined ? (p.value = v) : null);
  set(l.positionX, pos.x);
  set(l.positionY, pos.y);
  set(l.positionZ, pos.z);
  set(l.forwardX, forward.x);
  set(l.forwardY, forward.y);
  set(l.forwardZ, forward.z);
  set(l.upX, up.x);
  set(l.upY, up.y);
  set(l.upZ, up.z);
}

function voice(at, targetBus, type = "sine", envelope = { attack: 0.005, decay: 0.15, sustain: 0.1, release: 0.25 }) {
  const dest = targetBus ?? buses.ui;
  const out = at
    ? new Tone.Panner3D({ panningModel: "HRTF", positionX: at.x, positionY: at.y, positionZ: at.z, rolloffFactor: 0.3 }).connect(dest)
    : dest;
  const synth = new Tone.Synth({ oscillator: { type }, envelope }).connect(out);
  return {
    synth,
    dispose: (afterS) =>
      setTimeout(() => {
        synth.dispose();
        if (out !== dest) out.dispose();
      }, afterS * 1000),
  };
}

function seq(notes, { at, bus, type, step = 0.11, dur = "16n", vel = 0.7 } = {}) {
  const v = voice(at, bus, type);
  const now = Tone.now();
  notes.forEach((n, i) => v.synth.triggerAttackRelease(n, dur, now + i * step, vel));
  v.dispose(notes.length * step + 1.2);
}

const throttle = (key, ms) => {
  const t = performance.now();
  if (t - (lastCue.get(key) ?? -1e9) < ms) return false;
  lastCue.set(key, t);
  return true;
};

/** #10 Procedural Walk-mode footstep impact synth (low thump + subtle floor tap). */
export function footstep(at, forceN = 180) {
  if (!enabled || !Tone || !buses) return;
  const now = performance.now();
  if (now - lastStep < 140) return;
  lastStep = now;
  const k = Math.min(1, Math.max(0.2, forceN / 300));
  const out = at
    ? new Tone.Panner3D({ panningModel: "HRTF", positionX: at.x, positionY: at.y, positionZ: at.z, rolloffFactor: 0.4 }).connect(buses.walk)
    : buses.walk;
  const mem = new Tone.MembraneSynth({
    pitchDecay: 0.04,
    octaves: 2.5,
    envelope: { attack: 0.002, decay: 0.09, sustain: 0, release: 0.06 },
  }).connect(out);
  mem.triggerAttackRelease(65 + 25 * k, "32n", Tone.now(), 0.25 + 0.35 * k);
  setTimeout(() => {
    mem.dispose();
    if (out !== buses.walk) out.dispose();
  }, 500);
}

/**
 * kind: virtualStart | practiceStart | realStart | ok | fail | stop | collision | hot | limit
 * at: optional three.js world position; value: 0..1 for 'limit' (1 = at the limit).
 */
export function cue(kind, at = null, value = 0) {
  if (!enabled || !Tone || !buses) return;
  switch (kind) {
    case "virtualStart":
      return seq(["C5", "G5"], { at, bus: buses.ui, type: "sine" });
    case "practiceStart":
      return seq(["C5", "E5", "G5"], { at, bus: buses.ui, type: "triangle" });
    case "realStart":
      return seq(["A4", "E5", "A4", "E5"], { at, bus: buses.safety, type: "square", step: 0.14, vel: 0.55 });
    case "ok":
      return seq(["C5", "E5", "G5", "C6"], { at, bus: buses.ui, type: "sine", step: 0.08 });
    case "fail":
      return seq(["E4", "C4", "A3"], { at, bus: buses.safety, type: "sawtooth", step: 0.18, dur: "8n", vel: 0.5 });
    case "stop":
      return seq(["A3", "A3"], { at, bus: buses.safety, type: "square", step: 0.2, dur: "8n", vel: 0.55 });
    case "collision":
      if (throttle("collision", 350)) seq(["F#3"], { at, bus: buses.safety, type: "sawtooth", dur: "16n", vel: 0.55 });
      return;
    case "hot":
      if (throttle("hot", 4000)) seq(["D6", "A5"], { at, bus: buses.telemetry, type: "sine", step: 0.15 });
      return;
    case "limit": {
      const now = performance.now();
      const gap = 260 - 200 * value;
      if (now - lastTick < gap) return;
      lastTick = now;
      tickSynth?.triggerAttackRelease(400 + 900 * value, "64n", Tone.now(), 0.35 + 0.4 * value);
      return;
    }
    default:
  }
}

/** A low pulse every 1.5 s while the physical robot is powered and moving (job 'run' on real hardware). */
export function setPowered(on) {
  if (!Tone) return;
  if (on && enabled && !poweredLoop && buses) {
    const synth = new Tone.Synth({ oscillator: { type: "sine" }, envelope: { attack: 0.02, decay: 0.2, sustain: 0, release: 0.2 } }).connect(buses.telemetry);
    const id = setInterval(() => {
      if (enabled) synth.triggerAttackRelease("C3", "8n", Tone.now(), 0.3);
    }, 1500);
    poweredLoop = {
      stop: () => {
        clearInterval(id);
        synth.dispose();
      },
    };
  } else if (!on && poweredLoop) {
    poweredLoop.stop();
    poweredLoop = null;
  }
}
