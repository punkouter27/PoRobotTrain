// Enhancement #3 (Web Worker): MCTS Adversarial Disturbance Scheduler
// Runs off the main Blazor/Three.js thread with a strict 1.5 ms anytime budget (20 Hz).

const ACTION_PALETTE = [
  { angleRad: 0.0, impulseNs: 12.0, frictionScale: 0.85 },
  { angleRad: Math.PI * 0.25, impulseNs: 15.0, frictionScale: 0.70 },
  { angleRad: Math.PI * 0.50, impulseNs: 18.0, frictionScale: 0.60 },
  { angleRad: Math.PI * 0.75, impulseNs: 15.0, frictionScale: 0.75 },
  { angleRad: Math.PI * 1.00, impulseNs: 14.0, frictionScale: 0.80 },
  { angleRad: Math.PI * 1.25, impulseNs: 16.0, frictionScale: 0.65 },
  { angleRad: Math.PI * 1.50, impulseNs: 18.0, frictionScale: 0.55 },
  { angleRad: Math.PI * 1.75, impulseNs: 13.0, frictionScale: 0.90 }
];

const MAX_NODES = 512;
const EXPLORATION_C = Math.SQRT2;

// Flat typed-array arena (zero GC churn per search)
const parentArr = new Int32Array(MAX_NODES);
const actionArr = new Int32Array(MAX_NODES);
const firstChildArr = new Int32Array(MAX_NODES);
const childCountArr = new Int32Array(MAX_NODES);
const visitsArr = new Int32Array(MAX_NODES);
const depthArr = new Int32Array(MAX_NODES);
const rewardArr = new Float32Array(MAX_NODES);
const stateArr = new Float32Array(MAX_NODES * 6); // [x, y, vx, vy, margin, phase]

let s0 = 0x5eedc0de >>> 0;
let s1 = 0x9e3779b9 >>> 0;
let s2 = 0x85ebca6b >>> 0;
let s3 = 0xc2b2ae35 >>> 0;

function rotl(x, k) {
  return ((x << k) | (x >>> (32 - k))) >>> 0;
}

function nextUInt() {
  const result = Math.imul(rotl(Math.imul(s1, 5), 7), 9) >>> 0;
  const t = (s1 << 9) >>> 0;
  s2 ^= s0;
  s3 ^= s1;
  s1 ^= s2;
  s0 ^= s3;
  s2 ^= t;
  s3 = rotl(s3, 11);
  return result;
}

function stepSurrogate(baseOffset, action, outArr, outOffset) {
  const x0 = stateArr[baseOffset];
  const y0 = stateArr[baseOffset + 1];
  const vx0 = stateArr[baseOffset + 2];
  const vy0 = stateArr[baseOffset + 3];
  const margin0 = stateArr[baseOffset + 4];
  const phase0 = stateArr[baseOffset + 5];

  const dt = 0.05;
  const dv = (action.impulseNs / 25.0) / Math.max(0.3, action.frictionScale);
  const vx = vx0 * 0.9 + Math.cos(action.angleRad) * dv;
  const vy = vy0 * 0.9 + Math.sin(action.angleRad) * dv;
  const x = x0 + vx * dt;
  const y = y0 + vy * dt;
  const phase = (phase0 + 0.6283) % (2 * Math.PI);
  const phaseVuln = 0.5 + 0.5 * Math.abs(Math.sin(phase));
  const disp = Math.hypot(x, y);
  const margin = Math.max(0, Math.min(1, margin0 - disp * 1.4 * phaseVuln));

  outArr[outOffset] = x;
  outArr[outOffset + 1] = y;
  outArr[outOffset + 2] = vx;
  outArr[outOffset + 3] = vy;
  outArr[outOffset + 4] = margin;
  outArr[outOffset + 5] = phase;
}

const rolloutTmp = new Float32Array(6);

function searchMcts(root, budgetMs = 1.5, maxIterations = 320) {
  const start = performance.now();
  let nodeCount = 1;

  parentArr[0] = -1;
  actionArr[0] = -1;
  firstChildArr[0] = -1;
  childCountArr[0] = 0;
  visitsArr[0] = 0;
  depthArr[0] = 0;
  rewardArr[0] = 0;
  stateArr[0] = root.comOffsetX || 0;
  stateArr[1] = root.comOffsetY || 0;
  stateArr[2] = root.comVelX || 0;
  stateArr[3] = root.comVelY || 0;
  stateArr[4] = root.stabilityMargin ?? 1.0;
  stateArr[5] = root.gaitPhaseRad || 0;

  let iterations = 0;
  while (iterations < maxIterations && (iterations < 16 || performance.now() - start < budgetMs)) {
    let idx = 0;
    while (childCountArr[idx] > 0) {
      const first = firstChildArr[idx];
      const count = childCountArr[idx];
      const logP = Math.log(Math.max(1, visitsArr[idx]));
      let best = first;
      let bestUcb = -Infinity;
      for (let i = 0; i < count; i++) {
        const c = first + i;
        if (visitsArr[c] === 0) {
          best = c;
          break;
        }
        const ucb = (rewardArr[c] / visitsArr[c]) + EXPLORATION_C * Math.sqrt(logP / visitsArr[c]);
        if (ucb > bestUcb) {
          bestUcb = ucb;
          best = c;
        }
      }
      idx = best;
    }

    if (visitsArr[idx] > 0 && depthArr[idx] < 4 && nodeCount + ACTION_PALETTE.length <= MAX_NODES) {
      const first = nodeCount;
      for (let a = 0; a < ACTION_PALETTE.length; a++) {
        stepSurrogate(idx * 6, ACTION_PALETTE[a], stateArr, nodeCount * 6);
        parentArr[nodeCount] = idx;
        actionArr[nodeCount] = a;
        firstChildArr[nodeCount] = -1;
        childCountArr[nodeCount] = 0;
        visitsArr[nodeCount] = 0;
        depthArr[nodeCount] = depthArr[idx] + 1;
        rewardArr[nodeCount] = 0;
        nodeCount++;
      }
      firstChildArr[idx] = first;
      childCountArr[idx] = ACTION_PALETTE.length;
      idx = first + (nextUInt() % ACTION_PALETTE.length);
    }

    for (let k = 0; k < 6; k++) rolloutTmp[k] = stateArr[idx * 6 + k];
    for (let s = 0; s < 3; s++) {
      const act = ACTION_PALETTE[nextUInt() % ACTION_PALETTE.length];
      const dt = 0.05;
      const dv = (act.impulseNs / 25.0) / Math.max(0.3, act.frictionScale);
      rolloutTmp[2] = rolloutTmp[2] * 0.9 + Math.cos(act.angleRad) * dv;
      rolloutTmp[3] = rolloutTmp[3] * 0.9 + Math.sin(act.angleRad) * dv;
      rolloutTmp[0] += rolloutTmp[2] * dt;
      rolloutTmp[1] += rolloutTmp[3] * dt;
      rolloutTmp[5] = (rolloutTmp[5] + 0.6283) % (2 * Math.PI);
      const pv = 0.5 + 0.5 * Math.abs(Math.sin(rolloutTmp[5]));
      rolloutTmp[4] = Math.max(0, Math.min(1, rolloutTmp[4] - Math.hypot(rolloutTmp[0], rolloutTmp[1]) * 1.4 * pv));
    }

    const speed = Math.hypot(rolloutTmp[2], rolloutTmp[3]);
    const reward = Math.max(0, Math.min(1, (1 - rolloutTmp[4]) * 0.7 + Math.min(0.3, speed * 0.35)));

    let cur = idx;
    while (cur >= 0) {
      visitsArr[cur]++;
      rewardArr[cur] += reward;
      cur = parentArr[cur];
    }
    iterations++;
  }

  let bestAction = ACTION_PALETTE[0];
  let bestScore = 0;
  if (childCountArr[0] > 0) {
    const first = firstChildArr[0];
    for (let i = 0; i < childCountArr[0]; i++) {
      const c = first + i;
      const mean = visitsArr[c] > 0 ? rewardArr[c] / visitsArr[c] : 0;
      if (mean > bestScore) {
        bestScore = mean;
        bestAction = ACTION_PALETTE[actionArr[c]];
      }
    }
  }

  return {
    bestAction,
    iterationsExecuted: iterations,
    estimatedVulnerabilityScore: Math.max(0, Math.min(1, bestScore)),
    elapsedMs: performance.now() - start
  };
}

self.onmessage = (event) => {
  const { id, state, budgetMs, maxIterations } = event.data || {};
  const result = searchMcts(state || {}, budgetMs ?? 1.5, maxIterations ?? 320);
  self.postMessage({ id, ...result });
};
