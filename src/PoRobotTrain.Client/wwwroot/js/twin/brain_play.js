// In-app UNITE brain player view (docs/service_api.md section 9). Display only: the brain runs on the behaviour
// service's MuJoCo twin (RobotControl/behaviours/unite_desk.py); this draws its pose on the three.js twin in walk
// mode (floating base, no stand) and hands the page a throttled copy for its readout.
// - polls GET /api/robot/unite/play at 10 Hz while a brain plays, 1 Hz while idle (short requests, no open stream).
// - nothing here sends commands: the page posts the skill command itself (sliders clamp to the trained range and
//   the service clamps again).
import { create as createTwin } from "./twin.js";

const HUD_MS = 250;
const POLL_MS = 100;

class BrainPlayView {
  constructor(dotnet) {
    this.dotnet = dotnet;
    this.disposed = false;
    this.lastHud = 0;
    this.state = null;
  }

  async init(canvas) {
    try {
      this.twin = await createTwin(canvas, { base: "twin/", mode: "walk" });
    } catch (e) {
      this.twinError = String(e?.message ?? e);
      console.warn("[brain_play] 3D view unavailable", e);
    }
    this._poll();
  }

  _onState(json) {
    let s;
    try {
      s = JSON.parse(json);
    } catch {
      return;
    }
    this.state = s;
    if (s?.running && this.twin) this.twin.setWalk(s);
    const now = performance.now();
    if (now - this.lastHud >= HUD_MS) {
      this.lastHud = now;
      this.dotnet.invokeMethodAsync("OnPlayState", json).catch(() => {});
    }
  }

  async _poll() {
    while (!this.disposed) {
      if (!document.hidden) {
        try {
          const r = await fetch("/api/robot/unite/play", { cache: "no-store" });
          if (r.ok) this._onState(await r.text());
        } catch {
          // service away: keep the last pose on screen
        }
      }
      await new Promise((res) => setTimeout(res, this.state?.running ? POLL_MS : 1000));
    }
  }

  twinStatus() {
    return this.twinError ?? "";
  }

  dispose() {
    this.disposed = true;
    this.twin?.dispose();
  }
}

/** The view as a JS object reference; ``twinStatus()`` is "" when the 3D twin drew, else why it could not. */
export async function create(canvas, dotnet) {
  const v = new BrainPlayView(dotnet);
  await v.init(canvas);
  return v;
}
