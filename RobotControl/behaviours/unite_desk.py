"""UNITE brains and robot bench work for the behaviour service (``svc.desk``; docs/service_api.md section 9).

Library (owner decision 2026-12-03, "Complete brains only": only brains marked Complete in PoPunkouterSoftware reach
this app, through its Step 6 "Export to repo" or a ``brains.py fetch`` from the shared brain store, both into
unite/brains/<name>/ (UNITE RULES.md R52); the store index is listed too. PoPunkouterSoftware's training folders are never
read, and there is no way to add another folder), the in-app twin player (any accepted UNITE brain, standing or posture, on the stand / ground / gantry / supine scene, with
the skill's command), the bring-up flow over ``unite_runner`` stages (gate status, push with a ticket, stage start
with a typed confirmation, the automatic sim_real_diff and the recorded result), the lying-flat leg tests
(``tools/supine_tests.py``), single-joint jog by small steps and the robot head camera.

Safety contract (the same as the console's):
  * nothing here weakens a gate: real stages need the typed stage name, a complete pre-flight, the robot_gate verdict
    and the robot-side ticket (checked again by unite_runner on the Jetson); jog goes through ``Service.move_joint``
    (validated, session-limited, pre-flight gated) with steps of at most 5 deg;
  * anything that needs the robot answers 409 ``{"needs_robot": true}`` while no real telemetry has been seen, and
    opens no connection to it; the twin player and the sim rehearsals never touch the robot.
"""

from __future__ import annotations

import json
import math
import os
import re
import shlex
import subprocess
import sys
import threading
import time
import urllib.request
from pathlib import Path
from typing import Dict, List, Optional

from .. import LOGS_DIR, PACKAGE_DIR, PROJECT_ROOT
from ..configs import contract as C
from ..configs import postures as P
from ..utils import ROBOT_DIR, ROBOT_HOST, SSH_OPTS, remote_quote, sha256_file

UNITE_DIR = C.resolve_unite_dir()
STORE_INDEX = UNITE_DIR / "brains.json"
# The only library folder (owner decisions 2026-12-03, "Complete brains only", and 2026-12-06, one UNITE folder per repo,
# UNITE R52): unite/brains is where PoPunkouterSoftware Step 6 "Export to repo" and ``brains.py fetch`` put brains,
# committed. Never PoPunkouterSoftware's training folders, never a folder added at run time.
DEFAULT_DIRS = (PROJECT_ROOT / "unite" / "brains",)
NOT_COMPLETE = "not Complete in PoPunkouterSoftware"
ACCEPT_DIR = LOGS_DIR / "unite" / "accept"
BRINGUP_DIR = LOGS_DIR / "bringup"
SUPINE_DIR = LOGS_DIR / "supine"
CAMERA_PORT = 8090
JOG_MAX_DEG = 5.0
NEEDS_ROBOT = (
    "robot not connected: no telemetry from the R1 yet (power it on, join 192.168.123.x, then Connect in Step 1)"
)


def _read(p: Path) -> dict:
    try:
        return json.loads(Path(p).read_text(encoding="utf-8-sig"))
    except (OSError, ValueError):
        return {}


def robot_ip(host: str = ROBOT_HOST) -> str:
    return host.split("@", 1)[-1]


def needs_robot(extra: str = "") -> tuple:
    return 409, {"ok": False, "needs_robot": True, "error": NEEDS_ROBOT + (f" - {extra}" if extra else "")}


def is_complete(sidecar: dict) -> bool:
    """Complete in PoPunkouterSoftware = v4 ``ready: true`` (scope ``portable`` or ``posture``), or v3 ``portable`` /
    ``posture_portable``."""
    if "scope" in sidecar and "ready" in sidecar:
        return bool(sidecar.get("ready")) and sidecar.get("scope") in ("portable", "posture")
    return bool(sidecar.get("portable") or sidecar.get("posture_portable"))


def brain_facts(onnx: Path, source: str = "local") -> dict:
    """The library card of one brain folder: skill, tier, portable / posture-portable, posture, eval corners, command
    range and meaning, and this app's acceptance verdict (from accept_brain.ps1's evidence) if there is one."""
    from ..configs import contract as C

    onnx = Path(onnx)
    sc = _read(onnx.with_suffix(".json"))
    card = _read(onnx.parent / (sc.get("training_card") or (onnx.stem + ".training.json")))
    sha = sha256_file(onnx)
    c = C.load()
    posture = P.posture_of_sidecar(sc)
    if posture == P.STANDING and card:
        posture = P.posture_of_card(card)
    corners = ((card.get("eval") or {}).get("corners") or {}) if card else {}
    verdict = _read(ACCEPT_DIR / sha[:16] / "verdict.json")
    why_not = None
    if not is_complete(sc):
        why_not = NOT_COMPLETE
    elif sc.get("creature") and sc["creature"] != c.creature:
        why_not = f"trained for {sc['creature']}, not the R1"
    elif int(sc.get("n_obs", -1)) != c.n_obs or int(sc.get("n_action", -1)) != c.n_action:
        why_not = f"not the UNITE {c.n_obs}/{c.n_action} interface"
    elif sc.get("contract_version") is not None and int(sc["contract_version"]) != c.contract_version:
        why_not = f"contract major v{sc['contract_version']} differs from contracts.lock.json (v{c.contract_version})"
    elif sc.get("interface_sha256") and sc.get("interface_sha256") != c.hashes["interface_sha256"]:
        why_not = "interface hash differs from contracts.lock.json"
    elif sc.get("morphology_sha256") and sc.get("morphology_sha256") != c.hashes["morphology_sha256"]:
        why_not = "morphology hash differs from contracts.lock.json"
    elif sc.get("physics_sha256") and sc.get("physics_sha256") != c.hashes["physics_sha256"]:
        why_not = "physics hash differs (trained on other physics: retrain in PoPunkouterSoftware)"
    elif sc.get("policy_sha256") and sc["policy_sha256"] != sha:
        why_not = "policy.onnx changed after its sidecar was written"
    ranges = P.command_ranges(card) if card else {k: (0.0, 0.0) for k in ("vx", "vy", "wz")}
    scope = sc.get("scope") or ("posture" if posture != P.STANDING else "portable")
    ready = bool(sc["ready"]) if "ready" in sc else is_complete(sc)
    posture_ready = (
        (bool(sc.get("ready")) if sc.get("scope") == "posture" else sc.get("posture_portable"))
        if posture != P.STANDING
        else None
    )
    not_ready = sc.get("not_ready_reasons")
    if not_ready is None:
        not_ready = sc.get("posture_not_portable_reasons") if posture != P.STANDING else sc.get("not_portable_reasons")
    return {
        "name": onnx.parent.name,
        "path": str(onnx),
        "dir": str(onnx.parent),
        "source": source,
        "sha16": sha[:16],
        "creature": sc.get("creature"),
        "skill": sc.get("skill") or ((card.get("skill") or {}).get("name") if card else None),
        "tier": sc.get("tier") or card.get("tier"),
        "unite_version": sc.get("unite_version"),
        "scope": scope,
        "ready": ready,
        "portable": bool(sc.get("portable")),
        "posture": posture,
        "posture_portable": posture_ready,
        "robot_ready": bool(sc.get("robot_ready") or sc.get("posture_robot_ready")),
        "not_portable": not_ready or [],
        "corners": {k: bool((v or {}).get("pass")) for k, v in corners.items() if isinstance(v, dict)},
        "command_ranges": {k: [float(v[0]), float(v[1])] for k, v in ranges.items()},
        "command_meaning": P.command_meaning(card) if card else {},
        "playable": why_not is None,
        "why_not_playable": why_not,
        "accepted": verdict.get("accepted") if verdict else None,
        "refused": verdict.get("refused") if verdict else None,
        "accepted_at": time.strftime(
            "%Y-%m-%d %H:%M", time.localtime((ACCEPT_DIR / sha[:16] / "verdict.json").stat().st_mtime)
        )
        if verdict
        else None,  # fmt: skip
    }


def find_brains(root: Path, depth: int = 2) -> List[Path]:
    """policy.onnx files with a sidecar under ``root`` (the folder itself, its children, their children)."""
    root = Path(root)
    out: List[Path] = []
    if not root.is_dir():
        return out
    levels = [root]
    for _ in range(depth + 1):
        nxt = []
        for d in levels:
            onnx = d / "policy.onnx"
            if onnx.is_file() and onnx.with_suffix(".json").is_file():
                out.append(onnx)
                continue
            try:
                nxt += sorted(p for p in d.iterdir() if p.is_dir() and not p.name.startswith((".", "__")))
            except OSError:
                pass
        levels = nxt
    return out


class UniteDesk:
    def __init__(self, svc, data_dir: Optional[Path] = None):
        self.svc = svc
        self.data_dir = Path(data_dir or (PACKAGE_DIR / "user_data"))
        self.lock = threading.Lock()
        self.player = None
        self.player_stop = threading.Event()
        self.player_thread: Optional[threading.Thread] = None
        self.player_info: dict = {}
        self.player_error: Optional[str] = None
        self.player_resets = 0
        self.accepts: Dict[str, dict] = {}
        self.fit_state: dict = {"running": False, "results": [], "error": None}
        self.last_stage: dict = {}
        self._kit: dict = {}
        self._kit_at = 0.0

    # ------------------------------------------------------------------ library (C)
    def dirs(self) -> List[str]:
        """The fixed library folder (Step 6 exports and store fetches, unite/brains). No run-time additions: that would be a way
        around PoPunkouterSoftware's Step 6."""
        return [str(d) for d in DEFAULT_DIRS]

    def store(self) -> dict:
        if not STORE_INDEX.is_file():
            return {"ok": False, "path": str(STORE_INDEX), "brains": [], "error": "no PoPunkouterSoftware brain store "
                    "index next to this repo"}  # fmt: skip
        ix = _read(STORE_INDEX)
        return {"ok": True, "path": str(STORE_INDEX), "brains": list(ix.get("brains") or [])}

    def library(self) -> dict:
        brains, seen = [], set()
        errors = []
        for d in self.dirs():
            for onnx in find_brains(Path(d)):
                try:
                    b = brain_facts(onnx, "local")
                except (OSError, ValueError) as e:
                    errors.append(f"{onnx}: {e}")
                    continue
                key = str(onnx.resolve()).lower()
                if key in seen:  # the same folder reached through two library folders
                    continue
                seen.add(key)
                b["accepting"] = bool((self.accepts.get(b["sha16"]) or {}).get("running"))
                brains.append(b)
        st = self.store()
        local = {b["sha16"]: b for b in brains}
        store_rows = []
        for e in st["brains"]:
            sha16 = str(e.get("policy_sha256", ""))[:16]
            store_rows.append({
                "name": e.get("name"),
                "creature": e.get("creature"),
                "skill": e.get("skill"),
                "tier": e.get("status"),
                "portable": bool(e.get("portable")),
                "robot_ready": bool(e.get("robot_ready")),
                "sha16": sha16,
                "published": e.get("published"),
                "local_path": (local.get(sha16) or {}).get("path"),
                "fetch_command": (f"python ../PoPunkouterSoftware/unite/tools/brains.py fetch {e.get('name')} "
                                  "--out unite/brains"),  # fmt: skip
            })  # fmt: skip
        return {
            "ok": True,
            "dirs": self.dirs(),
            "brains": brains,
            "store": {
                "ok": st["ok"],
                "path": st["path"],
                "count": len(store_rows),
                "brains": store_rows,
                "error": st.get("error"),
            },  # fmt: skip
            "errors": errors[:5],
        }

    def _known_onnx(self, path: str) -> Path:
        """Only Complete brains the library lists are run: no arbitrary paths, nothing that is not Complete in
        PoPunkouterSoftware."""
        p = Path(str(path or ""))
        if p.is_dir():
            p = p / "policy.onnx"
        if p.name != "policy.onnx" or not p.is_file() or not p.with_suffix(".json").is_file():
            raise ValueError(f"not a brain (policy.onnx + policy.json): {path}")
        rp = p.resolve()
        if not any(str(rp).startswith(str(Path(d).resolve())) for d in self.dirs()):
            raise ValueError("that brain is not in the library folder (unite/brains, from PoPunkouterSoftware Step 6 "
                             "or the brain store)")  # fmt: skip
        if not is_complete(_read(rp.with_suffix(".json"))):
            raise ValueError(f"that brain is {NOT_COMPLETE}: mark it Complete on Step 5 and export it on Step 6")
        return rp

    def accept(self, body: dict) -> tuple:
        onnx = self._known_onnx(body.get("path"))
        seconds = float(body.get("seconds") or 20.0)
        if not 3.0 <= seconds <= 60.0:
            raise ValueError("seconds must be 3..60")
        posture = str(body.get("require_posture") or "")
        if posture and posture not in P.POSTURES:
            raise ValueError(f"require_posture must be one of {', '.join(P.POSTURES)}")
        sha16 = sha256_file(onnx)[:16]
        with self.lock:
            if (self.accepts.get(sha16) or {}).get("running"):
                return 409, {"ok": False, "error": "acceptance already running for this brain"}
            self.accepts[sha16] = {"running": True, "started": time.time(), "verdict": None, "error": None}
        threading.Thread(target=self._accept_job, args=(onnx, sha16, seconds, posture), daemon=True).start()
        return 200, {"ok": True, "sha16": sha16, "running": True}

    def _accept_job(self, onnx: Path, sha16: str, seconds: float, posture: str) -> None:
        shell = "powershell" if os.name == "nt" else "pwsh"
        cmd = [shell, "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", str(PROJECT_ROOT / "scripts" /
               "accept_brain.ps1"), "-Brain", str(onnx), "-Seconds", f"{seconds:g}"]  # fmt: skip
        if posture:
            cmd += ["-RequirePosture", posture]
        verdict, err = None, None
        try:
            r = subprocess.run(cmd, cwd=str(PROJECT_ROOT), capture_output=True, text=True, timeout=600)
            for line in reversed(r.stdout.strip().splitlines()):
                if line.strip().startswith("{"):
                    verdict = json.loads(line)
                    break
            if verdict is None:
                err = (r.stderr or r.stdout or f"exit {r.returncode}").strip()[-400:]
        except (OSError, subprocess.TimeoutExpired, ValueError) as e:
            err = str(e)
        with self.lock:
            self.accepts[sha16] = {"running": False, "finished": time.time(), "verdict": verdict, "error": err}
        self.svc.log(f"accept {sha16}: " + ("accepted" if (verdict or {}).get("accepted") else (err or "not accepted")))

    def accept_state(self, qs: dict) -> dict:
        sha16 = str(qs.get("sha16") or "")
        st = self.accepts.get(sha16)
        if st is None:
            v = _read(ACCEPT_DIR / sha16 / "verdict.json") if sha16 else {}
            return {"ok": True, "running": False, "verdict": v or None, "error": None}
        return {"ok": True, **st}

    # ------------------------------------------------------------------ twin player (D)
    def play_start(self, body: dict) -> tuple:
        from ..execution.unite_play import SCENES, BrainPlayer

        onnx = self._known_onnx(body.get("path"))
        scene = str(body.get("scene") or "auto")
        if scene != "auto" and scene not in SCENES:
            raise ValueError(f"scene must be auto or one of {', '.join(SCENES)}")
        self.play_stop()
        try:
            pl = BrainPlayer(onnx, scene=scene, realistic=bool(body.get("realistic", False)),
                             command=body.get("command"))  # fmt: skip
        except SystemExit as e:
            return 400, {"ok": False, "error": str(e)}
        except Exception as e:  # ContractMismatch (R14) and the like: refused, never converted
            return 400, {"ok": False, "error": f"refused: {e}"}
        with self.lock:
            self.player, self.player_error, self.player_resets = pl, None, 0
            self.player_stop = threading.Event()
            self.player_info = {"path": str(onnx), "name": onnx.parent.name, "skill": pl.skill, "posture": pl.posture,
                                "scene": pl.scene, "ranges": {k: list(v) for k, v in pl.ranges.items()}}  # fmt: skip
            self.player_thread = threading.Thread(target=self._play_loop, args=(pl, self.player_stop), daemon=True)
            self.player_thread.start()
        return 200, {"ok": True, **self.play_state()}

    def _play_loop(self, pl, stop: threading.Event) -> None:
        t0 = time.perf_counter()
        k, ended_at = 0, None
        try:
            while not stop.is_set():
                with self.lock:
                    r = pl.step()
                k += 1
                if r["ended"]:
                    ended_at = ended_at if ended_at is not None else pl.t
                    if pl.t - ended_at > 2.0:  # show the end for 2 s, then start again
                        with self.lock:
                            pl.reset()
                            self.player_resets += 1
                        ended_at = None
                else:
                    ended_at = None
                slack = t0 + k * pl.dt - time.perf_counter()
                if slack > 0:
                    time.sleep(slack)
                elif slack < -0.5:
                    t0, k = time.perf_counter(), 0
        except Exception as e:  # pragma: no cover - surfaced in the state
            self.player_error = f"{type(e).__name__}: {e}"

    def play_command(self, body: dict) -> tuple:
        with self.lock:
            if self.player is None:
                return 409, {"ok": False, "error": "no brain is playing"}
            cmd = self.player.set_command(body.get("command") or [0.0, 0.0, 0.0])
        return 200, {"ok": True, "command": [round(float(v), 4) for v in cmd]}

    def play_stop(self) -> dict:
        self.player_stop.set()
        th = self.player_thread
        if th is not None and th.is_alive() and th is not threading.current_thread():
            th.join(timeout=2.0)
        with self.lock:
            if self.player is not None:
                self.player.close()
            self.player, self.player_thread = None, None
        return {"ok": True}

    def play_state(self) -> dict:
        with self.lock:
            pl = self.player
            if pl is None:
                return {"ok": True, "running": False, "error": self.player_error, **({"last": self.player_info}
                                                                                       if self.player_info else {})}  # fmt: skip
            st = pl.state()
        return {"ok": True, "running": True, "resets": self.player_resets, "error": self.player_error,
                **self.player_info, **st}  # fmt: skip

    # ------------------------------------------------------------------ bring-up (G)
    def gate(self, qs: dict) -> tuple:
        from ..tools import robot_gate as G

        onnx = self._known_onnx(qs.get("path"))
        try:
            st = G.status(onnx.parent)
        except SystemExit as e:
            return 400, {"ok": False, "error": str(e)}
        rec = G.load_record(onnx)
        pushes = [p for p in rec.get("pushes") or [] if isinstance(p, dict)]
        return 200, {
            "ok": True,
            **st,
            "stage_list": list(st["stages"]),
            "pushes": pushes[-5:],
            "failures": (rec.get("failures") or [])[-5:],
            "robot_connected": bool(self.svc.real_connected),
            "preflight": self.svc.console.preflight_brief("bench"),
            "last_stage": self.last_stage if self.last_stage.get("path") == str(onnx) else None,
        }

    def push(self, body: dict) -> tuple:
        from ..tools import robot_gate as G

        onnx = self._known_onnx(body.get("path"))
        stage = str(body.get("stage") or "")
        if stage not in G.STAGES:
            raise ValueError(f"stage must be one of {', '.join(G.STAGES)}")
        bal_raw = body.get("balance_brain_path")
        bal_onnx = None
        if bal_raw:
            bal_onnx = self._known_onnx(bal_raw)
            bal_posture = P.brain_posture(bal_onnx.parent)
            if bal_posture != P.STANDING:
                return 400, {"ok": False, "error": f"balance brain must be a standing brain, got {bal_posture!r}"}
        if not self.svc.real_connected:
            return needs_robot("push copies the brain and a one-stage ticket to the Jetson")
        try:
            remote = G.push(onnx.parent, stage)
            if bal_onnx is not None and bal_onnx != onnx:
                G.push(bal_onnx.parent, stage)
        except SystemExit as e:
            return 400, {"ok": False, "error": str(e)}
        except (subprocess.CalledProcessError, subprocess.TimeoutExpired, OSError) as e:
            return 502, {"ok": False, "error": f"copy to the robot failed: {e}"}
        return 200, {"ok": True, "remote": remote, "ticket_hours": G.TICKET_HOURS}

    def stage_start(self, body: dict) -> tuple:
        from ..tools import robot_gate as G
        from ..unite_runner import posture_refusal

        onnx = self._known_onnx(body.get("path"))
        stage = str(body.get("stage") or "")
        target = str(body.get("target") or "sim")
        if stage not in G.STAGES:
            raise ValueError(f"stage must be one of {', '.join(G.STAGES)}")
        if target not in ("sim", "real"):
            raise ValueError("target must be sim or real")
        why = posture_refusal(P.brain_posture(onnx.parent), stage)
        if why:
            return 400, {"ok": False, "error": why}
        cmd = [float(v) for v in (body.get("command") or [0.0, 0.0, 0.0])][:3]
        while len(cmd) < 3:
            cmd.append(0.0)
        cargs = ["--vx", f"{cmd[0]:g}", "--vy", f"{cmd[1]:g}", "--wz", f"{cmd[2]:g}"]
        duration = body.get("duration")
        if duration is not None:
            if not 2.0 <= float(duration) <= 120.0:
                raise ValueError("duration must be 2..120 s")
            cargs += ["--duration", f"{float(duration):g}"]
        active_joints_raw = body.get("active_joints")
        active_joints = None
        if active_joints_raw is not None:
            if not isinstance(active_joints_raw, list) or not active_joints_raw:
                raise ValueError("active_joints must be a non-empty list")
            known = set(self.svc.jm.names)
            active_joints = [str(j) for j in active_joints_raw]
            unknown = sorted(set(active_joints) - known)
            if unknown:
                raise ValueError(f"unknown active joints: {', '.join(unknown)}")
            cargs += [arg for joint in active_joints for arg in ("--active-joint", joint)]
        gain_scale_raw = body.get("gain_scale")
        gain_scale = 1.0
        if gain_scale_raw is not None:
            gain_scale = float(gain_scale_raw)
            if not 0.25 <= gain_scale <= 1.0:
                raise ValueError("gain_scale must be 0.25..1.0")
            if gain_scale < 0.999:
                cargs += ["--gain-scale", f"{gain_scale:g}"]
        bal_raw = body.get("balance_brain_path")
        bal_onnx = None
        bal_hold_s = 3.0
        if bal_raw:
            if stage == "supine":
                return 400, {"ok": False, "error": "balance-hold handoff cannot be used on lying-flat supine stage"}
            bal_onnx = self._known_onnx(bal_raw)
            bal_posture = P.brain_posture(bal_onnx.parent)
            if bal_posture != P.STANDING:
                return 400, {"ok": False, "error": f"balance brain must be a standing brain, got {bal_posture!r}"}
            bal_hold_raw = body.get("balance_hold_s")
            if bal_hold_raw is not None:
                bal_hold_s = float(bal_hold_raw)
                if not 1.0 <= bal_hold_s <= 15.0:
                    raise ValueError("balance_hold_s must be 1..15 s")
        meta = {
            "behaviour": f"unite:{onnx.parent.name}:{stage}",
            "amplitude": 0.0,
            "target": target,
            "active_joints": active_joints,
            "gain_scale": gain_scale,
            "balance_brain": str(bal_onnx.parent) if bal_onnx is not None else None,
        }
        if target == "sim":
            sim_extra = (
                ["--balance-brain", str(bal_onnx.parent), "--balance-hold-s", f"{bal_hold_s:g}"]
                if bal_onnx is not None
                else []
            )
            with self.svc.lock:
                if self.svc.job:
                    return 409, {"ok": False, "error": f"{self.svc.job} is running"}
                self.svc._start(
                    "stage_sim",
                    [
                        sys.executable,
                        "-u",
                        "-m",
                        "robotcontrol.unite_runner",
                        str(onnx.parent),
                        "--stage",
                        stage,
                        "--target",
                        "sim",
                        "--realistic",  # rehearse on the calibrated twin: the closest the twin gets to the R1
                        "--telemetry-lines",
                        *cargs,
                        *sim_extra,
                        "--log-dir",
                        str(LOGS_DIR / "unite_runs"),
                    ],
                    meta,
                )
            self.last_stage = {"path": str(onnx), "stage": stage, "target": "sim", "at": time.time()}
            return 200, {"ok": True, "job": "stage_sim"}
        observe = bool(body.get("observe", False))
        if not observe and str(body.get("confirm_text") or "").strip() != stage:
            return 400, {"ok": False, "error": f"type the stage name '{stage}' to start it on the real robot"}
        if not self.svc.real_connected:
            return needs_robot("the stage runs on the Jetson")
        v = G.stage_verdict(G.status(onnx.parent), stage)
        if not observe and not v["allowed"]:
            return 400, {"ok": False, "error": f"deploy gate: {stage} is blocked - " + "; ".join(v["why"])}
        pf = self.svc.console.preflight_why_not("bench")
        if not observe and pf:
            return 400, {"ok": False, "error": pf}
        remote_dir = f"{ROBOT_DIR}/{G.REMOTE_BRAINS}/{sha256_file(onnx)[:16]}"
        real_extra = (
            [
                "--balance-brain",
                f"{ROBOT_DIR}/{G.REMOTE_BRAINS}/{sha256_file(bal_onnx)[:16]}",
                "--balance-hold-s",
                f"{bal_hold_s:g}",
            ]
            if bal_onnx is not None
            else []
        )
        remote = (
            f"cd {remote_quote(ROBOT_DIR)} && PYTHONUNBUFFERED=1 ./run.sh robotcontrol.unite_runner {remote_dir} "
            f"--stage {stage} --target real --telemetry-lines --yes "
            + ("--observe " if observe else "")
            + " ".join(shlex.quote(a) for a in [*cargs, *real_extra])
        )
        with self.svc.lock:
            if self.svc.job:
                return 409, {"ok": False, "error": f"{self.svc.job} is running"}
            self.svc._start("stage_real", ["ssh", "-tt", *SSH_OPTS, ROBOT_HOST, remote], meta, pty=True)
        self.last_stage = {"path": str(onnx), "stage": stage, "target": "real", "observe": observe, "at": time.time()}
        return 200, {"ok": True, "job": "stage_real"}

    def fetch_log(self, body: dict) -> tuple:
        """Copy the newest powered-run log of THIS brain and stage back from the robot (scp; needs the robot). The
        robot names a stage log ``<sha16>_<stage>_real_<time>.npz``; a watch-only run is ``_real-observe_``."""
        path, stage = body.get("path") or self.last_stage.get("path"), body.get("stage") or self.last_stage.get("stage")
        if not path or not stage:
            return 400, {"ok": False, "error": "pick the brain and the stage whose log you want"}
        onnx = self._known_onnx(path)
        if not re.fullmatch(r"[a-z_]+", str(stage)):
            raise ValueError("stage must be a stage name")
        if not self.svc.real_connected:
            return needs_robot("the stage log is on the Jetson")
        dest = LOGS_DIR / "unite_runs"
        dest.mkdir(parents=True, exist_ok=True)
        pattern = f"{ROBOT_DIR}/logs/unite_runs/{sha256_file(onnx)[:16]}_{stage}_real_*.npz"
        try:
            r = subprocess.run(["ssh", *SSH_OPTS, ROBOT_HOST, f"ls -t {pattern} 2>/dev/null | head -1"],
                               capture_output=True, text=True, timeout=20)  # fmt: skip
            remote = r.stdout.strip()
            if r.returncode == 255:
                return 502, {"ok": False, "error": "the robot did not answer"}
            if not remote:
                return 404, {"ok": False, "error": f"no {stage} run of this brain on the robot yet: run the stage first "
                                                   "(a watch-only run does not count)"}  # fmt: skip
            subprocess.run(["scp", "-q", *SSH_OPTS, f"{ROBOT_HOST}:{remote}", str(dest) + "/"], check=True,
                           timeout=60)  # fmt: skip
        except (subprocess.CalledProcessError, subprocess.TimeoutExpired, OSError) as e:
            return 502, {"ok": False, "error": f"copy from the robot failed: {e}"}
        return 200, {"ok": True, "real_log": str(dest / Path(remote).name)}

    def report(self, body: dict) -> tuple:
        from ..tools import bringup_report as BR

        onnx = self._known_onnx(body.get("path"))
        stage = str(body.get("stage") or "")
        real_log = Path(str(body.get("real_log") or ""))
        outcome = body.get("outcome")
        if outcome not in (None, "pass", "fail"):
            raise ValueError("outcome must be pass, fail or null")
        if not real_log.is_file() or real_log.suffix != ".npz":
            return 400, {"ok": False, "error": f"no telemetry log {real_log} (a .npz from the stage run)"}
        # the gate's sim-vs-real evidence must come from the robot: a twin rehearsal compared with the twin proves nothing
        if "_real_" not in real_log.name:
            return 400, {"ok": False, "error": f"{real_log.name} is a twin rehearsal, not a log from the R1: "
                                               "fetch the stage log from the robot first"}  # fmt: skip
        try:
            s = BR.report(onnx.parent, stage, real_log, outcome, str(body.get("note") or ""))
        except SystemExit as e:
            return 400, {"ok": False, "error": str(e)}
        return 200, {"ok": True, **s}

    def kit(self, refresh: bool = False) -> dict:
        """The robot's code version against this PC's (``robot_gate push`` refuses a robot on older code). Cached; the
        robot is asked only when connected."""
        from ..tools import robot_kit as K

        now = time.time()
        if refresh or now - self._kit_at > 60.0 or self._kit.get("connected") != bool(self.svc.real_connected):
            out = {"connected": bool(self.svc.real_connected), "laptop": K.code_sha256(), "robot": None,
                   "current": None, "error": None, "checked_at": now}  # fmt: skip
            if self.svc.real_connected:
                try:
                    st = K.robot_kit_status()
                    out.update(robot=st["robot"], current=st["current"])
                    if st["robot"] is None:
                        out["error"] = "the robot has no PoRobotTrain code yet (or an old kit without a version)"
                except (subprocess.TimeoutExpired, OSError) as e:
                    out["error"] = f"could not ask the robot: {e}"
            self._kit, self._kit_at = out, now
        return {"ok": True, **self._kit, "updating": self.svc.job == "kit_update",
                "last_update": self.svc.results.get("kit_update")}  # fmt: skip

    def kit_update(self, body: dict) -> tuple:
        """Build the robot kit from this PC's code and install it on the Jetson (scripts/push_to_robot.ps1, as a job).
        Copies files and runs the software-only setup: no motor command is sent."""
        if not self.svc.real_connected:
            return needs_robot("the update is copied to the Jetson")
        with self.svc.lock:
            if self.svc.job:
                return 409, {"ok": False, "error": f"{self.svc.job} is running"}
            self.svc._start("kit_update", [sys.executable, "-u", "-m", "robotcontrol.tools.robot_kit", "--push"],
                            {"behaviour": "kit_update", "amplitude": 0.0})  # fmt: skip
        self._kit_at = 0.0
        return 200, {"ok": True, "job": "kit_update"}

    def reports(self) -> dict:
        rows = []
        for p in sorted(BRINGUP_DIR.glob("*.json"), key=lambda q: q.stat().st_mtime, reverse=True)[:20]:
            d = _read(p)
            keys = ("stage", "posture", "outcome", "tripped", "next_stage", "written_at", "real_log",
                    "measured_json_command")  # fmt: skip
            hp = p.with_suffix(".html")
            rows.append({**{k: d.get(k) for k in keys}, "file": str(p), "html_name": hp.name if hp.is_file() else None})
        return {"ok": True, "reports": rows}

    def bringup_file(self, name: str) -> tuple:
        from ..tools import bringup_html as BH

        if not re.fullmatch(r"[A-Za-z0-9_.-]+\.(html|json|md)", name):
            return 400, {"ok": False, "error": "invalid report file name"}
        BRINGUP_DIR.mkdir(parents=True, exist_ok=True)
        root = BRINGUP_DIR.resolve()
        target = (root / name).resolve()
        if target.parent != root:
            return 400, {"ok": False, "error": "invalid report file name"}
        if name == "index.html" and not target.is_file():
            BH.rebuild_library_index(BRINGUP_DIR)
        if not target.is_file():
            return 404, {"ok": False, "error": f"report file not found: {name}"}
        ctype = (
            "text/html; charset=utf-8"
            if target.suffix == ".html"
            else "application/json; charset=utf-8"
            if target.suffix == ".json"
            else "text/markdown; charset=utf-8"
        )
        return 200, target.read_bytes(), ctype

    def runs(self) -> dict:
        d = LOGS_DIR / "unite_runs"
        files = sorted(d.glob("*.npz"), key=lambda q: q.stat().st_mtime, reverse=True)[:20] if d.is_dir() else []
        return {"ok": True, "logs": [{"file": str(p), "name": p.name, "real": "_real_" in p.name} for p in files]}

    # ------------------------------------------------------------------ lying-flat tests (B)
    def supine_plan(self) -> dict:
        from ..tools import supine_tests as S

        logs = sorted(SUPINE_DIR.glob("supine_*.json"), key=lambda q: q.stat().st_mtime, reverse=True)[:30] \
            if SUPINE_DIR.is_dir() else []  # fmt: skip
        rows = []
        for p in logs:
            m = _read(p)
            rows.append({"file": str(p.with_suffix(".npz")), "joint": m.get("joint"), "target": m.get("target"),
                         "aborted": m.get("aborted"), "peak_track_err_deg": m.get("peak_track_err_deg"),
                         "recorded_at": m.get("recorded_at")})  # fmt: skip
        return {"ok": True, **S.plan_json(), "logs": rows, "fit": self.fit_state,
                "robot_connected": bool(self.svc.real_connected)}  # fmt: skip

    def supine_run(self, body: dict) -> tuple:
        from ..tools import supine_tests as S

        target = str(body.get("target") or "sim")
        joints = [str(j) for j in (body.get("joints") or [])]
        S.plan(joints)  # unknown joints refused here
        jarg = ["--joints", ",".join(joints)] if joints else []
        meta = {"behaviour": "supine_tests", "amplitude": 0.0, "target": target}
        if target == "sim":
            with self.svc.lock:
                if self.svc.job:
                    return 409, {"ok": False, "error": f"{self.svc.job} is running"}
                self.svc._start("supine_sim", [sys.executable, "-u", "-m", "robotcontrol.tools.supine_tests", "run",
                                "--target", "sim", "--telemetry-lines", *jarg], meta)  # fmt: skip
            return 200, {"ok": True, "job": "supine_sim"}
        if target != "real":
            raise ValueError("target must be sim or real")
        if str(body.get("confirm_text") or "").strip() != S.CONFIRM:
            return 400, {"ok": False, "error": f"type '{S.CONFIRM}' to confirm the robot lies flat on its back"}
        if not self.svc.real_connected:
            return needs_robot("the lying-flat tests run on the Jetson")
        pf = self.svc.console.preflight_why_not("bench")
        if pf:
            return 400, {"ok": False, "error": pf}
        remote = (
            f"cd {remote_quote(ROBOT_DIR)} && PYTHONUNBUFFERED=1 ./run.sh robotcontrol.tools.supine_tests run "
            f"--target real --yes --telemetry-lines --log-dir logs/supine " + " ".join(shlex.quote(a) for a in jarg)
        )
        with self.svc.lock:
            if self.svc.job:
                return 409, {"ok": False, "error": f"{self.svc.job} is running"}
            self.svc._start("supine_real", ["ssh", "-tt", *SSH_OPTS, ROBOT_HOST, remote], meta, pty=True)
        return 200, {"ok": True, "job": "supine_real"}

    def supine_fit(self, body: dict) -> tuple:
        from ..tools import supine_tests as S

        logs = [Path(str(p)) for p in (body.get("logs") or [])]
        bad = [str(p) for p in logs if not (p.is_file() and p.suffix == ".npz" and p.with_suffix(".json").is_file())]
        if not logs or bad:
            return 400, {"ok": False, "error": "pick lying-flat logs (.npz with their .json): " + ", ".join(bad[:2])}
        if self.fit_state.get("running"):
            return 409, {"ok": False, "error": "a fit is running"}
        write = bool(body.get("write", False))
        self.fit_state = {"running": True, "results": [], "error": None, "write": write}

        def job():
            try:
                for p in logs:
                    self.fit_state["results"].append(S.fit(p, write=write))
            except (SystemExit, ValueError, OSError) as e:
                self.fit_state["error"] = str(e)
            finally:
                self.fit_state["running"] = False
                if write:
                    from ..configs.sim_calibration import SimCalibration

                    self.svc.calibration = SimCalibration.load(jm=self.svc.jm)

        threading.Thread(target=job, daemon=True).start()
        return 200, {"ok": True, "running": True}

    def supine_diff(self, body: dict) -> tuple:
        from ..tools import supine_tests as S

        log = Path(str(body.get("log") or ""))
        if not (log.is_file() and log.with_suffix(".json").is_file()):
            return 400, {"ok": False, "error": f"not a lying-flat log: {log}"}
        brain = self._known_onnx(body["brain"]).parent if body.get("brain") else None
        try:
            return 200, {"ok": True, **S.diff(log, brain)}
        except SystemExit as e:
            return 400, {"ok": False, "error": str(e)}

    # ------------------------------------------------------------------ jog (E)
    def jog(self, body: dict) -> tuple:
        joint = str(body.get("joint") or "")
        step = float(body.get("step_deg") or 0.0)
        target = str(body.get("target") or "sim")
        if not 0.0 < abs(step) <= JOG_MAX_DEG:
            raise ValueError(f"step_deg must be non-zero and at most {JOG_MAX_DEG:g} deg")
        jm = self.svc.jm
        if joint and not joint.endswith("_joint"):
            joint += "_joint"  # /status lists the joints without the suffix; the joint map has it
        i = jm.index_of(joint)  # KeyError -> 400 for an unknown joint
        if target == "real":
            if not self.svc.real_connected or not self.svc.last_real_q_deg:
                return needs_robot("jog needs the robot's current joint angles")
            cur = float(self.svc.last_real_q_deg[i])
        elif target == "practice":
            cur = float(self.svc.practice_q_deg[i])
        elif target == "sim":
            q = (self.svc.telemetry.get("virtual") or {}).get("q_deg")
            cur = float(q[i]) if isinstance(q, list) and len(q) == jm.num_joints else math.degrees(jm.defaults[i])
        else:
            raise ValueError("target must be real, practice or sim")
        res = self.svc.move_joint(joint, cur + step, target=target, confirm=bool(body.get("confirm", False)))
        return (200 if res.get("ok") else 400), {**res, "from_deg": round(cur, 2), "to_deg": round(cur + step, 2)}

    # ------------------------------------------------------------------ camera (F)
    def camera_status(self) -> dict:
        return {
            "ok": True,
            "connected": bool(self.svc.real_connected),
            "stream_url": f"http://{robot_ip()}:{CAMERA_PORT}/frame.jpg",
            "rtsp": getattr(getattr(self, "_rtsp", None), "url", None)
            or "rtsp://192.168.123.161:8551 (PC1; path found by head_camera probe)",
            "start_command": f"cd {ROBOT_DIR} && ./run.sh robotcontrol.tools.head_camera serve --port {CAMERA_PORT}",
            "probe_command": f"cd {ROBOT_DIR} && ./run.sh robotcontrol.tools.head_camera probe",
            "twin": "/api/robot/camera.png?source=twin&mode=virtual",
            "note": None if self.svc.real_connected else NEEDS_ROBOT,
        }

    def camera_real(self, qs: dict):
        """A head camera frame: PC1's RTSP feed read straight from the laptop (tools/head_camera.py), else the Jetson's
        head_camera server; 503 'robot not connected' without opening any connection."""
        if not self.svc.real_connected and str(qs.get("probe")) != "1":
            return 503, {"ok": False, "needs_robot": True, "error": "robot not connected"}
        from ..tools import head_camera as H

        try:
            if getattr(self, "_rtsp", None) is None:
                self._rtsp = H.RTSPCamera()
            data, ctype = self._rtsp.grab()
            return 200, data, ctype
        except (ImportError, OSError, RuntimeError, ValueError):  # no ffmpeg, no PC1 feed: try the Jetson server below
            self._rtsp = None
        try:
            with urllib.request.urlopen(f"http://{robot_ip()}:{CAMERA_PORT}/frame.jpg", timeout=1.5) as r:
                data, ctype = r.read(), r.headers.get("Content-Type", "image/jpeg")
            return 200, data, ctype
        except (OSError, ValueError) as e:
            return 503, {"ok": False, "needs_robot": not self.svc.real_connected, "error": "no head camera stream "
                         f"from the robot ({e}); start it on the Jetson: {self.camera_status()['start_command']}"}  # fmt: skip

    # ------------------------------------------------------------------ routing
    def handle_get(self, path: str, qs: dict):
        if path == "/unite/brains":
            return 200, self.library()
        if path == "/unite/accept":
            return 200, self.accept_state(qs)
        if path == "/unite/play":
            return 200, self.play_state()
        if path == "/unite/gate":
            return self.gate(qs)
        if path == "/unite/runs":
            return 200, self.runs()
        if path == "/bringup/reports":
            return 200, self.reports()
        if path.startswith("/bringup/file/"):
            return self.bringup_file(path[len("/bringup/file/") :])
        if path == "/robot/kit":
            return 200, self.kit(refresh=qs.get("refresh") in ("1", "true"))
        if path == "/supine":
            return 200, self.supine_plan()
        if path == "/camera/status":
            return 200, self.camera_status()
        if path == "/camera/real":
            return self.camera_real(qs)
        return None

    def handle_post(self, path: str, body: dict):
        routes = {
            "/unite/accept": self.accept,
            "/unite/play/start": self.play_start,
            "/unite/play/command": self.play_command,
            "/unite/gate/push": self.push,
            "/unite/stage/start": self.stage_start,
            "/unite/stage/fetch_log": self.fetch_log,
            "/bringup/report": self.report,
            "/robot/kit/update": self.kit_update,
            "/supine/run": self.supine_run,
            "/supine/fit": self.supine_fit,
            "/supine/diff": self.supine_diff,
            "/jog": self.jog,
        }
        if path == "/unite/play/stop":
            return 200, self.play_stop()
        fn = routes.get(path)
        return None if fn is None else fn(body)
