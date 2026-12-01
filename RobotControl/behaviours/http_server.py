"""HTTP/SSE transport layer for the local behaviour service (extracted from service.py)."""

from __future__ import annotations

import json
import socket
import sys
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import TYPE_CHECKING
from urllib.parse import parse_qs, urlparse

if TYPE_CHECKING:
    from .service import Service


class ServiceHTTPServer(ThreadingHTTPServer):
    """The stdlib default accepts 5 pending connections; the web app's /diag page and status polls open more at
    once, and on Windows an overflow is refused outright (the API then reports 503). Review 2026-11-30."""

    request_queue_size = 128
    daemon_threads = True
    # HTTPServer turns SO_REUSEADDR on. On Windows that lets a second service bind the same port next to a running
    # one, and requests then land on either process (a stale copy answered 404 for /stream/telemetry; UI audit
    # 2026-11-30). Bind exclusively there so a second start fails loudly instead.
    allow_reuse_address = sys.platform != "win32"

    def server_bind(self) -> None:
        if sys.platform == "win32" and hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        super().server_bind()

    def shutdown_request(self, request) -> None:
        """Lingering close: send FIN, then read until the client closes (at most 2 s) before closing. Closing with
        client bytes still unread makes Windows send RST, and the client then drops a response it already received
        (.NET HttpClient: WSAECONNABORTED / 'response ended prematurely', ~1% of proxied calls; E2EUI 2026-12-01)."""
        try:
            request.shutdown(socket.SHUT_WR)
            request.settimeout(2.0)
            while request.recv(4096):
                pass
        except OSError:
            pass
        self.close_request(request)


def make_handler(svc: Service, logs_dir: Path, parse_params, skill_detail):
    class H(BaseHTTPRequestHandler):
        def _send(self, code: int, obj: dict) -> None:
            data = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, *a):
            pass  # no access log per request (the console polls at ~3 Hz)

        def log_error(self, fmt, *args):
            # request-level failures (timeouts, bad request lines) used to go through log_message and vanish
            sys.stderr.write(f"http_server: {self.address_string()} {fmt % args}\n")

        def _read_body(self) -> bytes:
            """Request body with Content-Length or chunked transfer encoding."""
            if "chunked" in (self.headers.get("Transfer-Encoding") or "").lower():
                out = b""
                while True:
                    size = int(self.rfile.readline().split(b";")[0].strip() or b"0", 16)
                    if size == 0:
                        self.rfile.readline()
                        return out
                    out += self.rfile.read(size)
                    self.rfile.readline()
            return self.rfile.read(int(self.headers.get("Content-Length") or 0))

        def _reply(self, res: dict) -> None:
            """HTTP status from the result (409 busy, 400 refused, 200 ok)."""
            code = res.pop("_code", None) or (200 if res.get("ok") else 400)
            self._send(code, res)

        def _console(self, res) -> bool:
            if res is None:
                return False
            if len(res) == 3:
                code, data, ctype = res
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            else:
                self._send(*res)
            return True

        def do_GET(self):
            if urlparse(self.path).path == "/poses":
                return self._send(200, svc.poses_get())
            try:
                if self._console(svc.console.handle_get(self.path)):
                    return
            except (ValueError, KeyError) as e:
                return self._send(400, {"ok": False, "error": str(e)})
            if self.path in ("/", "/index.html"):
                self._send(
                    200,
                    {"service": "porobottrain-behaviours", "ui": "Use the Blazor console at http://127.0.0.1:5080"},
                )
            elif self.path.startswith("/status"):
                since = (parse_qs(urlparse(self.path).query).get("skills") or [""])[0]
                self._send(200, svc.status(skills_since=since))
            elif self.path.startswith("/robustness"):
                self._send(200, svc.robustness_report())
            elif self.path.startswith("/skills/montage"):
                skill = (parse_qs(urlparse(self.path).query).get("skill") or [""])[0]
                self._reply(svc.montage(skill))
            elif self.path.startswith("/scenarios"):
                from ..sim_features.scenarios import list_scenarios

                self._send(200, {"ok": True, "scenarios": list_scenarios()})
            elif urlparse(self.path).path == "/runs":
                self._send(200, svc.runs())
            elif urlparse(self.path).path == "/runs/export.mcap":
                from ..tools.export_mcap import csv_to_mcap_bytes

                name = (parse_qs(urlparse(self.path).query).get("file") or [""])[0]
                safe = Path(name).name
                target = logs_dir / safe
                if not safe or not safe.endswith(".csv") or not target.is_file():
                    return self._send(404, {"ok": False, "error": f"Run CSV not found: {safe}"})
                mcap_bytes = csv_to_mcap_bytes(target)
                self.send_response(200)
                self.send_header("Content-Type", "application/octet-stream")
                self.send_header("Content-Disposition", f'attachment; filename="{target.stem}.mcap"')
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(mcap_bytes)))
                self.end_headers()
                self.wfile.write(mcap_bytes)
            elif urlparse(self.path).path == "/stream/telemetry":
                qs = parse_qs(urlparse(self.path).query)
                channel = (qs.get("channel") or ["walk"])[0]
                hz = min(30.0, max(1.0, float((qs.get("hz") or ["20"])[0])))
                period = 1.0 / hz
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("X-Accel-Buffering", "no")
                self.end_headers()
                try:
                    for _ in range(int(hz * 300)):
                        payload = svc.walk_state() if channel == "walk" else svc.status()
                        chunk = f"data: {json.dumps(payload, separators=(',', ':'))}\n\n".encode()
                        self.wfile.write(chunk)
                        self.wfile.flush()
                        time.sleep(period)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return
            elif self.path.startswith("/skills/detail"):
                qs = parse_qs(urlparse(self.path).query)
                ver = (qs.get("version") or [None])[0]
                self._reply(skill_detail((qs.get("id") or [""])[0], int(ver) if ver and ver.isdigit() else None))
            elif self.path.startswith("/skills"):
                self._send(200, svc.skills())
            elif self.path.startswith("/walk/state"):
                self._send(200, svc.walk_state())
            elif self.path.startswith("/robot_view.png"):
                qs = parse_qs(urlparse(self.path).query)
                mode = (qs.get("mode") or ["real"])[0]
                cam = (qs.get("cam") or ["iso"])[0]
                j_raw = (qs.get("j") or [None])[0]
                d_raw = (qs.get("deg") or [None])[0]
                j_idx = int(j_raw) if j_raw is not None and j_raw.isdigit() else None
                d_val = float(d_raw) if d_raw is not None else None
                png = svc.render_stand_png(mode=mode, cam=cam, joint_idx=j_idx, deg=d_val)
                self.send_response(200)
                self.send_header("Content-Type", "image/png")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(png)))
                self.end_headers()
                self.wfile.write(png)
            else:
                self._send(404, {"ok": False, "error": "not found"})

        def do_POST(self):
            try:
                body = json.loads(self._read_body() or b"{}")
                if not isinstance(body, dict):
                    raise ValueError("body must be a JSON object")
                if self.path == "/poses":
                    return self._reply(svc.poses_post(body))
                if self.path == "/poses/delete":
                    return self._reply(svc.poses_delete(body))
                if self.path == "/poses/preview" and self._console(svc.taught_pose_preview(body)):
                    return
                if self._console(svc.console.handle_post(self.path, body)):
                    return
                if self.path == "/stop":
                    return self._send(200, svc.stop())
                if self.path == "/assistant/interpret":
                    return self._send(200, svc.interpret(body))
                if self.path == "/robustness/run":
                    return self._reply(svc.robustness_run(quick=bool(body.get("quick", False))))
                if self.path == "/skills/train":
                    return self._reply(svc.train_skill(body))
                if self.path == "/skills/activate":
                    return self._reply(svc.activate_skill(body))
                if self.path == "/skills/verify":
                    return self._reply(svc.verify_skill(body))
                if self.path == "/skills/reject":
                    return self._reply(svc.reject_skill(body))
                if self.path == "/skills/push":
                    return self._reply(svc.push_skill(body))
                if self.path == "/skills/share":
                    return self._reply(svc.share_skill(body))
                if self.path == "/skills/duel":
                    return self._reply(svc.skill_duel(body))
                if self.path == "/gap":
                    return self._reply(svc.gap(body))
                if self.path.startswith("/walk/"):
                    return self._reply(svc.walk_post(self.path[len("/walk/") :], body))
                if self.path == "/monitor":
                    return self._send(200, svc.monitor(practice=bool(body.get("practice", False))))
                if self.path == "/snapshot":
                    return self._send(200, svc.snapshot(practice=bool(body.get("practice", False))))
                if self.path == "/move_joint":
                    return self._send(
                        200,
                        svc.move_joint(
                            joint=str(body.get("joint", "")),
                            target_deg=float(body["target_deg"]),
                            target=str(body.get("target", "real")),
                            confirm=bool(body.get("confirm", False)),
                        ),
                    )
                p = parse_params(body)
                svc.console.limits.check_params(p)
                if self.path == "/preview":
                    return self._send(200, svc.preview(p, target=str(body.get("target", "sim"))))
                if self.path == "/check":
                    return self._send(200, svc.check(p, practice=bool(body.get("practice", False))))
                if self.path == "/run":
                    return self._send(
                        200, svc.run(p, bool(body.get("confirm")), practice=bool(body.get("practice", False)))
                    )
                self._send(404, {"ok": False, "error": "not found"})
            except (ValueError, json.JSONDecodeError) as e:
                self._send(400, {"ok": False, "error": str(e)})

    return H
