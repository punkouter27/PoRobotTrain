"""The R1 head camera on the robot's Jetson: find it, grab a frame, serve frames to the laptop. Read-only: no motor.

    ./run.sh robotcontrol.tools.head_camera probe                   # which camera paths this Jetson has
    ./run.sh robotcontrol.tools.head_camera snap --out head.jpg     # one frame
    ./run.sh robotcontrol.tools.head_camera serve --port 8090       # GET /frame.jpg, /stream.mjpg, /status

What the code and the vendored SDK say (docs/robot_connection_guide.md, "Head camera"):

* The R1 twin's MJCF has the head camera as ``head_rgbd`` (58 deg vertical FOV) on ``head_yaw_link``: an RGB-D
  module, as on the G1, whose head D435i is read on the robot's own computer, not over DDS.
* ``vendor/robot/src/unitree_sdk2_python`` has no R1 camera client (``unitree_sdk2py/r1`` holds only the loco
  client). Go2/B2 serve camera JPEGs through the ``videohub`` RPC service (``VideoClient.GetImageSample``, API 1001);
  whether the R1 firmware runs it is unknown until it is tried on the robot.

Field report (MYBOTSHOP forum, staff on an R1 EDU, 2026-11): the head camera is wired to PC1, the closed motion
controller at 192.168.123.161, not to the Jetson; PC1 exports one RGB feed as H.264 RTSP on port 8551 (also an H.264
multicast on 230.1.1.1:1720 and the videohub RPC). Depth and the stereo pair are not published on current firmware.
So ``rtsp`` comes first and works from the laptop too (same subnet; needs ``ffmpeg`` on PATH). The RTSP path is not
documented, so ``probe`` tries the common ones and reports the URL that answered (pass it back with ``--url``).

The module tries, in order, and reports which one answered: ``rtsp`` (ffmpeg, PC1), ``realsense`` (pyrealsense2, colour stream),
``v4l2`` (OpenCV ``VideoCapture`` on /dev/video*, the camera's UVC colour node), ``videohub`` (the SDK RPC). None of
these packages are in the offline kit wheels: install pyrealsense2 or opencv on the Jetson if ``probe`` finds no path.
Frames are JPEG when OpenCV is present (or the source is already JPEG), else PNG (encoded here with zlib only).
"""

from __future__ import annotations

import argparse
import glob
import json
import shutil
import struct
import subprocess
import sys
import threading
import time
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import List, Optional, Tuple

DEFAULT_PORT = 8090
BACKENDS = ("rtsp", "realsense", "v4l2", "videohub")
RTSP_HOST = "192.168.123.161"  # PC1, the motion controller: the camera is wired there (see the module docstring)
RTSP_PORT = 8551
RTSP_PATHS = ("", "/", "/video", "/live", "/stream", "/h264", "/main", "/0", "/1", "/video0", "/camera")


def rgb_to_png(rgb) -> bytes:
    """HxWx3 uint8 -> PNG bytes, no Pillow / OpenCV needed."""
    h, w = int(rgb.shape[0]), int(rgb.shape[1])
    raw = b"".join(b"\x00" + rgb[y].tobytes() for y in range(h))

    def chunk(tag: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    ihdr = struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(raw, 4)) + chunk(b"IEND", b"")


def _encode(rgb) -> Tuple[bytes, str]:
    try:
        import cv2

        ok, buf = cv2.imencode(".jpg", rgb[:, :, ::-1], [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        if ok:
            return bytes(buf), "image/jpeg"
    except ImportError:
        pass
    return rgb_to_png(rgb), "image/png"


class Camera:
    """One open camera path; ``grab()`` -> (bytes, content type)."""

    name = ""

    def grab(self) -> Tuple[bytes, str]:
        raise NotImplementedError

    def close(self) -> None:
        pass


def rtsp_grab(url: str, timeout: float = 8.0) -> bytes:
    """One JPEG frame from an RTSP URL through ffmpeg (TCP transport); raises when no frame came."""
    ffmpeg = shutil.which("ffmpeg")
    if not ffmpeg:
        raise RuntimeError("rtsp: ffmpeg is not on PATH")
    r = subprocess.run(
        [ffmpeg, "-loglevel", "error", "-rtsp_transport", "tcp", "-i", url, "-frames:v", "1", "-q:v", "4",
         "-f", "image2pipe", "-vcodec", "mjpeg", "-"],
        capture_output=True,
        timeout=timeout,
    )  # fmt: skip
    if r.returncode != 0 or not r.stdout.startswith(b"\xff\xd8"):
        raise RuntimeError(f"rtsp: {url}: {r.stderr.decode(errors='replace').strip()[-160:] or 'no frame'}")
    return r.stdout


class RTSPCamera(Camera):
    """PC1's RTSP feed: the first candidate URL that gives a frame (or exactly ``url``)."""

    name = "rtsp"

    def __init__(self, url: Optional[str] = None, host: str = RTSP_HOST, port: int = RTSP_PORT):
        import socket

        try:  # fail fast while PC1 is off, instead of one ffmpeg timeout per candidate path
            socket.create_connection((host, port), timeout=1.5).close()
        except OSError as e:
            raise RuntimeError(f"rtsp: {host}:{port} not reachable ({e})") from None
        cands = [url] if url else [f"rtsp://{host}:{port}{p}" for p in RTSP_PATHS]
        why = []
        for u in cands:
            try:
                rtsp_grab(u)
                self.url = u
                return
            except (RuntimeError, subprocess.TimeoutExpired) as e:
                why.append(str(e)[:80])
                if "ffmpeg is not on PATH" in str(e):
                    break
        raise RuntimeError(f"rtsp: no frame from {host}:{port} ({'; '.join(why[:3])})")

    def grab(self) -> Tuple[bytes, str]:
        return rtsp_grab(self.url), "image/jpeg"


class RealSenseCamera(Camera):
    name = "realsense"

    def __init__(self, width: int = 640, height: int = 480, fps: int = 15):
        import numpy as np
        import pyrealsense2 as rs

        self.np = np
        self.pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.color, width, height, rs.format.rgb8, fps)
        self.pipe.start(cfg)

    def grab(self):
        frames = self.pipe.wait_for_frames(2000)
        c = frames.get_color_frame()
        if not c:
            raise RuntimeError("realsense: no colour frame")
        return _encode(self.np.asanyarray(c.get_data()))

    def close(self):
        self.pipe.stop()


class V4L2Camera(Camera):
    name = "v4l2"

    def __init__(self, device: Optional[str] = None):
        import cv2

        self.cv2 = cv2
        devices = [device] if device else sorted(glob.glob("/dev/video*"))
        for dev in devices:
            cap = cv2.VideoCapture(dev)
            ok, frame = cap.read() if cap.isOpened() else (False, None)
            if ok and frame is not None and frame.ndim == 3:
                self.cap, self.device = cap, dev
                return
            cap.release()
        raise RuntimeError(f"v4l2: no colour video node answered ({', '.join(devices) or 'no /dev/video*'})")

    def grab(self):
        ok, frame = self.cap.read()
        if not ok:
            raise RuntimeError(f"v4l2: {self.device} gave no frame")
        ok, buf = self.cv2.imencode(".jpg", frame, [int(self.cv2.IMWRITE_JPEG_QUALITY), 80])
        return bytes(buf), "image/jpeg"

    def close(self):
        self.cap.release()


class VideohubCamera(Camera):
    name = "videohub"

    def __init__(self, iface: Optional[str] = None):
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize
        from unitree_sdk2py.go2.video.video_client import VideoClient  # the "videohub" RPC service (API 1001)

        try:
            ChannelFactoryInitialize(0, iface) if iface else ChannelFactoryInitialize(0)
        except Exception:  # already initialised in this process
            pass
        self.client = VideoClient()
        self.client.SetTimeout(3.0)
        self.client.Init()
        self.grab()  # fail now if the service does not answer

    def grab(self):
        code, data = self.client.GetImageSample()
        if code != 0 or not data:
            raise RuntimeError(f"videohub: GetImageSample returned code {code}")
        return bytes(data), "image/jpeg"


OPENERS = {"rtsp": RTSPCamera, "realsense": RealSenseCamera, "v4l2": V4L2Camera, "videohub": VideohubCamera}


def open_camera(order: Optional[List[str]] = None, **kw) -> Tuple[Optional[Camera], List[dict]]:
    """The first camera path that gives a frame, and what each tried path said."""
    tried = []
    for name in order or list(BACKENDS):
        try:
            args = {
                "rtsp": {"url": kw.get("url")},
                "realsense": {},
                "v4l2": {"device": kw.get("device")},
                "videohub": {"iface": kw.get("iface")},
            }[name]
            cam = OPENERS[name](**args)
            tried.append({"backend": name, "ok": True, **({"url": cam.url} if name == "rtsp" else {})})
            return cam, tried
        except Exception as e:  # ImportError (package missing) or the device not answering
            tried.append({"backend": name, "ok": False, "why": f"{type(e).__name__}: {e}"[:200]})
    return None, tried


class FrameServer:
    """Grabs frames on one thread (~10 Hz); the HTTP handlers only read the newest one."""

    def __init__(self, cam: Camera, hz: float = 10.0):
        self.cam, self.period = cam, 1.0 / hz
        self.frame: Optional[Tuple[bytes, str]] = None
        self.at = 0.0
        self.error: Optional[str] = None
        self._stop = threading.Event()
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while not self._stop.is_set():
            try:
                self.frame, self.at, self.error = self.cam.grab(), time.time(), None
            except Exception as e:
                self.error = str(e)
            time.sleep(self.period)

    def stop(self):
        self._stop.set()
        self.cam.close()


def make_handler(fs: FrameServer):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _json(self, code, obj):
            data = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            path = self.path.split("?")[0]
            if path == "/status":
                return self._json(200, {"ok": fs.frame is not None, "backend": fs.cam.name, "age_s":
                                        round(time.time() - fs.at, 2) if fs.at else None, "error": fs.error})  # fmt: skip
            if path == "/frame.jpg":
                if fs.frame is None:
                    return self._json(503, {"ok": False, "error": fs.error or "no frame yet"})
                data, ctype = fs.frame
                self.send_response(200)
                self.send_header("Content-Type", ctype)
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Camera-Backend", fs.cam.name)
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
                return None
            if path == "/stream.mjpg":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                try:
                    while True:
                        if fs.frame is not None:
                            data, ctype = fs.frame
                            self.wfile.write(
                                b"--frame\r\nContent-Type: " + ctype.encode() + b"\r\n"
                                + f"Content-Length: {len(data)}\r\n\r\n".encode() + data + b"\r\n"
                            )  # fmt: skip
                        time.sleep(fs.period)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return None
            return self._json(404, {"ok": False, "error": "not found"})

    return H


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="R1 head camera: PC1's RTSP feed (laptop or Jetson) or the Jetson (read-only)"
    )
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("probe", "snap", "serve"):
        p = sub.add_parser(name)
        p.add_argument("--backend", choices=BACKENDS, default=None, help="try only this path")
        p.add_argument("--iface", default=None, help="videohub: DDS network interface")
        p.add_argument("--device", default=None, help="v4l2: e.g. /dev/video4")
        p.add_argument("--url", default=None, help="rtsp: the exact URL (probe prints the one that answered)")
        if name == "snap":
            p.add_argument("--out", default="head.jpg")
        if name == "serve":
            p.add_argument("--port", type=int, default=DEFAULT_PORT)
            p.add_argument("--host", default="0.0.0.0")
    a = ap.parse_args(argv)
    cam, tried = open_camera([a.backend] if a.backend else None, iface=a.iface, device=a.device, url=a.url)
    if a.cmd == "probe":
        print(json.dumps({"ok": cam is not None, "backend": cam.name if cam else None, "tried": tried}, indent=1))
        if cam:
            cam.close()
        return 0 if cam else 1
    if cam is None:
        print(json.dumps({"ok": False, "error": "no head camera path answered", "tried": tried}, indent=1))
        return 1
    if a.cmd == "snap":
        data, ctype = cam.grab()
        out = a.out if ctype == "image/jpeg" or not a.out.endswith(".jpg") else a.out[:-4] + ".png"
        with open(out, "wb") as f:
            f.write(data)
        cam.close()
        print(f"{cam.name}: {len(data)} bytes -> {out}")
        return 0
    fs = FrameServer(cam)
    srv = ThreadingHTTPServer((a.host, a.port), make_handler(fs))
    print(f"head camera ({cam.name}) on http://{a.host}:{a.port}/frame.jpg  (Ctrl-C stops)", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        fs.stop()
    return 0


if __name__ == "__main__":  # pragma: no cover
    sys.exit(main())
