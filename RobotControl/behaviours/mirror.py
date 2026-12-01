"""The real R1's read-only joint-state / telemetry stream, as seen from the PC.

``robot_stream`` ssh-es to the Jetson and runs the READ-ONLY ``stream_state`` (subscribes to rt/lowstate only);
the behaviour service uses it for the live monitor and to read the robot's measured angles. Nothing here
commands the robot. (The module keeps its historical name ``mirror``.)
"""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
from typing import Iterator, Optional

from ..utils import ROBOT_DIR, ROBOT_HOST

ROBOT = ROBOT_HOST

# Why the last ``--telemetry`` stream gave no data before robot_stream fell back to joint angles only ("" = it worked).
last_telemetry_error = ""


def _spawn_robot_stream(
    hz: float, include_telemetry: bool, duration: float, stderr=subprocess.DEVNULL
) -> subprocess.Popen:
    cmd = ["robotcontrol.behaviours.stream_state", "--hz", str(hz)]
    if duration > 0:
        cmd += ["--duration", str(duration)]
    if include_telemetry:
        cmd.append("--telemetry")
    return subprocess.Popen(
        [
            "ssh",
            "-o",
            "BatchMode=yes",
            "-o",
            "ConnectTimeout=2",
            ROBOT,
            f"cd {ROBOT_DIR} && exec ./run.sh {' '.join(cmd)}",
        ],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=stderr,
        text=True,
        bufsize=1,
    )


def robot_stream(
    hz: float = 30.0, proc_out: Optional[list] = None, include_telemetry: bool = False, duration: float = 0.0
) -> Iterator:
    """Yields joint-angle lists (or full telemetry dicts when ``include_telemetry`` is true) over ssh."""
    global last_telemetry_error
    for with_tel in (True, False) if include_telemetry else (False,):
        # stderr goes to a file (not a pipe) so a chatty SDK can never fill the buffer and stall the stream
        err = tempfile.TemporaryFile(mode="w+", encoding="utf-8", errors="replace") if with_tel else None
        p = _spawn_robot_stream(hz, with_tel, duration, stderr=err if err is not None else subprocess.DEVNULL)
        if proc_out is not None:
            proc_out.append(p)
        yielded = 0
        code = None
        try:
            for line in p.stdout:
                try:
                    msg = json.loads(line)
                except ValueError:
                    continue
                if "q" in msg:
                    yielded += 1
                    yield msg if include_telemetry else msg["q"]
            code = p.wait()
        finally:
            if p.poll() is None:
                p.terminate()
            if err is not None:
                if yielded == 0 and code not in (None, 0):
                    err.seek(0)
                    tail = [ln.strip() for ln in err.read().splitlines() if ln.strip()][-3:]
                    last_telemetry_error = f"exit {code}: " + (" | ".join(tail) or "no error output")
                    print(
                        f"robot_stream: --telemetry gave no data ({last_telemetry_error}); retrying without it",
                        file=sys.stderr,
                        flush=True,
                    )
                elif yielded > 0:
                    last_telemetry_error = ""
                err.close()
        if yielded > 0 or code == 0:
            return
