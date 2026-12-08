"""Shared utilities for RobotControl: repo root, SHA-256 hashing, YAML loading, and SSH config."""

from __future__ import annotations

import hashlib
import os
import pickle
import threading
from pathlib import Path
from typing import Any, Dict, Tuple

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
SSH_OPTS = ["-o", "BatchMode=yes", "-o", "ConnectTimeout=5"]

ROBOT_HOST = os.environ.get("POROBOT_SSH_HOST", "unitree@192.168.123.164")
ROBOT_DIR = os.environ.get("POROBOT_REMOTE_DIR", "~/porobot")
MOTION_CONTROLLER_IP = os.environ.get("POROBOT_MC_IP", "192.168.123.161")


def remote_quote(path: str) -> str:
    """Quote a path for the robot's shell, keeping a leading ``~/`` unquoted so the shell still expands it.

    ``shlex.quote("~/porobot")`` gives ``'~/porobot'``: a folder literally named ``~`` in the home directory, where
    ``mkdir -p`` then creates a stray tree and ``cd`` lands in a folder with no ``run.sh``.
    """
    import shlex

    if path == "~":
        return "~"
    if path.startswith("~/"):
        return "~/" + shlex.quote(path[2:])
    return shlex.quote(path)


_SHA_CACHE: Dict[Tuple[str, int, int], str] = {}
_YAML_CACHE: Dict[Tuple[str, int, int], Any] = {}
_CACHE_LOCK = threading.Lock()


def _file_key(path: Path) -> Tuple[str, int, int]:
    st = path.stat()
    return str(path), st.st_mtime_ns, st.st_size


def sha256_file(path: Path | str, cache: bool = False) -> str:
    """The repo's one file hash. ``cache=True`` reuses the digest while (path, mtime, size) is unchanged: for hot paths
    such as /status, which re-checks every policy each second. Integrity checks (deploy_pack) keep the default and
    always re-read the bytes."""
    path = Path(path)
    key = _file_key(path) if cache else None
    if key is not None:
        with _CACHE_LOCK:
            if key in _SHA_CACHE:
                return _SHA_CACHE[key]
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    digest = h.hexdigest()
    if key is not None:
        with _CACHE_LOCK:
            _SHA_CACHE[key] = digest
    return digest


_MISSING = object()


def load_yaml(path: Path | str, default: Any = _MISSING) -> Any:
    """The repo's one YAML loader: parsed once per (path, mtime, size) with libyaml when installed, returned as a copy
    so callers may change it. /status reads ~60 deploy.yaml files a second; pure-Python parsing took ~0.7 s (2026-12-01).
    With ``default``, a missing or unparsable file returns it instead of raising."""
    path = Path(path)
    try:
        key = _file_key(path)
        with _CACHE_LOCK:
            hit = _YAML_CACHE.get(key, _MISSING)
        if hit is _MISSING:
            loader = getattr(yaml, "CSafeLoader", yaml.SafeLoader)
            hit = yaml.load(path.read_text(encoding="utf-8"), Loader=loader) or {}  # noqa: S506 (a safe loader)
            with _CACHE_LOCK:
                _YAML_CACHE[key] = hit
        return pickle.loads(pickle.dumps(hit, pickle.HIGHEST_PROTOCOL))  # a deep copy, ~5x faster than copy.deepcopy
    except (OSError, yaml.YAMLError):
        if default is _MISSING:
            raise
        return default


def ssh_cmd(remote_cmd: str, host: str | None = None) -> list[str]:
    return ["ssh", *SSH_OPTS, host or ROBOT_HOST, remote_cmd]
