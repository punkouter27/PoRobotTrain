"""Shared utilities for RobotControl: repo root, SHA-256 hashing, YAML loading, and SSH config."""

from __future__ import annotations

import hashlib
import os
from pathlib import Path
from typing import Any

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
SSH_OPTS = ["-o", "BatchMode=yes", "-o", "ConnectTimeout=5"]

ROBOT_HOST = os.environ.get("POROBOT_SSH_HOST", "unitree@192.168.123.164")
ROBOT_DIR = os.environ.get("POROBOT_REMOTE_DIR", "~/porobot")
MOTION_CONTROLLER_IP = os.environ.get("POROBOT_MC_IP", "192.168.123.161")


def sha256_file(path: Path | str) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def load_yaml(path: Path | str) -> dict[str, Any]:
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def ssh_cmd(remote_cmd: str, host: str | None = None) -> list[str]:
    return ["ssh", *SSH_OPTS, host or ROBOT_HOST, remote_cmd]
