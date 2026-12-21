"""Tests for offline HTML bring-up diagnostic reports and analysis library serving."""

from __future__ import annotations

import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from robotcontrol.behaviours import unite_desk as UD
from robotcontrol.tools import bringup_html as BH
from robotcontrol.tools import bringup_report as BR


def _write_synth_npz(path: Path, n: int = 30) -> list[str]:
    names = [
        "left_hip_pitch_joint",
        "left_knee_joint",
        "right_knee_joint",
        "left_shoulder_pitch_joint",
        "head_yaw_joint",
        "waist_yaw_joint",
    ]
    t = np.linspace(0.0, 1.5, n)
    q = np.zeros((n, len(names)), dtype=np.float64)
    tgt = np.zeros_like(q)
    tau = np.zeros_like(q)
    dq = np.zeros_like(q)
    q[:, 1] = np.radians(25.0 * np.sin(2.0 * np.pi * t))
    tgt[:, 1] = np.radians(28.0 * np.sin(2.0 * np.pi * t + 0.15))
    tau[:, 1] = 6.5 * np.sin(2.0 * np.pi * t)
    dq[:, 1] = np.radians(40.0 * np.cos(2.0 * np.pi * t))
    flags = np.zeros(n, dtype=np.int64)
    flags[5:8] = 2
    np.savez(
        path,
        t=t,
        q=q,
        target_q=tgt,
        tau=tau,
        dq=dq,
        flags=flags,
        command=np.tile([0.0, 0.5, 0.0], (n, 1)),
        joint_names=np.array(names),
    )
    return names


def test_build_report_html_and_library(tmp_path: Path) -> None:
    real_npz = tmp_path / "real_run.npz"
    _write_synth_npz(real_npz)
    mt = BR.motor_tracking(real_npz)
    assert mt is not None

    summary = {
        "brain": "C:/brains/r1_air_march_q1206c",
        "policy_sha256": "deadbeef12345678cafebabe99998888",
        "posture": "gantry",
        "stage": "gantry",
        "real_log": str(real_npz),
        "tripped": False,
        "outcome": None,
        "note": "Checked <script>alert(1)</script> safety",
        "sim_real_diff": {"max_deg": 6.4, "worst_joint": "left_knee_joint", "ticks": 30, "ok": False},
        "fidelity": {
            "score": 84,
            "grade": "B",
            "verdict": "Strong motion shape (r=0.95)",
            "shape_corr": 0.95,
            "amplitude_ratio": 0.91,
            "lag_ms": 140.0,
            "lag_adjusted_rms_deg": 2.1,
            "active_rms_deg": 4.8,
            "passive_rms_deg": 0.4,
            "top_joints": [
                {
                    "name": "left_knee_joint",
                    "active": True,
                    "rms_deg": 4.8,
                    "lag_rms_deg": 2.1,
                    "corr": 0.95,
                    "lag_ms": 140.0,
                    "cause": "phase lag",
                }
            ],
        },
        "motor_tracking": mt,
        "measured_json_command": "uv run build_creatures.py unitree_r1_a5",
        "written_at": "2026-12-19T14:35:00",
        "summary_file": str(tmp_path / "deadbeef12345678_gantry_20261219_143500.json"),
    }
    html_text = BH.build_report_html(summary, real_npz)
    assert "26-Joint Anatomical Health Map" in html_text
    assert "<svg" in html_text
    assert "All 26 Joints Diagnostic Table" in html_text
    assert "<script>alert(1)</script>" not in html_text
    assert "&lt;script&gt;alert(1)&lt;/script&gt;" in html_text

    jp = tmp_path / "deadbeef12345678_gantry_20261219_143500.json"
    jp.write_text(json.dumps(summary), encoding="utf-8")
    jp.with_suffix(".html").write_text(html_text, encoding="utf-8")

    idx = BH.rebuild_library_index(tmp_path)
    assert idx.is_file()
    idx_text = idx.read_text(encoding="utf-8")
    assert "R1 Diagnostic Analysis Library" in idx_text
    assert "deadbeef12345678_gantry_20261219_143500.html" in idx_text
    assert "deadbeef12345678_gantry_20261219_143500.json" in idx_text


def test_unite_desk_bringup_file_security_and_serving(tmp_path: Path, monkeypatch) -> None:
    monkeypatch.setattr(UD, "BRINGUP_DIR", tmp_path)
    sample = tmp_path / "run_01.html"
    sample.write_text("<html><body>ok</body></html>", encoding="utf-8")
    desk = UD.UniteDesk(SimpleNamespace())

    code, data, ctype = desk.bringup_file("run_01.html")
    assert code == 200
    assert b"ok" in data
    assert "text/html" in ctype

    bad_code, bad_body = desk.bringup_file("../secret.html")
    assert bad_code == 400
    assert bad_body["ok"] is False

    miss_code, _ = desk.bringup_file("missing.html")
    assert miss_code == 404
