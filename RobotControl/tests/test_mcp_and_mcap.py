"""Tests for Upgrade #5 (MCP server) and Upgrade #13 (MCAP telemetry exporter)."""

from __future__ import annotations

from pathlib import Path

import pytest

from robotcontrol.mcp_server import _http_json, handle_rpc
from robotcontrol.tools.export_mcap import MCAP_MAGIC, csv_to_mcap_bytes


def check_mcp_initialize_and_lists():
    init = handle_rpc({"jsonrpc": "2.0", "id": 1, "method": "initialize"})
    assert init["result"]["serverInfo"]["name"] == "porobottrain-mcp"

    tools = handle_rpc({"jsonrpc": "2.0", "id": 2, "method": "tools/list"})
    names = {t["name"] for t in tools["result"]["tools"]}
    assert "get_robot_health" in names
    assert "preview_behaviour_sim" in names
    assert "run_real" not in names

    resources = handle_rpc({"jsonrpc": "2.0", "id": 3, "method": "resources/list"})
    uris = {r["uri"] for r in resources["result"]["resources"]}
    assert "r1://joint_map" in uris
    assert "r1://registry" in uris


def check_mcp_reads_local_joint_map_and_registry():
    res = handle_rpc({"jsonrpc": "2.0", "id": 4, "method": "resources/read", "params": {"uri": "r1://joint_map"}})
    text = res["result"]["contents"][0]["text"]
    assert "head_yaw_joint" in text

    reg = handle_rpc({"jsonrpc": "2.0", "id": 5, "method": "resources/read", "params": {"uri": "r1://registry"}})
    assert '"n_obs": 131' in reg["result"]["contents"][0]["text"]


def check_mcp_refuses_hardware_paths():
    for forbidden in ("/run", "/estop", "/skills/push", "/move_joint"):
        with pytest.raises(PermissionError):
            _http_json(forbidden, {"confirm": True})


def check_mcap_export_valid_magic_and_records(tmp_path: Path):
    csv_file = tmp_path / "sample_sim.csv"
    csv_file.write_text("t,head_yaw_joint,right_shoulder_pitch_joint\n0.00,0.0,10.5\n0.02,1.2,11.0\n", encoding="utf-8")
    data = csv_to_mcap_bytes(csv_file)
    assert data.startswith(MCAP_MAGIC)
    assert data.endswith(MCAP_MAGIC)
    assert b"/joint_states" in data
    assert b"head_yaw_joint" in data
    assert len(data) > 128


# ------------------------------------------------------------ collected tests: one per behaviour; each check gets fresh fixtures


def test_mcp_server_and_mcap_export(checks):
    """MCP tools stay local and read-only; MCAP export is valid."""
    checks(
        check_mcp_initialize_and_lists,
        check_mcp_reads_local_joint_map_and_registry,
        check_mcp_refuses_hardware_paths,
        check_mcap_export_valid_magic_and_records,
    )
