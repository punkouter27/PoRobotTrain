"""PoRobotTrain local Model Context Protocol (MCP) server over stdio (Upgrade #5).

    python -m robotcontrol.mcp_server

Exposes strictly read-only telemetry/diagnostics and simulation-only tools to AI agents.
Never exposes /run, /estop, or any real-robot actuation path.
"""

from __future__ import annotations

import json
import sys
import urllib.error
import urllib.request
from typing import Any

from . import PROJECT_ROOT

SERVICE_BASE = "http://127.0.0.1:8765"
FORBIDDEN_PATHS = ("/run", "/estop", "/skills/push", "/move_joint")

RESOURCES = [
    {
        "uri": "r1://status",
        "name": "Live Behaviour Service Status",
        "mimeType": "application/json",
        "description": "Current virtual/real connection state, active job, and button gates.",
    },
    {
        "uri": "r1://joint_map",
        "name": "R1 Joint Map (Source of Truth)",
        "mimeType": "text/yaml",
        "description": "RobotControl/configs/r1_joint_map.yaml — policy joint order, motor slots, limits, gains.",
    },
    {
        "uri": "r1://registry",
        "name": "Policy Registry",
        "mimeType": "application/json",
        "description": "agents/registry.json — all UNITE 131/28 and legacy policies keyed by sha256.",
    },
    {
        "uri": "r1://robustness/latest",
        "name": "Latest Robustness Report",
        "mimeType": "application/json",
        "description": "91-case domain-randomization sweep report (logs/robustness/latest.json).",
    },
]

TOOLS = [
    {
        "name": "get_robot_health",
        "description": "Read-only health summary, temperatures, battery, and active gates from the local behaviour service.",
        "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False},
    },
    {
        "name": "list_runs",
        "description": "List logged simulation and stand runs available in logs/ for gap checking or MCAP export.",
        "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False},
    },
    {
        "name": "run_gap_check",
        "description": "Compare two logged runs (e.g. sim vs real) and return per-joint RMS and max error.",
        "inputSchema": {
            "type": "object",
            "properties": {"run_a": {"type": "string"}, "run_b": {"type": "string"}},
            "required": ["run_a", "run_b"],
            "additionalProperties": False,
        },
    },
    {
        "name": "run_skill_duel",
        "description": "Simulation-only side-by-side duel between two trained skill versions.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "skill": {"type": "string"},
                "version_a": {"type": "integer"},
                "version_b": {"type": "integer"},
                "scenario": {"type": "string"},
            },
            "required": ["skill", "version_a", "version_b"],
            "additionalProperties": False,
        },
    },
    {
        "name": "preview_behaviour_sim",
        "description": "Run a behaviour preview on the virtual MuJoCo/Unreal twin only (never touches real hardware).",
        "inputSchema": {
            "type": "object",
            "properties": {
                "behaviour": {"type": "string"},
                "amplitude": {"type": "number"},
                "freq": {"type": "number"},
                "duration": {"type": "number"},
            },
            "required": ["behaviour"],
            "additionalProperties": False,
        },
    },
]


def _http_json(path: str, payload: dict[str, Any] | None = None, base: str = SERVICE_BASE) -> dict[str, Any]:
    for bad in FORBIDDEN_PATHS:
        if path.startswith(bad):
            raise PermissionError(f"MCP server refuses hardware-actuating path: {path}")
    url = base.rstrip("/") + path
    data = json.dumps(payload).encode("utf-8") if payload is not None else None
    headers = {"Content-Type": "application/json"} if data is not None else {}
    req = urllib.request.Request(url, data=data, headers=headers, method="POST" if data is not None else "GET")
    try:
        with urllib.request.urlopen(req, timeout=15) as resp:
            return json.loads(resp.read().decode("utf-8"))
    except urllib.error.URLError as e:
        return {"ok": False, "error": f"Behaviour service unreachable at {base}: {e}"}


def read_resource(uri: str, base: str = SERVICE_BASE) -> dict[str, Any]:
    if uri == "r1://status":
        text = json.dumps(_http_json("/status", base=base), indent=2)
        return {"contents": [{"uri": uri, "mimeType": "application/json", "text": text}]}
    if uri == "r1://joint_map":
        p = PROJECT_ROOT / "RobotControl" / "configs" / "r1_joint_map.yaml"
        return {"contents": [{"uri": uri, "mimeType": "text/yaml", "text": p.read_text(encoding="utf-8")}]}
    if uri == "r1://registry":
        p = PROJECT_ROOT / "agents" / "registry.json"
        return {"contents": [{"uri": uri, "mimeType": "application/json", "text": p.read_text(encoding="utf-8")}]}
    if uri == "r1://robustness/latest":
        p = PROJECT_ROOT / "logs" / "robustness" / "latest.json"
        text = p.read_text(encoding="utf-8") if p.is_file() else json.dumps({"available": False})
        return {"contents": [{"uri": uri, "mimeType": "application/json", "text": text}]}
    raise ValueError(f"Unknown resource URI: {uri}")


def call_tool(name: str, args: dict[str, Any], base: str = SERVICE_BASE) -> dict[str, Any]:
    if name == "get_robot_health":
        res = _http_json("/health", base=base)
    elif name == "list_runs":
        res = _http_json("/runs", base=base)
    elif name == "run_gap_check":
        res = _http_json("/gap", {"run_a": args["run_a"], "run_b": args["run_b"]}, base=base)
    elif name == "run_skill_duel":
        body = {
            "skill": args["skill"],
            "version_a": int(args["version_a"]),
            "version_b": int(args["version_b"]),
        }
        if args.get("scenario"):
            body["scenario"] = str(args["scenario"])
        res = _http_json("/skills/duel", body, base=base)
    elif name == "preview_behaviour_sim":
        body = {
            "behaviour": str(args["behaviour"]),
            "amplitude": float(args.get("amplitude", 10.0)),
            "freq": float(args.get("freq", 0.2)),
            "duration": float(args.get("duration", 10.0)),
            "engine": "mujoco",
        }
        res = _http_json("/preview", body, base=base)
    else:
        raise ValueError(f"Unknown or forbidden tool: {name}")
    return {"content": [{"type": "text", "text": json.dumps(res, indent=2)}]}


def handle_rpc(msg: dict[str, Any], base: str = SERVICE_BASE) -> dict[str, Any] | None:
    req_id = msg.get("id")
    method = msg.get("method", "")
    params = msg.get("params") or {}
    if method == "notifications/initialized":
        return None
    try:
        if method == "initialize":
            result = {
                "protocolVersion": "2024-11-05",
                "capabilities": {"tools": {}, "resources": {}},
                "serverInfo": {"name": "porobottrain-mcp", "version": "1.0.0"},
            }
        elif method == "tools/list":
            result = {"tools": TOOLS}
        elif method == "tools/call":
            result = call_tool(params.get("name", ""), params.get("arguments") or {}, base=base)
        elif method == "resources/list":
            result = {"resources": RESOURCES}
        elif method == "resources/read":
            result = read_resource(params.get("uri", ""), base=base)
        else:
            return {"jsonrpc": "2.0", "id": req_id, "error": {"code": -32601, "message": f"Method not found: {method}"}}
        return {"jsonrpc": "2.0", "id": req_id, "result": result}
    except Exception as e:
        return {"jsonrpc": "2.0", "id": req_id, "error": {"code": -32000, "message": str(e)}}


def main() -> int:
    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        try:
            msg = json.loads(line)
        except json.JSONDecodeError:
            continue
        reply = handle_rpc(msg)
        if reply is not None:
            sys.stdout.write(json.dumps(reply) + "\n")
            sys.stdout.flush()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
