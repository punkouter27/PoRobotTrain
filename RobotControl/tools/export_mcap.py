"""Pure-Python MCAP v0 telemetry exporter for Foxglove Studio / Lichtblick (Upgrade #13).

    python -m robotcontrol.tools.export_mcap logs/neck_nod_sim_20261130_170202.csv -o out.mcap

Writes a standards-compliant MCAP v0 binary container (magic, Header, JSON Schema, /joint_states
Channel, timestamped Message records, DataEnd, Summary/Footer, trailing magic) with zero external
dependencies.
"""

from __future__ import annotations

import argparse
import csv
import io
import json
import struct
import zlib
from pathlib import Path

MCAP_MAGIC = b"\x89MCAP0\r\n"

OP_HEADER = 0x01
OP_FOOTER = 0x02
OP_SCHEMA = 0x03
OP_CHANNEL = 0x04
OP_MESSAGE = 0x05
OP_DATA_END = 0x0F


def _str(s: str) -> bytes:
    b = s.encode("utf-8")
    return struct.pack("<I", len(b)) + b


def _bytes(b: bytes) -> bytes:
    return struct.pack("<I", len(b)) + b


def _record(opcode: int, body: bytes) -> bytes:
    return struct.pack("<BQ", opcode, len(body)) + body


def csv_to_mcap_bytes(csv_path: Path) -> bytes:
    """Convert a PoRobotTrain run CSV into a valid MCAP v0 byte buffer."""
    buf = io.BytesIO()
    buf.write(MCAP_MAGIC)

    # Header: profile="porobottrain", library="robotcontrol.tools.export_mcap"
    buf.write(_record(OP_HEADER, _str("porobottrain") + _str("robotcontrol.tools.export_mcap")))

    # JSON Schema (id=1) for /joint_states
    schema_json = json.dumps(
        {
            "type": "object",
            "properties": {
                "t": {"type": "number"},
                "values": {"type": "object"},
            },
        }
    ).encode("utf-8")
    buf.write(
        _record(
            OP_SCHEMA,
            struct.pack("<H", 1) + _str("porobottrain.JointTelemetry") + _str("jsonschema") + _bytes(schema_json),
        )
    )

    # Channel (id=1, schema_id=1, topic="/joint_states", encoding="json", metadata={})
    buf.write(
        _record(
            OP_CHANNEL,
            struct.pack("<HH", 1, 1) + _str("/joint_states") + _str("json") + struct.pack("<I", 0),
        )
    )

    seq = 0
    with csv_path.open("r", encoding="utf-8", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            t_raw = row.get("t") or row.get("time") or row.get("t_s") or str(seq * 0.02)
            try:
                t_sec = float(t_raw)
            except ValueError:
                t_sec = seq * 0.02
            ts_ns = max(0, int(t_sec * 1e9))
            parsed = {}
            for k, v in row.items():
                if k is None:
                    continue
                try:
                    parsed[k] = float(v) if v not in ("", None) else None
                except ValueError:
                    parsed[k] = v
            payload = json.dumps({"t": t_sec, "values": parsed}, separators=(",", ":")).encode("utf-8")
            msg_body = struct.pack("<HIQQ", 1, seq, ts_ns, ts_ns) + payload
            buf.write(_record(OP_MESSAGE, msg_body))
            seq += 1

    data_crc = zlib.crc32(buf.getvalue()[len(MCAP_MAGIC) :]) & 0xFFFFFFFF
    buf.write(_record(OP_DATA_END, struct.pack("<I", data_crc)))

    # Footer: summary_start=0, summary_offset_start=0, summary_crc=0 (valid minimal MCAP v0)
    buf.write(_record(OP_FOOTER, struct.pack("<QQI", 0, 0, 0)))
    buf.write(MCAP_MAGIC)
    return buf.getvalue()


def main() -> int:
    ap = argparse.ArgumentParser(description="Export a PoRobotTrain run CSV to MCAP v0 for Foxglove Studio.")
    ap.add_argument("csv_path", type=Path, help="Input run CSV in logs/")
    ap.add_argument("-o", "--output", type=Path, default=None, help="Output .mcap path")
    args = ap.parse_args()
    out = args.output or args.csv_path.with_suffix(".mcap")
    data = csv_to_mcap_bytes(args.csv_path)
    out.write_bytes(data)
    print(f"Wrote {out} ({len(data)} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
