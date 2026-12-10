"""Shared MAVLink 2 TUNNEL protocol for remote Pi script launching & log streaming.

Used by both the Raspberry Pi daemon (pi_scripts/pi_cmd_bridge.py) and the
Ground Station GUI (ground_station/ground_launcher.py) over the DroneBridge
ESP32 telemetry link.
"""

from __future__ import annotations

import json
import struct
from typing import Any, Dict, Optional

TUNNEL_PAYLOAD_TYPE = 0x5243  # 'RC' (Remote Command)
TUNNEL_MAX_PAYLOAD = 128
HEADER_FMT = "<BBH"
HEADER_SIZE = struct.calcsize(HEADER_FMT)  # 4 bytes
MAX_BODY_SIZE = TUNNEL_MAX_PAYLOAD - HEADER_SIZE  # 124 bytes

# Component IDs
COMP_PI_BRIDGE = 192  # MAV_COMP_ID_ONBOARD_COMPUTER2
COMP_AUTOPILOT = 1

# Frame types
MSG_CMD = 1
MSG_STATUS = 2
MSG_LOG = 3
MSG_ACK = 4
MSG_KML_META = 5
MSG_KML_CHUNK = 6

# Target IDs
TARGET_BRIDGE = 0
TARGET_SCOUT = 1
TARGET_MISSION = 2

# Command IDs (Ground -> Pi)
CMD_START_SCOUT = 1
CMD_STOP_SCOUT = 2
CMD_START_MISSION = 3
CMD_STOP_MISSION = 4
CMD_GET_STATUS = 5
CMD_KML_UPLOAD = 6

# Command flags
FLAG_SCOUT_STANDBY = 0x01

CMD_NAMES = {
    CMD_START_SCOUT: "START_SCOUT",
    CMD_STOP_SCOUT: "STOP_SCOUT",
    CMD_START_MISSION: "START_MISSION",
    CMD_STOP_MISSION: "STOP_MISSION",
    CMD_GET_STATUS: "GET_STATUS",
    CMD_KML_UPLOAD: "KML_UPLOAD",
}


def pack_frame(msg_type: int, seq: int = 0, flags: int = 0, body: bytes = b"") -> bytes:
    """Pack a TUNNEL payload (<= 128 bytes) with a 4-byte header."""
    if len(body) > MAX_BODY_SIZE:
        body = body[:MAX_BODY_SIZE]
    return struct.pack(HEADER_FMT, msg_type & 0xFF, seq & 0xFF, flags & 0xFFFF) + body


def unpack_frame(payload: bytes) -> Optional[Dict[str, Any]]:
    """Unpack a TUNNEL payload into a dict, or None if malformed."""
    if len(payload) < HEADER_SIZE:
        return None
    msg_type, seq, flags = struct.unpack(HEADER_FMT, payload[:HEADER_SIZE])
    return {
        "type": msg_type,
        "seq": seq,
        "flags": flags,
        "body": payload[HEADER_SIZE:],
    }


def make_cmd(cmd_id: int, seq: int) -> bytes:
    """Encode a ground-to-Pi command frame."""
    return pack_frame(MSG_CMD, seq=seq, flags=0, body=struct.pack("<B", cmd_id & 0xFF))


def parse_cmd(body: bytes) -> Optional[int]:
    """Decode command ID from MSG_CMD body."""
    if not body:
        return None
    return body[0]


def make_ack(cmd_id: int, seq: int, ok: bool, note: str = "") -> bytes:
    """Encode a Pi-to-ground command ACK frame."""
    note_bytes = note.encode("utf-8", errors="replace")[: MAX_BODY_SIZE - 2]
    body = struct.pack("<BB", cmd_id & 0xFF, 1 if ok else 0) + note_bytes
    return pack_frame(MSG_ACK, seq=seq, flags=0, body=body)


def parse_ack(body: bytes) -> Optional[Dict[str, Any]]:
    """Decode MSG_ACK body."""
    if len(body) < 2:
        return None
    return {
        "cmd_id": body[0],
        "ok": bool(body[1]),
        "note": body[2:].decode("utf-8", errors="replace"),
    }


def make_status(
    scout_running: bool,
    scout_code: Optional[int],
    mission_running: bool,
    mission_code: Optional[int],
    seq: int = 0,
) -> bytes:
    """Encode compact JSON process status into MSG_STATUS."""
    obj = {
        "s": 1 if scout_running else 0,
        "sc": -1 if scout_code is None else int(scout_code),
        "m": 1 if mission_running else 0,
        "mc": -1 if mission_code is None else int(mission_code),
    }
    body = json.dumps(obj, separators=(",", ":")).encode("utf-8")
    return pack_frame(MSG_STATUS, seq=seq, flags=0, body=body)


def parse_status(body: bytes) -> Optional[Dict[str, Any]]:
    """Decode MSG_STATUS JSON body."""
    try:
        obj = json.loads(body.decode("utf-8", errors="replace"))
        return {
            "scout_running": bool(obj.get("s", 0)),
            "scout_code": None if obj.get("sc", -1) == -1 else int(obj["sc"]),
            "mission_running": bool(obj.get("m", 0)),
            "mission_code": None if obj.get("mc", -1) == -1 else int(obj["mc"]),
        }
    except Exception:
        return None


def make_log(target: int, line: str, seq: int = 0) -> bytes:
    """Encode a single stdout/stderr log line into MSG_LOG."""
    text_bytes = line.encode("utf-8", errors="replace")[: MAX_BODY_SIZE - 1]
    body = struct.pack("<B", target & 0xFF) + text_bytes
    return pack_frame(MSG_LOG, seq=seq, flags=0, body=body)


def parse_log(body: bytes) -> Optional[Dict[str, Any]]:
    """Decode MSG_LOG body."""
    if not body:
        return None
    return {
        "target": body[0],
        "line": body[1:].decode("utf-8", errors="replace"),
    }


# ---------------------------------------------------------------------------
# Additive extensions: command flags/args & zlib-compressed KML upload
# ---------------------------------------------------------------------------

def make_cmd_ex(cmd_id: int, seq: int, flags: int = 0, arg_text: str = "") -> bytes:
    """Encode a ground-to-Pi command frame with optional flags and UTF-8 argument."""
    arg_bytes = arg_text.encode("utf-8", errors="replace")[: MAX_BODY_SIZE - 1]
    body = struct.pack("<B", cmd_id & 0xFF) + arg_bytes
    return pack_frame(MSG_CMD, seq=seq, flags=flags, body=body)


def parse_cmd_ex(body: bytes) -> Optional[Dict[str, Any]]:
    """Decode MSG_CMD body into {'cmd_id': int, 'arg': str}."""
    if not body:
        return None
    return {
        "cmd_id": body[0],
        "arg": body[1:].decode("utf-8", errors="replace").strip(),
    }


def make_kml_meta(filename: str, total_chunks: int, crc32: int, seq: int = 0) -> bytes:
    """Encode MSG_KML_META header with chunk count, CRC32 of raw KML, and basename."""
    name_bytes = filename.encode("utf-8", errors="replace")[: MAX_BODY_SIZE - 6]
    body = struct.pack("<HI", total_chunks & 0xFFFF, crc32 & 0xFFFFFFFF) + name_bytes
    return pack_frame(MSG_KML_META, seq=seq, flags=0, body=body)


def parse_kml_meta(body: bytes) -> Optional[Dict[str, Any]]:
    """Decode MSG_KML_META body."""
    if len(body) < 7:
        return None
    total_chunks, crc32 = struct.unpack("<HI", body[:6])
    filename = body[6:].decode("utf-8", errors="replace").strip("\x00 ")
    if not filename:
        return None
    return {
        "total_chunks": total_chunks,
        "crc32": crc32,
        "filename": filename,
    }


def make_kml_chunk(chunk_idx: int, data: bytes, seq: int = 0) -> bytes:
    """Encode one compressed KML chunk; chunk_idx is stored in the 16-bit flags field."""
    return pack_frame(MSG_KML_CHUNK, seq=seq, flags=chunk_idx & 0xFFFF, body=data[:MAX_BODY_SIZE])


def parse_kml_chunk(frame: Dict[str, Any]) -> Optional[Dict[str, Any]]:
    """Decode MSG_KML_CHUNK frame."""
    if frame.get("type") != MSG_KML_CHUNK:
        return None
    return {
        "chunk_idx": int(frame["flags"]),
        "data": frame["body"],
    }
