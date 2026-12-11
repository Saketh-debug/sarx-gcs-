//! Shared MAVLink 2 TUNNEL protocol for remote Pi script launching & log streaming.
//!
//! Wire-compatible Rust port of `common/remote_cmd_codec.py`, used with
//! `pi_scripts/pi_cmd_bridge.py` over the DroneBridge ESP32 telemetry link.

use serde::Deserialize;
use serde_json::{Map, Value};
use std::collections::BTreeMap;

pub const TUNNEL_PAYLOAD_TYPE: u16 = 0x5243; // 'RC' (Remote Command)
pub const TUNNEL_MAX_PAYLOAD: usize = 128;
pub const HEADER_SIZE: usize = 4; // <BBH: msg_type(u8), seq(u8), flags(u16)
pub const MAX_BODY_SIZE: usize = TUNNEL_MAX_PAYLOAD - HEADER_SIZE; // 124 bytes

// Component IDs
pub const COMP_PI_BRIDGE: u8 = 192; // MAV_COMP_ID_ONBOARD_COMPUTER2
pub const COMP_AUTOPILOT: u8 = 1;

// Frame types
pub const MSG_CMD: u8 = 1;
pub const MSG_STATUS: u8 = 2;
pub const MSG_LOG: u8 = 3;
pub const MSG_ACK: u8 = 4;
pub const MSG_KML_META: u8 = 5;
pub const MSG_KML_CHUNK: u8 = 6;
pub const MSG_ARGS_META: u8 = 7;
pub const MSG_ARGS_CHUNK: u8 = 8;

// Target IDs
#[allow(dead_code)]
pub const TARGET_BRIDGE: u8 = 0;
pub const TARGET_SCOUT: u8 = 1;
#[allow(dead_code)]
pub const TARGET_MISSION: u8 = 2;

// Command IDs (Ground -> Pi)
pub const CMD_START_SCOUT: u8 = 1;
pub const CMD_STOP_SCOUT: u8 = 2;
pub const CMD_START_MISSION: u8 = 3;
pub const CMD_STOP_MISSION: u8 = 4;
pub const CMD_GET_STATUS: u8 = 5;
pub const CMD_KML_UPLOAD: u8 = 6;
pub const CMD_ARGS_UPLOAD: u8 = 7;

// Command flags
#[allow(dead_code)]
pub const FLAG_SCOUT_STANDBY: u16 = 0x01;
pub const FLAG_USE_STAGED_ARGS: u16 = 0x02;

pub fn cmd_name(cmd_id: u8) -> &'static str {
    match cmd_id {
        CMD_START_SCOUT => "START_SCOUT",
        CMD_STOP_SCOUT => "STOP_SCOUT",
        CMD_START_MISSION => "START_MISSION",
        CMD_STOP_MISSION => "STOP_MISSION",
        CMD_GET_STATUS => "GET_STATUS",
        CMD_KML_UPLOAD => "KML_UPLOAD",
        CMD_ARGS_UPLOAD => "ARGS_UPLOAD",
        _ => "UNKNOWN",
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TunnelFrame {
    pub msg_type: u8,
    pub seq: u8,
    pub flags: u16,
    pub body: Vec<u8>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AckPayload {
    pub cmd_id: u8,
    pub ok: bool,
    pub note: String,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ProcessStatus {
    pub scout_running: bool,
    pub scout_code: Option<i64>,
    pub mission_running: bool,
    pub mission_code: Option<i64>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LogEntry {
    pub target: u8,
    pub line: String,
}

fn truncate_utf8(s: &str, max_bytes: usize) -> &[u8] {
    let bytes = s.as_bytes();
    if bytes.len() <= max_bytes {
        return bytes;
    }
    let mut end = max_bytes;
    while end > 0 && !s.is_char_boundary(end) {
        end -= 1;
    }
    &bytes[..end]
}

/// Pack a TUNNEL payload (<= 128 bytes) with a 4-byte little-endian header.
pub fn pack_frame(msg_type: u8, seq: u8, flags: u16, body: &[u8]) -> Vec<u8> {
    let body_len = body.len().min(MAX_BODY_SIZE);
    let mut out = Vec::with_capacity(HEADER_SIZE + body_len);
    out.push(msg_type);
    out.push(seq);
    out.extend_from_slice(&flags.to_le_bytes());
    out.extend_from_slice(&body[..body_len]);
    out
}

/// Unpack a TUNNEL payload into a `TunnelFrame`, or `None` if malformed.
pub fn unpack_frame(payload: &[u8]) -> Option<TunnelFrame> {
    if payload.len() < HEADER_SIZE {
        return None;
    }
    let msg_type = payload[0];
    let seq = payload[1];
    let flags = u16::from_le_bytes([payload[2], payload[3]]);
    Some(TunnelFrame {
        msg_type,
        seq,
        flags,
        body: payload[HEADER_SIZE..].to_vec(),
    })
}

/// Encode a ground-to-Pi command frame with optional flags and UTF-8 argument.
pub fn make_cmd_ex(cmd_id: u8, seq: u8, flags: u16, arg_text: &str) -> Vec<u8> {
    let arg_bytes = truncate_utf8(arg_text, MAX_BODY_SIZE - 1);
    let mut body = Vec::with_capacity(1 + arg_bytes.len());
    body.push(cmd_id);
    body.extend_from_slice(arg_bytes);
    pack_frame(MSG_CMD, seq, flags, &body)
}

/// Encode MSG_KML_META header with chunk count, CRC32 of raw KML, and basename.
pub fn make_kml_meta(filename: &str, total_chunks: u16, crc32: u32, seq: u8) -> Vec<u8> {
    let name_bytes = truncate_utf8(filename, MAX_BODY_SIZE - 6);
    let mut body = Vec::with_capacity(6 + name_bytes.len());
    body.extend_from_slice(&total_chunks.to_le_bytes());
    body.extend_from_slice(&crc32.to_le_bytes());
    body.extend_from_slice(name_bytes);
    pack_frame(MSG_KML_META, seq, 0, &body)
}

/// Encode one compressed KML chunk; `chunk_idx` is stored in the 16-bit flags field.
pub fn make_kml_chunk(chunk_idx: u16, data: &[u8], seq: u8) -> Vec<u8> {
    pack_frame(MSG_KML_CHUNK, seq, chunk_idx, data)
}

/// Encode MSG_ARGS_META header for multi-frame JSON CLI arguments.
pub fn make_args_meta(target_cmd: u8, total_chunks: u16, crc32: u32, seq: u8) -> Vec<u8> {
    let mut body = Vec::with_capacity(7);
    body.push(target_cmd);
    body.extend_from_slice(&total_chunks.to_le_bytes());
    body.extend_from_slice(&crc32.to_le_bytes());
    pack_frame(MSG_ARGS_META, seq, 0, &body)
}

/// Encode one compressed JSON CLI args chunk; `chunk_idx` is stored in flags.
pub fn make_args_chunk(chunk_idx: u16, data: &[u8], seq: u8) -> Vec<u8> {
    pack_frame(MSG_ARGS_CHUNK, seq, chunk_idx, data)
}

/// Decode MSG_ACK body.
pub fn parse_ack(body: &[u8]) -> Option<AckPayload> {
    if body.len() < 2 {
        return None;
    }
    Some(AckPayload {
        cmd_id: body[0],
        ok: body[1] != 0,
        note: String::from_utf8_lossy(&body[2..]).into_owned(),
    })
}

#[derive(Deserialize)]
struct RawStatus {
    #[serde(default)]
    s: i64,
    #[serde(default = "default_neg_one")]
    sc: i64,
    #[serde(default)]
    m: i64,
    #[serde(default = "default_neg_one")]
    mc: i64,
}

fn default_neg_one() -> i64 {
    -1
}

/// Decode MSG_STATUS JSON body.
pub fn parse_status(body: &[u8]) -> Option<ProcessStatus> {
    let text = String::from_utf8_lossy(body);
    let raw: RawStatus = serde_json::from_str(&text).ok()?;
    Some(ProcessStatus {
        scout_running: raw.s != 0,
        scout_code: if raw.sc == -1 { None } else { Some(raw.sc) },
        mission_running: raw.m != 0,
        mission_code: if raw.mc == -1 { None } else { Some(raw.mc) },
    })
}

/// Decode MSG_LOG body.
pub fn parse_log(body: &[u8]) -> Option<LogEntry> {
    if body.is_empty() {
        return None;
    }
    Some(LogEntry {
        target: body[0],
        line: String::from_utf8_lossy(&body[1..]).into_owned(),
    })
}

// ---------------------------------------------------------------------------
// Shared CLI flag specifications (exact parity with common/remote_cmd_codec.py)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlagKind {
    Str,
    Int,
    Float,
    Bool,
}

#[derive(Debug, Clone, Copy)]
pub struct FlagSpec {
    pub flag: &'static str,
    pub kind: FlagKind,
    pub default_enabled: bool,
    pub default_value: &'static str,
    pub help: &'static str,
}

pub const SCOUT_FLAG_SPEC: &[FlagSpec] = &[
    FlagSpec { flag: "--model", kind: FlagKind::Str, default_enabled: true, default_value: "models/yolo26n_640_ncnn_model", help: "YOLO model path" },
    FlagSpec { flag: "--fps", kind: FlagKind::Float, default_enabled: true, default_value: "6", help: "Target detection FPS" },
    FlagSpec { flag: "--conf", kind: FlagKind::Float, default_enabled: false, default_value: "0.25", help: "Confidence threshold" },
    FlagSpec { flag: "--imgsz", kind: FlagKind::Int, default_enabled: false, default_value: "640", help: "Inference image size" },
    FlagSpec { flag: "--threads", kind: FlagKind::Int, default_enabled: false, default_value: "4", help: "CPU threads" },
    FlagSpec { flag: "--alt", kind: FlagKind::Float, default_enabled: false, default_value: "20.0", help: "Fallback altitude AGL (m)" },
    FlagSpec { flag: "--tilt", kind: FlagKind::Float, default_enabled: false, default_value: "-30.0", help: "Camera mount pitch (deg)" },
    FlagSpec { flag: "--hfov", kind: FlagKind::Float, default_enabled: false, default_value: "62.2", help: "Camera horizontal FOV (deg)" },
    FlagSpec { flag: "--dedup", kind: FlagKind::Float, default_enabled: false, default_value: "5.0", help: "Survivor dedup radius (m)" },
    FlagSpec { flag: "--min-det", kind: FlagKind::Int, default_enabled: false, default_value: "3", help: "Min detections to confirm" },
    FlagSpec { flag: "--source", kind: FlagKind::Str, default_enabled: false, default_value: "0", help: "Camera source index or video path" },
    FlagSpec { flag: "--out-video", kind: FlagKind::Str, default_enabled: false, default_value: "", help: "Output video filename" },
    FlagSpec { flag: "--standby", kind: FlagKind::Bool, default_enabled: false, default_value: "1", help: "Start in standby (wait for mission)" },
    FlagSpec { flag: "--no-record", kind: FlagKind::Bool, default_enabled: false, default_value: "1", help: "Disable video recording" },
];

pub const MISSION_FLAG_SPEC: &[FlagSpec] = &[
    FlagSpec { flag: "--kml", kind: FlagKind::Str, default_enabled: true, default_value: "cricket_ground.kml", help: "KML waypoint filename" },
    FlagSpec { flag: "--alt", kind: FlagKind::Float, default_enabled: true, default_value: "10", help: "Takeoff/cruise altitude (m)" },
    FlagSpec { flag: "--delay", kind: FlagKind::Int, default_enabled: true, default_value: "10", help: "Countdown timer before launch (s)" },
    FlagSpec { flag: "--dry-run", kind: FlagKind::Bool, default_enabled: false, default_value: "1", help: "Dry-run: parse KML & check links only" },
    FlagSpec { flag: "--launch", kind: FlagKind::Str, default_enabled: false, default_value: "", help: "Optional launch coord 'lat,lon'" },
    FlagSpec { flag: "--land", kind: FlagKind::Str, default_enabled: false, default_value: "", help: "Optional land coord 'lat,lon'" },
    FlagSpec { flag: "--use-kml-alt", kind: FlagKind::Bool, default_enabled: false, default_value: "1", help: "Use positive KML altitudes" },
    FlagSpec { flag: "--accept-radius", kind: FlagKind::Float, default_enabled: false, default_value: "2.5", help: "Waypoint acceptance radius (m)" },
    FlagSpec { flag: "--dwell", kind: FlagKind::Float, default_enabled: false, default_value: "2.0", help: "Waypoint dwell time (s)" },
    FlagSpec { flag: "--yaw-rate", kind: FlagKind::Float, default_enabled: false, default_value: "45.0", help: "360-deg yaw rate (deg/s)" },
    FlagSpec { flag: "--min-sats", kind: FlagKind::Int, default_enabled: false, default_value: "8", help: "Min GPS satellites for prearm" },
    FlagSpec { flag: "--max-hdop", kind: FlagKind::Float, default_enabled: false, default_value: "2.0", help: "Max GPS HDOP for prearm" },
    FlagSpec { flag: "--max-wp-dist", kind: FlagKind::Float, default_enabled: false, default_value: "2000.0", help: "Max waypoint distance (m)" },
    FlagSpec { flag: "--max-alt", kind: FlagKind::Float, default_enabled: false, default_value: "120.0", help: "Max allowed altitude (m)" },
];

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FlagValue {
    Bool(bool),
    Text(String),
}

pub type FlagMap = BTreeMap<String, FlagValue>;

/// Build initial default flags from a `FlagSpec` slice.
pub fn default_flags(spec: &[FlagSpec]) -> FlagMap {
    let mut map = BTreeMap::new();
    for item in spec {
        if item.default_enabled && !item.default_value.is_empty() {
            let val = match item.kind {
                FlagKind::Bool => FlagValue::Bool(true),
                _ => FlagValue::Text(item.default_value.to_string()),
            };
            map.insert(item.flag.to_string(), val);
        }
    }
    map
}

/// Convert a `FlagMap` into compact JSON string matching Python `json.dumps(..., separators=(",", ":"))`.
pub fn flags_to_json(flags: &FlagMap) -> String {
    let mut obj = Map::new();
    for (k, v) in flags {
        match v {
            FlagValue::Bool(b) => {
                obj.insert(k.clone(), Value::Bool(*b));
            }
            FlagValue::Text(s) => {
                obj.insert(k.clone(), Value::String(s.clone()));
            }
        }
    }
    serde_json::to_string(&Value::Object(obj)).unwrap_or_else(|_| "{}".to_string())
}

/// Validate and build CLI argument list from a spec and active flags, omitting unset flags.
pub fn build_flag_args(spec: &[FlagSpec], values: &FlagMap) -> Result<Vec<String>, String> {
    let mut out = Vec::new();
    for item in spec {
        let Some(raw) = values.get(item.flag) else {
            continue;
        };
        match item.kind {
            FlagKind::Bool => {
                let enabled = match raw {
                    FlagValue::Bool(b) => *b,
                    FlagValue::Text(s) => {
                        let lower = s.trim().to_ascii_lowercase();
                        !matches!(lower.as_str(), "" | "0" | "false" | "no")
                    }
                };
                if enabled {
                    out.push(item.flag.to_string());
                }
            }
            FlagKind::Str => {
                let text = match raw {
                    FlagValue::Text(s) => s.trim(),
                    FlagValue::Bool(b) => if *b { "true" } else { "false" },
                };
                if !text.is_empty() {
                    out.push(item.flag.to_string());
                    out.push(text.to_string());
                }
            }
            FlagKind::Int => {
                let text = match raw {
                    FlagValue::Text(s) => s.trim(),
                    FlagValue::Bool(_) => return Err(format!("Invalid int for {}", item.flag)),
                };
                if text.is_empty() {
                    continue;
                }
                let parsed: i64 = text
                    .parse()
                    .map_err(|_| format!("invalid literal for int() on {}: {:?}", item.flag, text))?;
                out.push(item.flag.to_string());
                out.push(parsed.to_string());
            }
            FlagKind::Float => {
                let text = match raw {
                    FlagValue::Text(s) => s.trim(),
                    FlagValue::Bool(_) => return Err(format!("Invalid float for {}", item.flag)),
                };
                if text.is_empty() {
                    continue;
                }
                let parsed: f64 = text
                    .parse()
                    .map_err(|_| format!("could not convert string to float on {}: {:?}", item.flag, text))?;
                if !parsed.is_finite() {
                    return Err(format!("non-finite float on {}: {:?}", item.flag, text));
                }
                let formatted = if parsed.fract() == 0.0 {
                    format!("{:.1}", parsed)
                } else {
                    parsed.to_string()
                };
                out.push(item.flag.to_string());
                out.push(formatted);
            }
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pack_unpack_roundtrip() {
        let frame = make_cmd_ex(CMD_START_MISSION, 42, FLAG_USE_STAGED_ARGS, "{\"--kml\":\"a.kml\"}");
        let unpacked = unpack_frame(&frame).expect("valid frame");
        assert_eq!(unpacked.msg_type, MSG_CMD);
        assert_eq!(unpacked.seq, 42);
        assert_eq!(unpacked.flags, FLAG_USE_STAGED_ARGS);
        assert_eq!(unpacked.body[0], CMD_START_MISSION);
        assert_eq!(std::str::from_utf8(&unpacked.body[1..]).unwrap(), "{\"--kml\":\"a.kml\"}");
    }

    #[test]
    fn kml_meta_and_chunk_encoding() {
        let meta = make_kml_meta("cricket_ground.kml", 5, 0x1234_ABCD, 7);
        let u = unpack_frame(&meta).unwrap();
        assert_eq!(u.msg_type, MSG_KML_META);
        assert_eq!(u.seq, 7);
        assert_eq!(u16::from_le_bytes([u.body[0], u.body[1]]), 5);
        assert_eq!(u32::from_le_bytes([u.body[2], u.body[3], u.body[4], u.body[5]]), 0x1234_ABCD);
        assert_eq!(&u.body[6..], b"cricket_ground.kml");

        let chunk = make_kml_chunk(3, b"abc", 8);
        let uc = unpack_frame(&chunk).unwrap();
        assert_eq!(uc.msg_type, MSG_KML_CHUNK);
        assert_eq!(uc.flags, 3);
        assert_eq!(uc.body, b"abc");
    }

    #[test]
    fn parse_status_ack_log() {
        let st = parse_status(br#"{"s":1,"sc":-1,"m":0,"mc":2}"#).unwrap();
        assert!(st.scout_running);
        assert_eq!(st.scout_code, None);
        assert!(!st.mission_running);
        assert_eq!(st.mission_code, Some(2));

        let ack = parse_ack(&[CMD_START_SCOUT, 1, b'O', b'K']).unwrap();
        assert_eq!(ack.cmd_id, CMD_START_SCOUT);
        assert!(ack.ok);
        assert_eq!(ack.note, "OK");

        let log = parse_log(&[TARGET_MISSION, b'h', b'i']).unwrap();
        assert_eq!(log.target, TARGET_MISSION);
        assert_eq!(log.line, "hi");
    }

    #[test]
    fn build_flag_args_matches_python() {
        let mut flags = default_flags(SCOUT_FLAG_SPEC);
        flags.insert("--standby".into(), FlagValue::Bool(true));
        let args = build_flag_args(SCOUT_FLAG_SPEC, &flags).unwrap();
        assert_eq!(
            args,
            vec!["--model", "models/yolo26n_640_ncnn_model", "--fps", "6.0", "--standby"]
        );

        flags.insert("--fps".into(), FlagValue::Text("not_a_num".into()));
        assert!(build_flag_args(SCOUT_FLAG_SPEC, &flags).is_err());
    }
}

