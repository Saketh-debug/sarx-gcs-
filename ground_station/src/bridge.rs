//! High-efficiency Serial <-> UDP MAVLink 2 bridge & TUNNEL command client.
//!
//! Opens the Ground ESP32 (DroneBridge) serial port once, forwards raw MAVLink
//! bytes to Mission Planner on `127.0.0.1:<mp_udp_port>` with zero parsing
//! latency, and parses MAVLink telemetry + TUNNEL frames on a dedicated thread.

use crate::codec::{
    self, AckPayload, FlagMap, LogEntry, ProcessStatus, COMP_AUTOPILOT, COMP_PI_BRIDGE,
    FLAG_USE_STAGED_ARGS, MAX_BODY_SIZE, MSG_ACK, MSG_LOG, MSG_STATUS, TUNNEL_MAX_PAYLOAD,
    TUNNEL_PAYLOAD_TYPE,
};
use chrono::Local;
use crc32fast::Hasher as Crc32Hasher;
use crossbeam_channel::{bounded, Receiver, Sender, TrySendError};
use flate2::{write::ZlibEncoder, Compression};
use mavlink::ardupilotmega::{MavMessage, TUNNEL_DATA};
use mavlink::peek_reader::PeekReader;
use mavlink::utils::remove_trailing_zeroes;
use mavlink::{
    read_any_raw_message, MAVLinkMessageRaw, MAVLinkV2MessageRaw, MavHeader, MavlinkVersion,
    Message, MessageData,
};
use serialport::SerialPort;
use std::collections::{HashMap, VecDeque};
use std::io::{self, Read, Write};
use std::net::{SocketAddr, UdpSocket};
use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread;
use std::time::{Duration, Instant};

#[derive(Debug, Clone, Default)]
pub struct TelemetrySnapshot {
    pub alt: Option<f64>,
    pub groundspeed: Option<f64>,
    pub dist_wp: Option<f64>,
    pub yaw: Option<f64>,
    pub vspeed: Option<f64>,
    pub dist_mav: Option<f64>,
    pub armed: Option<bool>,
    pub custom_mode: Option<u32>,
}

#[derive(Debug, Clone)]
pub enum BridgeEvent {
    PiHeartbeat(Instant),
    FcHeartbeat(Instant),
    Telemetry(TelemetrySnapshot),
    StatusText(String),
    ProcessStatus(ProcessStatus),
    Log(LogEntry),
    Ack(AckPayload),
    Stats {
        ser_rx: u64,
        ser_tx: u64,
        udp_rx: u64,
        udp_tx: u64,
    },
    KmlDone {
        ok: bool,
        note: String,
        filename: String,
    },
    Info(String),
    Error(String),
}

pub type EventCallback = Arc<dyn Fn(BridgeEvent) + Send + Sync>;

/// List available serial port device names on the host OS.
pub fn list_serial_ports() -> Vec<String> {
    match serialport::available_ports() {
        Ok(ports) => ports.into_iter().map(|p| p.port_name).collect(),
        Err(_) => Vec::new(),
    }
}

/// Great-circle distance in meters between two lat/lon points.
pub fn haversine_m(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    let r = 6_371_000.0_f64;
    let p1 = lat1.to_radians();
    let p2 = lat2.to_radians();
    let dp = (lat2 - lat1).to_radians();
    let dl = (lon2 - lon1).to_radians();
    let a = (dp / 2.0).sin().powi(2) + p1.cos() * p2.cos() * (dl / 2.0).sin().powi(2);
    2.0 * r * a.sqrt().min(1.0).asin()
}

/// Streaming `Read` adapter over a bounded chunk channel so MAVLink frames
/// split across multiple serial `read()` calls parse seamlessly.
struct ChannelByteReader {
    rx: Receiver<Vec<u8>>,
    running: Arc<AtomicBool>,
    buf: VecDeque<u8>,
}

impl ChannelByteReader {
    fn new(rx: Receiver<Vec<u8>>, running: Arc<AtomicBool>) -> Self {
        Self {
            rx,
            running,
            buf: VecDeque::with_capacity(8192),
        }
    }
}

impl Read for ChannelByteReader {
    fn read(&mut self, out: &mut [u8]) -> io::Result<usize> {
        while self.buf.is_empty() {
            if !self.running.load(Ordering::Relaxed) {
                return Err(io::Error::new(io::ErrorKind::UnexpectedEof, "bridge stopped"));
            }
            match self.rx.recv_timeout(Duration::from_millis(200)) {
                Ok(chunk) => {
                    self.buf.extend(chunk);
                }
                Err(crossbeam_channel::RecvTimeoutError::Timeout) => continue,
                Err(crossbeam_channel::RecvTimeoutError::Disconnected) => {
                    return Err(io::Error::new(io::ErrorKind::UnexpectedEof, "channel closed"));
                }
            }
        }
        let n = out.len().min(self.buf.len());
        for slot in out.iter_mut().take(n) {
            *slot = self.buf.pop_front().unwrap();
        }
        Ok(n)
    }
}

/// Raw MAVLink 2 TUNNEL encoder that accepts arbitrary `u16` `payload_type`
/// (such as `0x5243` `'RC'`), bypassing ArduPilot XML enum restrictions.
struct RawTunnelPacket {
    payload_type: u16,
    target_system: u8,
    target_component: u8,
    payload_length: u8,
    payload: [u8; TUNNEL_MAX_PAYLOAD],
}

impl MessageData for RawTunnelPacket {
    type Message = MavMessage;
    const ID: u32 = TUNNEL_DATA::ID;
    const NAME: &'static str = TUNNEL_DATA::NAME;
    const EXTRA_CRC: u8 = TUNNEL_DATA::EXTRA_CRC;
    const ENCODED_LEN: usize = TUNNEL_DATA::ENCODED_LEN;

    fn ser(&self, version: MavlinkVersion, bytes: &mut [u8]) -> usize {
        bytes[0..2].copy_from_slice(&self.payload_type.to_le_bytes());
        bytes[2] = self.target_system;
        bytes[3] = self.target_component;
        bytes[4] = self.payload_length;
        bytes[5..5 + TUNNEL_MAX_PAYLOAD].copy_from_slice(&self.payload);
        if matches!(version, MavlinkVersion::V2) {
            remove_trailing_zeroes(&bytes[..Self::ENCODED_LEN])
        } else {
            Self::ENCODED_LEN
        }
    }

    fn deser(_version: MavlinkVersion, _payload: &[u8]) -> Result<Self, mavlink::error::ParserError> {
        unreachable!("use decode_raw_tunnel for deserializing raw TUNNEL frames")
    }
}

fn decode_raw_tunnel(payload: &[u8]) -> Option<(u16, u8, &[u8])> {
    if payload.len() < 5 {
        return None;
    }
    let payload_type = u16::from_le_bytes([payload[0], payload[1]]);
    let payload_len = (payload[4] as usize).min(TUNNEL_MAX_PAYLOAD);
    let available = payload.len().saturating_sub(5);
    let actual_len = payload_len.min(available);
    Some((payload_type, payload_len as u8, &payload[5..5 + actual_len]))
}

type AckWaiter = Arc<(Mutex<Option<AckPayload>>, Condvar)>;

struct BridgeInner {
    running: Arc<AtomicBool>,
    ser_tx: Mutex<Box<dyn SerialPort>>,
    on_event: EventCallback,
    tunnel_seq: Mutex<u8>,
    mav_tx_seq: Mutex<u8>,
    pending_acks: Mutex<HashMap<u8, AckWaiter>>,
    ser_rx_bytes: AtomicU64,
    ser_tx_bytes: AtomicU64,
    udp_rx_bytes: AtomicU64,
    udp_tx_bytes: AtomicU64,
}

impl BridgeInner {
    fn emit(&self, ev: BridgeEvent) {
        (self.on_event)(ev);
    }

    fn write_serial(&self, data: &[u8]) {
        if !self.running.load(Ordering::Relaxed) {
            return;
        }
        let mut guard = match self.ser_tx.lock() {
            Ok(g) => g,
            Err(_) => return,
        };
        match guard.write_all(data) {
            Ok(()) => {
                self.ser_tx_bytes.fetch_add(data.len() as u64, Ordering::Relaxed);
            }
            Err(exc) => {
                self.emit(BridgeEvent::Error(format!("Serial write error: {exc}")));
            }
        }
    }

    fn next_tunnel_seq(&self) -> u8 {
        let mut seq = self.tunnel_seq.lock().unwrap();
        *seq = seq.wrapping_add(1);
        *seq
    }

    fn next_mav_seq(&self) -> u8 {
        let mut seq = self.mav_tx_seq.lock().unwrap();
        *seq = seq.wrapping_add(1);
        *seq
    }

    fn pack_tunnel(&self, payload: &[u8]) -> Result<Vec<u8>, String> {
        let len = payload.len().min(TUNNEL_MAX_PAYLOAD);
        let mut padded = [0u8; TUNNEL_MAX_PAYLOAD];
        padded[..len].copy_from_slice(&payload[..len]);

        let pkt = RawTunnelPacket {
            payload_type: TUNNEL_PAYLOAD_TYPE,
            target_system: 1,
            target_component: COMP_PI_BRIDGE,
            payload_length: len as u8,
            payload: padded,
        };
        let header = MavHeader {
            system_id: 255,
            component_id: 190,
            sequence: self.next_mav_seq(),
        };
        let mut raw = MAVLinkV2MessageRaw::new();
        raw.serialize_message_data(header, &pkt);
        Ok(raw.raw_bytes().to_vec())
    }

    fn send_tunnel_and_wait(
        &self,
        payload: &[u8],
        seq: u8,
        label: &str,
        retries: usize,
        timeout: Duration,
    ) -> (bool, String) {
        let pkt = match self.pack_tunnel(payload) {
            Ok(p) => p,
            Err(e) => return (false, e),
        };
        let waiter: AckWaiter = Arc::new((Mutex::new(None), Condvar::new()));
        self.pending_acks.lock().unwrap().insert(seq, waiter.clone());

        let result = (|| {
            for attempt in 0..retries {
                if !self.running.load(Ordering::Relaxed) {
                    return (false, "Disconnected".to_string());
                }
                self.write_serial(&pkt);

                let (lock, cvar) = &*waiter;
                let mut guard = lock.lock().unwrap();
                let deadline = Instant::now() + timeout;
                while guard.is_none() {
                    let now = Instant::now();
                    if now >= deadline {
                        break;
                    }
                    let (g, wait_res) = cvar.wait_timeout(guard, deadline - now).unwrap();
                    guard = g;
                    if wait_res.timed_out() {
                        break;
                    }
                }
                if let Some(ack) = guard.take() {
                    return (ack.ok, ack.note);
                }
                if attempt + 1 < retries {
                    self.emit(BridgeEvent::Info(format!(
                        "Retrying {label} ({}/{retries})...",
                        attempt + 2
                    )));
                }
            }
            (false, format!("No ACK from Pi Bridge for {label}"))
        })();

        self.pending_acks.lock().unwrap().remove(&seq);
        result
    }
}

struct ParserState {
    home_lat: Option<f64>,
    home_lon: Option<f64>,
    cur_lat: Option<f64>,
    cur_lon: Option<f64>,
    tlm: TelemetrySnapshot,
}

impl ParserState {
    fn new() -> Self {
        Self {
            home_lat: None,
            home_lon: None,
            cur_lat: None,
            cur_lon: None,
            tlm: TelemetrySnapshot::default(),
        }
    }

    fn handle_raw_tunnel(&self, inner: &BridgeInner, raw_payload: &[u8]) {
        let Some((payload_type, declared_len, body_slice)) = decode_raw_tunnel(raw_payload) else {
            return;
        };
        if payload_type != TUNNEL_PAYLOAD_TYPE {
            return;
        }
        // Zero-pad if MAVLink 2 trimmed trailing zeros within declared_len
        let mut buf = [0u8; TUNNEL_MAX_PAYLOAD];
        let copy_len = body_slice.len().min(declared_len as usize);
        buf[..copy_len].copy_from_slice(&body_slice[..copy_len]);
        let Some(frame) = codec::unpack_frame(&buf[..declared_len as usize]) else {
            return;
        };
        match frame.msg_type {
            MSG_STATUS => {
                if let Some(status) = codec::parse_status(&frame.body) {
                    inner.emit(BridgeEvent::ProcessStatus(status));
                }
            }
            MSG_LOG => {
                if let Some(log_entry) = codec::parse_log(&frame.body) {
                    inner.emit(BridgeEvent::Log(log_entry));
                }
            }
            MSG_ACK => {
                if let Some(ack) = codec::parse_ack(&frame.body) {
                    let maybe_waiter = inner.pending_acks.lock().unwrap().get(&frame.seq).cloned();
                    if let Some(waiter) = maybe_waiter {
                        let (lock, cvar) = &*waiter;
                        *lock.lock().unwrap() = Some(ack.clone());
                        cvar.notify_all();
                    }
                    inner.emit(BridgeEvent::Ack(ack));
                }
            }
            _ => {}
        }
    }

    fn handle_msg(&mut self, inner: &BridgeInner, header: MavHeader, msg: MavMessage) {
        match msg {
            MavMessage::HEARTBEAT(hb) => {
                if header.component_id == COMP_PI_BRIDGE {
                    inner.emit(BridgeEvent::PiHeartbeat(Instant::now()));
                } else if header.component_id == COMP_AUTOPILOT {
                    inner.emit(BridgeEvent::FcHeartbeat(Instant::now()));
                    let armed = (hb.base_mode.bits() & 128) != 0;
                    self.tlm.armed = Some(armed);
                    self.tlm.custom_mode = Some(hb.custom_mode);
                    inner.emit(BridgeEvent::Telemetry(self.tlm.clone()));
                }
            }
            MavMessage::GLOBAL_POSITION_INT(gpi) => {
                self.tlm.alt = Some(gpi.relative_alt as f64 / 1000.0);
                let lat = gpi.lat as f64 / 1e7;
                let lon = gpi.lon as f64 / 1e7;
                self.cur_lat = Some(lat);
                self.cur_lon = Some(lon);
                if let (Some(hlat), Some(hlon)) = (self.home_lat, self.home_lon) {
                    self.tlm.dist_mav = Some(haversine_m(hlat, hlon, lat, lon));
                }
                inner.emit(BridgeEvent::Telemetry(self.tlm.clone()));
            }
            MavMessage::HOME_POSITION(hp) => {
                let hlat = hp.latitude as f64 / 1e7;
                let hlon = hp.longitude as f64 / 1e7;
                self.home_lat = Some(hlat);
                self.home_lon = Some(hlon);
                if let (Some(clat), Some(clon)) = (self.cur_lat, self.cur_lon) {
                    self.tlm.dist_mav = Some(haversine_m(hlat, hlon, clat, clon));
                    inner.emit(BridgeEvent::Telemetry(self.tlm.clone()));
                }
            }
            MavMessage::VFR_HUD(hud) => {
                self.tlm.groundspeed = Some(hud.groundspeed as f64);
                self.tlm.vspeed = Some(hud.climb as f64);
                if self.tlm.alt.is_none() {
                    self.tlm.alt = Some(hud.alt as f64);
                }
                if self.tlm.yaw.is_none() {
                    self.tlm.yaw = Some((hud.heading as f64).rem_euclid(360.0));
                }
                inner.emit(BridgeEvent::Telemetry(self.tlm.clone()));
            }
            MavMessage::ATTITUDE(att) => {
                self.tlm.yaw = Some((att.yaw as f64).to_degrees().rem_euclid(360.0));
                inner.emit(BridgeEvent::Telemetry(self.tlm.clone()));
            }
            MavMessage::NAV_CONTROLLER_OUTPUT(nav) => {
                self.tlm.dist_wp = Some(nav.wp_dist as f64);
                inner.emit(BridgeEvent::Telemetry(self.tlm.clone()));
            }
            MavMessage::STATUSTEXT(st) => {
                let raw = String::from_utf8_lossy(&st.text);
                let clean = raw.trim_end_matches('\0').trim();
                if !clean.is_empty() {
                    let ts_str = Local::now().format("%d-%m-%Y %H:%M:%S");
                    inner.emit(BridgeEvent::StatusText(format!("{ts_str} : {clean}")));
                }
            }
            _ => {}
        }
    }
}

pub struct SerialMavlinkBridge {
    inner: Arc<BridgeInner>,
    _udp_guard: Option<UdpSocket>,
}

impl SerialMavlinkBridge {
    pub fn start(
        port: &str,
        baud: u32,
        mp_udp_port: u16,
        on_event: EventCallback,
    ) -> Result<Self, String> {
        let ser_tx = serialport::new(port, baud)
            .timeout(Duration::from_millis(10))
            .open()
            .map_err(|e| format!("Failed to open {port}: {e}"))?;

        let mut ser_rx = ser_tx
            .try_clone()
            .map_err(|e| format!("Failed to clone serial port {port}: {e}"))?;

        let udp_tx = UdpSocket::bind("127.0.0.1:0")
            .map_err(|e| format!("Failed to bind UDP socket: {e}"))?;
        udp_tx
            .set_read_timeout(Some(Duration::from_millis(200)))
            .map_err(|e| format!("Failed to configure UDP socket: {e}"))?;
        let udp_rx = udp_tx
            .try_clone()
            .map_err(|e| format!("Failed to clone UDP socket: {e}"))?;

        let running = Arc::new(AtomicBool::new(true));
        let inner = Arc::new(BridgeInner {
            running: running.clone(),
            ser_tx: Mutex::new(ser_tx),
            on_event,
            tunnel_seq: Mutex::new(0),
            mav_tx_seq: Mutex::new(0),
            pending_acks: Mutex::new(HashMap::new()),
            ser_rx_bytes: AtomicU64::new(0),
            ser_tx_bytes: AtomicU64::new(0),
            udp_rx_bytes: AtomicU64::new(0),
            udp_tx_bytes: AtomicU64::new(0),
        });

        let (parse_tx, parse_rx): (Sender<Vec<u8>>, Receiver<Vec<u8>>) = bounded(512);

        // Thread 1: Serial RX -> immediate Mission Planner UDP forward + bounded parse queue
        {
            let inner = inner.clone();
            let parse_rx_drop = parse_rx.clone();
            let mp_addr: SocketAddr = format!("127.0.0.1:{mp_udp_port}").parse().unwrap();
            let udp_for_rx = udp_tx.try_clone().ok();
            thread::Builder::new()
                .name("serial-rx".into())
                .spawn(move || {
                    let mut buf = [0u8; 4096];
                    while inner.running.load(Ordering::Relaxed) {
                        match ser_rx.read(&mut buf) {
                            Ok(0) => continue,
                            Ok(n) => {
                                inner.ser_rx_bytes.fetch_add(n as u64, Ordering::Relaxed);
                                let chunk = &buf[..n];
                                if mp_udp_port > 0 {
                                    if let Some(ref sock) = udp_for_rx {
                                        if let Ok(sent) = sock.send_to(chunk, mp_addr) {
                                            inner.udp_tx_bytes.fetch_add(sent as u64, Ordering::Relaxed);
                                        }
                                    }
                                }
                                let owned = chunk.to_vec();
                                match parse_tx.try_send(owned) {
                                    Ok(()) => {}
                                    Err(TrySendError::Full(owned)) => {
                                        let _ = parse_rx_drop.try_recv();
                                        let _ = parse_tx.try_send(owned);
                                    }
                                    Err(TrySendError::Disconnected(_)) => break,
                                }
                            }
                            Err(ref e) if e.kind() == io::ErrorKind::TimedOut => continue,
                            Err(e) => {
                                if inner.running.load(Ordering::Relaxed) {
                                    inner.emit(BridgeEvent::Error(format!("Serial read error: {e}")));
                                }
                                break;
                            }
                        }
                    }
                })
                .map_err(|e| format!("Spawn serial-rx error: {e}"))?;
        }

        // Thread 2: MAVLink 1/2 stream parser
        {
            let inner = inner.clone();
            thread::Builder::new()
                .name("mav-parse".into())
                .spawn(move || {
                    let reader = ChannelByteReader::new(parse_rx, inner.running.clone());
                    let mut peek = PeekReader::new(reader);
                    let mut state = ParserState::new();
                    while inner.running.load(Ordering::Relaxed) {
                        match read_any_raw_message::<MavMessage, _>(&mut peek) {
                            Ok(raw_msg) => {
                                let (version, header, msg_id, payload) = match &raw_msg {
                                    MAVLinkMessageRaw::V1(m) => (
                                        MavlinkVersion::V1,
                                        MavHeader {
                                            sequence: m.sequence(),
                                            system_id: m.system_id(),
                                            component_id: m.component_id(),
                                        },
                                        u32::from(m.message_id()),
                                        m.payload(),
                                    ),
                                    MAVLinkMessageRaw::V2(m) => (
                                        MavlinkVersion::V2,
                                        MavHeader {
                                            sequence: m.sequence(),
                                            system_id: m.system_id(),
                                            component_id: m.component_id(),
                                        },
                                        m.message_id(),
                                        m.payload(),
                                    ),
                                };

                                if msg_id == TUNNEL_DATA::ID {
                                    state.handle_raw_tunnel(&inner, payload);
                                } else if let Ok(msg) = MavMessage::parse(version, msg_id, payload) {
                                    state.handle_msg(&inner, header, msg);
                                }
                            }
                            Err(mavlink::error::MessageReadError::Io(e))
                                if e.kind() == io::ErrorKind::UnexpectedEof =>
                            {
                                break;
                            }
                            Err(_) => {
                                continue;
                            }
                        }
                    }
                })
                .map_err(|e| format!("Spawn mav-parse error: {e}"))?;
        }

        // Thread 3: Mission Planner UDP RX -> Serial TX
        {
            let inner = inner.clone();
            thread::Builder::new()
                .name("udp-rx".into())
                .spawn(move || {
                    let mut buf = [0u8; 4096];
                    while inner.running.load(Ordering::Relaxed) {
                        match udp_rx.recv_from(&mut buf) {
                            Ok((n, _)) if n > 0 => {
                                inner.udp_rx_bytes.fetch_add(n as u64, Ordering::Relaxed);
                                inner.write_serial(&buf[..n]);
                            }
                            Ok(_) => continue,
                            Err(ref e)
                                if e.kind() == io::ErrorKind::TimedOut
                                    || e.kind() == io::ErrorKind::WouldBlock =>
                            {
                                continue;
                            }
                            Err(_) => break,
                        }
                    }
                })
                .map_err(|e| format!("Spawn udp-rx error: {e}"))?;
        }

        // Thread 4: Periodic I/O byte statistics
        {
            let inner = inner.clone();
            thread::Builder::new()
                .name("bridge-stats".into())
                .spawn(move || {
                    while inner.running.load(Ordering::Relaxed) {
                        inner.emit(BridgeEvent::Stats {
                            ser_rx: inner.ser_rx_bytes.load(Ordering::Relaxed),
                            ser_tx: inner.ser_tx_bytes.load(Ordering::Relaxed),
                            udp_rx: inner.udp_rx_bytes.load(Ordering::Relaxed),
                            udp_tx: inner.udp_tx_bytes.load(Ordering::Relaxed),
                        });
                        thread::sleep(Duration::from_millis(500));
                    }
                })
                .map_err(|e| format!("Spawn bridge-stats error: {e}"))?;
        }

        Ok(Self {
            inner,
            _udp_guard: Some(udp_tx),
        })
    }

    pub fn stop(&self) {
        self.inner.running.store(false, Ordering::Relaxed);
        // Wake any waiting ACK callers immediately
        let waiters: Vec<AckWaiter> = self
            .inner
            .pending_acks
            .lock()
            .unwrap()
            .values()
            .cloned()
            .collect();
        for w in waiters {
            w.1.notify_all();
        }
    }

    /// Send a TUNNEL command (with optional JSON CLI args) asynchronously.
    pub fn send_command(&self, cmd_id: u8, args: Option<FlagMap>, flags: u16) {
        let inner = self.inner.clone();
        thread::spawn(move || {
            let label = codec::cmd_name(cmd_id);
            let Some(args_map) = args else {
                let seq = inner.next_tunnel_seq();
                let payload = codec::make_cmd_ex(cmd_id, seq, flags, "");
                let (ok, note) =
                    inner.send_tunnel_and_wait(&payload, seq, label, 3, Duration::from_millis(700));
                if !ok {
                    inner.emit(BridgeEvent::Error(note));
                }
                return;
            };

            let json_str = codec::flags_to_json(&args_map);
            let json_bytes = json_str.as_bytes();
            if json_bytes.len() <= MAX_BODY_SIZE - 1 {
                let seq = inner.next_tunnel_seq();
                let payload = codec::make_cmd_ex(cmd_id, seq, flags, &json_str);
                let (ok, note) =
                    inner.send_tunnel_and_wait(&payload, seq, label, 3, Duration::from_millis(700));
                if !ok {
                    inner.emit(BridgeEvent::Error(note));
                }
                return;
            }

            // Multi-frame compressed args transfer when >123 bytes
            let mut hasher = Crc32Hasher::new();
            hasher.update(json_bytes);
            let crc = hasher.finalize();

            let mut enc = ZlibEncoder::new(Vec::new(), Compression::best());
            if enc.write_all(json_bytes).is_err() {
                inner.emit(BridgeEvent::Error("Failed to compress args".into()));
                return;
            }
            let compressed = match enc.finish() {
                Ok(c) => c,
                Err(e) => {
                    inner.emit(BridgeEvent::Error(format!("Args zlib finish failed: {e}")));
                    return;
                }
            };
            let chunks: Vec<&[u8]> = compressed.chunks(MAX_BODY_SIZE).collect();
            let meta_seq = inner.next_tunnel_seq();
            let meta_payload = codec::make_args_meta(cmd_id, chunks.len() as u16, crc, meta_seq);
            let (ok, note) = inner.send_tunnel_and_wait(
                &meta_payload,
                meta_seq,
                &format!("{label} ARGS_META"),
                3,
                Duration::from_millis(700),
            );
            if !ok {
                inner.emit(BridgeEvent::Error(note));
                return;
            }

            for (idx, chunk) in chunks.iter().enumerate() {
                let c_seq = inner.next_tunnel_seq();
                let c_payload = codec::make_args_chunk(idx as u16, chunk, c_seq);
                let (ok, note) = inner.send_tunnel_and_wait(
                    &c_payload,
                    c_seq,
                    &format!("{label} ARGS {}/{}", idx + 1, chunks.len()),
                    3,
                    Duration::from_millis(700),
                );
                if !ok {
                    inner.emit(BridgeEvent::Error(note));
                    return;
                }
            }

            let seq = inner.next_tunnel_seq();
            let final_payload =
                codec::make_cmd_ex(cmd_id, seq, flags | FLAG_USE_STAGED_ARGS, "");
            let (ok, note) = inner.send_tunnel_and_wait(
                &final_payload,
                seq,
                label,
                3,
                Duration::from_millis(700),
            );
            if !ok {
                inner.emit(BridgeEvent::Error(note));
            }
        });
    }

    /// Compress and upload a `.kml` file to `/home/sarx/Desktop/sgc/pi_scripts` on the Pi.
    pub fn upload_kml(&self, file_path: &Path) {
        let inner = self.inner.clone();
        let path_owned = file_path.to_path_buf();
        thread::spawn(move || {
            let filename = path_owned
                .file_name()
                .map(|n| n.to_string_lossy().into_owned())
                .unwrap_or_else(|| "mission.kml".to_string());

            let raw = match std::fs::read(&path_owned) {
                Ok(b) => b,
                Err(exc) => {
                    inner.emit(BridgeEvent::KmlDone {
                        ok: false,
                        note: format!("Read failed: {exc}"),
                        filename,
                    });
                    return;
                }
            };

            let mut hasher = Crc32Hasher::new();
            hasher.update(&raw);
            let crc = hasher.finalize();

            let mut enc = ZlibEncoder::new(Vec::new(), Compression::best());
            if let Err(e) = enc.write_all(&raw) {
                inner.emit(BridgeEvent::KmlDone {
                    ok: false,
                    note: format!("Zlib write failed: {e}"),
                    filename,
                });
                return;
            }
            let compressed = match enc.finish() {
                Ok(c) => c,
                Err(e) => {
                    inner.emit(BridgeEvent::KmlDone {
                        ok: false,
                        note: format!("Zlib finish failed: {e}"),
                        filename,
                    });
                    return;
                }
            };

            let mut chunks: Vec<&[u8]> = compressed.chunks(MAX_BODY_SIZE).collect();
            if chunks.is_empty() {
                chunks.push(&[]);
            }

            inner.emit(BridgeEvent::Info(format!(
                "Uploading {filename} ({} chunks)...",
                chunks.len()
            )));
            let meta_seq = inner.next_tunnel_seq();
            let meta_payload =
                codec::make_kml_meta(&filename, chunks.len() as u16, crc, meta_seq);
            let (ok, note) = inner.send_tunnel_and_wait(
                &meta_payload,
                meta_seq,
                &format!("KML_META ({filename})"),
                4,
                Duration::from_millis(900),
            );
            if !ok {
                inner.emit(BridgeEvent::KmlDone {
                    ok: false,
                    note,
                    filename,
                });
                return;
            }

            let mut last_note = note;
            for (idx, chunk) in chunks.iter().enumerate() {
                let c_seq = inner.next_tunnel_seq();
                let c_payload = codec::make_kml_chunk(idx as u16, chunk, c_seq);
                let (ok, note) = inner.send_tunnel_and_wait(
                    &c_payload,
                    c_seq,
                    &format!("KML {}/{}", idx + 1, chunks.len()),
                    4,
                    Duration::from_millis(900),
                );
                if !ok {
                    inner.emit(BridgeEvent::KmlDone {
                        ok: false,
                        note,
                        filename,
                    });
                    return;
                }
                last_note = note;
                inner.emit(BridgeEvent::Info(format!(
                    "Uploading {filename}: {}/{} chunks",
                    idx + 1,
                    chunks.len()
                )));
            }

            inner.emit(BridgeEvent::KmlDone {
                ok: true,
                note: last_note,
                filename,
            });
        });
    }
}

impl Drop for SerialMavlinkBridge {
    fn drop(&mut self) {
        self.stop();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn haversine_accuracy() {
        // ~111.195 km per degree latitude
        let d = haversine_m(17.0, 78.0, 18.0, 78.0);
        assert!((d - 111_194.9).abs() < 50.0, "got {d}");
        assert_eq!(haversine_m(17.385, 78.486, 17.385, 78.486), 0.0);
    }

    #[test]
    fn raw_tunnel_roundtrip_custom_payload_type() {
        let app_payload = codec::make_cmd_ex(codec::CMD_START_SCOUT, 9, 0, "{\"--fps\":\"6\"}");
        let mut padded = [0u8; TUNNEL_MAX_PAYLOAD];
        padded[..app_payload.len()].copy_from_slice(&app_payload);

        let pkt = RawTunnelPacket {
            payload_type: TUNNEL_PAYLOAD_TYPE,
            target_system: 1,
            target_component: COMP_PI_BRIDGE,
            payload_length: app_payload.len() as u8,
            payload: padded,
        };
        let header = MavHeader {
            system_id: 255,
            component_id: 190,
            sequence: 3,
        };
        let mut raw = MAVLinkV2MessageRaw::new();
        raw.serialize_message_data(header, &pkt);

        let mut peek = PeekReader::new(std::io::Cursor::new(raw.raw_bytes().to_vec()));
        let parsed = read_any_raw_message::<MavMessage, _>(&mut peek).expect("valid MAVLink2 TUNNEL");
        let MAVLinkMessageRaw::V2(v2) = parsed else {
            panic!("expected MAVLink v2");
        };
        assert_eq!(v2.message_id(), TUNNEL_DATA::ID);
        let (ptype, plen, body) = decode_raw_tunnel(v2.payload()).unwrap();
        assert_eq!(ptype, TUNNEL_PAYLOAD_TYPE);
        assert_eq!(plen as usize, app_payload.len());
        let frame = codec::unpack_frame(body).unwrap();
        assert_eq!(frame.msg_type, codec::MSG_CMD);
        assert_eq!(frame.seq, 9);
    }
}

