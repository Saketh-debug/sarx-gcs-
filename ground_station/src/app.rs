//! Native GPU-accelerated egui/eframe Ground Station Launcher UI.

use crate::bridge::{list_serial_ports, BridgeEvent, EventCallback, SerialMavlinkBridge, TelemetrySnapshot};
use crate::codec::{
    self, FlagKind, FlagMap, FlagSpec, FlagValue, ProcessStatus, MISSION_FLAG_SPEC,
    SCOUT_FLAG_SPEC,
};
use crossbeam_channel::{unbounded, Receiver, Sender};
use eframe::egui::{self, Align, Color32, CornerRadius, FontId, RichText, Stroke, Vec2};
use std::collections::{BTreeMap, VecDeque};
use std::sync::Arc;
use std::time::{Duration, Instant};

const MAX_LOG_LINES: usize = 5000;
const MAX_MSG_LINES: usize = 1000;

// GitHub-dark inspired high-contrast telemetry palette
const BG_CANVAS: Color32 = Color32::from_rgb(13, 17, 23);
const BG_CARD: Color32 = Color32::from_rgb(22, 27, 34);
const BG_TERM: Color32 = Color32::from_rgb(10, 14, 18);
const BORDER_SUBTLE: Color32 = Color32::from_rgb(48, 54, 61);
const TEXT_PRIMARY: Color32 = Color32::from_rgb(230, 237, 243);
const TEXT_MUTED: Color32 = Color32::from_rgb(139, 148, 158);
const ACCENT_GREEN: Color32 = Color32::from_rgb(46, 160, 67);
const TEXT_GREEN: Color32 = Color32::from_rgb(86, 211, 100);
const ACCENT_RED: Color32 = Color32::from_rgb(218, 54, 51);
const TEXT_RED: Color32 = Color32::from_rgb(248, 81, 73);
const TEXT_AMBER: Color32 = Color32::from_rgb(210, 153, 34);
const TEXT_BLUE: Color32 = Color32::from_rgb(88, 166, 255);

#[derive(Clone, Copy, PartialEq, Eq)]
enum FlagTarget {
    Scout,
    Mission,
}

struct FlagRowState {
    flag: &'static str,
    kind: FlagKind,
    help: &'static str,
    enabled: bool,
    value: String,
}

struct FlagEditorModal {
    target: FlagTarget,
    title: String,
    rows: Vec<FlagRowState>,
}

impl FlagEditorModal {
    fn open(target: FlagTarget, title: &str, spec: &[FlagSpec], current: &FlagMap) -> Self {
        let rows = spec
            .iter()
            .map(|item| {
                let active = current.get(item.flag);
                let enabled = active.is_some();
                let value = match active {
                    Some(FlagValue::Text(s)) => s.clone(),
                    Some(FlagValue::Bool(true)) => "1".to_string(),
                    Some(FlagValue::Bool(false)) => String::new(),
                    None => item.default_value.to_string(),
                };
                FlagRowState {
                    flag: item.flag,
                    kind: item.kind,
                    help: item.help,
                    enabled,
                    value,
                }
            })
            .collect();
        Self {
            target,
            title: title.to_string(),
            rows,
        }
    }

    fn collect_flags(&self) -> FlagMap {
        let mut out = BTreeMap::new();
        for row in &self.rows {
            if !row.enabled {
                continue;
            }
            if row.kind == FlagKind::Bool {
                out.insert(row.flag.to_string(), FlagValue::Bool(true));
                continue;
            }
            let text = row.value.trim();
            if !text.is_empty() {
                out.insert(row.flag.to_string(), FlagValue::Text(text.to_string()));
            }
        }
        out
    }
}

pub struct GroundLauncherApp {
    bridge: Option<SerialMavlinkBridge>,
    event_tx: Sender<BridgeEvent>,
    event_rx: Receiver<BridgeEvent>,

    // Connection settings
    ports: Vec<String>,
    selected_port: String,
    baud_input: String,
    mp_port_input: String,

    // Link & status state
    last_pi_hb: Option<Instant>,
    last_fc_hb: Option<Instant>,
    bridge_note: String,
    ser_rx: u64,
    ser_tx: u64,
    udp_rx: u64,
    udp_tx: u64,
    tlm: TelemetrySnapshot,
    proc_status: Option<ProcessStatus>,
    uploading_kml: bool,

    // Flags & quick mission controls
    scout_flags: FlagMap,
    mission_flags: FlagMap,
    kml_input: String,
    delay_input: String,
    dry_run_chk: bool,
    scout_preview: String,
    mission_preview: String,
    flag_editor: Option<FlagEditorModal>,

    // Streaming consoles (bounded ring buffers)
    scout_logs: VecDeque<String>,
    mission_logs: VecDeque<String>,
    statustext_msgs: VecDeque<String>,
}

impl GroundLauncherApp {
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        Self::configure_style(&cc.egui_ctx);

        let (event_tx, event_rx) = unbounded();
        let ports = list_serial_ports();
        let selected_port = ports.first().cloned().unwrap_or_default();

        let scout_flags = codec::default_flags(SCOUT_FLAG_SPEC);
        let mission_flags = codec::default_flags(MISSION_FLAG_SPEC);

        let kml_input = match mission_flags.get("--kml") {
            Some(FlagValue::Text(s)) => s.clone(),
            _ => String::new(),
        };
        let delay_input = match mission_flags.get("--delay") {
            Some(FlagValue::Text(s)) => s.clone(),
            _ => String::new(),
        };
        let dry_run_chk = matches!(mission_flags.get("--dry-run"), Some(FlagValue::Bool(true)));

        let mut app = Self {
            bridge: None,
            event_tx,
            event_rx,
            ports,
            selected_port,
            baud_input: "115200".to_string(),
            mp_port_input: "14550".to_string(),
            last_pi_hb: None,
            last_fc_hb: None,
            bridge_note: String::new(),
            ser_rx: 0,
            ser_tx: 0,
            udp_rx: 0,
            udp_tx: 0,
            tlm: TelemetrySnapshot::default(),
            proc_status: None,
            uploading_kml: false,
            scout_flags,
            mission_flags,
            kml_input,
            delay_input,
            dry_run_chk,
            scout_preview: String::new(),
            mission_preview: String::new(),
            flag_editor: None,
            scout_logs: VecDeque::with_capacity(MAX_LOG_LINES),
            mission_logs: VecDeque::with_capacity(MAX_LOG_LINES),
            statustext_msgs: VecDeque::with_capacity(MAX_MSG_LINES),
        };
        app.update_cmd_previews();
        app
    }

    fn configure_style(ctx: &egui::Context) {
        let mut style = (*ctx.style()).clone();
        style.visuals = egui::Visuals::dark();
        style.visuals.panel_fill = BG_CANVAS;
        style.visuals.window_fill = BG_CARD;
        style.visuals.widgets.noninteractive.bg_fill = BG_CARD;
        style.visuals.widgets.noninteractive.bg_stroke = Stroke::new(1.0_f32, BORDER_SUBTLE);
        style.visuals.widgets.inactive.bg_fill = Color32::from_rgb(33, 38, 45);
        style.visuals.widgets.hovered.bg_fill = Color32::from_rgb(48, 54, 61);
        style.visuals.widgets.active.bg_fill = Color32::from_rgb(56, 62, 70);
        style.spacing.item_spacing = Vec2::new(8.0, 6.0);
        ctx.set_style(style);
    }

    fn refresh_ports(&mut self) {
        self.ports = list_serial_ports();
        if !self.ports.is_empty() && !self.ports.contains(&self.selected_port) {
            self.selected_port = self.ports[0].clone();
        }
    }

    fn update_cmd_previews(&mut self) {
        let scout_str = match codec::build_flag_args(SCOUT_FLAG_SPEC, &self.scout_flags) {
            Ok(args) => args.join(" "),
            Err(e) => format!("<invalid: {e}>"),
        };
        self.scout_preview = format!("Cmd: pi_scout_runner.py {scout_str}");

        let mission_str = match codec::build_flag_args(MISSION_FLAG_SPEC, &self.mission_flags) {
            Ok(args) => args.join(" "),
            Err(e) => format!("<invalid: {e}>"),
        };
        self.mission_preview = format!("Cmd: saketh.py {mission_str}");
    }

    fn sync_quick_mission_to_flags(&mut self) {
        let kml = self.kml_input.trim();
        if kml.is_empty() {
            self.mission_flags.remove("--kml");
        } else {
            self.mission_flags
                .insert("--kml".to_string(), FlagValue::Text(kml.to_string()));
        }

        let delay = self.delay_input.trim();
        if delay.is_empty() {
            self.mission_flags.remove("--delay");
        } else {
            self.mission_flags
                .insert("--delay".to_string(), FlagValue::Text(delay.to_string()));
        }

        if self.dry_run_chk {
            self.mission_flags
                .insert("--dry-run".to_string(), FlagValue::Bool(true));
        } else {
            self.mission_flags.remove("--dry-run");
        }
        self.update_cmd_previews();
    }

    fn sync_flags_to_quick_mission(&mut self) {
        self.kml_input = match self.mission_flags.get("--kml") {
            Some(FlagValue::Text(s)) => s.clone(),
            _ => String::new(),
        };
        self.delay_input = match self.mission_flags.get("--delay") {
            Some(FlagValue::Text(s)) => s.clone(),
            _ => String::new(),
        };
        self.dry_run_chk = matches!(
            self.mission_flags.get("--dry-run"),
            Some(FlagValue::Bool(true))
        );
    }

    fn toggle_connect(&mut self, ctx: &egui::Context) {
        if let Some(bridge) = self.bridge.take() {
            bridge.stop();
            self.uploading_kml = false;
            self.bridge_note = "[GROUND] Disconnected".to_string();
            return;
        }

        let port = self.selected_port.trim().to_string();
        if port.is_empty() {
            self.bridge_note = "[GROUND] Select a COM/serial port first.".to_string();
            return;
        }
        let Ok(baud) = self.baud_input.trim().parse::<u32>() else {
            self.bridge_note = "[GROUND] Invalid baud rate.".to_string();
            return;
        };
        let mp_raw = self.mp_port_input.trim();
        let mp_port: u16 = if mp_raw.is_empty() {
            0
        } else {
            match mp_raw.parse() {
                Ok(p) => p,
                Err(_) => {
                    self.bridge_note = "[GROUND] Invalid UDP port.".to_string();
                    return;
                }
            }
        };

        let tx = self.event_tx.clone();
        let repaint_ctx = ctx.clone();
        let on_event: EventCallback = Arc::new(move |ev| {
            let _ = tx.send(ev);
            repaint_ctx.request_repaint();
        });

        match SerialMavlinkBridge::start(&port, baud, mp_port, on_event) {
            Ok(bridge) => {
                self.bridge = Some(bridge);
                self.ser_rx = 0;
                self.ser_tx = 0;
                self.udp_rx = 0;
                self.udp_tx = 0;
                self.bridge_note = format!(
                    "[GROUND] Connected to {port} @ {baud} (forwarding to UDP 127.0.0.1:{mp_port})"
                );
            }
            Err(err) => {
                self.bridge_note = format!("[GROUND] {err}");
            }
        }
    }

    fn send_cmd(&mut self, cmd_id: u8) {
        let Some(ref bridge) = self.bridge else {
            return;
        };
        self.bridge_note = format!("Sending {}...", codec::cmd_name(cmd_id));
        bridge.send_command(cmd_id, None, 0);
    }

    fn start_scout(&mut self) {
        let Some(ref bridge) = self.bridge else {
            return;
        };
        if let Err(exc) = codec::build_flag_args(SCOUT_FLAG_SPEC, &self.scout_flags) {
            self.bridge_note = format!("[Vision] Invalid flag value: {exc}");
            return;
        }
        self.bridge_note = "Sending START_SCOUT...".to_string();
        bridge.send_command(codec::CMD_START_SCOUT, Some(self.scout_flags.clone()), 0);
    }

    fn start_mission(&mut self) {
        let Some(ref bridge) = self.bridge else {
            return;
        };
        if let Err(exc) = codec::build_flag_args(MISSION_FLAG_SPEC, &self.mission_flags) {
            self.bridge_note = format!("[Mission] Invalid flag value: {exc}");
            return;
        }
        if !self.mission_flags.contains_key("--kml") {
            self.bridge_note = "[Mission] --kml is required before starting mission.".to_string();
            return;
        }
        self.bridge_note = "Sending START_MISSION...".to_string();
        bridge.send_command(codec::CMD_START_MISSION, Some(self.mission_flags.clone()), 0);
    }

    fn browse_and_upload_kml(&mut self) {
        let Some(ref bridge) = self.bridge else {
            return;
        };
        let picked = rfd::FileDialog::new()
            .set_title("Select KML file to upload to Pi (/home/sarx/Desktop/sgc/pi_scripts)")
            .add_filter("KML files", &["kml"])
            .add_filter("All files", &["*"])
            .pick_file();
        if let Some(path) = picked {
            self.uploading_kml = true;
            bridge.upload_kml(&path);
        }
    }

    fn push_log(buf: &mut VecDeque<String>, line: String, cap: usize, front: bool) {
        if buf.len() >= cap {
            if front {
                buf.pop_back();
            } else {
                buf.pop_front();
            }
        }
        if front {
            buf.push_front(line);
        } else {
            buf.push_back(line);
        }
    }

    fn drain_events(&mut self) {
        while let Ok(ev) = self.event_rx.try_recv() {
            match ev {
                BridgeEvent::PiHeartbeat(ts) => self.last_pi_hb = Some(ts),
                BridgeEvent::FcHeartbeat(ts) => self.last_fc_hb = Some(ts),
                BridgeEvent::Telemetry(tlm) => self.tlm = tlm,
                BridgeEvent::StatusText(line) => {
                    Self::push_log(&mut self.statustext_msgs, line, MAX_MSG_LINES, true);
                }
                BridgeEvent::ProcessStatus(st) => self.proc_status = Some(st),
                BridgeEvent::Log(entry) => {
                    if entry.target == codec::TARGET_SCOUT {
                        Self::push_log(&mut self.scout_logs, entry.line, MAX_LOG_LINES, false);
                    } else {
                        Self::push_log(&mut self.mission_logs, entry.line, MAX_LOG_LINES, false);
                    }
                }
                BridgeEvent::Ack(ack) => {
                    let tag = if ack.ok { "OK" } else { "ERR" };
                    self.bridge_note = format!("[Bridge {tag}] {}", ack.note);
                }
                BridgeEvent::Stats {
                    ser_rx,
                    ser_tx,
                    udp_rx,
                    udp_tx,
                } => {
                    self.ser_rx = ser_rx;
                    self.ser_tx = ser_tx;
                    self.udp_rx = udp_rx;
                    self.udp_tx = udp_tx;
                }
                BridgeEvent::KmlDone { ok, note, filename } => {
                    self.uploading_kml = false;
                    if ok {
                        self.kml_input = filename;
                        self.sync_quick_mission_to_flags();
                        self.bridge_note = format!("[KML OK] {note}");
                    } else {
                        self.bridge_note = format!("[KML ERR] {note}");
                    }
                }
                BridgeEvent::Info(text) | BridgeEvent::Error(text) => {
                    self.bridge_note = text;
                }
            }
        }
    }

    fn card_frame() -> egui::Frame {
        egui::Frame::new()
            .fill(BG_CARD)
            .stroke(Stroke::new(1.0_f32, BORDER_SUBTLE))
            .corner_radius(CornerRadius::same(6))
            .inner_margin(egui::Margin::same(10))
    }

    fn render_connection_bar(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        Self::card_frame().show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new("Ground ESP32 (DroneBridge)").strong().color(TEXT_PRIMARY));
                ui.separator();

                ui.label("Port:");
                egui::ComboBox::from_id_salt("serial_port_combo")
                    .selected_text(if self.selected_port.is_empty() {
                        "<none>"
                    } else {
                        &self.selected_port
                    })
                    .width(200.0)
                    .show_ui(ui, |ui| {
                        for port in &self.ports {
                            ui.selectable_value(&mut self.selected_port, port.clone(), port);
                        }
                    });

                if ui.button("Refresh").clicked() {
                    self.refresh_ports();
                }

                ui.label("Baud:");
                ui.add(egui::TextEdit::singleline(&mut self.baud_input).desired_width(72.0));

                ui.label("MP UDP Port:");
                ui.add(egui::TextEdit::singleline(&mut self.mp_port_input).desired_width(58.0));

                let connected = self.bridge.is_some();
                let btn_text = if connected { "Disconnect" } else { "Connect" };
                let btn_fill = if connected { ACCENT_RED } else { ACCENT_GREEN };
                let btn = egui::Button::new(RichText::new(btn_text).strong().color(Color32::WHITE))
                    .fill(btn_fill);
                if ui.add(btn).clicked() {
                    self.toggle_connect(ctx);
                }
            });
        });
    }

    fn render_link_bar(&self, ui: &mut egui::Ui) {
        let now = Instant::now();
        let timeout = Duration::from_millis(3500);
        let connected = self.bridge.is_some();

        let (fc_text, fc_color) = if !connected {
            ("Pixhawk: Disconnected", TEXT_MUTED)
        } else if self
            .last_fc_hb
            .is_some_and(|t| now.duration_since(t) < timeout)
        {
            ("Pixhawk: Online", TEXT_GREEN)
        } else {
            ("Pixhawk: Waiting...", TEXT_AMBER)
        };

        let (pi_text, pi_color) = if !connected {
            ("Pi Bridge (192): Offline", TEXT_MUTED)
        } else if self
            .last_pi_hb
            .is_some_and(|t| now.duration_since(t) < timeout)
        {
            ("Pi Bridge (192): Online", TEXT_GREEN)
        } else {
            ("Pi Bridge (192): Offline", TEXT_RED)
        };

        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new(fc_text).strong().color(fc_color));
            if let Some(armed) = self.tlm.armed {
                let (arm_txt, arm_col) = if armed {
                    ("ARMED", TEXT_RED)
                } else {
                    ("DISARMED", TEXT_MUTED)
                };
                ui.label(RichText::new(format!("[{arm_txt}]")).size(11.5).color(arm_col));
            }
            ui.separator();
            ui.label(RichText::new(pi_text).strong().color(pi_color));
            if !self.bridge_note.is_empty() {
                ui.separator();
                ui.label(RichText::new(&self.bridge_note).color(TEXT_PRIMARY));
            }
            ui.with_layout(egui::Layout::right_to_left(Align::Center), |ui| {
                ui.label(
                    RichText::new(format!(
                        "MP UDP RX/TX: {}/{} B | Ser: {}/{} B",
                        self.udp_rx, self.udp_tx, self.ser_rx, self.ser_tx
                    ))
                    .size(11.5)
                    .color(TEXT_MUTED),
                );
                ui.separator();
                ui.label(
                    RichText::new(format!(
                        "Mission Planner: UDP -> {}",
                        self.mp_port_input.trim()
                    ))
                    .size(11.5)
                    .color(TEXT_MUTED),
                );
            });
        });
    }

    fn render_telemetry_strip(&self, ui: &mut egui::Ui) {
        let fmt_opt = |v: Option<f64>, prec: usize, signed: bool| -> String {
            match v {
                None => "--".to_string(),
                Some(x) if signed => format!("{x:+.prec$}"),
                Some(x) => format!("{x:.prec$}"),
            }
        };

        let metrics = [
            ("Altitude (m)", fmt_opt(self.tlm.alt, 1, false)),
            ("GroundSpeed (m/s)", fmt_opt(self.tlm.groundspeed, 1, false)),
            ("Dist to WP (m)", fmt_opt(self.tlm.dist_wp, 1, false)),
            ("Yaw (deg)", fmt_opt(self.tlm.yaw, 0, false)),
            ("Vertical Speed (m/s)", fmt_opt(self.tlm.vspeed, 1, true)),
            ("DisttoMAV (m)", fmt_opt(self.tlm.dist_mav, 1, false)),
        ];

        Self::card_frame().show(ui, |ui| {
            ui.columns(6, |cols| {
                for (col, (title, val)) in cols.iter_mut().zip(metrics.iter()) {
                    col.vertical_centered(|ui| {
                        ui.label(RichText::new(*title).size(11.0).color(TEXT_MUTED));
                        ui.label(
                            RichText::new(val)
                                .size(20.0)
                                .strong()
                                .color(TEXT_BLUE),
                        );
                    });
                }
            });
        });
    }

    fn format_proc_status(running: Option<bool>, code: Option<i64>) -> (String, Color32) {
        match running {
            None => ("Status: UNKNOWN".to_string(), TEXT_MUTED),
            Some(true) => ("Status: RUNNING".to_string(), TEXT_GREEN),
            Some(false) => {
                let txt = match code {
                    Some(c) => format!("Status: STOPPED (exit {c})"),
                    None => "Status: STOPPED".to_string(),
                };
                (txt, TEXT_RED)
            }
        }
    }

    fn render_control_cards(&mut self, ui: &mut egui::Ui) {
        let connected = self.bridge.is_some();
        let (scout_txt, scout_col) = match &self.proc_status {
            Some(s) => Self::format_proc_status(Some(s.scout_running), s.scout_code),
            None => Self::format_proc_status(None, None),
        };
        let (mission_txt, mission_col) = match &self.proc_status {
            Some(s) => Self::format_proc_status(Some(s.mission_running), s.mission_code),
            None => Self::format_proc_status(None, None),
        };

        ui.columns(2, |cols| {
            // Card 1: Vision Detection
            Self::card_frame().show(&mut cols[0], |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new("1. Vision Detection (pi_scout_runner.py)")
                            .strong()
                            .color(TEXT_PRIMARY),
                    );
                    ui.with_layout(egui::Layout::right_to_left(Align::Center), |ui| {
                        if ui.button("Edit Flags...").clicked() {
                            self.flag_editor = Some(FlagEditorModal::open(
                                FlagTarget::Scout,
                                "Vision Detection Flags (pi_scout_runner.py)",
                                SCOUT_FLAG_SPEC,
                                &self.scout_flags,
                            ));
                        }
                    });
                });
                ui.label(RichText::new(scout_txt).strong().color(scout_col));
                ui.label(
                    RichText::new(&self.scout_preview)
                        .font(FontId::monospace(11.0))
                        .color(TEXT_MUTED),
                );
                ui.add_space(4.0);
                ui.add_enabled_ui(connected, |ui| {
                    ui.columns(2, |bcols| {
                        if bcols[0]
                            .add_sized(
                                [bcols[0].available_width(), 28.0],
                                egui::Button::new("Start Vision"),
                            )
                            .clicked()
                        {
                            self.start_scout();
                        }
                        if bcols[1]
                            .add_sized(
                                [bcols[1].available_width(), 28.0],
                                egui::Button::new("Stop Vision"),
                            )
                            .clicked()
                        {
                            self.send_cmd(codec::CMD_STOP_SCOUT);
                        }
                    });
                });
            });

            // Card 2: Person-Detect Mission
            Self::card_frame().show(&mut cols[1], |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new("2. Person-Detect Mission (saketh.py)")
                            .strong()
                            .color(TEXT_PRIMARY),
                    );
                    ui.with_layout(egui::Layout::right_to_left(Align::Center), |ui| {
                        if ui.button("Edit All Flags...").clicked() {
                            self.flag_editor = Some(FlagEditorModal::open(
                                FlagTarget::Mission,
                                "Person-Detect Mission Flags (saketh.py)",
                                MISSION_FLAG_SPEC,
                                &self.mission_flags,
                            ));
                        }
                    });
                });
                ui.label(RichText::new(mission_txt).strong().color(mission_col));

                let mut quick_changed = false;
                ui.horizontal_wrapped(|ui| {
                    ui.label("KML:");
                    if ui
                        .add(egui::TextEdit::singleline(&mut self.kml_input).desired_width(135.0))
                        .changed()
                    {
                        quick_changed = true;
                    }
                    if ui
                        .add_enabled(
                            connected && !self.uploading_kml,
                            egui::Button::new("Upload KML..."),
                        )
                        .clicked()
                    {
                        self.browse_and_upload_kml();
                    }
                    ui.label("Delay (s):");
                    if ui
                        .add(egui::TextEdit::singleline(&mut self.delay_input).desired_width(42.0))
                        .changed()
                    {
                        quick_changed = true;
                    }
                    if ui
                        .checkbox(&mut self.dry_run_chk, "Dry Run (--dry-run)")
                        .changed()
                    {
                        quick_changed = true;
                    }
                });
                if quick_changed {
                    self.sync_quick_mission_to_flags();
                }

                ui.label(
                    RichText::new(&self.mission_preview)
                        .font(FontId::monospace(11.0))
                        .color(TEXT_MUTED),
                );
                ui.add_space(4.0);
                ui.add_enabled_ui(connected, |ui| {
                    ui.columns(2, |bcols| {
                        if bcols[0]
                            .add_sized(
                                [bcols[0].available_width(), 28.0],
                                egui::Button::new("Start Mission"),
                            )
                            .clicked()
                        {
                            self.start_mission();
                        }
                        if bcols[1]
                            .add_sized(
                                [bcols[1].available_width(), 28.0],
                                egui::Button::new("Stop Mission"),
                            )
                            .clicked()
                        {
                            self.send_cmd(codec::CMD_STOP_MISSION);
                        }
                    });
                });
            });
        });
    }

    /// Virtualized monospace log pane — O(visible_rows) rendering regardless of buffer length.
    fn render_log_rows(
        ui: &mut egui::Ui,
        id: &str,
        lines: &VecDeque<String>,
        height: f32,
        stick_bottom: bool,
        color: Color32,
    ) {
        egui::Frame::new()
            .fill(BG_TERM)
            .stroke(Stroke::new(1.0_f32, BORDER_SUBTLE))
            .corner_radius(CornerRadius::same(4))
            .inner_margin(egui::Margin::same(6))
            .show(ui, |ui| {
                let row_h = 16.0;
                egui::ScrollArea::both()
                    .id_salt(id)
                    .min_scrolled_height(height)
                    .max_height(height)
                    .auto_shrink([false, false])
                    .stick_to_bottom(stick_bottom)
                    .show_rows(ui, row_h, lines.len(), |ui, range| {
                        for idx in range {
                            if let Some(line) = lines.get(idx) {
                                ui.add(
                                    egui::Label::new(
                                        RichText::new(line)
                                            .font(FontId::monospace(11.5))
                                            .color(color),
                                    )
                                    .wrap_mode(egui::TextWrapMode::Extend),
                                );
                            }
                        }
                    });
            });
    }

    fn render_terminals_and_messages(&mut self, ui: &mut egui::Ui) {
        let total_avail = ui.available_height().max(260.0);
        let msg_h = (total_avail * 0.27).clamp(100.0, 175.0);
        let term_h = (total_avail - msg_h - 110.0).max(160.0);
        let connected = self.bridge.is_some();

        ui.columns(2, |cols| {
            // Left: Vision Detection Output
            Self::card_frame().show(&mut cols[0], |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new("Vision Detection Output (pi_scout_runner.py)")
                            .strong()
                            .color(TEXT_PRIMARY),
                    );
                    ui.with_layout(egui::Layout::right_to_left(Align::Center), |ui| {
                        if ui.button("Clear Vision").clicked() {
                            self.scout_logs.clear();
                        }
                    });
                });
                Self::render_log_rows(
                    ui,
                    "scout_log_scroll",
                    &self.scout_logs,
                    term_h,
                    true,
                    TEXT_PRIMARY,
                );
            });

            // Right: Person-Detect Mission Output
            Self::card_frame().show(&mut cols[1], |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new("Person-Detect Mission Output (saketh.py)")
                            .strong()
                            .color(TEXT_PRIMARY),
                    );
                    ui.with_layout(egui::Layout::right_to_left(Align::Center), |ui| {
                        if ui.button("Clear Mission").clicked() {
                            self.mission_logs.clear();
                        }
                        if ui
                            .add_enabled(connected, egui::Button::new("Refresh Status"))
                            .clicked()
                        {
                            self.send_cmd(codec::CMD_GET_STATUS);
                        }
                    });
                });
                Self::render_log_rows(
                    ui,
                    "mission_log_scroll",
                    &self.mission_logs,
                    term_h,
                    true,
                    TEXT_PRIMARY,
                );
            });
        });

        ui.add_space(2.0);

        // Messages (Pixhawk STATUSTEXT) — newest first
        Self::card_frame().show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new("Messages (Pixhawk STATUSTEXT)")
                        .strong()
                        .color(TEXT_PRIMARY),
                );
                ui.with_layout(egui::Layout::right_to_left(Align::Center), |ui| {
                    if ui.button("Clear Messages").clicked() {
                        self.statustext_msgs.clear();
                    }
                });
            });
            Self::render_log_rows(
                ui,
                "statustext_scroll",
                &self.statustext_msgs,
                msg_h,
                false,
                Color32::from_rgb(240, 246, 252),
            );
        });
    }

    fn render_flag_editor(&mut self, ctx: &egui::Context) {
        let Some(ref mut modal) = self.flag_editor else {
            return;
        };

        let mut close_modal = false;
        let mut apply_modal = false;
        let title = modal.title.clone();

        egui::Window::new(title)
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
            .show(ctx, |ui| {
                ui.label(
                    RichText::new(
                        "Only checked flags with non-empty values are passed to the Pi script.",
                    )
                    .color(TEXT_MUTED),
                );
                ui.add_space(6.0);

                egui::Grid::new("flag_editor_grid")
                    .num_columns(3)
                    .spacing([10.0, 5.0])
                    .show(ui, |ui| {
                        for row in &mut modal.rows {
                            ui.checkbox(&mut row.enabled, row.flag);
                            if row.kind == FlagKind::Bool {
                                ui.label(RichText::new("(boolean flag)").color(TEXT_MUTED));
                            } else {
                                ui.add(
                                    egui::TextEdit::singleline(&mut row.value).desired_width(180.0),
                                );
                            }
                            ui.label(RichText::new(row.help).color(TEXT_MUTED));
                            ui.end_row();
                        }
                    });

                ui.add_space(8.0);
                ui.horizontal(|ui| {
                    ui.with_layout(egui::Layout::right_to_left(Align::Center), |ui| {
                        if ui.button("Cancel").clicked() {
                            close_modal = true;
                        }
                        if ui.button("Apply").clicked() {
                            apply_modal = true;
                        }
                    });
                });
            });

        if apply_modal {
            let modal = self.flag_editor.take().unwrap();
            let new_flags = modal.collect_flags();
            match modal.target {
                FlagTarget::Scout => {
                    self.scout_flags = new_flags;
                }
                FlagTarget::Mission => {
                    self.mission_flags = new_flags;
                    self.sync_flags_to_quick_mission();
                }
            }
            self.update_cmd_previews();
        } else if close_modal {
            self.flag_editor = None;
        }
    }
}

impl eframe::App for GroundLauncherApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.drain_events();

        // Keep heartbeat timeout indicators accurate even during idle serial silence
        if self.bridge.is_some() {
            ctx.request_repaint_after(Duration::from_millis(250));
        }

        egui::CentralPanel::default()
            .frame(egui::Frame::new().fill(BG_CANVAS).inner_margin(egui::Margin::same(10)))
            .show(ctx, |ui| {
                self.render_connection_bar(ui, ctx);
                ui.add_space(4.0);
                self.render_link_bar(ui);
                ui.add_space(4.0);
                self.render_telemetry_strip(ui);
                ui.add_space(6.0);
                self.render_control_cards(ui);
                ui.add_space(6.0);
                self.render_terminals_and_messages(ui);
            });

        self.render_flag_editor(ctx);
    }

    fn on_exit(&mut self, _gl: Option<&eframe::glow::Context>) {
        if let Some(bridge) = self.bridge.take() {
            bridge.stop();
        }
    }
}

