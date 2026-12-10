#!/usr/bin/env python3
"""Ground Station 2-Button Launcher & COM-to-UDP Splitter for Mission Planner.

Opens the Ground ESP32 (DroneBridge) USB COM port once, forwards all MAVLink
traffic to Mission Planner on UDP 127.0.0.1:14550, and provides a 2-button GUI
to start/stop pi_scout_runner.py and saketh.py on the Raspberry Pi while
streaming their live console output back over MAVLink 2 TUNNEL frames.
"""

from __future__ import annotations

import math
import os
import queue
import socket
import sys
import threading
import time
import tkinter as tk
from tkinter import scrolledtext, ttk
from typing import Any, Callable, Dict, Optional

import serial
import serial.tools.list_ports
from pymavlink.dialects.v20 import ardupilotmega as mavlink2

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "common"))
import remote_cmd_codec as rc  # noqa: E402


def _haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Great-circle distance in meters between two lat/lon points."""
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2.0 * r * math.asin(min(1.0, math.sqrt(a)))


class SerialMavlinkBridge:
    """Bridges Ground ESP32 COM port <-> Mission Planner UDP & TUNNEL codec."""

    def __init__(
        self,
        port: str,
        baud: int,
        mp_udp_port: int,
        on_event: Callable[[Dict[str, Any]], None],
    ) -> None:
        self.port = port
        self.baud = baud
        self.mp_udp_port = mp_udp_port
        self._on_event = on_event

        self._ser: Optional[serial.Serial] = None
        self._udp: Optional[socket.socket] = None
        self._tx_lock = threading.Lock()
        self._running = False

        self._mav_tx = mavlink2.MAVLink(None, srcSystem=255, srcComponent=190)
        self._mav_rx = mavlink2.MAVLink(None)
        self._seq = 0
        self._pending_acks: Dict[int, threading.Event] = {}
        self._home_lat: Optional[float] = None
        self._home_lon: Optional[float] = None
        self._cur_lat: Optional[float] = None
        self._cur_lon: Optional[float] = None
        self._tlm: Dict[str, Optional[float]] = {
            "alt": None,
            "groundspeed": None,
            "dist_wp": None,
            "yaw": None,
            "vspeed": None,
            "dist_mav": None,
        }

    def start(self) -> None:
        self._ser = serial.Serial(self.port, self.baud, timeout=0.05)
        self._udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._udp.bind(("127.0.0.1", 0))
        self._udp.settimeout(0.2)
        self._running = True

        threading.Thread(target=self._serial_rx_loop, daemon=True).start()
        threading.Thread(target=self._udp_rx_loop, daemon=True).start()

    def stop(self) -> None:
        self._running = False
        if self._udp is not None:
            try:
                self._udp.close()
            except Exception:
                pass
            self._udp = None
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None

    def _write_serial(self, data: bytes) -> None:
        if not self._ser or not self._running:
            return
        with self._tx_lock:
            try:
                self._ser.write(data)
            except Exception as exc:
                self._on_event({"kind": "error", "text": f"Serial write error: {exc}"})

    def _serial_rx_loop(self) -> None:
        assert self._ser is not None
        assert self._udp is not None
        mp_addr = ("127.0.0.1", self.mp_udp_port)

        while self._running:
            try:
                chunk = self._ser.read(512)
            except Exception as exc:
                if self._running:
                    self._on_event({"kind": "error", "text": f"Serial read error: {exc}"})
                break
            if not chunk:
                continue

            # Forward raw MAVLink stream to Mission Planner UDP port
            if self.mp_udp_port > 0:
                try:
                    self._udp.sendto(chunk, mp_addr)
                except Exception:
                    pass

            # Parse MAVLink messages for Pi Bridge heartbeats & TUNNEL frames
            for b in chunk:
                try:
                    msg = self._mav_rx.parse_char(bytes([b]))
                except Exception:
                    continue
                if msg is None:
                    continue
                self._handle_mavlink_msg(msg)

    def _udp_rx_loop(self) -> None:
        assert self._udp is not None
        while self._running:
            try:
                data, _ = self._udp.recvfrom(4096)
            except socket.timeout:
                continue
            except Exception:
                break
            if data:
                self._write_serial(data)

    def _handle_mavlink_msg(self, msg: Any) -> None:
        mtype = msg.get_type()
        if mtype == "HEARTBEAT":
            src_comp = msg.get_srcComponent()
            if src_comp == rc.COMP_PI_BRIDGE:
                self._on_event({"kind": "pi_hb", "ts": time.time()})
            elif src_comp == rc.COMP_AUTOPILOT:
                self._on_event({"kind": "fc_hb", "ts": time.time()})
            return

        if mtype == "GLOBAL_POSITION_INT":
            self._tlm["alt"] = msg.relative_alt / 1000.0
            self._cur_lat = msg.lat / 1e7
            self._cur_lon = msg.lon / 1e7
            if self._home_lat is not None and self._home_lon is not None:
                self._tlm["dist_mav"] = _haversine_m(
                    self._home_lat, self._home_lon, self._cur_lat, self._cur_lon
                )
            self._on_event({"kind": "tlm", "data": dict(self._tlm)})
            return

        if mtype == "HOME_POSITION":
            self._home_lat = msg.latitude / 1e7
            self._home_lon = msg.longitude / 1e7
            if self._cur_lat is not None and self._cur_lon is not None:
                self._tlm["dist_mav"] = _haversine_m(
                    self._home_lat, self._home_lon, self._cur_lat, self._cur_lon
                )
                self._on_event({"kind": "tlm", "data": dict(self._tlm)})
            return

        if mtype == "VFR_HUD":
            self._tlm["groundspeed"] = float(msg.groundspeed)
            self._tlm["vspeed"] = float(msg.climb)
            if self._tlm["alt"] is None:
                self._tlm["alt"] = float(msg.alt)
            if self._tlm["yaw"] is None:
                self._tlm["yaw"] = float(msg.heading) % 360.0
            self._on_event({"kind": "tlm", "data": dict(self._tlm)})
            return

        if mtype == "ATTITUDE":
            self._tlm["yaw"] = math.degrees(msg.yaw) % 360.0
            self._on_event({"kind": "tlm", "data": dict(self._tlm)})
            return

        if mtype == "NAV_CONTROLLER_OUTPUT":
            self._tlm["dist_wp"] = float(msg.wp_dist)
            self._on_event({"kind": "tlm", "data": dict(self._tlm)})
            return

        if mtype == "STATUSTEXT":
            raw_text = msg.text
            if isinstance(raw_text, bytes):
                raw_text = raw_text.decode("utf-8", errors="replace")
            clean_text = str(raw_text).rstrip("\x00").strip()
            if clean_text:
                ts_str = time.strftime("%d-%m-%Y %H:%M:%S")
                self._on_event({"kind": "statustext", "text": f"{ts_str} : {clean_text}"})
            return

        if mtype == "TUNNEL" and msg.payload_type == rc.TUNNEL_PAYLOAD_TYPE:
            payload = bytes(msg.payload[: msg.payload_length])
            frame = rc.unpack_frame(payload)
            if not frame:
                return
            ftype = frame["type"]
            body = frame["body"]

            if ftype == rc.MSG_STATUS:
                status = rc.parse_status(body)
                if status:
                    self._on_event({"kind": "status", "data": status})
            elif ftype == rc.MSG_LOG:
                log_entry = rc.parse_log(body)
                if log_entry:
                    self._on_event({"kind": "log", "data": log_entry})
            elif ftype == rc.MSG_ACK:
                ack = rc.parse_ack(body)
                if ack:
                    ev = self._pending_acks.get(frame["seq"])
                    if ev:
                        ev.set()
                    self._on_event({"kind": "ack", "data": ack})

    def send_command(self, cmd_id: int) -> None:
        """Send a TUNNEL command in the background with up to 3 retries if unacked."""
        self._seq = (self._seq + 1) & 0xFF
        seq = self._seq
        payload = rc.make_cmd(cmd_id, seq)
        padded = list(payload) + [0] * (rc.TUNNEL_MAX_PAYLOAD - len(payload))
        pkt = self._mav_tx.tunnel_encode(
            1,
            rc.COMP_PI_BRIDGE,
            rc.TUNNEL_PAYLOAD_TYPE,
            len(payload),
            padded,
        ).pack(self._mav_tx)

        ack_ev = threading.Event()
        self._pending_acks[seq] = ack_ev

        def _send_with_retry() -> None:
            try:
                for attempt in range(3):
                    if not self._running:
                        return
                    self._write_serial(pkt)
                    if ack_ev.wait(timeout=0.6):
                        return
                    if attempt < 2:
                        self._on_event({
                            "kind": "info",
                            "text": f"Retrying {rc.CMD_NAMES.get(cmd_id, cmd_id)} ({attempt + 2}/3)...",
                        })
                self._on_event({
                    "kind": "error",
                    "text": f"No ACK from Pi Bridge for {rc.CMD_NAMES.get(cmd_id, cmd_id)}",
                })
            finally:
                self._pending_acks.pop(seq, None)

        threading.Thread(target=_send_with_retry, daemon=True).start()


class GroundLauncherApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("SARX Drone — Ground Station Launcher")
        self.root.geometry("1120x760")
        self.root.minsize(900, 620)

        self.bridge: Optional[SerialMavlinkBridge] = None
        self.events: "queue.Queue[Dict[str, Any]]" = queue.Queue()
        self._last_pi_hb = 0.0
        self._last_fc_hb = 0.0

        self._build_ui()
        self._refresh_ports()
        self.root.after(100, self._poll_events)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _build_ui(self) -> None:
        pad = {"padx": 8, "pady": 4}

        # --- Connection bar ---
        conn_frame = ttk.LabelFrame(self.root, text="Ground ESP32 Connection (DroneBridge)")
        conn_frame.pack(fill="x", **pad)

        ttk.Label(conn_frame, text="COM Port:").grid(row=0, column=0, padx=5, pady=6)
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(conn_frame, textvariable=self.port_var, width=22, state="readonly")
        self.port_combo.grid(row=0, column=1, padx=4, pady=6)

        ttk.Button(conn_frame, text="Refresh", command=self._refresh_ports).grid(row=0, column=2, padx=4, pady=6)

        ttk.Label(conn_frame, text="Baud:").grid(row=0, column=3, padx=(10, 4), pady=6)
        self.baud_var = tk.StringVar(value="115200")
        ttk.Entry(conn_frame, textvariable=self.baud_var, width=8).grid(row=0, column=4, padx=4, pady=6)

        ttk.Label(conn_frame, text="MP UDP Port:").grid(row=0, column=5, padx=(10, 4), pady=6)
        self.mp_port_var = tk.StringVar(value="14550")
        ttk.Entry(conn_frame, textvariable=self.mp_port_var, width=7).grid(row=0, column=6, padx=4, pady=6)

        self.connect_btn = ttk.Button(conn_frame, text="Connect", command=self._toggle_connect)
        self.connect_btn.grid(row=0, column=7, padx=8, pady=6)

        # --- Link status bar ---
        link_frame = ttk.Frame(self.root)
        link_frame.pack(fill="x", padx=10, pady=(0, 4))

        self.fc_lbl = ttk.Label(link_frame, text="Pixhawk: Disconnected", foreground="gray")
        self.fc_lbl.pack(side="left", padx=(0, 16))

        self.pi_lbl = ttk.Label(link_frame, text="Pi Bridge (192): Offline", foreground="gray")
        self.pi_lbl.pack(side="left", padx=(0, 16))

        self.bridge_note_lbl = ttk.Label(link_frame, text="", foreground="#333333")
        self.bridge_note_lbl.pack(side="left", padx=(0, 16))

        ttk.Label(
            link_frame,
            text="Mission Planner: Connect via UDP -> 14550",
            foreground="#555555",
        ).pack(side="right")

        # --- Mission Planner Telemetry Strip ---
        tlm_frame = ttk.LabelFrame(self.root, text="Telemetry")
        tlm_frame.pack(fill="x", **pad)
        self._tlm_labels: Dict[str, ttk.Label] = {}
        tlm_specs = [
            ("alt", "Altitude (m)"),
            ("groundspeed", "GroundSpeed (m/s)"),
            ("dist_wp", "Dist to WP (m)"),
            ("yaw", "Yaw (deg)"),
            ("vspeed", "Vertical Speed (m/s)"),
            ("dist_mav", "DisttoMAV (m)"),
        ]
        for idx, (key, title) in enumerate(tlm_specs):
            tlm_frame.columnconfigure(idx, weight=1)
            cell = ttk.Frame(tlm_frame)
            cell.grid(row=0, column=idx, sticky="nsew", padx=6, pady=4)
            ttk.Label(cell, text=title, font=("Segoe UI", 8), foreground="#555555").pack()
            val_lbl = ttk.Label(cell, text="--", font=("Segoe UI", 13, "bold"))
            val_lbl.pack()
            self._tlm_labels[key] = val_lbl

        # --- Two script control cards ---
        ctrl_frame = ttk.Frame(self.root)
        ctrl_frame.pack(fill="x", **pad)
        ctrl_frame.columnconfigure(0, weight=1)
        ctrl_frame.columnconfigure(1, weight=1)

        # Card 1: Vision (pi_scout_runner.py)
        scout_card = ttk.LabelFrame(ctrl_frame, text="1. Vision Detection (pi_scout_runner.py)")
        scout_card.grid(row=0, column=0, sticky="nsew", padx=(0, 5))

        self.scout_status_lbl = ttk.Label(scout_card, text="Status: UNKNOWN", font=("Segoe UI", 10, "bold"))
        self.scout_status_lbl.pack(anchor="w", padx=10, pady=(4, 4))

        scout_btns = ttk.Frame(scout_card)
        scout_btns.pack(fill="x", padx=10, pady=(0, 6))
        self.start_scout_btn = ttk.Button(
            scout_btns, text="Start Vision", command=lambda: self._send_cmd(rc.CMD_START_SCOUT)
        )
        self.start_scout_btn.pack(side="left", expand=True, fill="x", padx=(0, 4))
        self.stop_scout_btn = ttk.Button(
            scout_btns, text="Stop Vision", command=lambda: self._send_cmd(rc.CMD_STOP_SCOUT)
        )
        self.stop_scout_btn.pack(side="left", expand=True, fill="x", padx=(4, 0))

        # Card 2: Mission (saketh.py)
        mission_card = ttk.LabelFrame(ctrl_frame, text="2. Person-Detect Mission (saketh.py)")
        mission_card.grid(row=0, column=1, sticky="nsew", padx=(5, 0))

        self.mission_status_lbl = ttk.Label(mission_card, text="Status: UNKNOWN", font=("Segoe UI", 10, "bold"))
        self.mission_status_lbl.pack(anchor="w", padx=10, pady=(4, 4))

        mission_btns = ttk.Frame(mission_card)
        mission_btns.pack(fill="x", padx=10, pady=(0, 6))
        self.start_mission_btn = ttk.Button(
            mission_btns, text="Start Mission", command=lambda: self._send_cmd(rc.CMD_START_MISSION)
        )
        self.start_mission_btn.pack(side="left", expand=True, fill="x", padx=(0, 4))
        self.stop_mission_btn = ttk.Button(
            mission_btns, text="Stop Mission", command=lambda: self._send_cmd(rc.CMD_STOP_MISSION)
        )
        self.stop_mission_btn.pack(side="left", expand=True, fill="x", padx=(4, 0))

        # --- Two separate terminal outputs (side by side) ---
        terms_frame = ttk.Frame(self.root)
        terms_frame.pack(fill="both", expand=True, **pad)
        terms_frame.columnconfigure(0, weight=1)
        terms_frame.columnconfigure(1, weight=1)
        terms_frame.rowconfigure(0, weight=1)

        scout_log_frame = ttk.LabelFrame(terms_frame, text="Vision Detection Output (pi_scout_runner.py)")
        scout_log_frame.grid(row=0, column=0, sticky="nsew", padx=(0, 5))
        self.scout_log_text = scrolledtext.ScrolledText(
            scout_log_frame, wrap="word", font=("Consolas", 9), height=12,
            state="disabled", bg="#111418", fg="#e6edf3",
        )
        self.scout_log_text.pack(fill="both", expand=True, padx=6, pady=(6, 4))
        ttk.Button(
            scout_log_frame, text="Clear Vision",
            command=lambda: self._clear_widget(self.scout_log_text),
        ).pack(anchor="e", padx=6, pady=(0, 4))

        mission_log_frame = ttk.LabelFrame(terms_frame, text="Person-Detect Mission Output (saketh.py)")
        mission_log_frame.grid(row=0, column=1, sticky="nsew", padx=(5, 0))
        self.mission_log_text = scrolledtext.ScrolledText(
            mission_log_frame, wrap="word", font=("Consolas", 9), height=12,
            state="disabled", bg="#111418", fg="#e6edf3",
        )
        self.mission_log_text.pack(fill="both", expand=True, padx=6, pady=(6, 4))
        mission_log_bar = ttk.Frame(mission_log_frame)
        mission_log_bar.pack(fill="x", padx=6, pady=(0, 4))
        ttk.Button(
            mission_log_bar, text="Clear Mission",
            command=lambda: self._clear_widget(self.mission_log_text),
        ).pack(side="right")
        ttk.Button(
            mission_log_bar, text="Refresh Status",
            command=lambda: self._send_cmd(rc.CMD_GET_STATUS),
        ).pack(side="right", padx=(0, 6))

        # --- Mission Planner Messages panel (STATUSTEXT) ---
        msg_frame = ttk.LabelFrame(self.root, text="Messages (Pixhawk STATUSTEXT)")
        msg_frame.pack(fill="both", expand=False, **pad)
        self.msg_text = scrolledtext.ScrolledText(
            msg_frame, wrap="word", font=("Consolas", 9), height=7,
            state="disabled", bg="#161b22", fg="#f0f6fc",
        )
        self.msg_text.pack(fill="both", expand=True, padx=6, pady=(6, 4))
        ttk.Button(
            msg_frame, text="Clear Messages",
            command=lambda: self._clear_widget(self.msg_text),
        ).pack(anchor="e", padx=6, pady=(0, 4))

        self._set_controls_enabled(False)

    def _refresh_ports(self) -> None:
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_combo["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])

    def _set_controls_enabled(self, enabled: bool) -> None:
        state = "normal" if enabled else "disabled"
        for btn in (
            self.start_scout_btn,
            self.stop_scout_btn,
            self.start_mission_btn,
            self.stop_mission_btn,
        ):
            btn.configure(state=state)

    def _toggle_connect(self) -> None:
        if self.bridge is not None:
            self.bridge.stop()
            self.bridge = None
            self.connect_btn.configure(text="Connect")
            self._set_controls_enabled(False)
            self._append_log("[GROUND] Disconnected")
            return

        port = self.port_var.get().strip()
        if not port:
            self._append_log("[GROUND] Select a COM port first.")
            return
        try:
            baud = int(self.baud_var.get().strip())
            mp_port = int(self.mp_port_var.get().strip() or "0")
        except ValueError:
            self._append_log("[GROUND] Invalid baud or UDP port.")
            return

        bridge = SerialMavlinkBridge(
            port=port,
            baud=baud,
            mp_udp_port=mp_port,
            on_event=self.events.put,
        )
        try:
            bridge.start()
        except Exception as exc:
            self._append_log(f"[GROUND] Failed to open {port}: {exc}")
            return

        self.bridge = bridge
        self.connect_btn.configure(text="Disconnect")
        self._set_controls_enabled(True)
        self._append_log(f"[GROUND] Connected to {port} @ {baud} (forwarding to UDP 127.0.0.1:{mp_port})")

    def _send_cmd(self, cmd_id: int) -> None:
        if not self.bridge:
            return
        self._set_note(f"Sending {rc.CMD_NAMES.get(cmd_id, cmd_id)}...")
        self.bridge.send_command(cmd_id)

    def _set_note(self, text: str) -> None:
        self.bridge_note_lbl.configure(text=text)

    @staticmethod
    def _append_widget(widget: scrolledtext.ScrolledText, line: str, top: bool = False) -> None:
        widget.configure(state="normal")
        if top:
            widget.insert("1.0", line + "\n")
            widget.see("1.0")
        else:
            widget.insert("end", line + "\n")
            widget.see("end")
        widget.configure(state="disabled")

    @staticmethod
    def _clear_widget(widget: scrolledtext.ScrolledText) -> None:
        widget.configure(state="normal")
        widget.delete("1.0", "end")
        widget.configure(state="disabled")

    def _append_log(self, line: str) -> None:
        self._set_note(line)

    def _poll_events(self) -> None:
        while True:
            try:
                ev = self.events.get_nowait()
            except queue.Empty:
                break

            kind = ev.get("kind")
            if kind == "pi_hb":
                self._last_pi_hb = ev["ts"]
            elif kind == "fc_hb":
                self._last_fc_hb = ev["ts"]
            elif kind == "tlm":
                tlm = ev["data"]
                for key, fmt in (
                    ("alt", "{:.1f}"),
                    ("groundspeed", "{:.1f}"),
                    ("dist_wp", "{:.1f}"),
                    ("yaw", "{:.0f}"),
                    ("vspeed", "{:+.1f}"),
                    ("dist_mav", "{:.1f}"),
                ):
                    val = tlm.get(key)
                    self._tlm_labels[key].configure(
                        text="--" if val is None else fmt.format(val)
                    )
            elif kind == "statustext":
                self._append_widget(self.msg_text, ev["text"], top=True)
            elif kind == "status":
                st = ev["data"]
                s_txt = "RUNNING" if st["scout_running"] else (
                    f"STOPPED (exit {st['scout_code']})" if st["scout_code"] is not None else "STOPPED"
                )
                m_txt = "RUNNING" if st["mission_running"] else (
                    f"STOPPED (exit {st['mission_code']})" if st["mission_code"] is not None else "STOPPED"
                )
                self.scout_status_lbl.configure(
                    text=f"Status: {s_txt}",
                    foreground="#1a7f37" if st["scout_running"] else "#cf222e",
                )
                self.mission_status_lbl.configure(
                    text=f"Status: {m_txt}",
                    foreground="#1a7f37" if st["mission_running"] else "#cf222e",
                )
            elif kind == "log":
                d = ev["data"]
                target_widget = (
                    self.scout_log_text
                    if d["target"] == rc.TARGET_SCOUT
                    else self.mission_log_text
                )
                self._append_widget(target_widget, d["line"])
            elif kind == "ack":
                d = ev["data"]
                tag = "OK" if d["ok"] else "ERR"
                self._set_note(f"[Bridge {tag}] {d['note']}")
            elif kind in ("error", "info"):
                self._set_note(ev["text"])

        now = time.time()
        if self.bridge is None:
            self.fc_lbl.configure(text="Pixhawk: Disconnected", foreground="gray")
            self.pi_lbl.configure(text="Pi Bridge (192): Offline", foreground="gray")
        else:
            fc_ok = (now - self._last_fc_hb) < 3.5
            pi_ok = (now - self._last_pi_hb) < 3.5
            self.fc_lbl.configure(
                text="Pixhawk: Online" if fc_ok else "Pixhawk: Waiting...",
                foreground="#1a7f37" if fc_ok else "#9a6700",
            )
            self.pi_lbl.configure(
                text="Pi Bridge (192): Online" if pi_ok else "Pi Bridge (192): Offline",
                foreground="#1a7f37" if pi_ok else "#cf222e",
            )

        self.root.after(100, self._poll_events)

    def _on_close(self) -> None:
        if self.bridge is not None:
            self.bridge.stop()
        self.root.destroy()


def main() -> None:
    root = tk.Tk()
    GroundLauncherApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
