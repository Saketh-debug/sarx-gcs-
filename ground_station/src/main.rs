//! SARX Drone — Ground Station Launcher (Rust / egui).
//!
//! Opens the Ground ESP32 (DroneBridge) serial port once, forwards all MAVLink
//! traffic to Mission Planner on UDP 127.0.0.1:14550, and provides a native
//! GPU-accelerated interface to start/stop `pi_scout_runner.py` and `saketh.py`
//! on the Raspberry Pi while streaming live console output over MAVLink 2 TUNNEL.

mod app;
mod bridge;
mod codec;

use app::GroundLauncherApp;
use eframe::egui;

fn main() -> eframe::Result<()> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("SARX Drone — Ground Station Launcher")
            .with_inner_size([1160.0, 820.0])
            .with_min_inner_size([940.0, 680.0]),
        ..Default::default()
    };

    eframe::run_native(
        "SARX Drone — Ground Station Launcher",
        options,
        Box::new(|cc| Ok(Box::new(GroundLauncherApp::new(cc)))),
    )
}

