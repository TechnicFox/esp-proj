use eframe::egui;
use log::{error, info, warn};
use serde::{Deserialize, Serialize};
use serialport::{SerialPort, SerialPortType};
use std::io::{BufRead, BufReader};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

const YDOTOTOOL: &str = "ydotool";

// Local telemetry types matching the firmware's JSON schema
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TelemetryFrame {
    pub v: u8,
    pub seq: u32,
    pub t_us: u64,
    pub calibrated: bool,
    pub palm: SensorSample,
    pub fingers: [SensorSample; 5],
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[repr(u8)]
pub enum SensorStatus {
    Ready = 0,
    Missing = 1,
    Error = 2,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Attitude {
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SensorSample {
    pub status: SensorStatus,
    pub attitude: Attitude,
}

struct AppState {
    connected: AtomicBool,
    port: Mutex<Option<String>>,
    latest_frame: Mutex<Option<TelemetryFrame>>,
    log: Mutex<Vec<String>>,
}

impl Default for AppState {
    fn default() -> Self {
        Self {
            connected: AtomicBool::new(false),
            port: Mutex::new(None),
            latest_frame: Mutex::new(None),
            log: Mutex::new(Vec::new()),
        }
    }
}

impl AppState {
    fn add_log(&self, msg: String) {
        let mut log = self.log.lock().unwrap();
        let timestamp = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap_or_default()
            .as_secs();
        // Simple timestamp without chrono dependency
        log.push(format!("[{}] {}", timestamp, msg));
        if log.len() > 100 {
            log.remove(0);
        }
    }
}

struct MyApp {
    state: Arc<AppState>,
}

impl MyApp {
    fn new(state: Arc<AppState>) -> Self {
        Self { state }
    }

    fn ui(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        egui::CentralPanel::default().show(ctx, |ui| {
            ui.heading("BIHMO Air Hand Tracker");

            ui.separator();

            // Connection panel
            ui.group(|ui| {
                ui.label("Connection");

                // Refresh button
                if ui.button("Refresh Ports").clicked() {
                    // list_serial_ports() is called fresh each frame
                }

                if !self.state.connected.load(Ordering::SeqCst) {
                    let ports = list_serial_ports();

                    if ports.is_empty() {
                        ui.colored_label(
                            egui::Color32::YELLOW,
                            "No serial ports found. Is the device connected?",
                        );
                        ui.label("Try: sudo usermod -aG dialout $USER (then log out/in)");
                    } else {
                        ui.label(format!("Found {} port(s):", ports.len()));

                        // Extract just the device path from "path (description)" strings
                        let port_paths: Vec<String> = ports
                            .iter()
                            .filter_map(|p| p.split(" (").next().map(|s| s.to_string()))
                            .collect();

                        // Vertical list of selectable port buttons (more reliable than ComboBox)
                        let mut selected_path = self.state.port.lock().unwrap().clone();
                        ui.vertical(|ui| {
                            for p in &port_paths {
                                let is_selected = selected_path.as_deref() == Some(p);
                                if ui.selectable_label(is_selected, p).clicked() {
                                    selected_path = Some(p.clone());
                                    self.state.port.lock().unwrap().replace(p.clone());
                                }
                            }
                        });

                        let connect_enabled = selected_path.is_some();
                        if ui.add_enabled(connect_enabled, egui::Button::new("Connect")).clicked() {
                            if let Some(port) = selected_path {
                                self.connect_serial(port);
                            }
                        }
                    }
                } else {
                    let connected_port = self.state.port.lock().unwrap().clone();
                    ui.label(format!(
                        "Connected to {}",
                        connected_port.as_deref().unwrap_or("")
                    ));
                    if ui.button("Disconnect").clicked() {
                        self.disconnect_serial();
                    }
                }
            });

            ui.separator();

            // Telemetry display
            let frame_opt = self.state.latest_frame.lock().unwrap().clone();
            if let Some(frame) = frame_opt {
                let palm = &frame.palm;
                let ready = palm.status == SensorStatus::Ready;
                let index_ready = frame
                    .fingers
                    .get(0)
                    .map_or(false, |f| f.status == SensorStatus::Ready);

                ui.group(|ui| {
                    ui.label("Palm Attitude");
                    ui.colored_label(
                        if ready {
                            egui::Color32::GREEN
                        } else {
                            egui::Color32::RED
                        },
                        format!(
                            "Roll: {:.3} rad  Pitch: {:.3} rad  Yaw: {:.3} rad",
                            palm.attitude.roll, palm.attitude.pitch, palm.attitude.yaw
                        ),
                    );
                    ui.label(format!(
                        "Index finger: {}",
                        if index_ready { "READY (click)" } else { "not ready" }
                    ));
                });

                // Mouse pointer visualization
                ui.group(|ui| {
                    ui.label("Pointer");
                    let (x, y) = if ready {
                        let cx = (palm.attitude.roll * 50.0 + 50.0).clamp(0.0, 100.0);
                        let cy = (50.0 - palm.attitude.pitch * 50.0).clamp(0.0, 100.0);
                        (cx, cy)
                    } else {
                        (50.0, 50.0)
                    };
                    let rect = egui::Rect::from_center_size(
                        ui.cursor().center(),
                        egui::vec2(200.0, 200.0),
                    );
                    ui.painter().rect_filled(rect, 4.0, egui::Color32::from_black_alpha(40));
                    let pointer_pos = egui::pos2(rect.min.x + x / 100.0 * rect.width(), rect.min.y + y / 100.0 * rect.height());
                    let color = if index_ready { egui::Color32::RED } else { egui::Color32::GREEN };
                    ui.painter().circle_filled(pointer_pos, 8.0, color);
                });
            } else {
                ui.label("No telemetry data received yet");
            }

            ui.separator();

            // Log panel
            ui.group(|ui| {
                ui.label("Log");
                let log = self.state.log.lock().unwrap();
                for entry in log.iter().rev() {
                    ui.label(entry);
                }
            });
        });

        ctx.request_repaint_after(Duration::from_millis(50));
    }

    fn connect_serial(&self, port_name: String) {
        if self.state.connected.load(Ordering::SeqCst) {
            return;
        }

        match serialport::new(&port_name, 115200)
            .timeout(Duration::from_millis(100))
            .open()
        {
            Ok(port) => {
                self.state.connected.store(true, Ordering::SeqCst);
                *self.state.port.lock().unwrap() = Some(port_name.clone());
                self.state.add_log(format!("Connected to {}", port_name));

                let state_clone = self.state.clone();
                thread::spawn(move || {
                    if let Err(e) = telemetry_reader_loop(port, state_clone) {
                        error!("telemetry reader loop ended: {}", e);
                    }
                });
            }
            Err(e) => {
                error!("failed to open {}: {}", port_name, e);
                self.state.add_log(format!("Failed to open {}: {}", port_name, e));
            }
        }
    }

    fn disconnect_serial(&self) {
        self.state.connected.store(false, Ordering::SeqCst);
        *self.state.port.lock().unwrap() = None;
        self.state.add_log("Disconnected".to_string());
    }
}

impl eframe::App for MyApp {
    fn update(&mut self, ctx: &egui::Context, frame: &mut eframe::Frame) {
        self.ui(ctx, frame);
    }
}

fn list_serial_ports() -> Vec<String> {
    match serialport::available_ports() {
        Ok(ports) => {
            info!("Discovered {} serial port(s)", ports.len());
            for p in &ports {
                info!("  Port: {} type={:?}", p.port_name, p.port_type);
            }
            ports
                .iter()
                .filter_map(|p| match &p.port_type {
                    SerialPortType::UsbPort(info) => {
                        Some(format!(
                            "{} ({} {})",
                            p.port_name,
                            info.manufacturer.as_deref().unwrap_or(""),
                            info.product.as_deref().unwrap_or("")
                        ))
                    }
                    SerialPortType::PciPort => Some(format!("{} (PCI)", p.port_name)),
                    SerialPortType::BluetoothPort => Some(format!("{} (Bluetooth)", p.port_name)),
                    _ => Some(p.port_name.clone()),
                })
                .collect()
        }
        Err(e) => {
            error!("failed to list serial ports: {}", e);
            vec![]
        }
    }
}

fn telemetry_reader_loop(
    port: Box<dyn SerialPort>,
    state: Arc<AppState>,
) -> Result<(), Box<dyn std::error::Error>> {
    let mut reader = BufReader::new(port);
    let mut buf = String::new();

    info!("telemetry reader started");

    while state.connected.load(Ordering::SeqCst) {
        buf.clear();
        match reader.read_line(&mut buf) {
            Ok(0) => continue,
            Ok(_) => {
                let trimmed = buf.trim();
                if trimmed.is_empty() {
                    continue;
                }
                match serde_json::from_str::<TelemetryFrame>(trimmed) {
                    Ok(frame) => {
                        if let Some(cmd) = frame_to_mouse(&frame) {
                            if let Err(e) = inject_mouse(cmd) {
                                warn!("ydotool injection failed: {}", e);
                            }
                        }
                        state.latest_frame.lock().unwrap().replace(frame);
                    }
                    Err(e) => {
                        warn!("failed to parse telemetry frame: {}", e);
                    }
                }
            }
            Err(e) => {
                error!("serial read error: {}", e);
                break;
            }
        }
    }

    info!("telemetry reader stopped");
    Ok(())
}

/// Convert a telemetry frame into a mouse command.
fn frame_to_mouse(frame: &TelemetryFrame) -> Option<MouseCommand> {
    let palm = &frame.palm;
    if palm.status != SensorStatus::Ready {
        return None;
    }

    let roll = palm.attitude.roll;
    let pitch = palm.attitude.pitch;

    let gain = 30.0;
    let dead_zone = 0.05;

    let x = if roll.abs() > dead_zone {
        (roll * gain).clamp(-127.0, 127.0) as i32
    } else {
        0
    };
    let y = if pitch.abs() > dead_zone {
        (-(pitch) * gain).clamp(-127.0, 127.0) as i32
    } else {
        0
    };

    let left_click = frame.fingers.get(0).map_or(false, |f| {
        f.status == SensorStatus::Ready
    });

    if x == 0 && y == 0 && !left_click {
        return None;
    }

    Some(MouseCommand { x, y, wheel: 0, left_click })
}

/// Mouse command derived from telemetry.
#[derive(Debug, Clone)]
struct MouseCommand {
    x: i32,
    y: i32,
    wheel: i32,
    left_click: bool,
}

/// Inject a mouse command via ydotool.
fn inject_mouse(cmd: MouseCommand) -> Result<(), Box<dyn std::error::Error>> {
    if cmd.x != 0 || cmd.y != 0 {
        let output = std::process::Command::new(YDOTOTOOL)
            .args(["mousemove", &cmd.x.to_string(), &cmd.y.to_string()])
            .output()?;
        if !output.status.success() {
            error!(
                "ydotool mousemove failed: {}",
                String::from_utf8_lossy(&output.stderr)
            );
        }
    }

    if cmd.left_click {
        let output = std::process::Command::new(YDOTOTOOL)
            .args(["click", "1"])
            .output()?;
        if !output.status.success() {
            error!(
                "ydotool click failed: {}",
                String::from_utf8_lossy(&output.stderr)
            );
        }
    }

    Ok(())
}

pub fn main() {
    env_logger::init();

    let state = Arc::new(AppState::default());
    let app = MyApp::new(state.clone());

    let native_options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size(egui::vec2(800.0, 600.0))
            .with_title("BIHMO Air Hand Tracker"),
        ..Default::default()
    };

    eframe::run_native(
        "BIHMO Air Hand Tracker",
        native_options,
        Box::new(|_cc| Ok(Box::new(app))),
    )
    .expect("failed to run eframe app");
}
