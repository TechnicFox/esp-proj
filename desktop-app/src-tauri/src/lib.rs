use eframe::egui;
use log::{error, info, warn};
use serde::{Deserialize, Serialize};
use serialport::{SerialPort, SerialPortType};
use std::io::{BufRead, BufReader};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

// ---------------------------------------------------------------------------
// Telemetry types (match firmware's JSON schema)
// ---------------------------------------------------------------------------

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

// ---------------------------------------------------------------------------
// Graph state
// ---------------------------------------------------------------------------

const MAX_HISTORY: usize = 500;

#[derive(Default)]
struct GraphState {
    history: Vec<TelemetryFrame>,
    // Layer visibility: [palm_roll, palm_pitch, palm_yaw, f1_roll, f1_pitch, f1_yaw, ... f5_yaw]
    layer_visible: [bool; 18],
}

impl GraphState {
    fn new() -> Self {
        let mut layer_visible = [false; 18];
        layer_visible[0] = true; // palm roll
        layer_visible[1] = true; // palm pitch
        layer_visible[2] = true; // palm yaw
        Self {
            history: Vec::new(),
            layer_visible,
        }
    }

    fn push(&mut self, frame: TelemetryFrame) {
        self.history.push(frame);
        if self.history.len() > MAX_HISTORY {
            self.history.remove(0);
        }
    }

    fn layer_data(&self, layer: usize) -> Option<(Vec<f64>, Vec<f64>)> {
        if self.history.is_empty() {
            return None;
        }
        let (xs, ys): (Vec<f64>, Vec<f64>) = self
            .history
            .iter()
            .enumerate()
            .filter_map(|(i, f)| {
                let val = match layer {
                    0 => f.palm.attitude.roll as f64,
                    1 => f.palm.attitude.pitch as f64,
                    2 => f.palm.attitude.yaw as f64,
                    3 => f.fingers[0].attitude.roll as f64,
                    4 => f.fingers[0].attitude.pitch as f64,
                    5 => f.fingers[0].attitude.yaw as f64,
                    6 => f.fingers[1].attitude.roll as f64,
                    7 => f.fingers[1].attitude.pitch as f64,
                    8 => f.fingers[1].attitude.yaw as f64,
                    9 => f.fingers[2].attitude.roll as f64,
                    10 => f.fingers[2].attitude.pitch as f64,
                    11 => f.fingers[2].attitude.yaw as f64,
                    12 => f.fingers[3].attitude.roll as f64,
                    13 => f.fingers[3].attitude.pitch as f64,
                    14 => f.fingers[3].attitude.yaw as f64,
                    15 => f.fingers[4].attitude.roll as f64,
                    16 => f.fingers[4].attitude.pitch as f64,
                    17 => f.fingers[4].attitude.yaw as f64,
                    _ => return None,
                };
                Some(((i as f64) * 0.01, val)) // 100 Hz
            })
            .unzip();
        if xs.is_empty() {
            None
        } else {
            Some((xs, ys))
        }
    }

    fn layer_name(layer: usize) -> &'static str {
        match layer {
            0 => "Palm Roll", 1 => "Palm Pitch", 2 => "Palm Yaw",
            3 => "F1 Roll", 4 => "F1 Pitch", 5 => "F1 Yaw",
            6 => "F2 Roll", 7 => "F2 Pitch", 8 => "F2 Yaw",
            9 => "F3 Roll", 10 => "F3 Pitch", 11 => "F3 Yaw",
            12 => "F4 Roll", 13 => "F4 Pitch", 14 => "F4 Yaw",
            15 => "F5 Roll", 16 => "F5 Pitch", 17 => "F5 Yaw",
            _ => "Unknown",
        }
    }

    fn layer_color(layer: usize) -> egui::Color32 {
        match layer {
            0 => egui::Color32::from_rgb(255, 50, 50),
            1 => egui::Color32::from_rgb(50, 255, 50),
            2 => egui::Color32::from_rgb(50, 50, 255),
            3 => egui::Color32::from_rgb(255, 150, 50),
            4 => egui::Color32::from_rgb(255, 50, 150),
            5 => egui::Color32::from_rgb(150, 50, 255),
            6 => egui::Color32::from_rgb(50, 255, 150),
            7 => egui::Color32::from_rgb(50, 150, 255),
            8 => egui::Color32::from_rgb(255, 255, 50),
            9 => egui::Color32::from_rgb(255, 50, 200),
            10 => egui::Color32::from_rgb(100, 255, 100),
            11 => egui::Color32::from_rgb(100, 100, 255),
            12 => egui::Color32::from_rgb(255, 100, 100),
            13 => egui::Color32::from_rgb(100, 255, 200),
            14 => egui::Color32::from_rgb(200, 100, 255),
            15 => egui::Color32::from_rgb(255, 150, 100),
            16 => egui::Color32::from_rgb(150, 255, 50),
            17 => egui::Color32::from_rgb(200, 200, 50),
            _ => egui::Color32::WHITE,
        }
    }
}

// ---------------------------------------------------------------------------
// App state
// ---------------------------------------------------------------------------

struct AppState {
    connected: AtomicBool,
    port: Mutex<Option<String>>,
    latest_frame: Mutex<Option<TelemetryFrame>>,
    log: Mutex<Vec<String>>,
    graph: Mutex<GraphState>,
}

impl Default for AppState {
    fn default() -> Self {
        Self {
            connected: AtomicBool::new(false),
            port: Mutex::new(None),
            latest_frame: Mutex::new(None),
            log: Mutex::new(Vec::new()),
            graph: Mutex::new(GraphState::new()),
        }
    }
}

impl AppState {
    fn add_log(&self, msg: String) {
        let mut log = self.log.lock().unwrap();
        let ts = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap_or_default()
            .as_secs();
        log.push(format!("[{}] {}", ts, msg));
        if log.len() > 100 {
            log.remove(0);
        }
    }
}

// ---------------------------------------------------------------------------
// UI
// ---------------------------------------------------------------------------

struct MyApp {
    state: Arc<AppState>,
}

impl MyApp {
    fn new(state: Arc<AppState>) -> Self {
        Self { state }
    }

    fn ui(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        // Top toolbar
        egui::TopBottomPanel::top("toolbar").show(ctx, |ui| {
            ui.heading("BIHMO Air Hand Tracker — Telemetry Graph");
            ui.separator();

            if self.state.connected.load(Ordering::SeqCst) {
                let port = self.state.port.lock().unwrap().clone();
                ui.label(format!("Connected to {}", port.as_deref().unwrap_or("")));
                if ui.button("Disconnect").clicked() {
                    self.disconnect_serial();
                }
            } else {
                ui.label("Not connected");
            }

            ui.separator();

            if ui.button("Refresh Ports").clicked() {
                // Ports are re-scanned each frame anyway
            }

            if !self.state.connected.load(Ordering::SeqCst) {
                let ports = match serialport::available_ports() {
                    Ok(ports) => ports
                        .iter()
                        .filter_map(|p| match &p.port_type {
                            SerialPortType::UsbPort(info) => Some(format!(
                                "{} ({} {})",
                                p.port_name,
                                info.manufacturer.as_deref().unwrap_or(""),
                                info.product.as_deref().unwrap_or("")
                            )),
                            SerialPortType::PciPort => Some(format!("{} (PCI)", p.port_name)),
                            SerialPortType::BluetoothPort => Some(format!("{} (Bluetooth)", p.port_name)),
                            _ => Some(p.port_name.clone()),
                        })
                        .collect(),
                    Err(e) => {
                        error!("failed to list serial ports: {}", e);
                        vec![]
                    }
                };

                if ports.is_empty() {
                    ui.colored_label(
                        egui::Color32::YELLOW,
                        "No serial ports found. Is the device connected?",
                    );
                } else {
                    ui.label(format!("Found {} port(s):", ports.len()));
                    let port_paths: Vec<String> = ports
                        .iter()
                        .filter_map(|p| p.split(" (").next().map(|s| s.to_string()))
                        .collect();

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
            }
        });

        // Main area: layers + graph
        egui::CentralPanel::default().show(ctx, |ui| {
            ui.columns(2, |columns| {
                // Left column
                columns[0].group(|ui| {
                    ui.heading("Layers");

                    let mut graph = self.state.graph.lock().unwrap();
                    egui::Grid::new("layer_grid").show(ui, |ui| {
                        for layer in 0..18 {
                            let visible = &mut graph.layer_visible[layer];
                            ui.checkbox(visible, GraphState::layer_name(layer));
                            if (layer + 1) % 3 == 0 {
                                ui.end_row();
                            }
                        }
                    });

                    ui.separator();
                    ui.heading("Current Values");

                    if let Some(frame) = self.state.latest_frame.lock().unwrap().clone() {
                        let palm = &frame.palm;
                        ui.label(format!(
                            "Palm:  roll={:.4}  pitch={:.4}  yaw={:.4}",
                            palm.attitude.roll, palm.attitude.pitch, palm.attitude.yaw
                        ));
                        for (i, f) in frame.fingers.iter().enumerate() {
                            ui.label(format!(
                                "F{}:   roll={:.4}  pitch={:.4}  yaw={:.4}",
                                i + 1,
                                f.attitude.roll,
                                f.attitude.pitch,
                                f.attitude.yaw
                            ));
                        }
                        ui.label(format!("Seq: {}", frame.seq));
                        ui.label(format!("t_us: {}", frame.t_us));
                    } else {
                        ui.label("No telemetry yet");
                    }
                });

                // Right column: graph
                columns[1].group(|ui| {
                    ui.heading("Attitude Graph");

                    let graph = self.state.graph.lock().unwrap();

                    if graph.history.is_empty() {
                        ui.label("No telemetry data yet");
                    } else {
                        egui_plot::Plot::new("attitude_plot")
                            .view_aspect(2.0)
                            .show(ui, |plot_ui| {
                                for layer in 0..18 {
                                    if !graph.layer_visible[layer] {
                                        continue;
                                    }
                                    if let Some((xs, ys)) = graph.layer_data(layer) {
                                        let points: Vec<[f64; 2]> = xs
                                            .iter()
                                            .zip(ys.iter())
                                            .map(|(x, y)| [*x, *y])
                                            .collect();
                                        let line = egui_plot::Line::new(
                                            egui_plot::PlotPoints::from(points),
                                        )
                                        .color(GraphState::layer_color(layer))
                                        .name(GraphState::layer_name(layer));
                                        plot_ui.line(line);
                                    }
                                }
                            });
                    }
                });
            });
        });

        // Bottom log panel
        egui::TopBottomPanel::bottom("log").show(ctx, |ui| {
            ui.heading("Log");
            egui::ScrollArea::vertical().max_height(150.0).show(ui, |ui| {
                let log = self.state.log.lock().unwrap();
                for entry in log.iter().rev() {
                    ui.monospace(entry);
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

// ---------------------------------------------------------------------------
// Serial reader thread
// ---------------------------------------------------------------------------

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
                        state
                            .latest_frame
                            .lock()
                            .unwrap()
                            .replace(frame.clone());
                        state.graph.lock().unwrap().push(frame);
                    }
                    Err(e) => {
                        warn!("failed to parse telemetry frame: {}", e);
                    }
                }
            }
            Err(e) => {
                let msg = e.to_string();
                if msg.contains("timed out") || msg.contains("Timeout") {
                    continue;
                }
                error!("serial read error: {}", e);
                break;
            }
        }
    }

    info!("telemetry reader stopped");
    Ok(())
}

// ---------------------------------------------------------------------------
// Entry point
// ---------------------------------------------------------------------------

pub fn main() {
    env_logger::init();

    let state = Arc::new(AppState::default());
    let app = MyApp::new(state.clone());

    let native_options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size(egui::vec2(1200.0, 800.0))
            .with_title("BIHMO Air Hand Tracker — Telemetry Graph"),
        ..Default::default()
    };

    eframe::run_native(
        "BIHMO Air Hand Tracker",
        native_options,
        Box::new(|_cc| Ok(Box::new(app))),
    )
    .expect("failed to run eframe app");
}
