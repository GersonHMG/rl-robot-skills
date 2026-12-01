//! Debug screen: a native window (egui) that opens with the engine. It draws
//! the field with the robot, its heading, the ball and the current target,
//! and has a record button that sends the console's `rec` / `rec stop`.
//! Manual mode drives the robot from the keyboard: W/S forward/back, A/D
//! left/right, Q/E turn left/right (robot frame). The Filter panel turns the
//! velocity Kalman filter on/off and tunes it (console `kf`). A script's
//! declared `params()` become input fields; Play checks them and sends
//! `rhai <file> -- name=value ...`. The Vision panel sets the multicast
//! group / port / network card (console `vision`) and lists every robot
//! seen, to check the feed is arriving.

use crate::config::{Config, KalmanConfig, OutputKind, Team};
use crate::control::Waypoint;
use crate::script::{self, Kind, Param};
use crate::vision::{RobotObs, SharedVision};
use eframe::egui::{self, Color32, Pos2, Stroke, Vec2};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc, Mutex};
use std::time::Duration;

/// What the control loop shows, rewritten every tick.
#[derive(Clone, Default)]
pub struct State {
    pub robot: Option<RobotObs>,
    pub ball: Option<(f64, f64)>,
    pub target: Option<Waypoint>,
    pub mode: &'static str,
    /// Current output, e.g. "serial COM3 @ 460800".
    pub radio: String,
    /// Robots that answered over the serial radio, one line each.
    pub replies: Vec<String>,
    /// The robot we drive: radio id, and vision team + id.
    pub radio_id: u32,
    pub team: &'static str,
    pub robot_id: u32,
    /// Path of the running Rhai script.
    pub script: Option<String>,
    /// File name of the active recording.
    pub recording: Option<String>,
}

pub type SharedState = Arc<Mutex<State>>;

struct Screen {
    state: SharedState,
    /// The console's input: lines sent here run like typed ones.
    commands: mpsc::Sender<String>,
    /// Cleared when the engine stops; the window then closes.
    running: Arc<AtomicBool>,
    /// Radio id field in the Radio window.
    id_field: String,
    /// Name for the next recording (empty = timestamp).
    rec_name: String,
    color: Color32,
    half_length: f32,
    half_width: f32,
    /// Radio window and its fields.
    show_radio: bool,
    kind: OutputKind,
    port: String,
    baud: String,
    grsim_addr: String,
    ports: Vec<String>,
    /// Rhai script picked with "Open script".
    script_path: Option<String>,
    /// Its declared parameters, their values as text (same order), and the
    /// parameter window.
    params: Vec<Param>,
    values: Vec<String>,
    show_params: bool,
    /// Cannot read the script, or values to fix before it can run.
    script_error: Option<String>,
    /// Keyboard driving: on/off, speeds (m/s, rad/s), and whether a key was held last frame.
    manual: bool,
    manual_speed: f64,
    manual_omega: f64,
    driving: bool,
    /// Vision panel and its fields.
    vision: SharedVision,
    show_vision: bool,
    vision_addr: String,
    vision_port: String,
    vision_iface: String,
    /// Kalman filter panel and its values.
    show_filter: bool,
    kf: KalmanConfig,
}

fn serial_ports() -> Vec<String> {
    serialport::available_ports().unwrap_or_default().into_iter().map(|p| p.port_name).collect()
}

/// Opens the window; returns when it is closed.
pub fn run(cfg: &Config, state: SharedState, vision: SharedVision, commands: mpsc::Sender<String>, running: Arc<AtomicBool>) -> Result<(), String> {
    let (l, w) = (cfg.control.field_half_length, cfg.control.field_half_width);
    let screen = Screen {
        state,
        commands,
        running,
        id_field: cfg.radio_id.unwrap_or(cfg.robot_id).to_string(),
        rec_name: String::new(),
        color: if cfg.team == Team::Blue { Color32::from_rgb(58, 123, 255) } else { Color32::from_rgb(245, 208, 0) },
        half_length: if l > 0.0 { l as f32 } else { 4.5 },
        half_width: if w > 0.0 { w as f32 } else { 3.0 },
        show_radio: false,
        kind: cfg.output.kind,
        port: cfg.output.serial_port.clone(),
        baud: cfg.output.baud_rate.to_string(),
        grsim_addr: cfg.output.grsim_addr.clone(),
        ports: Vec::new(),
        script_path: None,
        params: Vec::new(),
        values: Vec::new(),
        show_params: false,
        script_error: None,
        manual: false,
        manual_speed: cfg.control.max_speed.min(0.5),
        manual_omega: cfg.control.max_omega.min(2.0),
        driving: false,
        vision,
        show_vision: false,
        vision_addr: cfg.vision.multicast_addr.clone(),
        vision_port: cfg.vision.port.to_string(),
        vision_iface: cfg.vision.interface.clone(),
        show_filter: false,
        kf: cfg.vision.kalman,
    };
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_title("small_engine").with_inner_size([900.0, 650.0]),
        ..Default::default()
    };
    eframe::run_native("small_engine", options, Box::new(|_| Ok(Box::new(screen)))).map_err(|e| e.to_string())
}

impl Screen {
    /// (Re)reads the script's `params()`. Values already typed are kept for
    /// parameters that still exist; new ones start at their default.
    fn load_params(&mut self) {
        let Some(path) = &self.script_path else { return };
        let old: std::collections::HashMap<String, String> =
            self.params.iter().map(|p| p.name.clone()).zip(self.values.drain(..)).collect();
        self.script_error = None;
        self.params = match script::read_params(path) {
            Ok(params) => params,
            Err(e) => {
                self.script_error = Some(e);
                self.show_params = true;
                Vec::new()
            }
        };
        self.values = self
            .params
            .iter()
            .map(|p| {
                let default = p.default.clone().unwrap_or_else(|| if p.kind == Kind::Bool { "false".into() } else { String::new() });
                old.get(&p.name).cloned().unwrap_or(default)
            })
            .collect();
    }

    /// Checks the values and starts (or restarts) the script.
    fn start_script(&mut self) {
        let Some(path) = self.script_path.clone() else { return };
        if self.script_error.is_some() {
            self.show_params = true;
            return;
        }
        if self.params.iter().zip(&self.values).any(|(p, v)| script::check(p, v).is_err()) {
            self.script_error = Some("fix the values marked in red".into());
            self.show_params = true;
            return;
        }
        let mut cmd = format!("rhai {path}");
        if !self.params.is_empty() {
            cmd += " --";
            for (p, v) in self.params.iter().zip(&self.values) {
                cmd += &format!(" {}={}", p.name, v.trim());
            }
        }
        let _ = self.commands.send(cmd);
    }

    /// Keyboard driving. While keys are held a short timed `vel` is sent
    /// every frame, so the robot stops by itself if the window stalls or
    /// loses focus; releasing every key sends `stop`.
    fn drive(&mut self, ctx: &egui::Context) {
        use egui::Key;
        if ctx.egui_wants_keyboard_input() {
            return; // typing in a text field
        }
        let axis = |plus: Key, minus: Key| ctx.input(|i| i.key_down(plus) as i32 - i.key_down(minus) as i32) as f64;
        let (vx, vy, w) = (
            axis(Key::W, Key::S) * self.manual_speed,
            axis(Key::A, Key::D) * self.manual_speed,
            axis(Key::Q, Key::E) * self.manual_omega,
        );
        if vx != 0.0 || vy != 0.0 || w != 0.0 {
            if !self.driving {
                let _ = self.commands.send("stop".into()); // aborts a running script
            }
            let _ = self.commands.send(format!("drive {vx} {vy} {w}")); // works without vision
            self.driving = true;
        } else if self.driving {
            let _ = self.commands.send("stop".into());
            self.driving = false;
        }
    }
}

impl eframe::App for Screen {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        if !self.running.load(Ordering::SeqCst) {
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }
        let s = self.state.lock().unwrap().clone();
        self.color = if s.team == "yellow" { Color32::from_rgb(245, 208, 0) } else { Color32::from_rgb(58, 123, 255) };

        egui::Panel::top("bar").show(ui, |ui| {
            ui.horizontal(|ui| {
                let recording = s.recording.is_some();
                let button = if recording {
                    egui::Button::new(egui::RichText::new("Stop recording").color(Color32::WHITE)).fill(Color32::from_rgb(200, 40, 40))
                } else {
                    egui::Button::new("Record")
                };
                let mut start = false;
                if !recording {
                    let field = ui.add(
                        egui::TextEdit::singleline(&mut self.rec_name).hint_text("recording name").desired_width(140.0),
                    );
                    start = field.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
                }
                if ui.add(button).clicked() || start {
                    let cmd = match self.rec_name.trim() {
                        _ if recording => "rec stop".to_string(),
                        "" => "rec".to_string(),
                        name => format!("rec {name}"),
                    };
                    let _ = self.commands.send(cmd);
                }
                let mut info = match s.robot {
                    Some(r) => format!(
                        "{} {} (radio {})  x {:.3}  y {:.3}  θ {:.3}  v ({:.2}, {:.2}, {:.2})",
                        s.team, s.robot_id, s.radio_id, r.x, r.y, r.theta, r.vx, r.vy, r.omega
                    ),
                    None => format!("{} {} not seen: holding still (radio {})", s.team, s.robot_id, s.radio_id),
                };
                info += &format!("  |  {}", s.mode);
                if let Some(name) = &s.recording {
                    info += &format!("  |  recording {name}");
                }
                ui.separator();
                if ui.button("Open script").clicked() {
                    if let Some(p) = rfd::FileDialog::new().add_filter("Rhai script", &["rhai"]).pick_file() {
                        self.script_path = Some(p.display().to_string());
                        self.params.clear();
                        self.values.clear();
                        self.load_params();
                        self.show_params |= !self.params.is_empty();
                    }
                }
                if let Some(path) = self.script_path.clone() {
                    let name = std::path::Path::new(&path).file_name().unwrap_or_default().to_string_lossy().into_owned();
                    let running = s.script.as_deref() == Some(path.as_str());
                    ui.label(name).on_hover_text(&path);
                    if running {
                        if ui.button("Stop").clicked() {
                            let _ = self.commands.send("stop".into());
                        }
                    } else if ui.button("Play").clicked() {
                        self.load_params();
                        self.start_script();
                    }
                    // Re-reads the file from disk and starts it over.
                    if ui.button("Reload").on_hover_text("re-read the file and restart it").clicked() {
                        self.load_params();
                        self.start_script();
                    }
                    if ui.button(format!("Params ({})", self.params.len())).on_hover_text("script parameters").clicked() {
                        self.show_params = !self.show_params;
                    }
                }
                ui.separator();
                if ui.checkbox(&mut self.manual, "Manual").on_hover_text("M toggles. W/S forward/back, A/D left/right, Q/E turn").changed()
                    && !self.manual
                    && self.driving
                {
                    let _ = self.commands.send("stop".into());
                    self.driving = false;
                }
                if self.manual {
                    ui.add(egui::DragValue::new(&mut self.manual_speed).range(0.0..=5.0).speed(0.05).suffix(" m/s"));
                    ui.add(egui::DragValue::new(&mut self.manual_omega).range(0.0..=20.0).speed(0.1).suffix(" rad/s"));
                }
                ui.separator();
                if ui.button("Vision").on_hover_text("vision address / port, robots seen").clicked() {
                    self.show_vision = !self.show_vision;
                }
                if ui.button("Filter").on_hover_text("velocity Kalman filter").clicked() {
                    self.show_filter = !self.show_filter;
                }
                if ui.button("Radio").clicked() {
                    self.show_radio = !self.show_radio;
                    self.ports = serial_ports();
                }
                ui.monospace(info);
            });
        });

        let mut open = self.show_radio;
        egui::Window::new("Radio").open(&mut open).resizable(false).show(&ctx, |ui| {
            ui.label(format!("current: {}, radio id {}", s.radio, s.radio_id));
            ui.horizontal(|ui| {
                ui.label("radio id").on_hover_text("0-5, the switches on the robot board. The vision robot is picked in the Vision panel (Track)");
                ui.add_sized([50.0, 20.0], egui::TextEdit::singleline(&mut self.id_field));
                if ui.button("Set").on_hover_text("stops the current robot, then switches").clicked() {
                    let _ = self.commands.send(format!("id {} {} {}", self.id_field.trim(), s.team, s.robot_id));
                }
            });
            ui.separator();
            ui.horizontal(|ui| {
                ui.radio_value(&mut self.kind, OutputKind::Serial, "serial");
                ui.radio_value(&mut self.kind, OutputKind::Grsim, "grSim");
                ui.radio_value(&mut self.kind, OutputKind::None, "none");
            });
            match self.kind {
                OutputKind::Serial => {
                    ui.horizontal(|ui| {
                        ui.label("port");
                        ui.add(egui::TextEdit::singleline(&mut self.port).desired_width(90.0));
                        egui::ComboBox::from_id_salt("ports").selected_text("detected").show_ui(ui, |ui| {
                            for p in &self.ports {
                                ui.selectable_value(&mut self.port, p.clone(), p);
                            }
                        });
                        if ui.button("Refresh").clicked() {
                            self.ports = serial_ports();
                        }
                    });
                    ui.horizontal(|ui| {
                        ui.label("baud");
                        ui.add(egui::TextEdit::singleline(&mut self.baud).desired_width(90.0));
                    });
                }
                OutputKind::Grsim => {
                    ui.horizontal(|ui| {
                        ui.label("address");
                        ui.text_edit_singleline(&mut self.grsim_addr);
                    });
                }
                OutputKind::None => {}
            }
            if ui.button("Apply").clicked() {
                let cmd = match self.kind {
                    OutputKind::Serial => format!("radio serial {} {}", self.port.trim(), self.baud.trim()),
                    OutputKind::Grsim => format!("radio grsim {}", self.grsim_addr.trim()),
                    OutputKind::None => "radio none".into(),
                };
                let _ = self.commands.send(cmd);
            }
            if s.radio.starts_with("serial") {
                ui.separator();
                if s.replies.is_empty() {
                    ui.colored_label(Color32::from_rgb(255, 90, 90), "no telemetry: no robot answered");
                }
                for l in &s.replies {
                    ui.monospace(l);
                }
            }
        });
        self.show_radio = open;

        let mut open = self.show_params && self.script_path.is_some();
        let mut run = false;
        let red = Color32::from_rgb(255, 90, 90);
        egui::Window::new("Script parameters").open(&mut open).resizable(false).show(&ctx, |ui| {
            if let Some(e) = &self.script_error {
                ui.colored_label(red, e);
            }
            if self.params.is_empty() && self.script_error.is_none() {
                ui.label("this script declares no parameters (fn params())");
            }
            egui::Grid::new("params").num_columns(3).show(ui, |ui| {
                for (p, v) in self.params.iter().zip(self.values.iter_mut()) {
                    let label = ui.label(&p.name);
                    if !p.help.is_empty() {
                        label.on_hover_text(&p.help);
                    }
                    match p.kind {
                        Kind::Bool => {
                            let mut b = v.trim() == "true";
                            if ui.checkbox(&mut b, "").changed() {
                                *v = b.to_string();
                            }
                        }
                        Kind::Choice => {
                            let shown = if v.is_empty() { "select...".to_string() } else { v.clone() };
                            egui::ComboBox::from_id_salt(format!("param_{}", p.name)).selected_text(shown).show_ui(ui, |ui| {
                                for o in &p.options {
                                    ui.selectable_value(v, o.clone(), o);
                                }
                            });
                        }
                        Kind::Float | Kind::Int => {
                            ui.add(egui::TextEdit::singleline(v).desired_width(80.0).hint_text(p.range()));
                        }
                    }
                    match script::check(p, v) {
                        Ok(_) => ui.weak(p.range()),
                        Err(e) => ui.colored_label(red, e),
                    };
                    ui.end_row();
                }
            });
            if ui.button("Run").on_hover_text("check the values and (re)start the script").clicked() {
                run = true;
            }
        });
        if self.script_path.is_some() {
            self.show_params = open;
        }
        if run {
            self.load_params();
            self.start_script();
        }

        let mut open = self.show_vision;
        egui::Window::new("Vision").open(&mut open).resizable(false).show(&ctx, |ui| {
            let v = self.vision.lock().unwrap().clone();
            let (green, red) = (Color32::from_rgb(90, 200, 90), Color32::from_rgb(255, 90, 90));
            ui.label(format!("current: {}", v.net.as_ref().map(|n| n.to_string()).unwrap_or_default()));
            egui::Grid::new("vision_net").show(ui, |ui| {
                for (name, value, tip) in [
                    ("group", &mut self.vision_addr, "multicast group, SSL-Vision default 224.5.23.2"),
                    ("port", &mut self.vision_port, "SSL-Vision 10006, grSim 10020"),
                    ("interface", &mut self.vision_iface, "IP of the network card on the vision network, 0.0.0.0 = default"),
                ] {
                    ui.label(name).on_hover_text(tip);
                    ui.add_sized([130.0, 20.0], egui::TextEdit::singleline(value));
                    ui.end_row();
                }
            });
            if ui.button("Apply").clicked() {
                let cmd = format!("vision {} {} {}", self.vision_addr.trim(), self.vision_port.trim(), self.vision_iface.trim());
                let _ = self.commands.send(cmd);
            }
            if let Some(e) = &v.error {
                ui.colored_label(red, e);
            }
            ui.separator();
            match v.last_packet.map(|t| t.elapsed().as_secs_f64()) {
                Some(age) if age < 1.0 => ui.colored_label(green, format!("receiving ({} packets)", v.packets)),
                Some(age) => ui.colored_label(red, format!("no packets for {age:.0} s")),
                None => ui.colored_label(red, "no packets yet"),
            };
            if v.seen.is_empty() {
                ui.weak("no robots seen");
                return;
            }
            egui::Grid::new("vision_seen").striped(true).show(ui, |ui| {
                for h in ["team", "id", "x", "y", "cam", "age", ""] {
                    ui.strong(h);
                }
                ui.end_row();
                for ((team, id), r) in &v.seen {
                    let age = r.at.elapsed().as_secs_f64();
                    let ours = *team == s.team && *id == s.robot_id;
                    let cells = [team.to_string(), id.to_string(), format!("{:.3}", r.x), format!("{:.3}", r.y), r.camera.to_string(), format!("{age:.1} s")];
                    for c in cells {
                        let mut text = egui::RichText::new(c).monospace();
                        if ours {
                            text = text.strong().color(self.color); // the robot we drive
                        }
                        if age > 1.0 {
                            text = text.weak();
                        }
                        ui.label(text);
                    }
                    if ours {
                        ui.label("driven");
                    } else if ui.small_button("Track").on_hover_text("drive this robot (with the current radio id)").clicked() {
                        let _ = self.commands.send(format!("id {} {team} {id}", s.radio_id));
                    }
                    ui.end_row();
                }
            });
        });
        self.show_vision = open;

        let mut open = self.show_filter;
        egui::Window::new("Kalman filter").open(&mut open).resizable(false).show(&ctx, |ui| {
            let k = &mut self.kf;
            if ui.checkbox(&mut k.enabled, "enabled").on_hover_text("off: raw finite differences").changed() {
                let _ = self.commands.send(if k.enabled { "kf on" } else { "kf off" }.into());
            }
            let mut changed = false;
            egui::Grid::new("kf").show(ui, |ui| {
                let rows = [
                    ("q_pos", &mut k.q_pos, 0.05, " m/s²", "acceleration noise: higher follows faster, noisier"),
                    ("r_pos", &mut k.r_pos, 0.0002, " m", "vision position noise: higher is smoother, more lag"),
                    ("q_theta", &mut k.q_theta, 0.2, " rad/s²", "angular acceleration noise"),
                    ("r_theta", &mut k.r_theta, 0.001, " rad", "vision heading noise"),
                ];
                for (name, value, speed, unit, tip) in rows {
                    ui.label(name).on_hover_text(tip);
                    let drag = egui::DragValue::new(value).range(1e-4..=1000.0).speed(speed).max_decimals(4).suffix(unit);
                    changed |= ui.add(drag).changed();
                    ui.end_row();
                }
            });
            if changed {
                let _ = self.commands.send(format!("kf {} {} {} {}", k.q_pos, k.r_pos, k.q_theta, k.r_theta));
            }
            if let Some(r) = s.robot {
                ui.monospace(format!("v ({:.3}, {:.3})  omega {:.3}", r.vx, r.vy, r.omega));
            }
        });
        self.show_filter = open;

        let field = egui::Frame::default().fill(Color32::from_rgb(30, 90, 40));
        egui::CentralPanel::default().frame(field).show(ui, |ui| {
            let rect = ui.max_rect();
            let (hl, hw, margin) = (self.half_length, self.half_width, 0.3);
            let k = (rect.width() / (2.0 * (hl + margin))).min(rect.height() / (2.0 * (hw + margin))); // px per metre
            let at = |x: f64, y: f64| rect.center() + Vec2::new(x as f32 * k, -(y as f32) * k); // world y up
            let p = ui.painter();
            let white = Stroke::new(2.0, Color32::WHITE);

            let corners = [at(-hl as f64, -hw as f64), at(hl as f64, -hw as f64), at(hl as f64, hw as f64), at(-hl as f64, hw as f64)];
            for i in 0..4 {
                p.line_segment([corners[i], corners[(i + 1) % 4]], white);
            }
            p.line_segment([at(0.0, -hw as f64), at(0.0, hw as f64)], white);
            p.circle_stroke(at(0.0, 0.0), 0.5 * k, white);

            if let Some(t) = s.target {
                let (c, d) = (at(t.x, t.y), 0.08 * k);
                let red = Stroke::new(2.0, Color32::from_rgb(255, 70, 70));
                p.line_segment([c + Vec2::splat(-d), c + Vec2::splat(d)], red);
                p.line_segment([c + Vec2::new(-d, d), c + Vec2::new(d, -d)], red);
            }
            if let Some((x, y)) = s.ball {
                p.circle_filled(at(x, y), (0.0215 * k).max(3.0), Color32::from_rgb(255, 140, 0));
            }
            if let Some(r) = s.robot {
                let c = at(r.x, r.y);
                p.circle_filled(c, (0.09 * k).max(4.0), self.color);
                let nose: Pos2 = at(r.x + 0.12 * r.theta.cos(), r.y + 0.12 * r.theta.sin());
                p.line_segment([c, nose], Stroke::new(3.0, Color32::BLACK));
            }
        });

        if !ctx.egui_wants_keyboard_input() && ctx.input(|i| i.key_pressed(egui::Key::M)) {
            self.manual = !self.manual;
            if !self.manual && self.driving {
                let _ = self.commands.send("stop".into());
                self.driving = false;
            }
        }
        if self.manual {
            self.drive(&ctx);
        }
        ctx.request_repaint_after(Duration::from_millis(if self.driving { 30 } else { 50 }));
    }
}
