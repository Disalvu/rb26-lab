mod audio;
mod engine_model;
mod mesh;
mod pad;
mod scene;
mod simulation;

use std::time::Instant;

use eframe::egui;
use engine_model::{Animation, EngineModel};
use pad::{button, Feel, Pad, PadStatus};
use scene::{Camera, CutAxis, SceneFrame, ViewMode};
use sim_core::engine::{EngineState, REV_LIMIT_RPM};
use sim_core::graph::{build_rb26_skeleton, Graph};
use sim_core::mechanics::{piston_position_m, ClutchState, variable_inertia, CRANK_RADIUS_M, ROD_LENGTH_M};
use sim_core::{DriverInput, Gear, SYNC_DT_SECONDS};
use simulation::{Controls, Simulation};

fn main() -> eframe::Result<()> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1280.0, 760.0])
            .with_min_inner_size([900.0, 560.0])
            .with_title("RB26 Lab — motor 3D"),
        renderer: eframe::Renderer::Wgpu,
        depth_buffer: scene::DEPTH_BITS,
        multisampling: scene::MSAA_SAMPLES,
        ..Default::default()
    };

    eframe::run_native(
        "RB26 Lab",
        options,
        Box::new(|cc| Ok(Box::new(Rb26LabApp::new(cc)))),
    )
}

struct Rb26LabApp {
    simulation: Simulation,
    sound_enabled: bool,
    graph: Graph,
    input: DriverInput,
    time_scale: f64,
    paused: bool,
    model: EngineModel,
    animation: Animation,
    camera: Camera,
    view_mode: ViewMode,
    cut_axis: CutAxis,
    cut_position: f32,
    show_pv: bool,
    pad: Pad,
    pad_status: PadStatus,
    adaptive_triggers: bool,
    /// Pedal físico do controle, somado ao do teclado (vale o maior).
    pad_input: (f64, f64),
    last_tick: u64,
    last_frame: Instant,
    frame_ms_ema: f64,
}

impl Rb26LabApp {
    fn new(cc: &eframe::CreationContext<'_>) -> Self {
        let model = EngineModel::new();
        if let Some(render_state) = &cc.wgpu_render_state {
            scene::install(render_state, &model);
        }

        Self {
            simulation: Simulation::start(),
            sound_enabled: true,
            graph: build_rb26_skeleton(),
            input: DriverInput { clutch: 0.0, ..DriverInput::default() },
            time_scale: 1.0,
            paused: false,
            model,
            animation: Animation::default(),
            camera: Camera::default(),
            view_mode: ViewMode::Closed,
            cut_axis: CutAxis::Along,
            cut_position: 0.0,
            show_pv: false,
            pad: Pad::start(),
            pad_status: PadStatus::default(),
            adaptive_triggers: true,
            pad_input: (0.0, 0.0),
            last_tick: 0,
            last_frame: Instant::now(),
            frame_ms_ema: 16.7,
        }
    }

    fn read_keyboard(&mut self, ctx: &egui::Context, frame_dt: f64) {
        use egui::Key;
        // Campos de texto dos controles deslizantes não dirigem o motor.
        if ctx.wants_keyboard_input() {
            return;
        }
        ctx.input(|i| {
            let pedal_rate = 2.5 * frame_dt;
            if i.key_down(Key::W) || i.key_down(Key::ArrowUp) {
                self.input.throttle += pedal_rate;
            }
            if i.key_down(Key::S) || i.key_down(Key::ArrowDown) {
                self.input.throttle -= pedal_rate;
            }
            self.input.throttle = self.input.throttle.clamp(0.0, 1.0);
            // Só nas bordas, para não brigar com o controle deslizante.
            if i.key_pressed(Key::C) {
                self.input.clutch = 1.0;
            }
            if i.key_released(Key::C) {
                self.input.clutch = 0.0;
            }
            if i.key_pressed(Key::E) {
                self.input.gear = self.input.gear.up();
            }
            if i.key_pressed(Key::Q) {
                self.input.gear = self.input.gear.down();
            }
            if i.key_pressed(Key::N) {
                self.input.gear = Gear::Neutral;
            }
            if i.key_pressed(Key::I) {
                self.input.ignition_on = !self.input.ignition_on;
            }
            if i.key_pressed(Key::V) {
                self.view_mode = self.view_mode.next();
            }
            if i.key_pressed(Key::X) {
                self.toggle_cut_axis();
            }
            if i.key_pressed(Key::R) {
                self.camera = Camera::default();
            }
            if i.key_pressed(Key::Space) {
                self.paused = !self.paused;
            }
        });
    }

    fn read_pad(&mut self, state: &EngineState, frame_dt: f64) {
        let (status, pressed) = self.pad.exchange(Feel {
            enabled: self.adaptive_triggers,
            rev_cut: state.rev_cut && !self.paused,
            engine_running: state.bench.rpm() > 500.0,
            boost_bar: state.turbos[0].boost_gauge_bar() as f32,
            clutch_slipping: state.bench.clutch_state == ClutchState::Slipping,
        });
        let reading = status.reading;
        self.pad_status = status;
        self.pad_input = (f64::from(reading.throttle), f64::from(reading.clutch));
        let dt = frame_dt as f32;
        self.camera.orbit(reading.look[0] * 2.4 * dt, reading.look[1] * 1.8 * dt);
        if reading.buttons & button::ZOOM_IN != 0 {
            self.camera.zoom(1.0 - dt);
        }
        if reading.buttons & button::ZOOM_OUT != 0 {
            self.camera.zoom(1.0 + dt);
        }
        if pressed & button::GEAR_UP != 0 {
            self.input.gear = self.input.gear.up();
        }
        if pressed & button::GEAR_DOWN != 0 {
            self.input.gear = self.input.gear.down();
        }
        if pressed & button::NEUTRAL != 0 {
            self.input.gear = Gear::Neutral;
        }
        if pressed & button::VIEW != 0 {
            self.view_mode = self.view_mode.next();
        }
        if pressed & button::IGNITION != 0 {
            self.input.ignition_on = !self.input.ignition_on;
        }
        if pressed & button::PAUSE != 0 {
            self.paused = !self.paused;
        }
    }

    fn toggle_cut_axis(&mut self) {
        (self.cut_axis, self.cut_position) = match self.cut_axis {
            // Centro do cilindro 3: válvulas e dutos à vista.
            CutAxis::Along => (CutAxis::Across, 0.066),
            CutAxis::Across => (CutAxis::Along, 0.0),
        };
    }

    /// Ângulos que a física não integra (turbos, eixo de saída, correia).
    fn animate(&mut self, state: &EngineState) {
        let dt = state.tick.wrapping_sub(self.last_tick) as f64 * SYNC_DT_SECONDS;
        self.last_tick = state.tick;
        let turn = |angle: f32, rad_s: f64| {
            (f64::from(angle) + rad_s * dt).rem_euclid(std::f64::consts::TAU) as f32
        };
        for (angle, turbo) in self.animation.rotor_angle.iter_mut().zip(&state.turbos) {
            *angle = turn(*angle, turbo.shaft_rpm * std::f64::consts::TAU / 60.0);
        }
        let output = match state.bench.clutch_state {
            ClutchState::Locked => state.bench.omega_rad_s,
            _ => self.input.gear.total_ratio().unwrap_or(0.0) * state.bench.load_omega_rad_s,
        };
        self.animation.output_angle = turn(self.animation.output_angle, output);
        // Passo de 8 mm entre dentes; raio da engrenagem do virabrequim.
        self.animation.belt = ((f64::from(self.animation.belt)
            - state.bench.omega_rad_s * 0.0245 * dt)
            .rem_euclid(0.008)) as f32;
        // O ferro esquenta devagar: só puxada sob carga deixa em brasa.
        let power_w = state.mean_gas_torque_nm * state.bench.omega_rad_s;
        let target = ((power_w - 40_000.0) / 160_000.0).clamp(0.0, 1.0);
        let heat = f64::from(self.animation.manifold_heat);
        self.animation.manifold_heat = (heat + (target - heat) * (dt / 5.0).min(1.0)) as f32;
        self.animation.clutch_pedal = self.input.clutch.max(self.pad_input.1) as f32;
    }

    fn view_3d(&mut self, ui: &mut egui::Ui, state: &EngineState) {
        let (rect, response) = ui.allocate_exact_size(ui.available_size(), egui::Sense::click_and_drag());
        let drag = response.drag_delta();
        if response.dragged_by(egui::PointerButton::Primary) {
            self.camera.orbit(drag.x * 0.008, drag.y * 0.008);
        } else if response.dragged() {
            self.camera.pan(drag.x / rect.height(), drag.y / rect.height());
        }
        if response.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            self.camera.zoom((-scroll * 0.0016).exp());
        }
        if response.double_clicked() {
            self.camera = Camera::default();
        }
        scene::paint(
            ui,
            rect,
            SceneFrame {
                camera: self.camera,
                mode: self.view_mode,
                cut_axis: self.cut_axis,
                cut_position: self.cut_position,
                instances: self.model.pose(state, &self.animation),
            },
        );
        draw_gauges(ui, rect, state, self.input.gear);
    }

    fn view_controls(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            for (mode, label) in ViewMode::ALL {
                ui.selectable_value(&mut self.view_mode, mode, label);
            }
            if self.view_mode == ViewMode::Cut {
                ui.separator();
                let along = self.cut_axis == CutAxis::Along;
                if ui.selectable_label(along, "Ao longo").clicked() && !along {
                    self.toggle_cut_axis();
                }
                if ui.selectable_label(!along, "Atravessado").clicked() && along {
                    self.toggle_cut_axis();
                }
                let range = if along { -0.10..=0.10 } else { -0.30..=0.30 };
                ui.add(egui::Slider::new(&mut self.cut_position, range).show_value(false).text("Posição do corte"));
            }
            ui.separator();
            ui.label("Velocidade:");
            for (label, scale) in [("Real", 1.0), ("1/5", 0.2), ("1/20", 0.05)] {
                if ui.selectable_label((self.time_scale - scale).abs() < 1e-6, label).clicked() {
                    self.time_scale = scale;
                }
            }
            ui.separator();
            ui.checkbox(&mut self.show_pv, "Diagrama P–V");
        });
    }
}

/// Conta-giros e avisos por cima da cena.
fn draw_gauges(ui: &egui::Ui, rect: egui::Rect, state: &EngineState, gear: Gear) {
    let painter = ui.painter_at(rect);
    let rpm = state.bench.rpm();
    let white = egui::Color32::from_gray(235);
    let gray = egui::Color32::from_gray(150);
    let red = egui::Color32::from_rgb(235, 60, 45);
    let origin = rect.left_bottom() + egui::vec2(20.0, -20.0);
    let rpm_color = if state.rev_cut { red } else { white };
    painter.text(origin - egui::vec2(0.0, 22.0), egui::Align2::LEFT_BOTTOM, format!("{rpm:.0}"), egui::FontId::proportional(46.0), rpm_color);
    painter.text(origin - egui::vec2(0.0, 72.0), egui::Align2::LEFT_BOTTOM, if state.rev_cut { "rpm · CORTE" } else { "rpm" }, egui::FontId::proportional(14.0), rpm_color);
    painter.text(
        origin + egui::vec2(150.0, -22.0),
        egui::Align2::LEFT_BOTTOM,
        gear.label(),
        egui::FontId::proportional(46.0),
        white,
    );
    painter.text(
        origin + egui::vec2(200.0, -28.0),
        egui::Align2::LEFT_BOTTOM,
        format!("boost {:.2} bar\npedal {:.0}%", state.turbos[0].boost_gauge_bar(), state.pedal * 100.0),
        egui::FontId::proportional(14.0),
        gray,
    );
    let bar = egui::Rect::from_min_size(origin - egui::vec2(0.0, 14.0), egui::vec2(300.0, 8.0));
    painter.rect_filled(bar, 2.0, egui::Color32::from_black_alpha(140));
    let fraction = (rpm / 9_000.0).clamp(0.0, 1.0) as f32;
    let fill = egui::Rect::from_min_size(bar.min, egui::vec2(bar.width() * fraction, bar.height()));
    painter.rect_filled(fill, 2.0, if rpm > 7_500.0 { red } else { egui::Color32::from_rgb(230, 190, 90) });
    let limit = bar.left() + bar.width() * (REV_LIMIT_RPM / 9_000.0) as f32;
    painter.vline(limit, bar.y_range(), egui::Stroke::new(2.0_f32, red));
    painter.text(
        rect.right_bottom() - egui::vec2(14.0, 12.0),
        egui::Align2::RIGHT_BOTTOM,
        "arrastar: girar · botão direito: mover · roda: zoom · V: corte · X: direção do corte · R: câmera",
        egui::FontId::proportional(12.0),
        gray,
    );
}

impl eframe::App for Rb26LabApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let now = Instant::now();
        let frame_dt = now.duration_since(self.last_frame).as_secs_f64().clamp(0.0, 0.1);
        self.last_frame = now;
        self.frame_ms_ema = self.frame_ms_ema * 0.92 + frame_dt * 1_000.0 * 0.08;

        self.read_keyboard(ctx, frame_dt);
        let view = self.simulation.view();
        self.read_pad(&view.state, frame_dt);
        self.simulation.set_controls(Controls {
            input: DriverInput {
                throttle: self.input.throttle.max(self.pad_input.0),
                clutch: self.input.clutch.max(self.pad_input.1),
                ..self.input
            },
            time_scale: self.time_scale,
            paused: self.paused,
            sound_enabled: self.sound_enabled,
        });
        let state = view.state;
        self.animate(&state);
        let pv_trace = view.pv_trace;
        let graph_components = self.graph.components().len();
        let graph_ports = self.graph.ports().len();
        let graph_edges = self.graph.edges().len();
        let graph_state_slots = self.graph.state().len();
        let bench = state.bench;
        let cylinder = state.cylinders[0];
        let turbos = state.turbos;
        let bank_pressure_pa = state.bank_pressure_pa;
        let mean_gas_torque_nm = state.mean_gas_torque_nm;
        let mean_imep_pa = state.cylinders.iter().map(|c| c.last_imep_pa).sum::<f64>() / 6.0;
        let piston1_mm =
            (piston_position_m(bench.theta_rad) - (ROD_LENGTH_M - CRANK_RADIUS_M)) * 1_000.0;
        let inertia = variable_inertia(bench.theta_rad);

        egui::SidePanel::left("controls")
            .resizable(false)
            .default_width(300.0)
            .show(ctx, |ui| egui::ScrollArea::vertical().show(ui, |ui| {
                ui.heading("RB26 Lab");
                ui.label("motor em tempo real");
                ui.separator();

                ui.label(format!("FPS: {:.0}", 1_000.0 / self.frame_ms_ema.max(0.001)));
                ui.label(format!("Frame: {:.2} ms", self.frame_ms_ema));
                ui.label(format!("Tick físico: {}", state.tick));
                ui.label(format!("Tempo físico: {:.3} s", state.tick as f64 * SYNC_DT_SECONDS));
                ui.label(format!("Áudio: {}", self.simulation.audio_status()));
                ui.separator();

                ui.heading("Comandos");
                ui.add(egui::Slider::new(&mut self.input.throttle, 0.0..=1.0).text("Acelerador"));
                ui.add(egui::Slider::new(&mut self.input.clutch, 0.0..=1.0).text("Embreagem"));
                ui.checkbox(&mut self.input.ignition_on, "Ignição ligada");
                ui.checkbox(&mut self.paused, "Pausar física (Espaço)");
                ui.checkbox(&mut self.sound_enabled, "Som do motor");
                ui.add(egui::Slider::new(&mut self.time_scale, 0.02..=2.0).logarithmic(true).text("Escala de tempo"));

                ui.horizontal(|ui| {
                    if ui.button("◀ Q").clicked() {
                        self.input.gear = self.input.gear.down();
                    }
                    ui.heading(format!("Marcha {}", self.input.gear.label()));
                    if ui.button("E ▶").clicked() {
                        self.input.gear = self.input.gear.up();
                    }
                });

                if let Some(ratio) = self.input.gear.total_ratio() {
                    ui.label(format!("Relação total: {ratio:.3}:1"));
                } else {
                    ui.label("Relação total: neutro");
                }

                ui.separator();
                ui.heading("Controle");
                ui.label(format!("Entrada: {}", self.pad_status.input_source.unwrap_or("só teclado")));
                ui.label(format!("Gatilhos: {}", self.pad_status.triggers));
                ui.checkbox(&mut self.adaptive_triggers, "Gatilhos adaptativos");
                ui.small("R2 acelera · L2 embreagem · R1/L1 marchas · círculo neutro · triângulo corte · quadrado ignição · Options pausa · analógico direito gira a câmera");

                ui.separator();
                ui.heading("Grafo RB26 (E2)");
                ui.label(format!("Componentes: {graph_components}"));
                ui.label(format!("Portas físicas: {graph_ports}"));
                ui.label(format!("Conexões: {graph_edges}"));
                ui.label(format!("Slots de estado plano: {graph_state_slots}"));
                ui.separator();
                ui.heading("Telemetria");
                ui.label(format!(
                    "Limitador ({REV_LIMIT_RPM:.0} rpm): {}",
                    if state.rev_cut {
                        "CORTANDO"
                    } else if state.overrun_cut {
                        "corte de desaceleração"
                    } else {
                        "livre"
                    }
                ));
                ui.label(format!("Boost: {:.2} bar", turbos[0].boost_gauge_bar()));
                ui.label(format!("Turbos: {:.0} / {:.0} rpm", turbos[0].shaft_rpm, turbos[1].shaft_rpm));
                ui.label(format!("Wastegate: {:.0}% · BOV: {}", turbos[0].wastegate_open * 100.0, if turbos[0].bov_open { "aberta" } else { "fechada" }));
                ui.label(format!("Ar admitido: {:.0} °C", turbos[0].intake_temp_k - 273.15));
                ui.label(format!("Torque médio do gás: {mean_gas_torque_nm:.0} N·m"));
                ui.label(format!("Potência indicada: {:.0} cv", mean_gas_torque_nm * bench.omega_rad_s / 735.5));
                ui.label(format!("IMEP médio: {:.2} bar", mean_imep_pa / 1e5));
                ui.label(format!("Escape 1-2-3 / 4-5-6: {:.2} / {:.2} bar", bank_pressure_pa[0] / 1e5, bank_pressure_pa[1] / 1e5));
                ui.label(format!("Pressão no cilindro: {:.1} bar", cylinder.pressure_pa / 1e5));
                ui.label(format!("Pico de pressão: {:.1} bar", cylinder.peak_pressure_pa / 1e5));
                ui.label(format!("Temperatura do gás: {:.0} °C", cylinder.temperature_k - 273.15));
                ui.label(format!("IMEP (1 cil.): {:.2} bar", cylinder.last_imep_pa / 1e5));
                ui.label(format!("Torque do gás: {:.0} N·m", cylinder.gas_torque_nm));
                ui.label(format!("Fase do ciclo: {:.0}° / 720°", cylinder.cycle_angle_deg));
                ui.label(format!("RPM do virabrequim: {:.0}", bench.rpm()));
                ui.label(format!("RPM do rolo: {:.0}", bench.load_rpm()));
                ui.label(format!("Embreagem: {}", bench.clutch_state.label()));
                ui.label(format!("Torque da bancada: {:.0} N·m", bench.drive_torque_nm));
                ui.label(format!("Torque de atrito: {:.1} N·m", bench.friction_torque_nm));
                ui.label(format!("J(θ): {inertia:.4} kg·m²"));
                ui.label(format!("Pistão 1 acima do PMI: {piston1_mm:.1} mm"));
                ui.label(format!(
                    "Ângulo do virabrequim: {:.1}°",
                    bench.theta_rad.to_degrees()
                ));
                ui.separator();
                ui.small("W/S: acelerador · C: embreagem · Q/E: marchas · N: neutro · I: ignição · Espaço: pausa");
                ui.small("O som é a vazão simulada das válvulas de escape propagada pelo escapamento. Escala de tempo 1,0 = som real; abaixo disso, câmera lenta.");
            }));

        egui::TopBottomPanel::top("vista").show(ctx, |ui| self.view_controls(ui));
        if self.show_pv {
            egui::TopBottomPanel::bottom("pv").resizable(true).default_height(240.0).show(ctx, |ui| {
                ui.label("Diagrama P–V do cilindro 1: pressão (bar) × volume (cm³). A área do laço é o trabalho do ciclo.");
                let size = ui.available_size();
                let (rect, _response) = ui.allocate_exact_size(size, egui::Sense::hover());
                let painter = ui.painter_at(rect);
                let plot = rect.shrink(36.0);
                painter.rect_stroke(plot, 4.0, egui::Stroke::new(1.0_f32, egui::Color32::from_gray(90)));
                let max_pressure = pv_trace.iter().map(|p| p.1).fold(10.0_f64, f64::max) * 1.1;
                let to_pos = |volume_cm3: f64, pressure_bar: f64| {
                    let x = plot.left() + ((volume_cm3 - 40.0) / 460.0) as f32 * plot.width();
                    let y = plot.bottom() - (pressure_bar / max_pressure) as f32 * plot.height();
                    egui::pos2(x.clamp(plot.left(), plot.right()), y.clamp(plot.top(), plot.bottom()))
                };
                let points: Vec<egui::Pos2> = pv_trace.iter().map(|&(v, p)| to_pos(v, p)).collect();
                if points.len() > 1 {
                    painter.add(egui::Shape::line(
                        points,
                        egui::Stroke::new(1.6_f32, egui::Color32::from_rgb(255, 140, 40)),
                    ));
                }
                painter.text(
                    plot.left_bottom() + egui::vec2(4.0, 6.0),
                    egui::Align2::LEFT_TOP,
                    "volume →",
                    egui::FontId::proportional(13.0),
                    egui::Color32::from_gray(180),
                );
                painter.text(
                    plot.left_top() + egui::vec2(6.0, 4.0),
                    egui::Align2::LEFT_TOP,
                    format!("{max_pressure:.0} bar"),
                    egui::FontId::proportional(13.0),
                    egui::Color32::from_gray(180),
                );
            });
        }
        egui::CentralPanel::default()
            .frame(egui::Frame::none())
            .show(ctx, |ui| self.view_3d(ui, &state));

        ctx.request_repaint();
    }
}
