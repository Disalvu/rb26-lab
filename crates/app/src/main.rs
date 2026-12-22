mod audio;
mod simulation;

use std::time::Instant;

use eframe::egui;
use eframe::egui_wgpu::{self, wgpu};
use sim_core::engine::REV_LIMIT_RPM;
use sim_core::graph::{build_rb26_skeleton, Graph};
use sim_core::mechanics::{piston_position_m, variable_inertia, CRANK_RADIUS_M, ROD_LENGTH_M};
use sim_core::{DriverInput, Gear, SYNC_DT_SECONDS};
use simulation::{Controls, Simulation};
use wgpu::util::DeviceExt as _;

fn main() -> eframe::Result<()> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1280.0, 760.0])
            .with_min_inner_size([900.0, 560.0])
            .with_title("RB26 Lab — E7"),
        renderer: eframe::Renderer::Wgpu,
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
    last_frame: Instant,
    frame_ms_ema: f64,
}

impl Rb26LabApp {
    fn new(cc: &eframe::CreationContext<'_>) -> Self {
        if let Some(render_state) = &cc.wgpu_render_state {
            let resources = TriangleResources::new(
                &render_state.device,
                render_state.target_format,
            );
            render_state
                .renderer
                .write()
                .callback_resources
                .insert(resources);
        }

        Self {
            simulation: Simulation::start(),
            sound_enabled: true,
            graph: build_rb26_skeleton(),
            input: DriverInput::default(),
            time_scale: 1.0,
            paused: false,
            last_frame: Instant::now(),
            frame_ms_ema: 16.7,
        }
    }

    fn read_keyboard(&mut self, ctx: &egui::Context, frame_dt: f64) {
        let (throttle_up, throttle_down, clutch_held, gear_up, gear_down, neutral, pause) =
            ctx.input(|input| {
                (
                    input.key_down(egui::Key::W) || input.key_down(egui::Key::ArrowUp),
                    input.key_down(egui::Key::S) || input.key_down(egui::Key::ArrowDown),
                    input.key_down(egui::Key::C),
                    input.key_pressed(egui::Key::E),
                    input.key_pressed(egui::Key::Q),
                    input.key_pressed(egui::Key::N),
                    input.key_pressed(egui::Key::Space),
                )
            });

        let pedal_rate = 2.5 * frame_dt;
        if throttle_up {
            self.input.throttle += pedal_rate;
        }
        if throttle_down {
            self.input.throttle -= pedal_rate;
        }
        self.input.throttle = self.input.throttle.clamp(0.0, 1.0);
        self.input.clutch = if clutch_held { 1.0 } else { 0.0 };

        if gear_up {
            self.input.gear = self.input.gear.up();
        }
        if gear_down {
            self.input.gear = self.input.gear.down();
        }
        if neutral {
            self.input.gear = Gear::Neutral;
        }
        if pause {
            self.paused = !self.paused;
        }
    }
}

impl eframe::App for Rb26LabApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let now = Instant::now();
        let frame_dt = now.duration_since(self.last_frame).as_secs_f64().clamp(0.0, 0.1);
        self.last_frame = now;
        self.frame_ms_ema = self.frame_ms_ema * 0.92 + frame_dt * 1_000.0 * 0.08;

        self.read_keyboard(ctx, frame_dt);
        self.simulation.set_controls(Controls {
            input: self.input,
            time_scale: self.time_scale,
            paused: self.paused,
            sound_enabled: self.sound_enabled,
        });
        let view = self.simulation.view();
        let state = view.state;
        let pv_trace = view.pv_trace;
        let graph_components = self.graph.components().len();
        let graph_ports = self.graph.ports().len();
        let graph_edges = self.graph.edges().len();
        let graph_state_slots = self.graph.state().len();
        let bench = state.bench;
        let cylinders_visual = state.cylinders;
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
            .show(ctx, |ui| {
                ui.heading("RB26 Lab");
                ui.label("E7 — áudio e visual");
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
                ui.add(egui::Slider::new(&mut self.time_scale, 0.05..=2.0).text("Escala de tempo"));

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
                ui.heading("Grafo RB26 (E2)");
                ui.label(format!("Componentes: {graph_components}"));
                ui.label(format!("Portas físicas: {graph_ports}"));
                ui.label(format!("Conexões: {graph_edges}"));
                ui.label(format!("Slots de estado plano: {graph_state_slots}"));
                ui.separator();
                ui.heading("Telemetria E7");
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
                ui.small("W/S: acelerador · C: embreagem · Q/E: marchas · N: neutro");
                ui.small("O som é a vazão simulada das válvulas de escape propagada pelo escapamento. Escala de tempo 1,0 = som real; abaixo disso, câmera lenta.");
            });

        egui::CentralPanel::default().show(ctx, |ui| {
            ui.heading("RB26 em corte — seis cilindros");
            ui.label("Cor do gás por pressão: azul frio, laranja combustão. Ordem 1-5-3-6-2-4.");
            let engine_size = egui::vec2(ui.available_width(), 300.0);
            let (engine_rect, _) = ui.allocate_exact_size(engine_size, egui::Sense::hover());
            let painter = ui.painter_at(engine_rect);
            painter.rect_filled(engine_rect, 6.0, egui::Color32::from_gray(24));
            let cell_w = engine_rect.width() / 6.0;
            for (i, cyl) in cylinders_visual.iter().enumerate() {
                let cx = engine_rect.left() + cell_w * (i as f32 + 0.5);
                let top = engine_rect.top() + 34.0;
                let bottom = engine_rect.bottom() - 62.0;
                let bore_w = cell_w * 0.52;
                let cyl_rect = egui::Rect::from_min_max(
                    egui::pos2(cx - bore_w / 2.0, top),
                    egui::pos2(cx + bore_w / 2.0, bottom),
                );
                painter.rect_stroke(cyl_rect, 3.0, egui::Stroke::new(2.0_f32, egui::Color32::from_gray(130)));
                let volume_cm3 = cyl.volume_m3() * 1e6;
                let frac = ((volume_cm3 - 57.0) / 428.0).clamp(0.0, 1.0) as f32;
                let piston_y = top + 18.0 + frac * (bottom - top - 70.0);
                let pressure_bar = cyl.pressure_pa / 1e5;
                let heat = (pressure_bar / 60.0).clamp(0.0, 1.0) as f32;
                let gas_color = egui::Color32::from_rgb(
                    (40.0 + heat * 215.0) as u8,
                    (90.0 + heat * 60.0) as u8,
                    (200.0 - heat * 170.0) as u8,
                );
                painter.rect_filled(
                    egui::Rect::from_min_max(egui::pos2(cx - bore_w / 2.0 + 2.0, top + 2.0), egui::pos2(cx + bore_w / 2.0 - 2.0, piston_y)),
                    2.0,
                    gas_color,
                );
                painter.rect_filled(
                    egui::Rect::from_min_max(egui::pos2(cx - bore_w / 2.0, piston_y), egui::pos2(cx + bore_w / 2.0, piston_y + 20.0)),
                    2.0,
                    egui::Color32::from_gray(190),
                );
                let crank_center = egui::pos2(cx, bottom + 28.0);
                let pin_angle = (cyl.cycle_angle_deg % 360.0).to_radians() as f32;
                let pin = crank_center + egui::vec2(pin_angle.sin() * 22.0, -pin_angle.cos() * 22.0);
                painter.line_segment([egui::pos2(cx, piston_y + 20.0), pin], egui::Stroke::new(5.0_f32, egui::Color32::from_rgb(220, 170, 60)));
                painter.circle_stroke(crank_center, 24.0, egui::Stroke::new(3.0_f32, egui::Color32::from_gray(150)));
                painter.circle_filled(pin, 5.0, egui::Color32::from_rgb(255, 90, 60));
                painter.text(egui::pos2(cx, engine_rect.top() + 10.0), egui::Align2::CENTER_TOP, format!("{}", i + 1), egui::FontId::proportional(16.0), egui::Color32::WHITE);
                painter.text(egui::pos2(cx, bottom + 48.0), egui::Align2::CENTER_TOP, format!("{pressure_bar:.0} bar"), egui::FontId::proportional(12.0), egui::Color32::from_gray(190));
            }
            ui.separator();
            ui.heading("Diagrama P–V — cilindro 1");
            ui.label("Pressão (bar) × volume (cm³). A área do laço é o trabalho do ciclo.");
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

        ctx.request_repaint();
    }
}

#[allow(dead_code)] // volta na cena 3D da E7
struct TriangleCallback {
    angle: f32,
    aspect: f32,
}

impl egui_wgpu::CallbackTrait for TriangleCallback {
    fn prepare(
        &self,
        _device: &wgpu::Device,
        queue: &wgpu::Queue,
        _screen_descriptor: &egui_wgpu::ScreenDescriptor,
        _egui_encoder: &mut wgpu::CommandEncoder,
        resources: &mut egui_wgpu::CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        if let Some(resources) = resources.get::<TriangleResources>() {
            resources.prepare(queue, self.angle, self.aspect);
        }
        Vec::new()
    }

    fn paint(
        &self,
        _info: egui::PaintCallbackInfo,
        render_pass: &mut wgpu::RenderPass<'static>,
        resources: &egui_wgpu::CallbackResources,
    ) {
        if let Some(resources) = resources.get::<TriangleResources>() {
            resources.paint(render_pass);
        }
    }
}

#[allow(dead_code)] // volta na cena 3D da E7
struct TriangleResources {
    pipeline: wgpu::RenderPipeline,
    bind_group: wgpu::BindGroup,
    uniform_buffer: wgpu::Buffer,
}

#[allow(dead_code)]
impl TriangleResources {
    fn new(device: &wgpu::Device, target_format: wgpu::TextureFormat) -> Self {
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("rb26_lab_e0_triangle"),
            source: wgpu::ShaderSource::Wgsl(SHADER.into()),
        });

        let uniform_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("rb26_lab_e0_uniforms"),
            contents: bytemuck::cast_slice(&[0.0_f32, 0.0, 0.0, 0.0]),
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        });

        let bind_group_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("rb26_lab_e0_bind_group_layout"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });

        let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("rb26_lab_e0_bind_group"),
            layout: &bind_group_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: uniform_buffer.as_entire_binding(),
            }],
        });

        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("rb26_lab_e0_pipeline_layout"),
            bind_group_layouts: &[&bind_group_layout],
            push_constant_ranges: &[],
        });

        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("rb26_lab_e0_pipeline"),
            layout: Some(&pipeline_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: "vs_main",
                compilation_options: Default::default(),
                buffers: &[],
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: "fs_main",
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: target_format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: None,
            multisample: wgpu::MultisampleState::default(),
            multiview: None,
            cache: None,
        });

        Self {
            pipeline,
            bind_group,
            uniform_buffer,
        }
    }

    fn prepare(&self, queue: &wgpu::Queue, angle: f32, aspect: f32) {
        queue.write_buffer(
            &self.uniform_buffer,
            0,
            bytemuck::cast_slice(&[angle, aspect, 0.0, 0.0]),
        );
    }

    fn paint(&self, render_pass: &mut wgpu::RenderPass<'_>) {
        render_pass.set_pipeline(&self.pipeline);
        render_pass.set_bind_group(0, &self.bind_group, &[]);
        render_pass.draw(0..3, 0..1);
    }
}

const SHADER: &str = r#"
struct Uniforms {
    // x = ângulo, y = aspecto da área de desenho. Um vec4 ocupa exatamente os
    // 16 bytes do buffer criado no lado Rust.
    data: vec4<f32>,
};

@group(0) @binding(0)
var<uniform> uniforms: Uniforms;

struct VertexOutput {
    @builtin(position) position: vec4<f32>,
    @location(0) color: vec3<f32>,
};

@vertex
fn vs_main(@builtin(vertex_index) index: u32) -> VertexOutput {
    var positions = array<vec2<f32>, 3>(
        vec2<f32>(0.0, 0.62),
        vec2<f32>(-0.54, -0.42),
        vec2<f32>(0.54, -0.42),
    );
    var colors = array<vec3<f32>, 3>(
        vec3<f32>(1.0, 0.18, 0.12),
        vec3<f32>(1.0, 0.72, 0.16),
        vec3<f32>(0.10, 0.75, 1.0),
    );

    let c = cos(uniforms.data.x);
    let s = sin(uniforms.data.x);
    let p = positions[index];
    var rotated = vec2<f32>(p.x * c - p.y * s, p.x * s + p.y * c);
    rotated.x /= max(uniforms.data.y, 0.1);
    rotated *= 0.72;

    var output: VertexOutput;
    output.position = vec4<f32>(rotated, 0.0, 1.0);
    output.color = colors[index];
    return output;
}

@fragment
fn fs_main(input: VertexOutput) -> @location(0) vec4<f32> {
    return vec4<f32>(input.color, 1.0);
}
"#;
