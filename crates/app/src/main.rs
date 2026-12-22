use std::time::Instant;

use eframe::egui;
use eframe::egui_wgpu::{self, wgpu};
use sim_core::graph::{build_rb26_skeleton, Graph};
use sim_core::mechanics::{
    piston_position_m, variable_inertia, MechanicalBench, CRANK_RADIUS_M, ROD_LENGTH_M,
};
use sim_core::thermo::{Cylinder, FIRING_OFFSET_DEG};
use sim_core::turbo::Turbo;
use std::sync::{Arc, Mutex};

#[derive(Clone, Copy)]
struct AudioParams {
    rpm: f32,
    throttle: f32,
    boost_bar: f32,
    turbo_rpm: f32,
    bov_open: bool,
    enabled: bool,
    crank_angle_deg: f32,
    time_scale: f32,
    exhaust_pulse: f32,
}

struct EngineSample {
    rpm: f32,
    on_load: bool,
    samples: Vec<f32>,
}

fn load_engine_samples() -> Vec<EngineSample> {
    let mut loaded = Vec::new();
    let entries = std::fs::read_dir("assets/sounds")
        .or_else(|_| std::fs::read_dir(r"D:\Motor\assets\sounds"));
    let Ok(entries) = entries else {
        return loaded;
    };
    for entry in entries.flatten() {
        let path = entry.path();
        let Some(stem) = path.file_stem().and_then(|s| s.to_str()) else { continue };
        let mut parts = stem.split('_');
        let Some(rpm) = parts.next().and_then(|s| s.parse::<f32>().ok()) else { continue };
        let on_load = parts.next() != Some("off");
        let Ok(mut reader) = hound::WavReader::open(&path) else { continue };
        let spec = reader.spec();
        let channels = spec.channels.max(1) as usize;
        let raw: Vec<f32> = match spec.sample_format {
            hound::SampleFormat::Float => reader.samples::<f32>().flatten().collect(),
            hound::SampleFormat::Int => {
                let scale = (1i64 << (spec.bits_per_sample - 1)) as f32;
                reader
                    .samples::<i32>()
                    .flatten()
                    .map(|s| s as f32 / scale)
                    .collect()
            }
        };
        let mono: Vec<f32> = raw
            .chunks(channels)
            .map(|frame| frame.iter().sum::<f32>() / frame.len() as f32)
            .collect();
        if mono.len() > 1024 {
            loaded.push(EngineSample { rpm, on_load, samples: mono });
        }
    }
    loaded.sort_by(|a, b| a.rpm.partial_cmp(&b.rpm).unwrap());
    loaded
}

fn load_exhaust_ir() -> Vec<(usize, f32)> {
    let path = if std::path::Path::new("assets/sounds/exhaust_ir.wav").exists() {
        "assets/sounds/exhaust_ir.wav"
    } else {
        r"D:\Motor\assets\sounds\exhaust_ir.wav"
    };
    let Ok(mut reader) = hound::WavReader::open(path) else { return Vec::new() };
    let spec = reader.spec();
    let scale = (1i64 << (spec.bits_per_sample - 1)) as f32;
    let mut taps: Vec<(usize, f32)> = reader
        .samples::<i32>()
        .flatten()
        .enumerate()
        .map(|(i, s)| (i, s as f32 / scale))
        .collect();
    taps.sort_by(|a, b| b.1.abs().partial_cmp(&a.1.abs()).unwrap());
    taps.truncate(384);
    taps
}

fn start_audio(params: Arc<Mutex<AudioParams>>) -> Option<cpal::Stream> {
    use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
    let host = cpal::default_host();
    let device = host.default_output_device()?;
    let config = device.default_output_config().ok()?;
    let sample_rate = config.sample_rate().0 as f32;
    let channels = config.channels() as usize;
    let mut phase = 0.0f32;
    let mut whistle_phase = 0.0f32;
    let mut noise_state = 0.12345f32;
    let mut lowpass = 0.0f32;
    let mut pulse_env = 0.0f32;
    // Ressonadores do escapamento (formantes aproximados, Hz).
    let mut resonators = [(0.0f32, 0.0f32); 5];
    let formants = [85.0f32, 170.0, 340.0, 720.0, 1_450.0];
    let mut intake_noise = 0.0f32;
    let mut crank_angle_deg = 0.0f32;
    let mut delay_line = [0.0f32; 2048];
    let mut delay_index = 0usize;
    let engine_samples = load_engine_samples();
    let mut sample_positions = vec![0.0f32; engine_samples.len()];
    let exhaust_ir = load_exhaust_ir();
    let mut ir_ring = vec![0.0f32; 32_768];
    let mut ir_index = 0usize;
    let stream = device.build_output_stream(
        &config.into(),
        move |data: &mut [f32], _| {
            let p = *params.lock().unwrap();
            for frame in data.chunks_mut(channels) {
                // Seis cilindros, quatro tempos: 3 ignições por volta.
                // Cada ignição excita o escapamento como um pulso de pressão;
                // os ressonadores dão o timbre de tubo/abafador.
                // Ângulo do virabrequim avançando amostra a amostra; o pulso
                // nasce na abertura da válvula de escape de cada cilindro
                // (EVO ≈ 170° após o PMS de combustão, ordem 1-5-3-6-2-4).
                let previous_angle = crank_angle_deg;
                crank_angle_deg = (crank_angle_deg
                    + p.rpm * 6.0 * p.time_scale / sample_rate)
                    .rem_euclid(720.0);
                phase = (crank_angle_deg / 240.0).fract();
                let load = 0.25 + p.throttle * 0.75 + p.boost_bar.max(0.0) * 0.45
                    + p.exhaust_pulse * 0.35;
                for firing_offset in [0.0f32, 480.0, 240.0, 600.0, 120.0, 360.0] {
                    let evo = (firing_offset + 170.0).rem_euclid(720.0);
                    let crossed = if previous_angle <= crank_angle_deg {
                        previous_angle < evo && evo <= crank_angle_deg
                    } else {
                        evo > previous_angle || evo <= crank_angle_deg
                    };
                    if crossed {
                        pulse_env = load;
                    }
                }
                pulse_env *= (-1.0 / (sample_rate * 0.012)).exp();
                noise_state = (noise_state * 16807.0).fract();
                let excitation = pulse_env * (0.75 + (noise_state - 0.5) * 0.5);
                // Nova abordagem: convolução dos pulsos físicos com a
                // resposta ao impulso gravada de um escapamento real
                // (Engine Simulator, MIT). Sem loops, sem helicóptero.
                ir_ring[ir_index] = excitation;
                let mut exhaust = 0.0f32;
                for (tap, coeff) in exhaust_ir.iter() {
                    let idx = (ir_index + ir_ring.len() - (tap % ir_ring.len())) % ir_ring.len();
                    exhaust += ir_ring[idx] * coeff;
                }
                ir_index = (ir_index + 1) % ir_ring.len();
                exhaust *= 2.2;
                // Fundamental e harmônicos graves do virabrequim.
                let fundamental = (phase * std::f32::consts::TAU).sin() * 0.10
                    + (phase * std::f32::consts::TAU * 2.0).sin() * 0.06;
                // Ruído de admissão filtrado, cresce com acelerador/boost.
                intake_noise += ((noise_state - 0.5) - intake_noise) * 0.08;
                let intake = intake_noise * (0.03 + p.throttle * 0.10 + p.boost_bar.max(0.0) * 0.08);
                // Propagação no tubo: reflexão atrasada do pulso (eco do
                // escapamento), ~7 ms ida e volta.
                let delayed = delay_line[delay_index];
                delay_line[delay_index] = exhaust;
                delay_index = (delay_index + 1) % 336;
                let mut sample = (exhaust + delayed * 0.35) * 0.34 + fundamental * load + intake;
                // Assobio do turbo e ruído da BOV.
                let whistle_hz = (p.turbo_rpm / 60.0 * 6.0).clamp(800.0, 9_000.0);
                whistle_phase = (whistle_phase + whistle_hz / sample_rate).fract();
                sample += (whistle_phase * std::f32::consts::TAU).sin()
                    * 0.018
                    * (p.boost_bar.max(0.0) * 2.0).min(1.0);
                noise_state = (noise_state * 16807.0).fract();
                if p.bov_open {
                    sample += (noise_state - 0.5) * 0.20;
                }
                let cutoff = 0.18 + (p.rpm / 8_000.0).clamp(0.0, 1.0) * 0.35;
                lowpass += (sample - lowpass) * cutoff;
                // Híbrido: gravações reais costuradas pela física. Cada loop
                // é nomeado pela rotação; pitch e crossfade seguem o rpm e
                // a carga escolhe entre loops on/off quando existirem.
                let mut recorded = 0.0f32;
                if !engine_samples.is_empty() {
                    let want_on = p.throttle > 0.18;
                    let mut best: Vec<(usize, f32)> = engine_samples
                        .iter()
                        .enumerate()
                        .filter(|(_, s)| s.on_load == want_on)
                        .map(|(i, s)| (i, (s.rpm - p.rpm).abs()))
                        .collect();
                    if best.is_empty() {
                        best = engine_samples.iter().enumerate().map(|(i, s)| (i, (s.rpm - p.rpm).abs())).collect();
                    }
                    best.sort_by(|a, b| a.1.partial_cmp(&b.1).unwrap());
                    let mut total_weight = 0.0f32;
                    for (index, distance) in best.iter().take(1) {
                        let sample = &engine_samples[*index];
                        let weight = 1.0 / (1.0 + distance / 700.0);
                        let position = &mut sample_positions[*index];
                        *position = (*position + (p.rpm / sample.rpm).clamp(0.55, 1.45) * p.time_scale)
                            .rem_euclid(sample.samples.len() as f32);
                        recorded += sample.samples[*position as usize] * weight;
                        total_weight += weight;
                    }
                    if total_weight > 0.0 {
                        recorded /= total_weight;
                    }
                }
                let _ = recorded;
                let hybrid = lowpass;
                let driven = (hybrid * 1.6).tanh() * 0.75;
                let out = if p.enabled && p.rpm > 300.0 && driven.is_finite() { driven } else { 0.0 };
                for channel in frame.iter_mut() {
                    *channel = out;
                }
            }
        },
        |_| {},
        None,
    ).ok()?;
    stream.play().ok()?;
    Some(stream)
}
use sim_core::{DriverInput, FixedClock, Gear, Snapshot, SYNC_DT_SECONDS};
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
    bench: MechanicalBench,
    cylinders: [Cylinder; 6],
    bank_pressure_pa: [f64; 2],
    turbos: [Turbo; 2],
    previous_throttle: f64,
    audio_params: Arc<Mutex<AudioParams>>,
    _audio_stream: Option<cpal::Stream>,
    sound_enabled: bool,
    samples_loaded: usize,
    mean_gas_torque_nm: f64,
    pv_trace: Vec<(f64, f64)>,
    tick: u64,
    previous_snapshot: Snapshot,
    current_snapshot: Snapshot,
    clock: FixedClock,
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

        let bench = MechanicalBench::default();
        let snapshot = Snapshot {
            tick: 0,
            crank_angle_rad: bench.theta_rad,
            rpm: bench.rpm(),
            input: DriverInput::default(),
        };
        let audio_params = Arc::new(Mutex::new(AudioParams {
            rpm: 950.0,
            throttle: 0.0,
            boost_bar: 0.0,
            turbo_rpm: 20_000.0,
            bov_open: false,
            enabled: true,
            crank_angle_deg: 0.0,
            time_scale: 0.1,
            exhaust_pulse: 0.0,
        }));
        let audio_stream = start_audio(audio_params.clone());
        Self {
            bench,
            cylinders: std::array::from_fn(|i| Cylinder::with_firing_offset(FIRING_OFFSET_DEG[i])),
            bank_pressure_pa: [105_000.0, 105_000.0],
            turbos: [Turbo::default(), Turbo::default()],
            previous_throttle: 0.0,
            audio_params,
            _audio_stream: audio_stream,
            sound_enabled: true,
            samples_loaded: load_engine_samples().len(),
            mean_gas_torque_nm: 0.0,
            pv_trace: Vec::new(),
            tick: 0,
            previous_snapshot: snapshot,
            current_snapshot: snapshot,
            clock: FixedClock::default(),
            graph: build_rb26_skeleton(),
            input: DriverInput::default(),
            time_scale: 0.1,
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

    fn advance_physics(&mut self, frame_dt: f64) {
        if self.paused {
            self.clock.steps_last_frame = 0;
            return;
        }

        let input = self.input;
        let bench = &mut self.bench;
        let cylinders = &mut self.cylinders;
        let bank_pressure_pa = &mut self.bank_pressure_pa;
        let turbos = &mut self.turbos;
        let previous_throttle = &mut self.previous_throttle;
        let mean_gas_torque_nm = &mut self.mean_gas_torque_nm;
        let pv_trace = &mut self.pv_trace;
        let tick = &mut self.tick;
        let previous_snapshot = &mut self.previous_snapshot;
        let current_snapshot = &mut self.current_snapshot;
        self.clock.advance(frame_dt, self.time_scale, || {
            *previous_snapshot = *current_snapshot;
            // AAC/IAC: abertura mínima que segura a marcha lenta ~950 rpm.
            let idle_opening = (0.10 + (950.0 - bench.rpm()) * 0.0004).clamp(0.04, 0.35);
            // Limitador de giro: corte de ignição/combustível a 8.000 rpm.
            let rev_limited = bench.rpm() > 8_000.0;
            let effective_throttle = if rev_limited { 0.0 } else { input.throttle.max(idle_opening) };
            let ignition = input.ignition_on && !rev_limited;
            let throttle_closed_fast = *previous_throttle - input.throttle > 0.3;
            *previous_throttle = input.throttle;
            for turbo in turbos.iter_mut() {
                turbo.step(bench.rpm(), effective_throttle, throttle_closed_fast, SYNC_DT_SECONDS);
            }
            let boost_pa = (turbos[0].boost_pressure_pa + turbos[1].boost_pressure_pa) / 2.0;
            let intake_temp_k = (turbos[0].intake_temp_k + turbos[1].intake_temp_k) / 2.0;
            let mut total_gas_torque = 0.0;
            for (i, cylinder) in cylinders.iter_mut().enumerate() {
                cylinder.exhaust_pressure_pa = bank_pressure_pa[usize::from(i >= 3)];
                cylinder.intake_pressure_pa = boost_pa;
                cylinder.intake_temp_k = intake_temp_k;
                cylinder.step(bench.omega_rad_s, effective_throttle, ignition, SYNC_DT_SECONDS);
                total_gas_torque += cylinder.gas_torque_nm;
            }
            // Bancos de escape: contrapressão sobe com carga/rotação.
            for bank in bank_pressure_pa.iter_mut() {
                let target = 105_000.0 + effective_throttle * bench.rpm() * 2.0
                    + (boost_pa - 101_325.0).max(0.0) * 0.55;
                *bank += (target - *bank) * 0.002;
            }
            bench.gas_torque_nm = total_gas_torque;
            *mean_gas_torque_nm += (total_gas_torque - *mean_gas_torque_nm) * 0.002;
            pv_trace.push((cylinders[0].volume_m3() * 1e6, cylinders[0].pressure_pa / 1e5));
            if pv_trace.len() > 4_000 {
                pv_trace.drain(..2_000);
            }
            bench.step(input, SYNC_DT_SECONDS);
            *tick += 1;
            *current_snapshot = Snapshot {
                tick: *tick,
                crank_angle_rad: bench.theta_rad,
                rpm: bench.rpm(),
                input,
            };
        });
    }

    fn render_snapshot(&self) -> Snapshot {
        Snapshot::interpolated(
            self.previous_snapshot,
            self.current_snapshot,
            self.clock.alpha(),
        )
    }
}

impl eframe::App for Rb26LabApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let now = Instant::now();
        let frame_dt = now.duration_since(self.last_frame).as_secs_f64().clamp(0.0, 0.1);
        self.last_frame = now;
        self.frame_ms_ema = self.frame_ms_ema * 0.92 + frame_dt * 1_000.0 * 0.08;

        self.read_keyboard(ctx, frame_dt);
        self.advance_physics(frame_dt);
        if let Ok(mut audio) = self.audio_params.lock() {
            audio.rpm = self.bench.rpm() as f32;
            audio.crank_angle_deg = self.cylinders[0].cycle_angle_deg as f32;
            audio.time_scale = self.time_scale as f32;
            audio.exhaust_pulse = (self.mean_gas_torque_nm / 220.0).clamp(0.0, 1.5) as f32;
            audio.throttle = self.input.throttle as f32;
            audio.boost_bar = self.turbos[0].boost_gauge_bar() as f32;
            audio.turbo_rpm = self.turbos[0].shaft_rpm as f32;
            audio.bov_open = self.turbos[0].bov_open;
            audio.enabled = self.sound_enabled && !self.paused && self.input.ignition_on;
        }
        let render_snapshot = self.render_snapshot();
        let cylinders_visual = self.cylinders;
        let clock = self.clock;
        let graph_components = self.graph.components().len();
        let graph_ports = self.graph.ports().len();
        let graph_edges = self.graph.edges().len();
        let graph_state_slots = self.graph.state().len();
        let bench = self.bench;
        let piston1_mm =
            (piston_position_m(bench.theta_rad) - (ROD_LENGTH_M - CRANK_RADIUS_M)) * 1_000.0;
        let inertia = variable_inertia(bench.theta_rad);
        let cylinder = self.cylinders[0];
        let mean_gas_torque_nm = self.mean_gas_torque_nm;
        let bank_pressure_pa = self.bank_pressure_pa;
        let turbos = self.turbos;
        let mean_imep_pa =
            self.cylinders.iter().map(|c| c.last_imep_pa).sum::<f64>() / 6.0;
        let pv_trace = self.pv_trace.clone();

        egui::SidePanel::left("controls")
            .resizable(false)
            .default_width(300.0)
            .show(ctx, |ui| {
                ui.heading("RB26 Lab");
                ui.label("E7 — áudio e visual");
                ui.separator();

                ui.label(format!("FPS: {:.0}", 1_000.0 / self.frame_ms_ema.max(0.001)));
                ui.label(format!("Frame: {:.2} ms", self.frame_ms_ema));
                ui.label(format!("Tick físico: {}", render_snapshot.tick));
                ui.label(format!("Tempo físico: {:.3} s", render_snapshot.time_seconds()));
                ui.label(format!("Passos neste frame: {}", clock.steps_last_frame));
                ui.label(format!("Alpha de interpolação: {:.3}", clock.alpha()));
                ui.label(format!("Tempo descartado: {:.3} s", clock.dropped_seconds));
                ui.separator();

                ui.heading("Comandos");
                ui.add(egui::Slider::new(&mut self.input.throttle, 0.0..=1.0).text("Acelerador"));
                ui.add(egui::Slider::new(&mut self.input.clutch, 0.0..=1.0).text("Embreagem"));
                ui.checkbox(&mut self.input.ignition_on, "Ignição ligada");
                ui.checkbox(&mut self.paused, "Pausar física (Espaço)");
                ui.checkbox(&mut self.sound_enabled, "Som do motor");
                ui.label(format!("Loops reais carregados: {}", self.samples_loaded));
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
                ui.label(format!("RPM do virabrequim: {:.0}", render_snapshot.rpm));
                ui.label(format!("RPM do rolo: {:.0}", bench.load_rpm()));
                ui.label(format!("Embreagem: {}", bench.clutch_state.label()));
                ui.label(format!("Torque da bancada: {:.0} N·m", bench.drive_torque_nm));
                ui.label(format!("Torque de atrito: {:.1} N·m", bench.friction_torque_nm));
                ui.label(format!("J(θ): {inertia:.4} kg·m²"));
                ui.label(format!("Pistão 1 acima do PMI: {piston1_mm:.1} mm"));
                ui.label(format!(
                    "Ângulo interpolado: {:.1}°",
                    render_snapshot.crank_angle_rad.to_degrees()
                )); 
                ui.separator();
                ui.small("W/S: acelerador · C: embreagem · Q/E: marchas · N: neutro");
                ui.small("Som sintetizado dos pulsos de ignição, assobio dos turbos e BOV. Sobe a escala de tempo para 1,0 para ouvir o ronco real.");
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
