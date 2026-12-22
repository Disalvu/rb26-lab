//! Som do motor a partir do gás simulado.
//!
//! A fonte é a vazão instantânea de cada válvula de escape, calculada a
//! 48 kHz pelo cilindro 0D. Ela entra em guias de onda 1D (ondas de pressão
//! indo e voltando, em Pa) com a topologia do carro: seis primários, dois
//! coletores de três, duas turbinas, downpipes, junção, tubo, ressonador,
//! abafador e ponteira. O que se ouve é a derivada da vazão na ponta.
//! Não há oscilador nem gravação no som do escape.
//!
//! Hipóteses: acoplamento só no sentido cilindro→escape, temperatura fixa por
//! trecho e geometria estimada — comprimentos e áreas NÃO são dados Nissan.

use crate::engine::Rng;
use crate::thermo::{Cylinder, GAS_RATE_HZ};
use crate::turbo::{Turbo, AMBIENT_PRESSURE_PA};
use std::f64::consts::{PI, TAU};

const GAS_CONSTANT: f64 = 287.0;
const GAMMA: f64 = 1.33;
const FUEL_LHV_J_KG: f64 = 44.0e6;
/// Parte do combustível não queimado que inflama no coletor (estouros do
/// corte). Estimativa rotulada.
const AFTERFIRE_FRACTION: f64 = 0.10;

/// Coeficiente de um passa-baixa de um polo.
fn pole(cutoff_hz: f64) -> f64 {
    1.0 - (-TAU * cutoff_hz / GAS_RATE_HZ).exp()
}

#[derive(Clone, Copy, Default)]
struct LowPass {
    state: f64,
    k: f64,
}

impl LowPass {
    fn new(cutoff_hz: f64) -> Self {
        Self { state: 0.0, k: pole(cutoff_hz) }
    }

    fn step(&mut self, x: f64) -> f64 {
        self.state += (x - self.state) * self.k;
        self.state
    }
}

/// Passa-banda: diferença de dois passa-baixas.
#[derive(Clone, Copy)]
struct Band(LowPass, LowPass);

impl Band {
    fn new(low_hz: f64, high_hz: f64) -> Self {
        Self(LowPass::new(low_hz), LowPass::new(high_hz))
    }

    fn step(&mut self, x: f64) -> f64 {
        let y = self.1.step(x);
        y - self.0.step(y)
    }
}

/// Linha de atraso fracionária.
struct Delay {
    buffer: Vec<f64>,
    write: usize,
}

impl Delay {
    fn new(max_samples: f64) -> Self {
        let len = (max_samples as usize + 4).next_power_of_two();
        Self { buffer: vec![0.0; len], write: 0 }
    }

    fn read(&self, delay: f64) -> f64 {
        let mask = self.buffer.len() - 1;
        let whole = delay as usize;
        let frac = delay - whole as f64;
        let newest = self.write + self.buffer.len();
        let a = self.buffer[(newest - whole) & mask];
        let b = self.buffer[(newest - whole - 1) & mask];
        a + (b - a) * frac
    }

    fn push(&mut self, x: f64) {
        self.write = (self.write + 1) & (self.buffer.len() - 1);
        self.buffer[self.write] = x;
    }
}

/// Trecho de tubo: onda de ida, onda de volta, perdas e impedância.
struct Pipe {
    forward: Delay,
    backward: Delay,
    delay: f64,
    gain: f64,
    forward_loss: LowPass,
    backward_loss: LowPass,
    /// Admitância acústica A/(ρc), em m³/(s·Pa).
    admittance: f64,
    /// Onda de alta pressão anda mais rápido (c+u) e a frente empina.
    steepening: f64,
    mean: LowPass,
}

impl Pipe {
    fn new(length_m: f64, diameter_m: f64, temp_k: f64, loss_hz: f64, gain: f64) -> Self {
        let c = (GAMMA * GAS_CONSTANT * temp_k).sqrt();
        let rho = AMBIENT_PRESSURE_PA / (GAS_CONSTANT * temp_k);
        let delay = (length_m / c * GAS_RATE_HZ - 1.0).max(1.0);
        Self {
            forward: Delay::new(delay * 1.3),
            backward: Delay::new(delay * 1.3),
            delay,
            gain,
            forward_loss: LowPass::new(loss_hz),
            backward_loss: LowPass::new(loss_hz),
            admittance: PI / 4.0 * diameter_m * diameter_m / (rho * c),
            steepening: 0.0,
            mean: LowPass::new(8.0),
        }
    }

    fn with_steepening(mut self) -> Self {
        self.steepening = (GAMMA + 1.0) / (2.0 * GAMMA) / AMBIENT_PRESSURE_PA;
        self
    }

    /// Onda que chega à ponta direita.
    fn right(&mut self) -> f64 {
        let mut x = self.forward.read(self.delay);
        if self.steepening > 0.0 {
            let shift = (self.steepening * (x - self.mean.step(x))).clamp(-0.2, 0.2);
            x = self.forward.read(self.delay * (1.0 - shift));
        }
        self.forward_loss.step(x) * self.gain
    }

    /// Onda que volta à ponta esquerda.
    fn left(&mut self) -> f64 {
        let x = self.backward.read(self.delay);
        self.backward_loss.step(x) * self.gain
    }
}

/// Coletor de três: junção com volume (coletor + carcaça) e turbina em série.
#[derive(Clone, Copy, Default)]
struct Bank {
    volume_wave: f64,
}

const TURBINE_RESISTANCE: f64 = 7.0e4;
/// Volume acústico do coletor e da voluta (estimativa).
const BANK_VOLUME_M3: f64 = 0.25e-3;

pub struct SoundInput<'a> {
    pub cylinders: &'a [Cylinder; 6],
    pub turbos: &'a [Turbo; 2],
}

pub struct EngineSound {
    rng: Rng,
    primaries: [Pipe; 6],
    banks: [Bank; 2],
    downpipes: [Pipe; 2],
    line: [Pipe; 5],
    tail_reflection: LowPass,
    tail_flow: f64,
    directivity: LowPass,
    jet_noise: Band,
    valve_noise: [LowPass; 6],
    intake_duct: Delay,
    intake_loss: LowPass,
    intake_out: Band,
    cylinder_pressure: f64,
    block: Band,
    shaft_phase: [f64; 2],
    blade_noise: Band,
    bov_noise: Band,
    last_boost_pa: f64,
    bov_level: LowPass,
    dc: [f64; 2],
    echo: Delay,
    loudness: f64,
}

impl Default for EngineSound {
    fn default() -> Self {
        // Primários desiguais: é o que dá a aspereza do seis com dois turbos.
        let primary = [0.34, 0.26, 0.20, 0.22, 0.29, 0.38];
        Self {
            rng: Rng::new(0x0052_4232_3644_4554),
            primaries: primary.map(|l| Pipe::new(l, 0.040, 1_050.0, 18_000.0, 0.985)),
            banks: [Bank::default(); 2],
            downpipes: [
                Pipe::new(0.62, 0.070, 880.0, 14_000.0, 0.97).with_steepening(),
                Pipe::new(0.45, 0.070, 880.0, 14_000.0, 0.97).with_steepening(),
            ],
            line: [
                Pipe::new(1.10, 0.080, 780.0, 12_000.0, 0.95).with_steepening(),
                Pipe::new(0.32, 0.125, 720.0, 9_000.0, 0.90),
                Pipe::new(1.25, 0.080, 660.0, 12_000.0, 0.95).with_steepening(),
                Pipe::new(0.38, 0.170, 600.0, 6_500.0, 0.82),
                Pipe::new(0.33, 0.090, 560.0, 14_000.0, 0.98),
            ],
            tail_reflection: LowPass::new(1_300.0),
            tail_flow: 0.0,
            directivity: LowPass::new(7_000.0),
            jet_noise: Band::new(600.0, 7_000.0),
            valve_noise: [LowPass::new(10_000.0); 6],
            intake_duct: Delay::new(200.0),
            intake_loss: LowPass::new(1_400.0),
            intake_out: Band::new(60.0, 1_800.0),
            cylinder_pressure: 6.0 * AMBIENT_PRESSURE_PA,
            block: Band::new(700.0, 2_800.0),
            shaft_phase: [0.0; 2],
            blade_noise: Band::new(3_000.0, 9_000.0),
            bov_noise: Band::new(900.0, 5_000.0),
            last_boost_pa: AMBIENT_PRESSURE_PA,
            bov_level: LowPass::new(25.0),
            dc: [0.0; 2],
            echo: Delay::new(1_500.0),
            loudness: 5.0,
        }
    }
}

impl EngineSound {
    pub fn step(&mut self, input: SoundInput<'_>) -> [f32; 2] {
        let exhaust = self.exhaust(input.cylinders);
        let intake = self.intake(input.cylinders);
        let block = self.block(input.cylinders);
        let turbo = self.turbos(input.turbos);
        self.listener(exhaust, intake + block + turbo)
    }

    /// Pressão irradiada pela ponteira a ~1 m (Pa).
    fn exhaust(&mut self, cylinders: &[Cylinder; 6]) -> f64 {
        // 1. Todas as ondas que chegam às junções neste instante.
        let primary_right: [f64; 6] = std::array::from_fn(|i| self.primaries[i].right());
        let primary_left: [f64; 6] = std::array::from_fn(|i| self.primaries[i].left());
        let down_right: [f64; 2] = std::array::from_fn(|i| self.downpipes[i].right());
        let down_left: [f64; 2] = std::array::from_fn(|i| self.downpipes[i].left());
        let line_right: [f64; 5] = std::array::from_fn(|i| self.line[i].right());
        let line_left: [f64; 5] = std::array::from_fn(|i| self.line[i].left());

        // 2. Válvulas: vazão volumétrica do gás entra no primário.
        for (i, cylinder) in cylinders.iter().enumerate() {
            let pipe = &mut self.primaries[i];
            let rho = cylinder.exhaust_pressure_pa / (GAS_CONSTANT * cylinder.temperature_k);
            let mut flow = cylinder.exhaust_flow_kg_s / rho;
            // Jato turbulento no assento da válvula, só enquanto há vazão.
            flow *= 1.0 + 0.16 * self.valve_noise[i].step(self.rng.bipolar());
            flow += cylinder.unburned_flow_kg_s * FUEL_LHV_J_KG * AFTERFIRE_FRACTION
                * (GAMMA - 1.0)
                / (GAMMA * cylinder.exhaust_pressure_pa);
            let reflection = 0.95 - 0.45 * cylinder.exhaust_lift;
            pipe.forward.push(flow / pipe.admittance + reflection * primary_left[i]);
        }

        // 3. Coletores 1-2-3 e 4-5-6 com a turbina de cada um.
        for b in 0..2 {
            let y_down = self.downpipes[b].admittance;
            let y_turbine = 1.0 / (TURBINE_RESISTANCE + 1.0 / y_down);
            let y_volume =
                2.0 * GAS_RATE_HZ * BANK_VOLUME_M3 / (GAMMA * AMBIENT_PRESSURE_PA);
            let mut numerator = 2.0 * y_turbine * down_left[b]
                + 2.0 * y_volume * self.banks[b].volume_wave;
            let mut total = y_turbine + y_volume;
            for i in b * 3..b * 3 + 3 {
                numerator += 2.0 * self.primaries[i].admittance * primary_right[i];
                total += self.primaries[i].admittance;
            }
            let p = numerator / total;
            for i in b * 3..b * 3 + 3 {
                self.primaries[i].backward.push(p - primary_right[i]);
            }
            self.banks[b].volume_wave = p - self.banks[b].volume_wave;
            let through = (p - 2.0 * down_left[b]) * y_turbine;
            self.downpipes[b].forward.push(down_left[b] + through / y_down);
        }

        // 4. Junção dos downpipes no tubo central.
        let y = [
            self.downpipes[0].admittance,
            self.downpipes[1].admittance,
            self.line[0].admittance,
        ];
        let p = 2.0 * (y[0] * down_right[0] + y[1] * down_right[1] + y[2] * line_left[0])
            / (y[0] + y[1] + y[2]);
        self.downpipes[0].backward.push(p - down_right[0]);
        self.downpipes[1].backward.push(p - down_right[1]);
        self.line[0].forward.push(p - line_left[0]);

        // 5. Mudanças de seção: ressonador, abafador, ponteira.
        for i in 0..4 {
            let (ya, yb) = (self.line[i].admittance, self.line[i + 1].admittance);
            let p = 2.0 * (ya * line_right[i] + yb * line_left[i + 1]) / (ya + yb);
            self.line[i].backward.push(p - line_right[i]);
            self.line[i + 1].forward.push(p - line_left[i + 1]);
        }

        // 6. Ponta aberta: reflete grave invertido, irradia o resto.
        let arriving = line_right[4];
        let reflected = -0.95 * self.tail_reflection.step(arriving);
        self.line[4].backward.push(reflected);
        let flow = (arriving - reflected) * self.line[4].admittance;
        let derivative = (flow - self.tail_flow) * GAS_RATE_HZ;
        self.tail_flow = flow;
        // Monopolo em meio espaço a 1 m: p = ρ/(2πr)·dQ/dt.
        let tone = self.directivity.step(derivative) * 1.2 / TAU;
        // Ruído do jato: cresce com a velocidade instantânea na ponta.
        let area = PI / 4.0 * 0.090 * 0.090;
        let speed = flow.max(0.0) / area;
        let jet = self.jet_noise.step(self.rng.bipolar()) * 1.6e-3 * speed * speed;
        tone + jet
    }

    /// Ronco das seis borboletas, pela tomada de ar (ouvido de longe).
    fn intake(&mut self, cylinders: &[Cylinder; 6]) -> f64 {
        let flow: f64 = cylinders.iter().map(|c| c.throttle_flow_kg_s).sum();
        // Duto de ~0,7 m fechado no motor e aberto na tomada.
        let back = self.intake_loss.step(self.intake_duct.read(194.0));
        let x = flow - 0.6 * back;
        self.intake_duct.push(x);
        self.intake_out.step(x) * 60.0
    }

    /// Ruído estrutural: o bloco responde à subida de pressão da queima.
    fn block(&mut self, cylinders: &[Cylinder; 6]) -> f64 {
        let pressure: f64 = cylinders.iter().map(|c| c.pressure_pa).sum();
        let rate = pressure - self.cylinder_pressure;
        self.cylinder_pressure = pressure;
        self.block.step(rate) * 1.2e-4
    }

    fn turbos(&mut self, turbos: &[Turbo; 2]) -> f64 {
        let mut out = 0.0;
        for (i, turbo) in turbos.iter().enumerate() {
            // Os dois eixos nunca giram idênticos: ~1% de diferença.
            let hz = turbo.shaft_rpm / 60.0 * if i == 0 { 1.0 } else { 1.011 };
            self.shaft_phase[i] = (self.shaft_phase[i] + hz / GAS_RATE_HZ).fract();
            let level = (turbo.shaft_rpm / 120_000.0).powi(3);
            out += (self.shaft_phase[i] * TAU).sin() * 0.45 * level;
            out += self.blade_noise.step(self.rng.bipolar()) * 0.8 * level;
        }
        // BOV: ruído proporcional ao ar que sai do plenum.
        let boost = turbos[0].boost_pressure_pa;
        let vent = if turbos[0].bov_open {
            (self.last_boost_pa - boost).max(0.0) * GAS_RATE_HZ / 12.0
        } else {
            0.0
        };
        // A pressão muda uma vez por tick; o passa-baixa refaz a média.
        self.last_boost_pa = boost;
        let level = self.bov_level.step(vent * 12.0);
        out + self.bov_noise.step(self.rng.bipolar()) * level * 2.0e-5
    }

    /// Ouvido: reflexões curtas do chão/parede, compressão e saída estéreo.
    fn listener(&mut self, exhaust: f64, front: f64) -> [f32; 2] {
        let direct = exhaust + front;
        self.echo.push(direct);
        let left = direct + 0.22 * self.echo.read(171.0) + 0.13 * self.echo.read(743.0);
        let right = direct + 0.22 * self.echo.read(229.0) + 0.13 * self.echo.read(911.0);

        // Um motor vai de ~80 a ~125 dB. O ganho lento comprime essa faixa
        // para caber no alto-falante sem achatar os pulsos.
        let level = direct.abs();
        let rate = if level > self.loudness { 1.0 / 1_500.0 } else { 1.0 / 24_000.0 };
        self.loudness += (level - self.loudness) * rate;
        let gain = 0.055 / self.loudness.max(0.5).powf(0.72);

        let mut out = [0.0; 2];
        for (c, x) in [left, right].into_iter().enumerate() {
            self.dc[c] += (x - self.dc[c]) * 0.002;
            let y = (x - self.dc[c]) * gain;
            // Linear até 0,6; acima disso dobra suave até 1.
            let a = y.abs();
            let soft = if a <= 0.6 { a } else { 0.6 + 0.4 * ((a - 0.6) / 0.4).tanh() };
            out[c] = (soft.min(1.0) * y.signum()) as f32;
        }
        out
    }
}
