//! Motor completo sem interface: seis cilindros, turbos, ECU e som.
//!
//! O app e os testes avançam exatamente este mesmo código.

use crate::acoustics::{EngineSound, SoundInput};
use crate::mechanics::MechanicalBench;
use crate::thermo::{Cylinder, FIRING_OFFSET_DEG, GAS_RATE_HZ};
use crate::turbo::{Turbo, AMBIENT_PRESSURE_PA};
use crate::{DriverInput, SYNC_DT_SECONDS};

/// Rotação de corte do limitador.
pub const REV_LIMIT_RPM: f64 = 8_000.0;
/// O corte só solta aqui: a histerese dá o "bate-corte".
pub const REV_RESUME_RPM: f64 = 7_900.0;
pub const IDLE_RPM: f64 = 950.0;
/// Corte de combustível em desaceleração (pedal solto).
const OVERRUN_CUT_RPM: f64 = 2_200.0;
const OVERRUN_RESUME_RPM: f64 = 1_500.0;

/// Velocidade máxima da borboleta (cursos por segundo): cabo e mola reais
/// não dão salto instantâneo, nem quando o controle da tela dá.
const THROTTLE_SLEW_PER_S: f64 = 10.0;

/// Amostras de áudio por tick físico: 0,25 ms × 48 kHz.
pub const SAMPLES_PER_TICK: usize = 12;

/// Gerador determinístico (xorshift64*), para replay idêntico.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Self(seed | 1)
    }

    /// Uniforme em [-1, 1).
    pub fn bipolar(&mut self) -> f64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        let bits = self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 11;
        bits as f64 / (1u64 << 52) as f64 - 1.0
    }
}

/// Parte do estado que a interface mostra (cópia barata).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EngineState {
    pub tick: u64,
    pub bench: MechanicalBench,
    pub cylinders: [Cylinder; 6],
    pub turbos: [Turbo; 2],
    pub bank_pressure_pa: [f64; 2],
    pub mean_gas_torque_nm: f64,
    /// Limitador cortando injeção e faísca agora.
    pub rev_cut: bool,
    /// Corte de combustível de desaceleração ativo.
    pub overrun_cut: bool,
    /// Posição real da borboleta, seguindo o pedal.
    pub pedal: f64,
    /// Abertura extra da válvula de marcha lenta (AAC/IAC).
    pub idle_opening: f64,
}

pub struct Engine {
    pub state: EngineState,
    sound: EngineSound,
    rng: Rng,
}

impl Default for Engine {
    fn default() -> Self {
        Self {
            state: EngineState {
                tick: 0,
                bench: MechanicalBench::default(),
                cylinders: std::array::from_fn(|i| {
                    Cylinder::with_firing_offset(FIRING_OFFSET_DEG[i])
                }),
                turbos: [Turbo::default(); 2],
                bank_pressure_pa: [105_000.0; 2],
                mean_gas_torque_nm: 0.0,
                rev_cut: false,
                overrun_cut: false,
                pedal: 0.0,
                idle_opening: 0.035,
            },
            sound: EngineSound::default(),
            rng: Rng::new(0x5242_3236),
        }
    }
}

impl Engine {
    /// Avança um tick de 0,25 ms e devolve o som estéreo desse intervalo.
    pub fn step(&mut self, input: DriverInput) -> [[f32; 2]; SAMPLES_PER_TICK] {
        let input = input.sanitized();
        let s = &mut self.state;
        let rpm = s.bench.rpm();
        let slew = THROTTLE_SLEW_PER_S * SYNC_DT_SECONDS;
        s.pedal += (input.throttle - s.pedal).clamp(-slew, slew);
        let pedal = s.pedal;

        // Limitador com histerese.
        if rpm >= REV_LIMIT_RPM {
            s.rev_cut = true;
        } else if rpm < REV_RESUME_RPM {
            s.rev_cut = false;
        }
        let pedal_released = pedal < 0.02;
        if !pedal_released || rpm < OVERRUN_RESUME_RPM {
            s.overrun_cut = false;
        } else if rpm > OVERRUN_CUT_RPM {
            s.overrun_cut = true;
        }
        let spark_on = input.ignition_on && !s.rev_cut;
        let fuel_on = spark_on && !s.overrun_cut;

        // AAC/IAC: controle PI de marcha lenta com pedal solto.
        let error = IDLE_RPM - rpm;
        if pedal_released && fuel_on && rpm < OVERRUN_CUT_RPM {
            s.idle_opening += error * 1.0e-4 * SYNC_DT_SECONDS;
        }
        s.idle_opening = s.idle_opening.clamp(0.02, 0.16);
        let idle = (s.idle_opening + error.clamp(-300.0, 300.0) * 6.0e-5).clamp(0.02, 0.22);
        let throttle = pedal.max(idle);

        // Turbos: sem combustão sobra pouca energia no escape.
        let exhaust_energy = if fuel_on { throttle } else { throttle * 0.25 };
        // A BOV é aberta pelo vácuo pós-borboleta contra a pressão do plenum.
        let boost_pa = (s.turbos[0].boost_pressure_pa + s.turbos[1].boost_pressure_pa) / 2.0;
        let bov_vacuum = pedal < 0.12 && boost_pa > AMBIENT_PRESSURE_PA + 5_000.0;
        for turbo in &mut s.turbos {
            turbo.step(rpm, exhaust_energy, bov_vacuum, SYNC_DT_SECONDS);
        }
        let intake_temp_k = (s.turbos[0].intake_temp_k + s.turbos[1].intake_temp_k) / 2.0;
        for bank in &mut s.bank_pressure_pa {
            let target = 103_000.0
                + exhaust_energy * rpm * 2.0
                + (boost_pa - AMBIENT_PRESSURE_PA).max(0.0) * 0.55;
            *bank += (target - *bank) * 0.002;
        }

        let dt = 1.0 / GAS_RATE_HZ;
        let omega = s.bench.omega_rad_s;
        let mut torque_sum = 0.0;
        let mut samples = [[0.0; 2]; SAMPLES_PER_TICK];
        for sample in &mut samples {
            for (i, cylinder) in s.cylinders.iter_mut().enumerate() {
                cylinder.exhaust_pressure_pa = s.bank_pressure_pa[i / 3];
                cylinder.intake_pressure_pa = boost_pa;
                cylinder.intake_temp_k = intake_temp_k;
                let before = cylinder.cycle_angle_deg;
                cylinder.substep(omega, throttle, fuel_on, spark_on, dt);
                if before < 600.0 && cylinder.cycle_angle_deg >= 600.0 {
                    // Dispersão ciclo a ciclo: maior com pouca carga e muito
                    // resíduo, como num motor real (estimativa).
                    let spread = 0.02 + 0.10 * cylinder.burned_fraction.clamp(0.0, 0.6);
                    cylinder.burn_heat_scale = 1.0 + spread * self.rng.bipolar();
                    cylinder.burn_duration_scale = 1.0 + 2.0 * spread * self.rng.bipolar();
                }
                torque_sum += cylinder.gas_torque_nm;
            }
            *sample = self.sound.step(SoundInput {
                cylinders: &s.cylinders,
                turbos: &s.turbos,
            });
        }

        s.bench.gas_torque_nm = torque_sum / SAMPLES_PER_TICK as f64;
        s.mean_gas_torque_nm += (s.bench.gas_torque_nm - s.mean_gas_torque_nm) * 0.002;
        s.bench.step(input, SYNC_DT_SECONDS);
        s.tick += 1;
        samples
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Gear;

    fn neutral(throttle: f64) -> DriverInput {
        DriverInput { throttle, clutch: 0.0, gear: Gear::Neutral, ignition_on: true }
    }

    fn run(engine: &mut Engine, input: DriverInput, seconds: f64) -> (f64, f64) {
        let (mut min, mut max) = (f64::MAX, 0.0_f64);
        for _ in 0..(seconds / SYNC_DT_SECONDS) as usize {
            engine.step(input);
            min = min.min(engine.state.bench.rpm());
            max = max.max(engine.state.bench.rpm());
        }
        (min, max)
    }

    #[test]
    fn idle_holds_with_pedal_released() {
        let mut engine = Engine::default();
        run(&mut engine, neutral(0.0), 6.0);
        let (min, max) = run(&mut engine, neutral(0.0), 4.0);
        assert!(min > 800.0 && max < 1_100.0, "lenta entre {min:.0} e {max:.0} rpm");
    }

    #[test]
    fn limiter_holds_8000_in_neutral_at_full_throttle() {
        let mut engine = Engine::default();
        run(&mut engine, neutral(0.0), 1.0);
        let (_, peak) = run(&mut engine, neutral(1.0), 3.0);
        assert!(peak < 8_100.0, "pico {peak:.0} rpm");
        let (min, max) = run(&mut engine, neutral(1.0), 5.0);
        assert!(min > 7_600.0 && max < 8_100.0, "corte entre {min:.0} e {max:.0} rpm");
    }

    #[test]
    fn limiter_holds_under_load() {
        let mut engine = Engine::default();
        let first = DriverInput { gear: Gear::First, ..neutral(1.0) };
        let (_, peak) = run(&mut engine, first, 20.0);
        assert!(peak > 7_950.0 && peak < 8_100.0, "pico {peak:.0} rpm");
    }

    #[test]
    fn revs_fall_back_to_idle_after_limiter() {
        let mut engine = Engine::default();
        run(&mut engine, neutral(1.0), 3.0);
        run(&mut engine, neutral(0.0), 8.0);
        let (min, max) = run(&mut engine, neutral(0.0), 2.0);
        assert!(min > 750.0 && max < 1_150.0, "voltou entre {min:.0} e {max:.0} rpm");
    }

    #[test]
    fn exhaust_valves_open_in_firing_order() {
        let mut engine = Engine::default();
        run(&mut engine, neutral(0.0), 2.0);
        let mut order = Vec::new();
        let mut open = engine.state.cylinders.map(|c| c.exhaust_lift > 0.0);
        while order.len() < 12 {
            engine.step(neutral(0.0));
            for (i, c) in engine.state.cylinders.iter().enumerate() {
                let now = c.exhaust_lift > 0.0;
                if now && !open[i] {
                    order.push(i + 1);
                }
                open[i] = now;
            }
        }
        let start = order.iter().position(|&c| c == 1).unwrap();
        assert_eq!(&order[start..start + 6], &[1, 5, 3, 6, 2, 4]);
    }

    #[test]
    fn sound_is_finite_bounded_and_deterministic() {
        let (mut a, mut b) = (Engine::default(), Engine::default());
        let mut energy = 0.0;
        for tick in 0..16_000 {
            let input = neutral(if tick < 4_000 { 0.0 } else { 1.0 });
            let (x, y) = (a.step(input), b.step(input));
            assert_eq!(x, y);
            for channel in x.iter().flatten() {
                assert!(channel.is_finite() && channel.abs() <= 1.0);
                energy += channel * channel;
            }
        }
        assert!(energy > 1.0, "motor mudo");
    }

    /// A fundamental do som tem de ser a frequência de ignição (3 por volta).
    #[test]
    fn sound_follows_firing_frequency() {
        let mut engine = Engine::default();
        let gear = DriverInput { gear: Gear::Fourth, ..neutral(1.0) };
        while engine.state.bench.rpm() < 5_000.0 {
            engine.step(gear);
            assert!(engine.state.tick < 400_000, "não chegou a 5.000 rpm");
        }
        let rpm = engine.state.bench.rpm();
        let audio: Vec<f64> =
            (0..400).flat_map(|_| engine.step(gear)).map(|s| f64::from(s[0])).collect();
        let power = |hz: f64| {
            let (mut re, mut im) = (0.0, 0.0);
            for (n, x) in audio.iter().enumerate() {
                let w = (std::f64::consts::PI * n as f64 / audio.len() as f64).sin().powi(2);
                let phase = std::f64::consts::TAU * hz * n as f64 / GAS_RATE_HZ;
                re += w * x * phase.cos();
                im += w * x * phase.sin();
            }
            re * re + im * im
        };
        let firing = rpm / 20.0;
        assert!(power(firing) > 4.0 * power(firing * 0.75));
        assert!(power(firing) > 4.0 * power(firing * 1.25));
    }
}
