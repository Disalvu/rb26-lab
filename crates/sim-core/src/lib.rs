//! Núcleo determinístico do RB26 Lab.
//!
//! Na E1 este crate contém o relógio físico de passo fixo, snapshots
//! interpoláveis, os comandos do usuário e um estado mecânico mínimo.
//! A termodinâmica, os
//! fluidos e a combustão entram nas etapas seguintes, sem animação falsa
//! disfarçada de física.

pub mod acoustics;
pub mod engine;
pub mod graph;
pub mod mechanics;
pub mod thermo;
pub mod turbo;

pub const SYNC_DT_SECONDS: f64 = 0.000_25;
pub const FINAL_DRIVE_RATIO: f64 = 3.545;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Gear {
    Neutral,
    First,
    Second,
    Third,
    Fourth,
    Fifth,
    Sixth,
}

impl Gear {
    pub fn ratio(self) -> Option<f64> {
        match self {
            Self::Neutral => None,
            Self::First => Some(3.827),
            Self::Second => Some(2.360),
            Self::Third => Some(1.685),
            Self::Fourth => Some(1.312),
            Self::Fifth => Some(1.000),
            Self::Sixth => Some(0.793),
        }
    }

    pub fn total_ratio(self) -> Option<f64> {
        self.ratio().map(|ratio| ratio * FINAL_DRIVE_RATIO)
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Neutral => "N",
            Self::First => "1",
            Self::Second => "2",
            Self::Third => "3",
            Self::Fourth => "4",
            Self::Fifth => "5",
            Self::Sixth => "6",
        }
    }

    pub fn up(self) -> Self {
        match self {
            Self::Neutral => Self::First,
            Self::First => Self::Second,
            Self::Second => Self::Third,
            Self::Third => Self::Fourth,
            Self::Fourth => Self::Fifth,
            Self::Fifth | Self::Sixth => Self::Sixth,
        }
    }

    pub fn down(self) -> Self {
        match self {
            Self::Neutral | Self::First => Self::Neutral,
            Self::Second => Self::First,
            Self::Third => Self::Second,
            Self::Fourth => Self::Third,
            Self::Fifth => Self::Fourth,
            Self::Sixth => Self::Fifth,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DriverInput {
    /// 0.0 = pedal solto, 1.0 = acelerador no fundo.
    pub throttle: f64,
    /// 0.0 = embreagem acoplada, 1.0 = pedal totalmente pressionado.
    pub clutch: f64,
    pub gear: Gear,
    pub ignition_on: bool,
}

impl Default for DriverInput {
    fn default() -> Self {
        Self {
            throttle: 0.0,
            clutch: 1.0,
            gear: Gear::Neutral,
            ignition_on: true,
        }
    }
}

impl DriverInput {
    pub fn sanitized(self) -> Self {
        Self {
            throttle: self.throttle.clamp(0.0, 1.0),
            clutch: self.clutch.clamp(0.0, 1.0),
            ..self
        }
    }
}

/// Estado mínimo da E0.
///
/// `rpm` ainda é apenas uma resposta de bancada para validar entrada,
/// renderização e telemetria. Ele será substituído pela dinâmica real do
/// virabrequim na E3 e pela combustão na E4.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShellState {
    pub tick: u64,
    pub crank_angle_rad: f64,
    pub rpm: f64,
    pub input: DriverInput,
}

impl Default for ShellState {
    fn default() -> Self {
        Self {
            tick: 0,
            crank_angle_rad: 0.0,
            rpm: 950.0,
            input: DriverInput::default(),
        }
    }
}

impl ShellState {
    pub fn time_seconds(&self) -> f64 {
        self.tick as f64 * SYNC_DT_SECONDS
    }

    pub fn step(&mut self, input: DriverInput) {
        self.input = input.sanitized();

        let target_rpm = if self.input.ignition_on {
            950.0 + self.input.throttle * 6_850.0
        } else {
            0.0
        };

        // Resposta de primeira ordem apenas para a casca E0. Não é modelo
        // de motor: serve para provar comandos, interpolação e telemetria.
        let response = 1.0 - (-SYNC_DT_SECONDS * 2.5).exp();
        self.rpm += (target_rpm - self.rpm) * response;

        let omega_rad_s = self.rpm * std::f64::consts::TAU / 60.0;
        self.crank_angle_rad = (self.crank_angle_rad + omega_rad_s * SYNC_DT_SECONDS)
            .rem_euclid(std::f64::consts::TAU);
        self.tick += 1;
    }
}

/// Fotografia imutável do estado físico para renderização e telemetria.
///
/// O renderizador nunca lê o estado mutável da física diretamente: ele
/// interpola entre dois snapshots consecutivos. Isso separa FPS de passo
/// físico e prepara o caminho para triple buffer entre threads.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Snapshot {
    pub tick: u64,
    pub crank_angle_rad: f64,
    pub rpm: f64,
    pub input: DriverInput,
}

impl From<ShellState> for Snapshot {
    fn from(state: ShellState) -> Self {
        Self {
            tick: state.tick,
            crank_angle_rad: state.crank_angle_rad,
            rpm: state.rpm,
            input: state.input,
        }
    }
}

impl Snapshot {
    pub fn time_seconds(&self) -> f64 {
        self.tick as f64 * SYNC_DT_SECONDS
    }

    pub fn interpolated(previous: Self, current: Self, alpha: f64) -> Self {
        let alpha = alpha.clamp(0.0, 1.0);
        let mut angle_delta = current.crank_angle_rad - previous.crank_angle_rad;
        if angle_delta > std::f64::consts::PI {
            angle_delta -= std::f64::consts::TAU;
        } else if angle_delta < -std::f64::consts::PI {
            angle_delta += std::f64::consts::TAU;
        }

        Self {
            tick: current.tick,
            crank_angle_rad: (previous.crank_angle_rad + angle_delta * alpha)
                .rem_euclid(std::f64::consts::TAU),
            rpm: previous.rpm + (current.rpm - previous.rpm) * alpha,
            input: current.input,
        }
    }
}

/// Relógio de passo fixo da E1.
///
/// O tempo de parede só alimenta o acumulador. A física avança em ticks
/// inteiros de `SYNC_DT_SECONDS`; o resto vira `alpha` de interpolação.
/// Se um frame travar, o excesso é descartado e contabilizado em vez de
/// virar uma espiral de passos atrasados.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FixedClock {
    accumulator_seconds: f64,
    pub dropped_seconds: f64,
    pub steps_last_frame: u32,
    pub max_steps_last_frame: u32,
}

impl Default for FixedClock {
    fn default() -> Self {
        Self {
            accumulator_seconds: 0.0,
            dropped_seconds: 0.0,
            steps_last_frame: 0,
            max_steps_last_frame: 0,
        }
    }
}

impl FixedClock {
    pub fn alpha(&self) -> f64 {
        (self.accumulator_seconds / SYNC_DT_SECONDS).clamp(0.0, 1.0)
    }

    pub fn advance<F>(&mut self, frame_dt_seconds: f64, time_scale: f64, mut step: F)
    where
        F: FnMut(),
    {
        let requested = (frame_dt_seconds.max(0.0) * time_scale.max(0.0)).min(0.25);
        let unclamped = frame_dt_seconds.max(0.0) * time_scale.max(0.0);
        if unclamped > requested {
            self.dropped_seconds += unclamped - requested;
        }

        self.accumulator_seconds += requested;
        let mut steps = 0_u32;
        while self.accumulator_seconds >= SYNC_DT_SECONDS {
            step();
            self.accumulator_seconds -= SYNC_DT_SECONDS;
            steps += 1;
        }
        self.steps_last_frame = steps;
        self.max_steps_last_frame = self.max_steps_last_frame.max(steps);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn total_ratio_includes_final_drive() {
        let ratio = Gear::Third.total_ratio().unwrap();
        assert!((ratio - 1.685 * 3.545).abs() < 1e-12);
    }

    #[test]
    fn neutral_has_no_total_ratio() {
        assert_eq!(Gear::Neutral.total_ratio(), None);
    }

    #[test]
    fn shell_time_comes_from_integer_ticks() {
        let mut state = ShellState::default();
        for _ in 0..4_000 {
            state.step(DriverInput::default());
        }
        assert_eq!(state.tick, 4_000);
        assert!((state.time_seconds() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn fixed_clock_counts_steps_and_alpha() {
        let mut clock = FixedClock::default();
        let mut steps = 0;
        clock.advance(0.001_125, 1.0, || steps += 1);
        assert_eq!(steps, 4);
        assert_eq!(clock.steps_last_frame, 4);
        assert!((clock.alpha() - 0.5).abs() < 1e-12);
    }

    #[test]
    fn snapshot_interpolation_wraps_angle() {
        let previous = Snapshot {
            tick: 10,
            crank_angle_rad: 350.0_f64.to_radians(),
            rpm: 900.0,
            input: DriverInput::default(),
        };
        let current = Snapshot {
            tick: 11,
            crank_angle_rad: 10.0_f64.to_radians(),
            rpm: 1_000.0,
            input: DriverInput::default(),
        };
        let middle = Snapshot::interpolated(previous, current, 0.5);
        assert!(middle.crank_angle_rad.to_degrees() < 1.0);
        assert!((middle.rpm - 950.0).abs() < 1e-12);
    }
}
