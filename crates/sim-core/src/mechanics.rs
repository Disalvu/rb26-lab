//! Bancada mecânica da E3: cinemática biela-manivela, inércia variável,
//! atrito, embreagem, caixa e dinamômetro. Ainda sem combustão — o
//! acelerador comanda o torque de um motor elétrico de bancada que gira o
//! conjunto, só para provar a mecânica antes da termodinâmica (E4).

use crate::DriverInput;

pub const BORE_M: f64 = 0.086;
pub const STROKE_M: f64 = 0.0737;
pub const CRANK_RADIUS_M: f64 = STROKE_M / 2.0;
/// Centro a centro; fonte de peças, confiança média (ver docs/FISICA.md).
pub const ROD_LENGTH_M: f64 = 0.1215;
/// Estimativas rotuladas, a substituir por dados medidos.
pub const RECIPROCATING_MASS_KG: f64 = 0.55;
pub const FIXED_INERTIA_KG_M2: f64 = 0.18; // virabrequim + volante + acessórios
pub const DYNO_INERTIA_KG_M2: f64 = 8.0;
pub const CYLINDER_SPACING_M: f64 = 0.096;

/// Fase de cada cilindro (graus de virabrequim), derivada da ordem de
/// ignição 1-5-3-6-2-4 com PMS de combustão a cada 120°.
pub const CYLINDER_PHASE_DEG: [f64; 6] = [0.0, 120.0, 240.0, 240.0, 120.0, 0.0];

/// Posição do pino do pistão medida do centro do virabrequim.
pub fn piston_position_m(theta_rad: f64) -> f64 {
    let r = CRANK_RADIUS_M;
    let l = ROD_LENGTH_M;
    let sin = theta_rad.sin();
    r * theta_rad.cos() + (l * l - r * r * sin * sin).sqrt()
}

/// dx/dθ analítico.
pub fn piston_dx_dtheta(theta_rad: f64) -> f64 {
    let r = CRANK_RADIUS_M;
    let l = ROD_LENGTH_M;
    let sin = theta_rad.sin();
    let cos = theta_rad.cos();
    let root = (l * l - r * r * sin * sin).sqrt();
    -r * sin - (r * r * sin * cos) / root
}

/// d²x/dθ² analítico.
pub fn piston_d2x_dtheta2(theta_rad: f64) -> f64 {
    let r = CRANK_RADIUS_M;
    let l = ROD_LENGTH_M;
    let sin = theta_rad.sin();
    let cos = theta_rad.cos();
    let root = (l * l - r * r * sin * sin).sqrt();
    -r * cos
        - r * r * (cos * cos - sin * sin) / root
        - r.powi(4) * sin * sin * cos * cos / root.powi(3)
}

/// J(θ) = J_fixo + Σ m_rec · (dx_i/dθ)². A força de inércia dos pistões
/// entra aqui — e só aqui, nunca também como torque externo.
pub fn variable_inertia(theta_rad: f64) -> f64 {
    let mut j = FIXED_INERTIA_KG_M2;
    for phase_deg in CYLINDER_PHASE_DEG {
        let dx = piston_dx_dtheta(theta_rad + phase_deg.to_radians());
        j += RECIPROCATING_MASS_KG * dx * dx;
    }
    j
}

pub fn variable_inertia_derivative(theta_rad: f64) -> f64 {
    let h = 1.0e-5;
    (variable_inertia(theta_rad + h) - variable_inertia(theta_rad - h)) / (2.0 * h)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ClutchState {
    Disengaged,
    Slipping,
    Locked,
}

impl ClutchState {
    pub fn label(self) -> &'static str {
        match self {
            Self::Disengaged => "desacoplada",
            Self::Slipping => "escorregando",
            Self::Locked => "travada",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MechanicalBench {
    pub theta_rad: f64,
    pub omega_rad_s: f64,
    pub load_omega_rad_s: f64,
    pub clutch_state: ClutchState,
    pub drive_torque_nm: f64,
    pub friction_torque_nm: f64,
    pub clutch_torque_nm: f64,
    /// Torque do gás (E4), somado ao torque da bancada.
    pub gas_torque_nm: f64,
}

impl Default for MechanicalBench {
    fn default() -> Self {
        Self {
            theta_rad: 0.0,
            // Parte da marcha lenta placeholder para a bancada já girar.
            omega_rad_s: 950.0 * std::f64::consts::TAU / 60.0,
            load_omega_rad_s: 0.0,
            clutch_state: ClutchState::Disengaged,
            drive_torque_nm: 0.0,
            friction_torque_nm: 0.0,
            clutch_torque_nm: 0.0,
            gas_torque_nm: 0.0,
        }
    }
}

impl MechanicalBench {
    pub fn rpm(&self) -> f64 {
        self.omega_rad_s * 60.0 / std::f64::consts::TAU
    }

    pub fn load_rpm(&self) -> f64 {
        self.load_omega_rad_s * 60.0 / std::f64::consts::TAU
    }

    pub fn step(&mut self, input: DriverInput, dt_seconds: f64) {
        let throttle = input.throttle.clamp(0.0, 1.0);
        let pedal = input.clutch.clamp(0.0, 1.0); // 1 = pedal apertado

        // E5: a bancada elétrica saiu; sobrou só o motor de arranque.
        let _ = throttle;
        self.drive_torque_nm = if input.ignition_on && self.rpm() < 500.0 {
            90.0
        } else {
            0.0
        };
        let total_drive_nm = self.drive_torque_nm + self.gas_torque_nm;
        // Atrito: Coulomb suave + viscoso + arrasto, contra o movimento.
        // Estimativa rotulada: FMEP de ~0,6 bar na lenta a ~2,4 bar a
        // 8.000 rpm, faixa típica de um seis em linha deste porte.
        self.friction_torque_nm = 10.0 * (self.omega_rad_s / 5.0).tanh()
            + 0.02 * self.omega_rad_s
            + 3.0e-5 * self.omega_rad_s * self.omega_rad_s;

        let j = variable_inertia(self.theta_rad);
        let dj = variable_inertia_derivative(self.theta_rad);
        let inertia_term = 0.5 * dj * self.omega_rad_s * self.omega_rad_s;

        let ratio = input.gear.total_ratio();
        let capacity = (1.0 - pedal) * 650.0;

        match ratio {
            None => {
                self.clutch_state = ClutchState::Disengaged;
                self.clutch_torque_nm = 0.0;
                let alpha = (total_drive_nm - self.friction_torque_nm - inertia_term) / j;
                self.omega_rad_s += alpha * dt_seconds;
                self.decay_load(dt_seconds);
            }
            Some(ratio) => {
                let slip = self.omega_rad_s - ratio * self.load_omega_rad_s;
                if capacity <= 1.0 {
                    self.clutch_state = ClutchState::Disengaged;
                    self.clutch_torque_nm = 0.0;
                    let alpha =
                        (total_drive_nm - self.friction_torque_nm - inertia_term) / j;
                    self.omega_rad_s += alpha * dt_seconds;
                    self.decay_load(dt_seconds);
                } else if slip.abs() < 2.0 {
                    // Travada: um único corpo rígido com inércia refletida.
                    self.clutch_state = ClutchState::Locked;
                    let reflected = DYNO_INERTIA_KG_M2 / (ratio * ratio);
                    let load_drag = self.load_drag_torque() / ratio;
                    self.clutch_torque_nm = load_drag;
                    let alpha = (total_drive_nm
                        - self.friction_torque_nm
                        - load_drag
                        - inertia_term)
                        / (j + reflected);
                    self.omega_rad_s += alpha * dt_seconds;
                    self.load_omega_rad_s = self.omega_rad_s / ratio;
                } else {
                    self.clutch_state = ClutchState::Slipping;
                    self.clutch_torque_nm = capacity * slip.signum();
                    let alpha = (total_drive_nm
                        - self.friction_torque_nm
                        - self.clutch_torque_nm
                        - inertia_term)
                        / j;
                    self.omega_rad_s += alpha * dt_seconds;
                    let load_alpha = (ratio * self.clutch_torque_nm - self.load_drag_torque())
                        / DYNO_INERTIA_KG_M2;
                    self.load_omega_rad_s += load_alpha * dt_seconds;
                }
            }
        }

        if self.omega_rad_s < 0.0 {
            self.omega_rad_s = 0.0;
        }
        if self.load_omega_rad_s < 0.0 {
            self.load_omega_rad_s = 0.0;
        }
        self.theta_rad =
            (self.theta_rad + self.omega_rad_s * dt_seconds).rem_euclid(std::f64::consts::TAU);
    }

    fn load_drag_torque(&self) -> f64 {
        // Arrasto assinado no rolo: τ = k·ω|ω| + rolamento.
        0.004 * self.load_omega_rad_s * self.load_omega_rad_s.abs()
            + 2.0 * (self.load_omega_rad_s / 5.0).tanh()
    }

    fn decay_load(&mut self, dt_seconds: f64) {
        let alpha = -self.load_drag_torque() / DYNO_INERTIA_KG_M2;
        self.load_omega_rad_s = (self.load_omega_rad_s + alpha * dt_seconds).max(0.0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Gear;

    #[test]
    fn piston_travel_equals_stroke() {
        let tdc = piston_position_m(0.0);
        let bdc = piston_position_m(std::f64::consts::PI);
        assert!((tdc - bdc - STROKE_M).abs() < 1e-12);
    }

    #[test]
    fn variable_inertia_is_positive_and_periodic() {
        for deg in (0..360).step_by(15) {
            let theta = (deg as f64).to_radians();
            assert!(variable_inertia(theta) > FIXED_INERTIA_KG_M2);
            let shifted = variable_inertia(theta + std::f64::consts::TAU);
            assert!((variable_inertia(theta) - shifted).abs() < 1e-9);
        }
    }

    #[test]
    fn inline_six_inertia_forces_and_moments_cancel() {
        // A rotação constante, forças primárias/secundárias e momentos se
        // cancelam. Resta só o harmônico de ordem múltipla de 3 da
        // cinemática exata (~0,1% da força de um pistão); o momento cancela
        // exatamente pela simetria dos pares 1-6, 2-5 e 3-4.
        for deg in (0..360).step_by(10) {
            let theta = (deg as f64).to_radians();
            let mut force = 0.0;
            let mut moment = 0.0;
            for (i, phase_deg) in CYLINDER_PHASE_DEG.iter().enumerate() {
                let f = -RECIPROCATING_MASS_KG
                    * piston_d2x_dtheta2(theta + phase_deg.to_radians());
                force += f;
                moment += f * (i as f64 - 2.5) * CYLINDER_SPACING_M;
            }
            assert!(force.abs() < 1e-4, "força {force} a {deg}°");
            assert!(moment.abs() < 1e-9, "momento {moment} a {deg}°");
        }
    }

    #[test]
    fn friction_alone_spins_bench_down() {
        let mut bench = MechanicalBench::default();
        let input = DriverInput {
            throttle: 0.0,
            clutch: 1.0,
            gear: Gear::Neutral,
            ignition_on: false,
        };
        let start = bench.rpm();
        for _ in 0..4000 {
            bench.step(input, 0.00025);
        }
        assert!(bench.rpm() < start);
        assert!(bench.rpm() >= 0.0);
    }

    #[test]
    fn locked_clutch_ties_load_speed_to_ratio() {
        let mut bench = MechanicalBench::default();
        let ratio = Gear::Third.total_ratio().unwrap();
        bench.load_omega_rad_s = bench.omega_rad_s / ratio;
        let input = DriverInput {
            throttle: 0.5,
            clutch: 0.0,
            gear: Gear::Third,
            ignition_on: true,
        };
        for _ in 0..400 {
            bench.step(input, 0.00025);
        }
        assert_eq!(bench.clutch_state, ClutchState::Locked);
        assert!((bench.omega_rad_s - ratio * bench.load_omega_rad_s).abs() < 1e-9);
    }
}
