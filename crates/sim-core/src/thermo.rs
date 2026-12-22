//! Cilindro termodinâmico 0D da E4: zona única, Wiebe + Woschni,
//! pseudoespécies com cp(T) e corredor pós-borboleta acoplado no mesmo
//! subpasso. Convenção: φ=0° é o PMS de combustão; ciclo de 720°.

use crate::mechanics::{piston_dx_dtheta, piston_position_m, BORE_M, CRANK_RADIUS_M, ROD_LENGTH_M, STROKE_M};

pub const COMPRESSION_RATIO: f64 = 8.5;
pub const PISTON_AREA_M2: f64 = std::f64::consts::PI / 4.0 * BORE_M * BORE_M;
pub const DISPLACED_VOLUME_M3: f64 = PISTON_AREA_M2 * STROKE_M;
pub const CLEARANCE_VOLUME_M3: f64 = DISPLACED_VOLUME_M3 / (COMPRESSION_RATIO - 1.0);
const GAS_CONSTANT: f64 = 287.0;
const AMBIENT_PRESSURE_PA: f64 = 101_325.0;
const EXHAUST_PRESSURE_PA: f64 = 105_000.0;
const FUEL_LHV_J_KG: f64 = 44.0e6;
const STOICH_AFR: f64 = 14.7;
const SPARK_ADVANCE_DEG: f64 = 18.0;
const BURN_DURATION_DEG: f64 = 45.0;

/// PMS de combustão de cada cilindro (1..6) no ciclo de 720°,
/// ordem de ignição 1-5-3-6-2-4 a cada 120°.
pub const FIRING_OFFSET_DEG: [f64; 6] = [0.0, 480.0, 240.0, 600.0, 120.0, 360.0];

pub fn cylinder_volume_m3(theta_rad: f64) -> f64 {
    let height_above_bdc =
        piston_position_m(theta_rad) - (ROD_LENGTH_M - CRANK_RADIUS_M);
    CLEARANCE_VOLUME_M3 + PISTON_AREA_M2 * (STROKE_M - height_above_bdc)
}

/// cp(T) de pseudoespécie: ar fresco, combustível e produtos têm curvas
/// próprias combinadas pela fração queimada (aproximação rotulada da E4).
pub fn cp_j_kg_k(temperature_k: f64, burned_fraction: f64) -> f64 {
    let t = temperature_k.clamp(250.0, 3_000.0);
    let fresh = 1_005.0 + 0.16 * (t - 300.0);
    let products = 1_100.0 + 0.28 * (t - 300.0);
    fresh * (1.0 - burned_fraction) + products * burned_fraction
}

pub fn wiebe_burned_fraction(degrees_since_spark: f64) -> f64 {
    if degrees_since_spark <= 0.0 {
        return 0.0;
    }
    let x = degrees_since_spark / BURN_DURATION_DEG;
    1.0 - (-6.9 * x.powi(3)).exp()
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cylinder {
    pub cycle_angle_deg: f64,
    pub mass_kg: f64,
    pub internal_energy_j: f64,
    pub burned_fraction: f64,
    pub runner_pressure_pa: f64,
    pub fuel_mass_kg: f64,
    pub pressure_pa: f64,
    pub temperature_k: f64,
    pub gas_torque_nm: f64,
    pub cycle_work_j: f64,
    pub last_imep_pa: f64,
    pub peak_pressure_pa: f64,
    /// Contrapressão do banco de escape (1-2-3 ou 4-5-6).
    pub exhaust_pressure_pa: f64,
    /// Pressão absoluta no plenum (boost pós-intercooler, E6).
    pub intake_pressure_pa: f64,
    pub intake_temp_k: f64,
}

impl Default for Cylinder {
    fn default() -> Self {
        let volume = cylinder_volume_m3(0.0);
        let temperature = 350.0;
        let mass = AMBIENT_PRESSURE_PA * volume / (GAS_CONSTANT * temperature);
        Self {
            cycle_angle_deg: 0.0,
            mass_kg: mass,
            internal_energy_j: mass * (cp_j_kg_k(temperature, 0.0) - GAS_CONSTANT) * temperature,
            burned_fraction: 0.0,
            runner_pressure_pa: 40_000.0,
            fuel_mass_kg: 0.0,
            pressure_pa: AMBIENT_PRESSURE_PA,
            temperature_k: temperature,
            gas_torque_nm: 0.0,
            cycle_work_j: 0.0,
            last_imep_pa: 0.0,
            peak_pressure_pa: AMBIENT_PRESSURE_PA,
            exhaust_pressure_pa: EXHAUST_PRESSURE_PA,
            intake_pressure_pa: AMBIENT_PRESSURE_PA,
            intake_temp_k: 320.0,
        }
    }
}

impl Cylinder {
    /// Cilindro deslocado no ciclo: `firing_offset_deg` é onde o PMS de
    /// combustão dele cai no ciclo global de 720°.
    pub fn with_firing_offset(firing_offset_deg: f64) -> Self {
        let mut cylinder = Self::default();
        cylinder.cycle_angle_deg = (720.0 - firing_offset_deg).rem_euclid(720.0);
        cylinder
    }

    pub fn volume_m3(&self) -> f64 {
        cylinder_volume_m3(self.crank_theta_rad())
    }

    fn crank_theta_rad(&self) -> f64 {
        (self.cycle_angle_deg % 360.0).to_radians()
    }

    /// Avança um subpasso. `throttle` 0..1, `ignition_on` habilita a faísca.
    pub fn step(&mut self, omega_rad_s: f64, throttle: f64, ignition_on: bool, dt: f64) {
        let dphi_deg = omega_rad_s.to_degrees() * dt;
        let old_phi = self.cycle_angle_deg;
        let old_volume = self.volume_m3();
        self.cycle_angle_deg = (self.cycle_angle_deg + dphi_deg) % 720.0;
        if self.cycle_angle_deg < old_phi {
            self.last_imep_pa = self.cycle_work_j / DISPLACED_VOLUME_M3;
            self.cycle_work_j = 0.0;
            self.peak_pressure_pa = self.pressure_pa;
        }
        let phi = self.cycle_angle_deg;
        if old_phi < 350.0 && phi >= 350.0 {
            // Nova admissão: resíduo queimado pequeno, combustível zerado.
            self.burned_fraction = 0.05;
            self.fuel_mass_kg = 0.0;
        }
        let volume = self.volume_m3();
        let d_volume = volume - old_volume;

        // Corredor pós-borboleta: pressão relaxa para o alvo da borboleta.
        let full_open_pa = self.intake_pressure_pa * 0.96;
        let runner_target = 35_000.0 + throttle.clamp(0.0, 1.0) * (full_open_pa - 35_000.0);
        self.runner_pressure_pa += (runner_target - self.runner_pressure_pa) * (dt / 0.02).min(1.0);

        // Fluxos pelas válvulas (levantamento senoidal simplificado).
        let intake_lift = valve_lift(phi, 350.0, 550.0);
        let exhaust_lift = valve_lift(phi, 170.0, 370.0);
        let mut dm = 0.0;
        let mut enthalpy_flow_j = 0.0;
        if intake_lift > 0.0 {
            let flow = orifice_flow(self.runner_pressure_pa, self.pressure_pa, self.intake_temp_k, intake_lift, 0.0013) * dt;
            dm += flow;
            let t_upwind = if flow >= 0.0 { self.intake_temp_k } else { self.temperature_k };
            enthalpy_flow_j += flow * cp_j_kg_k(t_upwind, 0.0) * t_upwind;
            if flow > 0.0 {
                // Combustível proporcional ao ar admitido (λ=1 na E4).
                self.fuel_mass_kg += flow / STOICH_AFR;
                self.burned_fraction *= self.mass_kg / (self.mass_kg + flow).max(1e-12);
            } else {
                // Refluxo pela admissão leva mistura junto: sem isso o
                // combustível acumula e o torque fica irreal.
                self.fuel_mass_kg = (self.fuel_mass_kg + flow / STOICH_AFR).max(0.0);
            }
        }
        if exhaust_lift > 0.0 {
            let flow = orifice_flow(self.exhaust_pressure_pa, self.pressure_pa, 700.0, exhaust_lift, 0.0013) * dt;
            // flow>0 significaria refluxo do escape; o normal é sair (flow<0
            // na convenção orifice_flow(montante=escape)).
            dm += flow;
            enthalpy_flow_j += flow * cp_j_kg_k(self.temperature_k, self.burned_fraction) * self.temperature_k;
        }

        // Combustão de Wiebe a partir da faísca (720-15=705°).
        let since_spark = (phi - (720.0 - SPARK_ADVANCE_DEG)).rem_euclid(720.0);
        let new_burned = if ignition_on && since_spark < 180.0 {
            wiebe_burned_fraction(since_spark)
        } else if phi > 180.0 && phi < 350.0 {
            1.0
        } else {
            self.burned_fraction
        };
        let d_burned = (new_burned - self.burned_fraction).max(0.0);
        let heat_release_j = if ignition_on {
            d_burned * self.fuel_mass_kg * FUEL_LHV_J_KG * 0.95
        } else {
            0.0
        };
        self.burned_fraction = new_burned.max(self.burned_fraction);
        if phi > 180.0 && phi < 350.0 {
            self.fuel_mass_kg = 0.0;
        }

        // Perda de calor estilo Woschni (coeficiente simplificado).
        let rpm = omega_rad_s * 60.0 / std::f64::consts::TAU;
        let h = 70.0
            * (self.pressure_pa / 100_000.0).powf(0.8)
            * (300.0 / self.temperature_k.max(300.0)).powf(0.5)
            * (rpm.max(100.0) / 3_000.0).powf(0.8);
        let wall_area = 2.0 * PISTON_AREA_M2 + std::f64::consts::PI * BORE_M * STROKE_M * 0.5;
        let heat_loss_j = h * wall_area * (self.temperature_k - 450.0).max(0.0) * dt;

        // Primeira lei: dU = -P·dV + Q_comb - Q_parede + entalpia dos fluxos.
        let boundary_work_j = self.pressure_pa * d_volume;
        self.cycle_work_j += boundary_work_j;
        self.internal_energy_j += -boundary_work_j + heat_release_j - heat_loss_j + enthalpy_flow_j;
        self.mass_kg = (self.mass_kg + dm).max(1e-6);

        // Estado a partir de U, m, V com cp(T) iterado uma vez.
        let cv = cp_j_kg_k(self.temperature_k, self.burned_fraction) - GAS_CONSTANT;
        self.temperature_k = (self.internal_energy_j / (self.mass_kg * cv)).clamp(250.0, 3_200.0);
        self.pressure_pa = self.mass_kg * GAS_CONSTANT * self.temperature_k / volume;
        self.peak_pressure_pa = self.peak_pressure_pa.max(self.pressure_pa);

        // Torque generalizado do gás sobre o virabrequim.
        let theta = self.crank_theta_rad();
        self.gas_torque_nm =
            -(self.pressure_pa - AMBIENT_PRESSURE_PA) * PISTON_AREA_M2 * piston_dx_dtheta(theta);
    }
}

fn valve_lift(phi_deg: f64, open_deg: f64, close_deg: f64) -> f64 {
    if phi_deg < open_deg || phi_deg > close_deg {
        0.0
    } else {
        ((phi_deg - open_deg) / (close_deg - open_deg) * std::f64::consts::PI).sin()
    }
}

/// Vazão mássica por orifício regularizada perto de ΔP=0 (kg/s, positivo
/// do montante para o cilindro).
fn orifice_flow(
    upstream_pa: f64,
    cylinder_pa: f64,
    upstream_temp_k: f64,
    lift: f64,
    max_cd_area_m2: f64,
) -> f64 {
    let cd_area = max_cd_area_m2 * lift; // m² efetivos, estimativa da E4
    let dp = upstream_pa - cylinder_pa;
    let rho = upstream_pa / (GAS_CONSTANT * upstream_temp_k);
    let regularized = dp / (dp.abs() + 500.0).sqrt();
    cd_area * (2.0 * rho).sqrt() * regularized
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn volume_ratio_matches_compression_ratio() {
        let v_tdc = cylinder_volume_m3(0.0);
        let v_bdc = cylinder_volume_m3(std::f64::consts::PI);
        assert!((v_bdc / v_tdc - COMPRESSION_RATIO).abs() < 1e-9);
        assert!((DISPLACED_VOLUME_M3 * 1e6 - 428.0).abs() < 1.0);
    }

    #[test]
    fn wiebe_is_monotonic_and_complete() {
        assert_eq!(wiebe_burned_fraction(0.0), 0.0);
        assert!(wiebe_burned_fraction(27.5) > 0.3);
        // 1 - exp(-6,9) = 0,99899: a duração de Wiebe é definida a 99,9%.
        assert!(wiebe_burned_fraction(BURN_DURATION_DEG) > 0.998);
    }

    #[test]
    fn full_throttle_cycle_makes_positive_imep() {
        let mut cyl = Cylinder::default();
        let omega = 3_000.0 * std::f64::consts::TAU / 60.0;
        // 8 ciclos completos a 4 kHz, para estabilizar o estado.
        for _ in 0..(8 * 720 * 4_000 / 18_000) {
            cyl.step(omega, 1.0, true, 0.00025);
        }
        assert!(cyl.peak_pressure_pa > 3.0e6, "pico {} Pa", cyl.peak_pressure_pa);
        assert!(cyl.peak_pressure_pa < 1.2e7, "pico {} Pa", cyl.peak_pressure_pa);
        assert!(cyl.last_imep_pa > 2.0e5, "IMEP {} Pa", cyl.last_imep_pa);
    }

    #[test]
    fn six_cylinders_make_positive_mean_torque() {
        let mut cylinders: [Cylinder; 6] =
            std::array::from_fn(|i| Cylinder::with_firing_offset(FIRING_OFFSET_DEG[i]));
        let omega = 3_000.0 * std::f64::consts::TAU / 60.0;
        let mut torque_sum = 0.0;
        let steps = 1_280; // 8 ciclos a 4 kHz
        for step in 0..steps {
            let mut total = 0.0;
            for cylinder in &mut cylinders {
                cylinder.step(omega, 1.0, true, 0.00025);
                total += cylinder.gas_torque_nm;
            }
            if step >= steps / 2 {
                torque_sum += total;
            }
        }
        let mean_torque = torque_sum / (steps / 2) as f64;
        assert!(mean_torque > 80.0, "torque médio {mean_torque} N·m");
        assert!(mean_torque < 400.0, "torque médio {mean_torque} N·m");
    }
}
