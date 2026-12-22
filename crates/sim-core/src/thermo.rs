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
/// Rendimento da combustão (o resto sai como perda química).
const COMBUSTION_EFFICIENCY: f64 = 0.95;
const EXHAUST_BACKFLOW_K: f64 = 900.0;

/// Subpasso interno do gás. É a taxa do áudio: a vazão da válvula de escape
/// calculada aqui é, amostra a amostra, a fonte do som.
pub const GAS_RATE_HZ: f64 = 48_000.0;

/// Eventos de válvula (graus após o PMS de combustão). Estimativas rotuladas
/// para comandos de ~240° efetivos; levantamento em sen², como um came suave.
pub const EXHAUST_OPEN_DEG: f64 = 125.0;
pub const EXHAUST_CLOSE_DEG: f64 = 375.0;
pub const INTAKE_OPEN_DEG: f64 = 345.0;
pub const INTAKE_CLOSE_DEG: f64 = 595.0;
const INTAKE_CD_AREA_M2: f64 = 0.0013;
const EXHAUST_CD_AREA_M2: f64 = 0.0011;

/// Borboleta individual de 45 mm e volume borboleta→válvula (estimativa).
const THROTTLE_CD_AREA_M2: f64 = 0.001_27;
const RUNNER_VOLUME_M3: f64 = 0.45e-3;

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
    /// Vazão pela válvula de escape (kg/s, positiva saindo): fonte do som.
    pub exhaust_flow_kg_s: f64,
    /// Vazão pela borboleta (kg/s): fonte do ronco de admissão.
    pub throttle_flow_kg_s: f64,
    /// Combustível não queimado saindo pelo escape (kg/s).
    pub unburned_flow_kg_s: f64,
    pub exhaust_lift: f64,
    /// Variação deste ciclo: multiplicam a duração e o calor da queima.
    pub burn_duration_scale: f64,
    pub burn_heat_scale: f64,
    burning: bool,
    burn_progress: f64,
    burn_fuel_kg: f64,
    burn_initial_fraction: f64,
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
            exhaust_flow_kg_s: 0.0,
            throttle_flow_kg_s: 0.0,
            unburned_flow_kg_s: 0.0,
            exhaust_lift: 0.0,
            burn_duration_scale: 1.0,
            burn_heat_scale: 1.0,
            burning: false,
            burn_progress: 0.0,
            burn_fuel_kg: 0.0,
            burn_initial_fraction: 0.0,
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

    /// A mistura está queimando neste instante.
    pub fn is_burning(&self) -> bool {
        self.burning
    }

    fn crank_theta_rad(&self) -> f64 {
        (self.cycle_angle_deg % 360.0).to_radians()
    }

    /// Avança `dt` dividindo em subpassos na taxa do gás. `throttle` 0..1;
    /// `ignition_on` habilita injeção e faísca juntas.
    pub fn step(&mut self, omega_rad_s: f64, throttle: f64, ignition_on: bool, dt: f64) {
        let substeps = (dt * GAS_RATE_HZ - 1e-6).ceil().max(1.0) as usize;
        let sub_dt = dt / substeps as f64;
        for _ in 0..substeps {
            self.substep(omega_rad_s, throttle, ignition_on, ignition_on, sub_dt);
        }
    }

    /// Um subpasso de gás. Injeção e faísca são separadas porque o corte de
    /// desaceleração tira só o combustível, e o limitador tira os dois.
    pub fn substep(
        &mut self,
        omega_rad_s: f64,
        throttle: f64,
        fuel_on: bool,
        spark_on: bool,
        dt: f64,
    ) {
        let old_phi = self.cycle_angle_deg;
        let old_volume = self.volume_m3();
        self.cycle_angle_deg = (old_phi + omega_rad_s.to_degrees() * dt) % 720.0;
        let phi = self.cycle_angle_deg;
        if phi < old_phi {
            self.last_imep_pa = self.cycle_work_j / DISPLACED_VOLUME_M3;
            self.cycle_work_j = 0.0;
            self.peak_pressure_pa = self.pressure_pa;
        }
        let volume = self.volume_m3();
        let d_volume = volume - old_volume;

        // Borboleta: orifício compressível alimentando o corredor. É o
        // estrangulamento sônico aqui que limita o ar com a rotação — sem
        // ele, qualquer fresta de acelerador leva o motor ao corte.
        let plate_angle = throttle.clamp(0.0, 1.0) * 85.0_f64.to_radians();
        let runner_gas_k = GAS_CONSTANT * self.intake_temp_k;
        let throttle_flow = limited_orifice_flow(
            self.intake_pressure_pa,
            self.intake_temp_k,
            self.runner_pressure_pa,
            self.intake_temp_k,
            THROTTLE_CD_AREA_M2 * (1.0 - plate_angle.cos()),
            RUNNER_VOLUME_M3,
            dt,
        );
        self.throttle_flow_kg_s = throttle_flow;

        let mut dm = 0.0;
        let mut enthalpy_flow_j = 0.0;
        let mut intake_flow = 0.0;
        let intake_lift = valve_lift(phi, INTAKE_OPEN_DEG, INTAKE_CLOSE_DEG);
        if intake_lift > 0.0 {
            intake_flow = limited_orifice_flow(
                self.runner_pressure_pa,
                self.intake_temp_k,
                self.pressure_pa,
                self.temperature_k,
                INTAKE_CD_AREA_M2 * intake_lift,
                volume.min(RUNNER_VOLUME_M3),
                dt,
            );
            let flow = intake_flow * dt;
            dm += flow;
            if flow >= 0.0 {
                enthalpy_flow_j += flow * cp_j_kg_k(self.intake_temp_k, 0.0) * self.intake_temp_k;
                if fuel_on {
                    self.fuel_mass_kg += flow / STOICH_AFR;
                }
                self.burned_fraction *= self.mass_kg / (self.mass_kg + flow);
            } else {
                enthalpy_flow_j += flow
                    * cp_j_kg_k(self.temperature_k, self.burned_fraction)
                    * self.temperature_k;
                self.fuel_mass_kg *= (1.0 + flow / self.mass_kg).max(0.0);
            }
        }
        self.runner_pressure_pa = (self.runner_pressure_pa
            + (throttle_flow - intake_flow) * runner_gas_k / RUNNER_VOLUME_M3 * dt)
            .clamp(5_000.0, 400_000.0);

        self.exhaust_flow_kg_s = 0.0;
        self.unburned_flow_kg_s = 0.0;
        self.exhaust_lift = valve_lift(phi, EXHAUST_OPEN_DEG, EXHAUST_CLOSE_DEG);
        if self.exhaust_lift > 0.0 {
            let out = limited_orifice_flow(
                self.pressure_pa,
                self.temperature_k,
                self.exhaust_pressure_pa,
                EXHAUST_BACKFLOW_K,
                EXHAUST_CD_AREA_M2 * self.exhaust_lift,
                volume,
                dt,
            );
            self.exhaust_flow_kg_s = out;
            let flow = out * dt;
            dm -= flow;
            if flow >= 0.0 {
                enthalpy_flow_j -= flow
                    * cp_j_kg_k(self.temperature_k, self.burned_fraction)
                    * self.temperature_k;
                let lost_fuel = self.fuel_mass_kg * (flow / self.mass_kg).min(1.0);
                self.fuel_mass_kg -= lost_fuel;
                self.unburned_flow_kg_s = lost_fuel / dt;
            } else {
                enthalpy_flow_j -= flow * cp_j_kg_k(EXHAUST_BACKFLOW_K, 1.0) * EXHAUST_BACKFLOW_K;
                let incoming = -flow;
                self.burned_fraction = (self.burned_fraction * self.mass_kg + incoming)
                    / (self.mass_kg + incoming);
            }
        }

        // A faísca é decidida uma vez por ciclo, ao cruzar o ponto. Queima
        // iniciada termina; religar a ignição não queima carga fora de hora.
        let spark_deg = 720.0 - SPARK_ADVANCE_DEG;
        if old_phi < spark_deg && (phi >= spark_deg || phi < old_phi) {
            self.burning = spark_on && self.fuel_mass_kg > 1e-7;
            self.burn_progress = 0.0;
            self.burn_fuel_kg = self.fuel_mass_kg;
            self.burn_initial_fraction = self.burned_fraction;
        }
        let mut heat_release_j = 0.0;
        if self.burning {
            let since_spark = (phi - spark_deg).rem_euclid(720.0);
            let progress = wiebe_burned_fraction(since_spark / self.burn_duration_scale);
            heat_release_j = (progress - self.burn_progress).max(0.0)
                * self.burn_fuel_kg
                * FUEL_LHV_J_KG
                * COMBUSTION_EFFICIENCY
                * self.burn_heat_scale;
            self.burn_progress = progress;
            self.fuel_mass_kg = self.burn_fuel_kg * (1.0 - progress);
            self.burned_fraction =
                self.burn_initial_fraction + (1.0 - self.burn_initial_fraction) * progress;
            if since_spark > 130.0 {
                self.burning = false;
                self.fuel_mass_kg = 0.0;
                self.burned_fraction = 1.0;
            }
        }

        // Perda de calor estilo Woschni (coeficiente simplificado).
        let rpm = omega_rad_s * 60.0 / std::f64::consts::TAU;
        let h = 70.0
            * (self.pressure_pa / 100_000.0).powf(0.8)
            * (300.0 / self.temperature_k.max(300.0)).sqrt()
            * (rpm.max(100.0) / 3_000.0).powf(0.8);
        let wall_area = 2.0 * PISTON_AREA_M2 + std::f64::consts::PI * BORE_M * STROKE_M * 0.5;
        let heat_loss_j = h * wall_area * (self.temperature_k - 450.0).max(0.0) * dt;

        // Primeira lei: dU = -P·dV + Q_comb - Q_parede + entalpia dos fluxos.
        // P no meio do passo (γ/2 ≈ 0,66): usar P do início criaria trabalho
        // falso proporcional à rotação.
        let mid_pressure = self.pressure_pa * (1.0 - 0.66 * d_volume / volume);
        let boundary_work_j = mid_pressure * d_volume;
        self.cycle_work_j += boundary_work_j;
        self.internal_energy_j +=
            -boundary_work_j + heat_release_j - heat_loss_j + enthalpy_flow_j;
        self.mass_kg = (self.mass_kg + dm).max(1e-6);

        // Estado a partir de U, m, V com cp(T) iterado uma vez.
        let cv = cp_j_kg_k(self.temperature_k, self.burned_fraction) - GAS_CONSTANT;
        self.temperature_k = (self.internal_energy_j / (self.mass_kg * cv)).clamp(250.0, 3_200.0);
        self.internal_energy_j = self.mass_kg * cv * self.temperature_k;
        self.pressure_pa = self.mass_kg * GAS_CONSTANT * self.temperature_k / volume;
        self.peak_pressure_pa = self.peak_pressure_pa.max(self.pressure_pa);

        // Torque generalizado do gás sobre o virabrequim.
        self.gas_torque_nm = -(self.pressure_pa - AMBIENT_PRESSURE_PA)
            * PISTON_AREA_M2
            * piston_dx_dtheta(self.crank_theta_rad());
    }
}

/// Levantamento normalizado (0..1) de uma válvula no ciclo de 720°.
pub fn valve_lift(phi_deg: f64, open_deg: f64, close_deg: f64) -> f64 {
    if phi_deg <= open_deg || phi_deg >= close_deg {
        0.0
    } else {
        ((phi_deg - open_deg) / (close_deg - open_deg) * std::f64::consts::PI)
            .sin()
            .powi(2)
    }
}

/// Vazão mássica compressível com estrangulamento sônico (kg/s, positiva de
/// A para B). A curva subsônica usa a elipse de Stodola. O limite final
/// impede que um subpasso ultrapasse o equilíbrio de pressão, que é onde o
/// orifício explícito oscilaria (e viraria chiado no som).
fn limited_orifice_flow(
    a_pa: f64,
    a_temp_k: f64,
    b_pa: f64,
    b_temp_k: f64,
    cd_area_m2: f64,
    smaller_volume_m3: f64,
    dt: f64,
) -> f64 {
    const CRITICAL_RATIO: f64 = 0.54;
    const CHOKED_COEFFICIENT: f64 = 0.68;
    let (up_pa, up_temp_k, down_pa, sign) = if a_pa >= b_pa {
        (a_pa, a_temp_k, b_pa, 1.0)
    } else {
        (b_pa, b_temp_k, a_pa, -1.0)
    };
    let x = ((down_pa / up_pa - CRITICAL_RATIO) / (1.0 - CRITICAL_RATIO)).clamp(0.0, 1.0);
    let flow = cd_area_m2 * up_pa / (GAS_CONSTANT * up_temp_k).sqrt()
        * CHOKED_COEFFICIENT
        * (1.0 - x * x).sqrt();
    let equalizing =
        0.35 * (up_pa - down_pa) * smaller_volume_m3 / (GAS_CONSTANT * up_temp_k * dt);
    sign * flow.min(equalizing)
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
