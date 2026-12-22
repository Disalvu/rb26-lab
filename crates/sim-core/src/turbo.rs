//! Turbos da E6: eixo com inércia (lag), compressor por razão de pressão,
//! wastegate limitando o boost, BOV de recirculação e intercooler.
//! Modelo 0D calibrado por estimativas rotuladas; mapas reais entram na E8.

pub const AMBIENT_PRESSURE_PA: f64 = 101_325.0;
/// Boost alvo de fábrica (estimativa; a confirmar com fonte na E8).
pub const TARGET_BOOST_GAUGE_PA: f64 = 85_000.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Turbo {
    pub shaft_rpm: f64,
    pub boost_pressure_pa: f64, // absoluta, pós-intercooler
    pub intake_temp_k: f64,
    pub wastegate_open: f64, // 0..1
    pub bov_open: bool,
}

impl Default for Turbo {
    fn default() -> Self {
        Self {
            shaft_rpm: 20_000.0,
            boost_pressure_pa: AMBIENT_PRESSURE_PA,
            intake_temp_k: 320.0,
            wastegate_open: 0.0,
            bov_open: false,
        }
    }
}

impl Turbo {
    pub fn boost_gauge_bar(&self) -> f64 {
        (self.boost_pressure_pa - AMBIENT_PRESSURE_PA) / 1e5
    }

    /// `engine_rpm` e `throttle` descrevem a energia disponível no escape;
    /// `throttle_closed_fast` dispara a BOV de recirculação.
    pub fn step(&mut self, engine_rpm: f64, throttle: f64, throttle_closed_fast: bool, dt: f64) {
        let load = throttle.clamp(0.0, 1.0);
        // Equilíbrio do eixo: energia de escape ∝ rotação × carga.
        let mut equilibrium_rpm = 15_000.0 + load * engine_rpm.max(0.0) * 17.0;
        // Wastegate: desvia escape quando o boost passa do alvo.
        let over_boost = self.boost_gauge_bar() - TARGET_BOOST_GAUGE_PA / 1e5;
        self.wastegate_open = (over_boost * 4.0).clamp(0.0, 1.0);
        equilibrium_rpm *= 1.0 - 0.45 * self.wastegate_open;
        equilibrium_rpm = equilibrium_rpm.min(165_000.0);

        // Inércia do eixo: spool mais lento que a queda.
        let tau = if equilibrium_rpm > self.shaft_rpm { 0.65 } else { 0.30 };
        self.shaft_rpm += (equilibrium_rpm - self.shaft_rpm) * (dt / tau).min(1.0);

        // Compressor: razão de pressão cresce com o quadrado da rotação.
        let pressure_ratio = 1.0 + 1.15 * (self.shaft_rpm / 150_000.0).powi(2);
        let mut boost_target = AMBIENT_PRESSURE_PA * pressure_ratio;
        boost_target = boost_target.min(AMBIENT_PRESSURE_PA + TARGET_BOOST_GAUGE_PA * 1.12);

        // BOV de recirculação: borboleta fechou com boost alto, alivia o
        // plenum de volta para antes do compressor (ar já medido fica).
        self.bov_open = throttle_closed_fast && self.boost_gauge_bar() > 0.25;
        let boost_tau = if self.bov_open { 0.06 } else { 0.18 };
        if self.bov_open {
            boost_target = AMBIENT_PRESSURE_PA;
        }
        self.boost_pressure_pa += (boost_target - self.boost_pressure_pa) * (dt / boost_tau).min(1.0);

        // Intercooler: remove ~72% do aquecimento da compressão.
        let compressor_outlet_k = 300.0 * pressure_ratio.powf(0.32);
        self.intake_temp_k = 300.0 + (compressor_outlet_k - 300.0) * 0.28;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn turbo_spools_and_wastegate_caps_boost() {
        let mut turbo = Turbo::default();
        for _ in 0..8_000 {
            turbo.step(6_000.0, 1.0, false, 0.00025);
        }
        assert!(turbo.shaft_rpm > 80_000.0, "eixo {} rpm", turbo.shaft_rpm);
        assert!(turbo.boost_gauge_bar() > 0.5, "boost {} bar", turbo.boost_gauge_bar());
        assert!(turbo.boost_gauge_bar() < 1.05, "boost {} bar", turbo.boost_gauge_bar());
    }

    #[test]
    fn bov_vents_boost_on_throttle_close() {
        let mut turbo = Turbo::default();
        for _ in 0..8_000 {
            turbo.step(6_000.0, 1.0, false, 0.00025);
        }
        let boosted = turbo.boost_gauge_bar();
        for _ in 0..400 {
            turbo.step(6_000.0, 0.0, true, 0.00025);
        }
        assert!(turbo.boost_gauge_bar() < boosted * 0.5);
    }
}
