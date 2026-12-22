//! Saída de áudio: reproduz a fila de amostras geradas pela física.
//!
//! As amostras estão em tempo simulado (48 kHz). O callback as lê na
//! velocidade `escala de tempo × 48 kHz / taxa da placa`; câmera lenta soa
//! mais grave, como uma gravação desacelerada.

use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use sim_core::thermo::GAS_RATE_HZ;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::Arc;

/// Comandos da simulação para o callback, sem travas.
pub struct AudioShared {
    time_scale: AtomicU32,
    audible: AtomicBool,
    /// Conta callbacks: a simulação percebe se a placa parou.
    pub callbacks: AtomicU64,
}

impl Default for AudioShared {
    fn default() -> Self {
        Self {
            time_scale: AtomicU32::new(1.0_f32.to_bits()),
            audible: AtomicBool::new(false),
            callbacks: AtomicU64::new(0),
        }
    }
}

impl AudioShared {
    pub fn set(&self, time_scale: f64, audible: bool) {
        self.time_scale.store((time_scale as f32).to_bits(), Ordering::Relaxed);
        self.audible.store(audible, Ordering::Relaxed);
    }
}

/// Interpolação cúbica de Hermite entre `h[1]` e `h[2]`.
fn hermite(h: &[[f32; 2]; 4], channel: usize, t: f32) -> f32 {
    let [a, b, c, d] = h.map(|frame| frame[channel]);
    let c1 = 0.5 * (c - a);
    let c2 = a - 2.5 * b + 2.0 * c - 0.5 * d;
    let c3 = 0.5 * (d - a) + 1.5 * (b - c);
    ((c3 * t + c2) * t + c1) * t + b
}

pub fn start(
    shared: Arc<AudioShared>,
    mut queue: rtrb::Consumer<[f32; 2]>,
) -> Result<cpal::Stream, String> {
    let device = cpal::default_host()
        .default_output_device()
        .ok_or("nenhuma saída de áudio")?;
    let supported = device.default_output_config().map_err(|e| e.to_string())?;
    if supported.sample_format() != cpal::SampleFormat::F32 {
        return Err(format!("formato {} não suportado", supported.sample_format()));
    }
    let config: cpal::StreamConfig = supported.into();
    let device_rate = f64::from(config.sample_rate.0);
    let channels = usize::from(config.channels);
    let mut history = [[0.0_f32; 2]; 4];
    let mut position = 0.0_f64;
    let mut fade = 0.0_f32;
    let fade_step = (1.0 / (0.010 * device_rate)) as f32;

    let stream = device
        .build_output_stream(
            &config,
            move |data: &mut [f32], _| {
                shared.callbacks.fetch_add(1, Ordering::Relaxed);
                let scale = f64::from(f32::from_bits(shared.time_scale.load(Ordering::Relaxed)));
                let ratio = scale * GAS_RATE_HZ / device_rate;
                let audible = shared.audible.load(Ordering::Relaxed);
                for frame in data.chunks_mut(channels) {
                    position += ratio;
                    let mut starved = false;
                    while position >= 1.0 {
                        let Ok(next) = queue.pop() else {
                            starved = true;
                            position = 1.0;
                            break;
                        };
                        history.rotate_left(1);
                        history[3] = next;
                        position -= 1.0;
                    }
                    // Sem amostras ou mudo: some em 10 ms, sem estalo.
                    let step = if audible && !starved { fade_step } else { -fade_step };
                    fade = (fade + step).clamp(0.0, 1.0);
                    let t = position.min(1.0) as f32;
                    let left = hermite(&history, 0, t) * fade;
                    let right = hermite(&history, 1, t) * fade;
                    if channels == 1 {
                        frame[0] = 0.5 * (left + right);
                    } else {
                        frame.fill(0.0);
                        frame[0] = left;
                        frame[1] = right;
                    }
                }
            },
            |error| eprintln!("áudio: {error}"),
            None,
        )
        .map_err(|e| e.to_string())?;
    stream.play().map_err(|e| e.to_string())?;
    Ok(stream)
}
