//! Gera um WAV do motor sem abrir a interface.
//!
//! cargo run --release -p sim-core --example render_wav -- saida.wav [roteiro]
//! Roteiros: `demo` (padrão) ou uma rotação, ex. `5000` (carga estável em 4ª).

use sim_core::engine::Engine;
use sim_core::{DriverInput, Gear, SYNC_DT_SECONDS};
use std::io::Write;

fn main() -> std::io::Result<()> {
    let mut args = std::env::args().skip(1);
    let path = args.next().unwrap_or_else(|| "rb26.wav".into());
    let script = args.next().unwrap_or_else(|| "demo".into());
    let mut engine = Engine::default();
    let mut pcm = Vec::<u8>::new();
    let started = std::time::Instant::now();
    let mut seconds = 0.0;
    let mut pedal = 0.0_f64;
    let mut run = |engine: &mut Engine, throttle: f64, gear: Gear, duration: f64, keep: bool| {
        let (mut min, mut max) = (f64::MAX, 0.0_f64);
        for _ in 0..(duration / SYNC_DT_SECONDS) as usize {
            // Pé real: ~0,2 s do zero ao fundo.
            pedal += (throttle - pedal).clamp(-0.00125, 0.00125);
            let samples =
                engine.step(DriverInput { throttle: pedal, clutch: 0.0, gear, ignition_on: true });
            min = min.min(engine.state.bench.rpm());
            max = max.max(engine.state.bench.rpm());
            if keep {
                for value in samples.iter().flatten() {
                    pcm.extend(((value * 32_000.0) as i16).to_le_bytes());
                }
            }
        }
        seconds += duration;
        if keep {
            println!(
                "pedal {throttle:.2} {} {duration:.1}s: {min:.0}..{max:.0} rpm, boost {:.2} bar",
                gear.label(),
                engine.state.turbos[0].boost_gauge_bar()
            );
        }
    };
    if let Ok(rpm) = script.parse::<f64>() {
        // Puxada em 4ª, gravando a janela centrada na rotação pedida.
        for _ in 0..240_000 {
            if engine.state.bench.rpm() >= rpm * 0.985 {
                break;
            }
            run(&mut engine, 1.0, Gear::Fourth, 0.01, false);
        }
        run(&mut engine, 1.0, Gear::Fourth, 0.35, true);
    } else {
        let n = Gear::Neutral;
        run(&mut engine, 0.0, n, 3.0, false);
        run(&mut engine, 0.0, n, 2.5, true);
        for _ in 0..2 {
            run(&mut engine, 0.6, n, 0.35, true);
            run(&mut engine, 0.0, n, 1.3, true);
        }
        run(&mut engine, 0.0, n, 1.0, true);
        run(&mut engine, 1.0, n, 2.5, true);
        run(&mut engine, 0.0, n, 3.0, true);
        run(&mut engine, 1.0, Gear::Third, 9.0, true);
        run(&mut engine, 0.0, Gear::Third, 2.5, true);
    }
    println!("tempo real: {:.0}x", seconds / started.elapsed().as_secs_f64());

    let mut file = std::fs::File::create(&path)?;
    file.write_all(b"RIFF")?;
    file.write_all(&(36 + pcm.len() as u32).to_le_bytes())?;
    file.write_all(b"WAVEfmt ")?;
    file.write_all(&16u32.to_le_bytes())?;
    for half in [1u16, 2] {
        file.write_all(&half.to_le_bytes())?;
    }
    file.write_all(&48_000u32.to_le_bytes())?;
    file.write_all(&192_000u32.to_le_bytes())?;
    file.write_all(&4u16.to_le_bytes())?;
    file.write_all(&16u16.to_le_bytes())?;
    file.write_all(b"data")?;
    file.write_all(&(pcm.len() as u32).to_le_bytes())?;
    file.write_all(&pcm)
}
