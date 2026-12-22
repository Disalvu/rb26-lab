//! Thread da física. O relógio é a placa de som: a simulação só mantém a
//! fila cheia, então travada de tela não picota o áudio e não há deriva.
//! Sem placa (ou se ela parar), o relógio passa a ser o do sistema.

use crate::audio::{self, AudioShared};
use sim_core::engine::{Engine, EngineState, SAMPLES_PER_TICK};
use sim_core::thermo::GAS_RATE_HZ;
use sim_core::{DriverInput, FixedClock};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// Som adiantado na fila, em segundos reais (a latência do acelerador).
const QUEUE_SECONDS: f64 = 0.045;
const QUEUE_CAPACITY: usize = 16_384;
const VIEW_INTERVAL: Duration = Duration::from_millis(8);
const AUDIO_TIMEOUT: Duration = Duration::from_millis(500);
const PV_POINTS: usize = 4_000;

#[derive(Clone, Copy)]
pub struct Controls {
    pub input: DriverInput,
    pub time_scale: f64,
    pub paused: bool,
    pub sound_enabled: bool,
}

#[derive(Clone)]
pub struct View {
    pub state: EngineState,
    pub pv_trace: Vec<(f64, f64)>,
}

pub struct Simulation {
    controls: Arc<Mutex<Controls>>,
    view: Arc<Mutex<View>>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
    stream: Result<cpal::Stream, String>,
}

impl Simulation {
    pub fn start() -> Self {
        let engine = Engine::default();
        let controls = Arc::new(Mutex::new(Controls {
            input: DriverInput::default(),
            time_scale: 1.0,
            paused: false,
            sound_enabled: true,
        }));
        let view = Arc::new(Mutex::new(View { state: engine.state, pv_trace: Vec::new() }));
        let stop = Arc::new(AtomicBool::new(false));
        let shared = Arc::new(AudioShared::default());
        let (producer, consumer) = rtrb::RingBuffer::new(QUEUE_CAPACITY);
        let stream = audio::start(shared.clone(), consumer);
        let thread = std::thread::Builder::new()
            .name("fisica".into())
            .spawn({
                let (controls, view, stop) = (controls.clone(), view.clone(), stop.clone());
                move || run(engine, &controls, &view, &stop, &shared, producer)
            })
            .expect("criar a thread da física");
        Self { controls, view, stop, thread: Some(thread), stream }
    }

    pub fn set_controls(&self, controls: Controls) {
        *self.controls.lock().unwrap() = controls;
    }

    pub fn view(&self) -> View {
        self.view.lock().unwrap().clone()
    }

    pub fn audio_status(&self) -> &str {
        match &self.stream {
            Ok(_) => "ligado",
            Err(error) => error,
        }
    }
}

impl Drop for Simulation {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

fn run(
    mut engine: Engine,
    controls: &Mutex<Controls>,
    view: &Mutex<View>,
    stop: &AtomicBool,
    shared: &AudioShared,
    mut queue: rtrb::Producer<[f32; 2]>,
) {
    let mut pv_trace = Vec::with_capacity(PV_POINTS);
    let mut wall_clock = FixedClock::default();
    let mut last_loop = Instant::now();
    let mut last_view = Instant::now();
    let mut last_callbacks = 0;
    let mut last_audio: Option<Instant> = None;

    while !stop.load(Ordering::Relaxed) {
        let now = Instant::now();
        let elapsed = now.duration_since(last_loop).as_secs_f64();
        last_loop = now;
        let control = *controls.lock().unwrap();
        shared.set(control.time_scale, control.sound_enabled && !control.paused);

        let callbacks = shared.callbacks.load(Ordering::Relaxed);
        if callbacks != last_callbacks {
            last_callbacks = callbacks;
            last_audio = Some(now);
        }
        let audio_alive = last_audio.is_some_and(|t| now.duration_since(t) < AUDIO_TIMEOUT);

        if !control.paused {
            let mut tick = |queue: &mut rtrb::Producer<[f32; 2]>| {
                for sample in engine.step(control.input) {
                    let _ = queue.push(sample);
                }
                let cylinder = &engine.state.cylinders[0];
                if pv_trace.len() >= PV_POINTS {
                    pv_trace.drain(..PV_POINTS / 2);
                }
                pv_trace.push((cylinder.volume_m3() * 1e6, cylinder.pressure_pa / 1e5));
            };
            if audio_alive {
                let target = ((QUEUE_SECONDS * GAS_RATE_HZ * control.time_scale) as usize)
                    .clamp(2 * SAMPLES_PER_TICK, QUEUE_CAPACITY - SAMPLES_PER_TICK);
                while QUEUE_CAPACITY - queue.slots() < target {
                    tick(&mut queue);
                }
            } else {
                wall_clock.advance(elapsed, control.time_scale, || tick(&mut queue));
            }
        }

        if now.duration_since(last_view) >= VIEW_INTERVAL {
            last_view = now;
            let mut view = view.lock().unwrap();
            view.state = engine.state;
            view.pv_trace.clone_from(&pv_trace);
        }
        std::thread::sleep(Duration::from_millis(1));
    }
}
