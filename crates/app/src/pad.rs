//! Controle: gamepad virtual do DS4Windows e DualSense de verdade.
//!
//! São dois caminhos independentes:
//! - **Entrada:** se houver um controle XInput (é o que o DS4Windows cria por
//!   padrão), ele manda. Senão, o DualSense é lido direto por HID.
//! - **Gatilhos adaptativos:** o controle virtual não tem gatilho adaptativo,
//!   então o efeito vai sempre por HID para o DualSense físico, inclusive com
//!   o DS4Windows aberto. O relatório só marca os bits dos gatilhos: luz e
//!   vibração continuam com o DS4Windows.
//!
//! O formato dos relatórios é documentação da comunidade e do driver do
//! Linux (`hid-playstation`), não da Sony.

use hidapi::{BusType, HidApi, HidDevice};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

const SONY: u16 = 0x054C;
const DUALSENSE: u16 = 0x0CE6;
const DUALSENSE_EDGE: u16 = 0x0DF2;
const POLL: Duration = Duration::from_millis(4);
const SEARCH_INTERVAL: Duration = Duration::from_secs(2);
/// O DS4Windows também escreve no controle e apaga o efeito; reenviar
/// periodicamente faz o gatilho voltar sozinho.
const RESEND_INTERVAL: Duration = Duration::from_millis(120);

/// Leitura normalizada, igual para todos os controles.
#[derive(Clone, Copy, Default, PartialEq, Debug)]
pub struct Reading {
    pub throttle: f32,
    pub clutch: f32,
    pub look: [f32; 2],
    pub buttons: u16,
}

pub mod button {
    pub const GEAR_UP: u16 = 1; // R1
    pub const GEAR_DOWN: u16 = 1 << 1; // L1
    pub const NEUTRAL: u16 = 1 << 2; // círculo
    pub const VIEW: u16 = 1 << 3; // triângulo
    pub const IGNITION: u16 = 1 << 4; // quadrado
    pub const PAUSE: u16 = 1 << 5; // Options
    pub const ZOOM_IN: u16 = 1 << 6; // direcional para cima
    pub const ZOOM_OUT: u16 = 1 << 7; // direcional para baixo
}

/// O que o motor faz o pé sentir.
#[derive(Clone, Copy, Default, PartialEq, Debug)]
pub struct Feel {
    pub enabled: bool,
    pub rev_cut: bool,
    pub engine_running: bool,
    pub boost_bar: f32,
    pub clutch_slipping: bool,
}

#[derive(Clone, Default)]
pub struct PadStatus {
    pub reading: Reading,
    pub input_source: Option<&'static str>,
    pub triggers: String,
}

#[derive(Default)]
struct Shared {
    status: PadStatus,
    /// Botões apertados desde a última leitura da interface.
    pressed: u16,
    feel: Feel,
}

pub struct Pad {
    shared: Arc<Mutex<Shared>>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl Pad {
    pub fn start() -> Self {
        let shared = Arc::new(Mutex::new(Shared::default()));
        let stop = Arc::new(AtomicBool::new(false));
        let thread = std::thread::Builder::new()
            .name("controle".into())
            .spawn({
                let (shared, stop) = (shared.clone(), stop.clone());
                move || run(&shared, &stop)
            })
            .ok();
        Self { shared, stop, thread }
    }

    /// Troca dados com a thread: estado atual e botões recém-apertados.
    pub fn exchange(&self, feel: Feel) -> (PadStatus, u16) {
        let mut shared = self.shared.lock().unwrap();
        shared.feel = feel;
        (shared.status.clone(), std::mem::take(&mut shared.pressed))
    }
}

impl Drop for Pad {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

/// Efeito de um gatilho: 11 bytes do relatório de saída.
type Trigger = [u8; 11];

const TRIGGER_OFF: Trigger = [0x05, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];

/// Empacota força 0..=8 para cada uma das dez zonas do curso.
fn zones(mode: u8, strength: [u8; 10], frequency: u8) -> Trigger {
    let (mut active, mut packed) = (0u16, 0u32);
    for (i, s) in strength.into_iter().enumerate() {
        if s > 0 {
            active |= 1 << i;
            packed |= u32::from(s.min(8) - 1) << (3 * i);
        }
    }
    if active == 0 {
        return TRIGGER_OFF;
    }
    let mut out = [0; 11];
    out[0] = mode;
    out[1..3].copy_from_slice(&active.to_le_bytes());
    out[3..7].copy_from_slice(&packed.to_le_bytes());
    out[9] = frequency;
    out
}

fn resistance(strength: [u8; 10]) -> Trigger {
    zones(0x21, strength, 0)
}

fn vibration(amplitude: [u8; 10], hz: u8) -> Trigger {
    zones(0x26, amplitude, hz)
}

/// (R2 = acelerador, L2 = embreagem)
fn trigger_effects(feel: Feel) -> (Trigger, Trigger) {
    if !feel.enabled {
        return (TRIGGER_OFF, TRIGGER_OFF);
    }
    let throttle = if feel.rev_cut {
        // Limitador: o pedal bate de volta no pé.
        vibration([0, 0, 5, 6, 7, 8, 8, 8, 8, 8], 28)
    } else if feel.engine_running {
        // Mola do cabo, mais pesada no fim; o boost endurece um pouco.
        let extra = (feel.boost_bar * 3.0).clamp(0.0, 2.0) as u8;
        resistance([0, 1, 1, 1, 2, 2, 2 + extra, 3 + extra, 3 + extra, 4 + extra])
    } else {
        resistance([0, 1, 1, 1, 1, 1, 1, 1, 2, 2])
    };
    let clutch = if feel.clutch_slipping {
        // Disco patinando: trepida no ponto de acoplamento.
        vibration([0, 2, 3, 4, 4, 4, 3, 2, 0, 0], 18)
    } else {
        // Mola membrana: endurece até o meio e alivia depois do ponto.
        resistance([0, 2, 4, 6, 7, 7, 5, 4, 3, 3])
    };
    (throttle, clutch)
}

fn crc32(bytes: impl IntoIterator<Item = u8>) -> u32 {
    !bytes.into_iter().fold(!0u32, |crc, byte| {
        (0..8).fold(crc ^ u32::from(byte), |c, _| (c >> 1) ^ (0xEDB8_8320 & (c & 1).wrapping_neg()))
    })
}

fn output_report(bluetooth: bool, sequence: u8, right: Trigger, left: Trigger) -> Vec<u8> {
    let mut common = [0u8; 47];
    common[0] = 0x04 | 0x08; // só os gatilhos R2 e L2
    common[10..21].copy_from_slice(&right);
    common[21..32].copy_from_slice(&left);
    if !bluetooth {
        let mut report = vec![0u8; 48];
        report[0] = 0x02;
        report[1..].copy_from_slice(&common);
        return report;
    }
    let mut report = vec![0u8; 78];
    report[0] = 0x31;
    report[1] = sequence << 4;
    report[2] = 0x10;
    report[3..50].copy_from_slice(&common);
    let crc = crc32(std::iter::once(0xA2).chain(report[..74].iter().copied()));
    report[74..].copy_from_slice(&crc.to_le_bytes());
    report
}

fn stick(raw: u8) -> f32 {
    let x = (f32::from(raw) - 127.5) / 127.5;
    if x.abs() < 0.12 { 0.0 } else { x }
}

fn trigger(raw: u8) -> f32 {
    ((f32::from(raw) - 6.0) / 244.0).clamp(0.0, 1.0)
}

fn parse_dualsense(data: &[u8], bluetooth: bool) -> Option<Reading> {
    // (eixos direitos, gatilhos, botões)
    let (look, triggers, buttons) = match (data.first()?, bluetooth) {
        (0x01, false) if data.len() >= 11 => (3, 5, 8),
        (0x31, true) if data.len() >= 12 => (4, 6, 9),
        // Bluetooth antes de ligar o modo completo: relatório curto.
        (0x01, true) if data.len() >= 10 => (3, 8, 5),
        _ => return None,
    };
    let (b0, b1) = (data[buttons], data[buttons + 1]);
    let mut out = 0;
    for (on, flag) in [
        (b1 & 0x02 != 0, button::GEAR_UP),
        (b1 & 0x01 != 0, button::GEAR_DOWN),
        (b0 & 0x40 != 0, button::NEUTRAL),
        (b0 & 0x80 != 0, button::VIEW),
        (b0 & 0x10 != 0, button::IGNITION),
        (b1 & 0x20 != 0, button::PAUSE),
        (matches!(b0 & 0x0F, 0 | 1 | 7), button::ZOOM_IN),
        (matches!(b0 & 0x0F, 3..=5), button::ZOOM_OUT),
    ] {
        if on {
            out |= flag;
        }
    }
    Some(Reading {
        clutch: trigger(data[triggers]),
        throttle: trigger(data[triggers + 1]),
        look: [stick(data[look]), stick(data[look + 1])],
        buttons: out,
    })
}

struct DualSense {
    device: HidDevice,
    bluetooth: bool,
    sequence: u8,
    last: Option<(Trigger, Trigger, Instant)>,
    reading: Reading,
}

enum Search {
    Found(DualSense),
    Missing,
    Blocked(String),
}

impl DualSense {
    fn find(api: &mut HidApi) -> Search {
        if api.refresh_devices().is_err() {
            return Search::Missing;
        }
        let Some(info) = api.device_list().find(|d| {
            d.vendor_id() == SONY
                && matches!(d.product_id(), DUALSENSE | DUALSENSE_EDGE)
                // Só a interface de gamepad (o USB também expõe áudio).
                && (d.usage_page(), d.usage()) == (0x01, 0x05)
        }) else {
            return Search::Missing;
        };
        let bluetooth = matches!(info.bus_type(), BusType::Bluetooth);
        let device = match info.open_device(api) {
            Ok(device) => device,
            Err(error) => return Search::Blocked(error.to_string()),
        };
        if device.set_blocking_mode(false).is_err() {
            return Search::Missing;
        }
        if bluetooth {
            // Ler a calibração liga o relatório completo no Bluetooth.
            let mut calibration = [0u8; 64];
            calibration[0] = 0x05;
            let _ = device.get_feature_report(&mut calibration);
        }
        Search::Found(Self { device, bluetooth, sequence: 0, last: None, reading: Reading::default() })
    }

    /// Lê tudo que chegou; `Err` = controle desconectado.
    fn poll(&mut self) -> Result<(), hidapi::HidError> {
        let mut buffer = [0u8; 128];
        for _ in 0..32 {
            let n = self.device.read(&mut buffer)?;
            if n == 0 {
                break;
            }
            if let Some(reading) = parse_dualsense(&buffer[..n], self.bluetooth) {
                self.reading = reading;
            }
        }
        Ok(())
    }

    fn apply(&mut self, (right, left): (Trigger, Trigger)) -> Result<(), hidapi::HidError> {
        if let Some((r, l, at)) = self.last {
            if (r, l) == (right, left) && at.elapsed() < RESEND_INTERVAL {
                return Ok(());
            }
        }
        self.sequence = (self.sequence + 1) & 0x0F;
        self.device.write(&output_report(self.bluetooth, self.sequence, right, left))?;
        self.last = Some((right, left, Instant::now()));
        Ok(())
    }
}

#[cfg(windows)]
mod xinput {
    use super::{button, Reading};
    use std::time::{Duration, Instant};
    use windows_sys::Win32::UI::Input::XboxController::*;

    /// Consultar portas vazias é lento: só procura de tempos em tempos.
    #[derive(Default)]
    pub struct XInput {
        slot: Option<u32>,
        searched: Option<Instant>,
    }

    impl XInput {
        pub fn read(&mut self) -> Option<Reading> {
            if let Some(slot) = self.slot {
                if let Some(reading) = read_slot(slot) {
                    return Some(reading);
                }
                self.slot = None;
            }
            if self.searched.is_some_and(|t| t.elapsed() < Duration::from_secs(1)) {
                return None;
            }
            self.searched = Some(Instant::now());
            self.slot = (0..4).find(|&slot| read_slot(slot).is_some());
            self.slot.and_then(read_slot)
        }
    }

    fn read_slot(slot: u32) -> Option<Reading> {
        // SAFETY: XINPUT_STATE é só dados; a função apenas a preenche.
        let pad = unsafe {
            let mut state: XINPUT_STATE = std::mem::zeroed();
            if XInputGetState(slot, &mut state) != 0 {
                return None;
            }
            state.Gamepad
        };
        let mut buttons = 0;
        for (mask, flag) in [
            (XINPUT_GAMEPAD_RIGHT_SHOULDER, button::GEAR_UP),
            (XINPUT_GAMEPAD_LEFT_SHOULDER, button::GEAR_DOWN),
            (XINPUT_GAMEPAD_B, button::NEUTRAL),
            (XINPUT_GAMEPAD_Y, button::VIEW),
            (XINPUT_GAMEPAD_X, button::IGNITION),
            (XINPUT_GAMEPAD_START, button::PAUSE),
            (XINPUT_GAMEPAD_DPAD_UP, button::ZOOM_IN),
            (XINPUT_GAMEPAD_DPAD_DOWN, button::ZOOM_OUT),
        ] {
            if pad.wButtons & mask != 0 {
                buttons |= flag;
            }
        }
        let axis = |raw: i16| {
            let x = f32::from(raw) / 32_768.0;
            if x.abs() < 0.18 { 0.0 } else { x }
        };
        Some(Reading {
            throttle: super::trigger(pad.bRightTrigger),
            clutch: super::trigger(pad.bLeftTrigger),
            // No XInput o eixo vertical cresce para cima.
            look: [axis(pad.sThumbRX), -axis(pad.sThumbRY)],
            buttons,
        })
    }
}

#[cfg(not(windows))]
mod xinput {
    #[derive(Default)]
    pub struct XInput;

    impl XInput {
        pub fn read(&mut self) -> Option<super::Reading> {
            None
        }
    }
}

fn run(shared: &Mutex<Shared>, stop: &AtomicBool) {
    let mut api = HidApi::new().ok();
    let mut dualsense: Option<DualSense> = None;
    let mut searched: Option<Instant> = None;
    let mut message = "procurando DualSense".to_owned();
    let mut xinput = xinput::XInput::default();
    let mut previous_buttons = 0;

    while !stop.load(Ordering::Relaxed) {
        if dualsense.is_none() && searched.is_none_or(|t| t.elapsed() > SEARCH_INTERVAL) {
            searched = Some(Instant::now());
            if let Some(api) = &mut api {
                match DualSense::find(api) {
                    Search::Found(device) => {
                        let link = if device.bluetooth { "Bluetooth" } else { "USB" };
                        message = format!("DualSense por {link}");
                        dualsense = Some(device);
                    }
                    Search::Missing => message = "DualSense não encontrado".into(),
                    Search::Blocked(error) => {
                        message = format!("DualSense bloqueado por outro programa ({error})");
                    }
                }
            }
        }

        let feel = shared.lock().unwrap().feel;
        if let Some(device) = &mut dualsense {
            if device.poll().is_err() || device.apply(trigger_effects(feel)).is_err() {
                message = "DualSense desconectado".into();
                dualsense = None;
            }
        }
        let (reading, source) = match (xinput.read(), &dualsense) {
            (Some(reading), _) => (reading, Some("DS4Windows / XInput")),
            (None, Some(device)) => (device.reading, Some("DualSense direto")),
            (None, None) => (Reading::default(), None),
        };
        {
            let mut shared = shared.lock().unwrap();
            shared.pressed |= reading.buttons & !previous_buttons;
            shared.status =
                PadStatus { reading, input_source: source, triggers: message.clone() };
        }
        previous_buttons = reading.buttons;
        std::thread::sleep(POLL);
    }
    // Devolve os gatilhos soltos ao sair.
    if let Some(device) = &mut dualsense {
        device.last = None;
        let _ = device.apply((TRIGGER_OFF, TRIGGER_OFF));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_matches_the_standard_check_value() {
        assert_eq!(crc32(*b"123456789"), 0xCBF4_3926);
    }

    #[test]
    fn zones_pack_three_bits_each() {
        let effect = resistance([0, 0, 0, 0, 0, 0, 0, 0, 0, 8]);
        assert_eq!(effect, [0x21, 0x00, 0x02, 0, 0, 0, 0x38, 0, 0, 0, 0]);
        assert_eq!(vibration([1; 10], 30)[9], 30);
        assert_eq!(resistance([0; 10]), TRIGGER_OFF);
    }

    #[test]
    fn reports_touch_only_the_triggers() {
        let (r, l) = trigger_effects(Feel { enabled: true, rev_cut: true, ..Feel::default() });
        let usb = output_report(false, 0, r, l);
        assert_eq!((usb.len(), usb[0], usb[1], usb[2]), (48, 0x02, 0x0C, 0));
        assert_eq!((usb[11], usb[22]), (0x26, 0x21));
        let bt = output_report(true, 3, r, l);
        assert_eq!((bt.len(), bt[0], bt[1], bt[2], bt[3]), (78, 0x31, 0x30, 0x10, 0x0C));
        assert_eq!((bt[13], bt[24]), (0x26, 0x21));
        let crc = crc32(std::iter::once(0xA2).chain(bt[..74].iter().copied()));
        assert_eq!(bt[74..], crc.to_le_bytes());
    }

    #[test]
    fn usb_and_bluetooth_inputs_agree() {
        // eixos, R2 no fundo, R1 + triângulo
        let common = [128, 128, 128, 255, 0, 255, 0, 0x88, 0x02, 0, 0];
        let usb = [&[0x01][..], &common].concat();
        let bt = [&[0x31, 0x00][..], &common].concat();
        let reading = parse_dualsense(&usb, false).unwrap();
        assert_eq!(parse_dualsense(&bt, true).unwrap(), reading);
        assert_eq!((reading.throttle, reading.clutch), (1.0, 0.0));
        assert_eq!(reading.buttons, button::GEAR_UP | button::VIEW);
        assert_eq!(reading.look, [0.0, 1.0]);
    }
}
