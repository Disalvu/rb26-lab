//! O RB26 em peças: geometria e pose de cada uma a partir do estado físico.
//!
//! Metros. +x = frente do carro (cilindro 1), +y = cima, +z = lado do escape.
//! Diâmetro, curso, biela, fases e levantamento de válvula são os da
//! simulação; o resto da carcaça é aproximação visual, não desenho Nissan.

use crate::mesh::{convex_hull, polar, rounded_rect, spline, Axis, MeshBuilder};
use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Quat, Vec2, Vec3, Vec4};
use sim_core::engine::EngineState;
use sim_core::mechanics::{piston_position_m, BORE_M, CRANK_RADIUS_M, ROD_LENGTH_M};
use sim_core::thermo::{
    valve_lift, EXHAUST_CLOSE_DEG, EXHAUST_OPEN_DEG, FIRING_OFFSET_DEG, INTAKE_CLOSE_DEG,
    INTAKE_OPEN_DEG,
};
use std::f32::consts::{PI, TAU};
use std::ops::Range;

const R: f32 = CRANK_RADIUS_M as f32;
const ROD: f32 = ROD_LENGTH_M as f32;
const BORE: f32 = BORE_M as f32 / 2.0;
const PITCH: f32 = 0.096;
const DECK: f32 = 0.190;
const CROWN: f32 = 0.030;
const DOME: f32 = 0.020;
const VALVE_TILT: f32 = 0.35; // 20°
const MAX_LIFT: f32 = 0.0085;
const CAM_BASE: f32 = 0.017;
const VALVE_LENGTH: f32 = 0.095;
const SPRING_LENGTH: f32 = 0.029;

fn cylinder_x(i: usize) -> f32 {
    PITCH * (2.5 - i as f32)
}

/// Como a peça reage ao corte.
#[derive(Clone, Copy, PartialEq)]
pub enum Role {
    /// Peça móvel interna: nunca é cortada.
    Moving,
    /// Carcaça: cortada com face serrada; transparente no raio-X.
    Casing,
    /// Some junto com a carcaça cortada (rotores dos turbos).
    Attached,
    /// Gás no cilindro: desenhado por último, translúcido.
    Gas,
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct Instance {
    pub model: Mat4,
    /// Cor linear e opacidade.
    pub color: Vec4,
    /// Metalicidade, rugosidade, emissão, papel (0 móvel, 1 carcaça, 2 presa, 3 gás, 4 correia).
    pub material: Vec4,
    /// Cor da emissão; w = deslocamento da correia.
    pub glow: Vec4,
}

#[derive(Clone, Copy)]
struct Material {
    color: [f32; 3],
    metal: f32,
    rough: f32,
}

const fn mat(color: [f32; 3], metal: f32, rough: f32) -> Material {
    Material { color, metal, rough }
}

const IRON: Material = mat([0.10, 0.11, 0.12], 0.35, 0.62);
const ALUMINUM: Material = mat([0.52, 0.53, 0.55], 0.75, 0.48);
const STEEL: Material = mat([0.56, 0.57, 0.60], 0.95, 0.24);
const DARK_STEEL: Material = mat([0.27, 0.28, 0.31], 0.90, 0.36);
const PISTON: Material = mat([0.74, 0.74, 0.76], 0.85, 0.30);
const GOLD: Material = mat([0.52, 0.34, 0.08], 0.60, 0.42);
const BLACK: Material = mat([0.022, 0.023, 0.026], 0.0, 0.55);
const RUBBER: Material = mat([0.030, 0.030, 0.034], 0.0, 0.85);
const MANIFOLD: Material = mat([0.23, 0.15, 0.11], 0.45, 0.66);
const COPPER: Material = mat([0.70, 0.30, 0.12], 0.8, 0.4);
const OIL: Material = mat([0.42, 0.22, 0.03], 0.0, 0.12);

/// O que move cada peça.
#[derive(Clone, Copy)]
enum Motion {
    Fixed,
    Crank,
    Belt,
    Piston(usize),
    Rod(usize),
    /// Cilindro, lado (-1 admissão, +1 escape), deslocamento em x.
    Valve(usize, f32, f32),
    Bucket(usize, f32, f32),
    Spring(usize, f32, f32),
    Lobe(usize, f32, f32),
    CamShaft(f32),
    Spark(usize),
    Gas(usize),
    Throttle(usize),
    Rotor(usize),
    ClutchDisc,
    Exhaust,
}

pub struct Part {
    pub range: Range<u32>,
    pub role: Role,
    motion: Motion,
    material: Material,
}

pub struct EngineModel {
    pub mesh: MeshBuilder,
    pub parts: Vec<Part>,
}

/// Grandezas de animação que a física não guarda.
#[derive(Clone, Copy, Default)]
pub struct Animation {
    pub rotor_angle: [f32; 2],
    pub output_angle: f32,
    pub belt: f32,
    pub clutch_pedal: f32,
    /// Quanto o coletor de escape está em brasa (0..1).
    pub manifold_heat: f32,
}

fn valve_axis(side: f32) -> Vec3 {
    Vec3::new(0.0, VALVE_TILT.cos(), side * VALVE_TILT.sin())
}

fn valve_seat(cylinder: usize, side: f32, dx: f32) -> Vec3 {
    let z = 0.021_f32;
    let r2 = (dx * dx + z * z) / (0.043 * 0.043);
    Vec3::new(cylinder_x(cylinder) + dx, DECK + DOME * (1.0 - r2) + 0.0006, side * z)
}

fn cam_center(side: f32) -> Vec3 {
    valve_seat(0, side, 0.0185) * Vec3::new(0.0, 1.0, 1.0)
        + valve_axis(side) * (VALVE_LENGTH + 0.004 + CAM_BASE)
}

fn turbo_center(i: usize) -> Vec3 {
    Vec3::new(if i == 0 { 0.115 } else { -0.175 }, 0.135, 0.215)
}

fn throttle_center(cylinder: usize) -> (Vec3, Vec3) {
    (Vec3::new(cylinder_x(cylinder), 0.262, -0.175), Vec3::new(0.0, 0.30, -0.954))
}

impl EngineModel {
    pub fn new() -> Self {
        let mut model = Self { mesh: MeshBuilder::default(), parts: Vec::new() };
        model.casings();
        model.rotating_group();
        model.valvetrain();
        model.intake();
        model.exhaust();
        model.gas();
        model
    }

    fn add(&mut self, role: Role, motion: Motion, material: Material, build: impl FnOnce(&mut MeshBuilder)) {
        build(&mut self.mesh);
        let range = self.mesh.finish();
        self.parts.push(Part { range, role, motion, material });
    }

    fn casings(&mut self) {
        use Motion::Fixed;
        // Bloco: seis células com camisa, mais galerias de água laterais.
        self.add(Role::Casing, Fixed, IRON, |m| {
            for i in 0..6 {
                let c = Vec2::new(cylinder_x(i), 0.0);
                let half = Vec2::new(PITCH / 2.0, 0.080);
                m.plate_with_hole(Axis::Y, c, BORE + 0.0002, c - half, c + half, [0.085, DECK - 0.001], [i == 5, i == 0, true, true]);
            }
            for side in [-1.0_f32, 1.0] {
                m.cavity(|m| {
                    let (a, b) = (side * 0.055, side * 0.070);
                    m.cuboid(Vec3::new(-0.275, 0.105, a.min(b)), Vec3::new(0.275, 0.178, a.max(b)), 0.004);
                });
            }
        });
        // Nervuras externas do bloco e cárter do virabrequim.
        self.add(Role::Casing, Fixed, IRON, |m| {
            for side in [-1.0_f32, 1.0] {
                let (a, b) = (side * 0.0805, side * 0.094);
                m.cuboid(Vec3::new(-0.288, -0.066, a.min(b)), Vec3::new(0.288, 0.100, a.max(b)), 0.003);
                for k in 0..7 {
                    let x = 0.288 - PITCH * k as f32;
                    let (a, b) = (side * 0.079, side * 0.089);
                    let (x0, x1) = ((x - 0.006).max(-0.288), (x + 0.006).min(0.288));
                    m.cuboid(Vec3::new(x0, 0.102, a.min(b)), Vec3::new(x1, 0.186, a.max(b)), 0.002);
                }
            }
            for k in 0..7 {
                let x = 0.288 - PITCH * k as f32;
                m.plate_with_hole(
                    Axis::X,
                    Vec2::ZERO,
                    0.0282,
                    Vec2::new(-0.080, -0.060),
                    Vec2::new(0.080, 0.084),
                    [x - 0.010, x + 0.010],
                    [true; 4],
                );
            }
        });
        // Cárter de óleo.
        self.add(Role::Casing, Fixed, BLACK, |m| {
            m.cuboid(Vec3::new(-0.296, -0.165, -0.098), Vec3::new(0.296, -0.0665, 0.098), 0.012);
            m.cavity(|m| m.cuboid(Vec3::new(-0.290, -0.159, -0.092), Vec3::new(0.290, -0.069, 0.092), 0.008));
        });
        self.add(Role::Casing, Fixed, OIL, |m| {
            m.cuboid(Vec3::new(-0.289, -0.158, -0.091), Vec3::new(0.289, -0.122, 0.091), 0.004);
        });
        // Cabeçote inferior: câmaras e dutos.
        self.add(Role::Casing, Fixed, ALUMINUM, |m| {
            for i in 0..6 {
                m.head_cell(cylinder_x(i), 0.0425, Vec2::new(PITCH / 2.0, 0.086), [DECK + 0.001, 0.247], DOME, [i == 5, i == 0]);
                for side in [-1.0_f32, 1.0] {
                    for dx in [-0.0185_f32, 0.0185] {
                        let seat = valve_seat(i, side, dx);
                        let x = cylinder_x(i);
                        let path = spline(
                            &[
                                seat + valve_axis(side) * 0.004,
                                seat + valve_axis(side) * 0.014 + Vec3::Z * side * 0.006,
                                Vec3::new(x + dx * 0.8, 0.229, side * 0.058),
                                Vec3::new(x + dx * 0.7, 0.231, side * 0.0855),
                            ],
                            6,
                        );
                        m.cavity(|m| m.sweep(&path, |_| 0.0115, 16));
                    }
                }
            }
        });
        // Caixas dos comandos: metade de baixo em alumínio, tampas douradas.
        let cam_box = |m: &mut MeshBuilder, y: [f32; 2], caps: [bool; 2], wall: f32| {
            for side in [-1.0_f32, 1.0] {
                let (a, b) = (side * 0.022, side * 0.090);
                let outer = rounded_rect(Vec2::new(-0.290, a.min(b)), Vec2::new(0.290, a.max(b)), 0.014, 5);
                let inner = rounded_rect(
                    Vec2::new(-0.290 + wall, a.min(b) + wall),
                    Vec2::new(0.290 - wall, a.max(b) - wall),
                    0.010,
                    5,
                );
                let c = Vec2::new(0.0, side * 0.056);
                m.extrude(Axis::Y, &outer, c, y, 0.010, caps);
                let y = [if caps[0] { y[0] + wall } else { y[0] }, if caps[1] { y[1] - wall } else { y[1] }];
                m.cavity(|m| m.extrude(Axis::Y, &inner, c, y, 0.0, caps));
            }
        };
        self.add(Role::Casing, Fixed, ALUMINUM, |m| {
            cam_box(m, [0.2475, 0.300], [true, false], 0.005);
            m.cuboid(Vec3::new(-0.288, 0.248, -0.0215), Vec3::new(0.288, 0.298, 0.0215), 0.002);
        });
        self.add(Role::Casing, Fixed, GOLD, |m| {
            cam_box(m, [0.300, 0.352], [false, true], 0.005);
        });
        // Tampa das bobinas no vale.
        self.add(Role::Casing, Fixed, BLACK, |m| {
            m.cuboid(Vec3::new(-0.270, 0.2985, -0.0205), Vec3::new(0.270, 0.334, 0.0205), 0.006);
        });
        // Tampa da correia.
        self.add(Role::Casing, Fixed, BLACK, |m| {
            let outer = rounded_rect(Vec2::new(-0.122, -0.060), Vec2::new(0.122, 0.375), 0.050, 8);
            let inner = rounded_rect(Vec2::new(-0.118, -0.056), Vec2::new(0.118, 0.371), 0.047, 8);
            let c = Vec2::new(0.0, 0.16);
            m.extrude(Axis::X, &outer, c, [0.301, 0.340], 0.005, [true; 2]);
            m.cavity(|m| m.extrude(Axis::X, &inner, c, [0.304, 0.336], 0.0, [true; 2]));
        });
        // Velas.
        for i in 0..6 {
            let x = cylinder_x(i);
            self.add(Role::Moving, Fixed, STEEL, |m| {
                m.lathe(
                    Vec3::new(x, DECK + DOME - 0.003, 0.0),
                    Vec3::Y,
                    &[(0.0, 0.0), (0.005, 0.0), (0.006, 0.016), (0.0095, 0.017), (0.0095, 0.026), (0.0055, 0.027), (0.0045, 0.055), (0.0, 0.055)],
                    16,
                );
            });
            self.add(Role::Moving, Fixed, BLACK, |m| {
                m.cylinder(Vec3::new(x, 0.258, 0.0), Vec3::Y, 0.010, 0.045, 16);
            });
        }
    }

    fn rotating_group(&mut self) {
        let pin_angle = |i: usize| -(FIRING_OFFSET_DEG[i] as f32).to_radians();
        // Virabrequim, no referencial dele (ângulo zero = PMS do cil. 1).
        self.add(Role::Moving, Motion::Crank, DARK_STEEL, |m| {
            for i in 0..6 {
                let (x, a) = (cylinder_x(i), pin_angle(i));
                // Contorno: colo do moente de um lado, contrapeso do outro.
                let web = polar(72, |phi| {
                    let rel = (phi - a + PI).rem_euclid(TAU) - PI;
                    let reach = 0.031_f32.powi(2) - (R * rel.sin()).powi(2);
                    let lobe = if rel.cos() > 0.0 && reach > 0.0 { R * rel.cos() + reach.sqrt() } else { 0.0 };
                    let weight = if rel.abs() > 2.15 { 0.066 } else { 0.036 };
                    lobe.max(weight)
                });
                let web: Vec<Vec2> = web.into_iter().map(|p| Vec2::new(-p.x, p.y)).collect();
                for [x0, x1] in [[x - 0.035, x - 0.0175], [x + 0.0175, x + 0.035]] {
                    m.extrude(Axis::X, &web, Vec2::ZERO, [x0, x1], 0.002, [true; 2]);
                }
            }
        });
        self.add(Role::Moving, Motion::Crank, STEEL, |m| {
            for k in 0..7 {
                let x = 0.288 - PITCH * k as f32;
                m.cylinder(Vec3::new(x - 0.0135, 0.0, 0.0), Vec3::X, 0.0275, 0.027, 40);
            }
            for i in 0..6 {
                let a = pin_angle(i);
                let pin = Vec3::new(cylinder_x(i) - 0.018, R * a.cos(), -R * a.sin());
                m.cylinder(pin, Vec3::X, 0.024, 0.036, 36);
            }
            m.cylinder(Vec3::new(0.300, 0.0, 0.0), Vec3::X, 0.016, 0.075, 28);
            m.cylinder(Vec3::new(-0.306, 0.0, 0.0), Vec3::X, 0.034, 0.012, 36);
            gear(m, 0.309, 0.0, 0.0, 0.0245, 22, 0.022);
        });
        // Polia/damper dianteiro.
        self.add(Role::Moving, Motion::Crank, BLACK, |m| {
            m.lathe(
                Vec3::new(0.345, 0.0, 0.0),
                Vec3::X,
                &[
                    (0.016, 0.0), (0.070, 0.0), (0.072, 0.002), (0.072, 0.008), (0.066, 0.011), (0.072, 0.014), (0.066, 0.017),
                    (0.072, 0.020), (0.072, 0.026), (0.060, 0.028), (0.055, 0.020), (0.030, 0.020), (0.028, 0.030), (0.016, 0.030), (0.016, 0.0),
                ],
                56,
            );
        });
        self.add(Role::Moving, Motion::Crank, STEEL, |m| {
            m.cylinder(Vec3::new(0.372, 0.0, 0.0), Vec3::X, 0.013, 0.010, 6);
            // Marca de PMS na polia: deixa a rotação visível.
            m.cuboid(Vec3::new(0.3725, 0.056, -0.0025), Vec3::new(0.3745, 0.070, 0.0025), 0.0005);
        });
        // Volante com cremalheira e platô.
        self.add(Role::Moving, Motion::Crank, DARK_STEEL, |m| {
            gear(m, -0.336, 0.0, 0.0, 0.142, 118, 0.012);
            m.ring(Vec3::new(-0.342, 0.0, 0.0), Vec3::X, 0.036, 0.134, 0.024, 64);
        });
        self.add(Role::Moving, Motion::Crank, STEEL, |m| {
            for k in 0..8 {
                let a = TAU * k as f32 / 8.0;
                m.cylinder(Vec3::new(-0.349, 0.120 * a.cos(), 0.120 * a.sin()), Vec3::X, 0.006, 0.010, 6);
            }
        });
        self.add(Role::Moving, Motion::ClutchDisc, COPPER, |m| {
            m.ring(Vec3::new(-0.351, 0.0, 0.0), Vec3::X, 0.072, 0.112, 0.007, 56);
        });
        self.add(Role::Moving, Motion::ClutchDisc, STEEL, |m| {
            m.ring(Vec3::new(-0.350, 0.0, 0.0), Vec3::X, 0.012, 0.074, 0.004, 40);
            m.cylinder(Vec3::new(-0.440, 0.0, 0.0), Vec3::X, 0.013, 0.095, 24);
            for k in 0..6 {
                let a = TAU * k as f32 / 6.0;
                m.cylinder(Vec3::new(-0.354, 0.045 * a.cos(), 0.045 * a.sin()), Vec3::X, 0.009, 0.010, 14);
            }
        });

        for i in 0..6 {
            // Pistão, com origem no pino; canaletas dos anéis no perfil.
            self.add(Role::Moving, Motion::Piston(i), PISTON, |m| {
                let r = BORE - 0.0004;
                let g = r - 0.0016;
                m.lathe(
                    Vec3::ZERO,
                    Vec3::Y,
                    &[
                        (0.030, -0.006), (0.036, -0.022), (r - 0.001, -0.022), (r, -0.018), (r, 0.0105), (g, 0.0105), (g, 0.0135), (r, 0.0135),
                        (r, 0.0170), (g, 0.0170), (g, 0.0188), (r, 0.0188), (r, 0.0222), (g, 0.0222), (g, 0.0238), (r, 0.0238),
                        (r, CROWN - 0.001), (r - 0.001, CROWN), (0.026, CROWN), (0.022, CROWN - 0.0015), (0.0, CROWN - 0.0015),
                    ],
                    56,
                );
                m.lathe(Vec3::ZERO, Vec3::Y, &[(0.0, 0.008), (0.030, 0.008), (0.030, -0.006)], 40);
            });
            self.add(Role::Moving, Motion::Piston(i), DARK_STEEL, |m| {
                for (y, h) in [(0.0107, 0.0026), (0.0172, 0.0014), (0.0224, 0.0012)] {
                    m.ring(Vec3::Y * y, Vec3::Y, BORE - 0.002, BORE, h, 56);
                }
                m.cylinder(Vec3::new(-0.031, 0.0, 0.0), Vec3::X, 0.0105, 0.062, 24);
            });
            // Biela, com origem no moente e o pino em +y.
            self.add(Role::Moving, Motion::Rod(i), STEEL, |m| {
                m.ring(Vec3::new(-0.0115, 0.0, 0.0), Vec3::X, 0.0242, 0.0345, 0.023, 40);
                m.ring(Vec3::new(-0.0115, ROD, 0.0), Vec3::X, 0.0106, 0.0165, 0.023, 28);
                let beam = |w0: f32, w1: f32| {
                    [Vec2::new(-w0, 0.031), Vec2::new(w0, 0.031), Vec2::new(w1, ROD - 0.013), Vec2::new(-w1, ROD - 0.013)]
                };
                let c = Vec2::new(0.0, 0.07);
                m.extrude(Axis::X, &beam(0.0125, 0.0085), c, [-0.0035, 0.0035], 0.0005, [true; 2]);
                for side in [-1.0_f32, 1.0] {
                    let rib = beam(0.0125, 0.0085).map(|p| Vec2::new(side * (p.x.abs() - if p.x < 0.0 { 0.004 } else { 0.0 }), p.y));
                    m.extrude(Axis::X, &rib, Vec2::new(side * 0.0085, 0.07), [-0.009, 0.009], 0.0008, [true; 2]);
                    m.cylinder(Vec3::new(0.0, -0.026, side * 0.0305), Vec3::Y, 0.0052, 0.052, 12);
                }
            });
            self.add(Role::Moving, Motion::Spark(i), mat([0.9, 0.95, 1.0], 0.0, 0.5), |m| {
                m.lathe(Vec3::ZERO, Vec3::Y, &[(0.0, -0.004), (0.003, -0.002), (0.004, 0.0), (0.003, 0.002), (0.0, 0.004)], 12);
            });
        }
    }

    fn valvetrain(&mut self) {
        for side in [-1.0_f32, 1.0] {
            self.add(Role::Moving, Motion::CamShaft(side), DARK_STEEL, |m| {
                m.cylinder(Vec3::new(-0.284, 0.0, 0.0), Vec3::X, 0.0115, 0.608, 24);
                for k in 0..7 {
                    m.cylinder(Vec3::new(0.288 - PITCH * k as f32 - 0.008, 0.0, 0.0), Vec3::X, 0.0145, 0.016, 28);
                }
            });
            self.add(Role::Moving, Motion::CamShaft(side), ALUMINUM, |m| {
                gear(m, 0.309, 0.0, 0.0, 0.049, 44, 0.022);
            });
            // Furos marcados na polia, para ver que ela gira.
            self.add(Role::Moving, Motion::CamShaft(side), BLACK, |m| {
                for k in 0..5 {
                    let a = TAU * k as f32 / 5.0;
                    m.cylinder(Vec3::new(0.3305, 0.028 * a.cos(), 0.028 * a.sin()), Vec3::X, 0.010, 0.0012, 20);
                }
            });
            let duration = if side < 0.0 { INTAKE_CLOSE_DEG - INTAKE_OPEN_DEG } else { EXHAUST_CLOSE_DEG - EXHAUST_OPEN_DEG } as f32;
            for i in 0..6 {
                for dx in [-0.0185_f32, 0.0185] {
                    self.add(Role::Moving, Motion::Lobe(i, side, dx), STEEL, |m| {
                        // O came desenha exatamente o levantamento da física.
                        let outline = polar(96, |a| {
                            let phase = (a.to_degrees() * 2.0 / duration + 0.5).clamp(0.0, 1.0);
                            CAM_BASE + MAX_LIFT * (phase * PI).sin().powi(2)
                        });
                        m.extrude(Axis::X, &outline, Vec2::ZERO, [-0.006, 0.006], 0.0008, [true; 2]);
                    });
                    let radius = if side < 0.0 { 0.0170 } else { 0.0150 };
                    let head = if side < 0.0 { STEEL } else { mat([0.42, 0.33, 0.27], 0.85, 0.38) };
                    self.add(Role::Moving, Motion::Valve(i, side, dx), head, |m| {
                        m.lathe(
                            Vec3::ZERO,
                            Vec3::Y,
                            &[
                                (0.0, 0.0), (radius - 0.0008, 0.0), (radius, 0.0015), (radius - 0.002, 0.0035), (radius * 0.45, 0.0075),
                                (0.0034, 0.015), (0.003, 0.022), (0.003, VALVE_LENGTH), (0.0, VALVE_LENGTH),
                            ],
                            28,
                        );
                    });
                    self.add(Role::Moving, Motion::Bucket(i, side, dx), DARK_STEEL, |m| {
                        m.cylinder(Vec3::Y * -0.018, Vec3::Y, 0.0155, 0.022, 28);
                    });
                    self.add(Role::Moving, Motion::Spring(i, side, dx), STEEL, |m| {
                        // Comprimento livre: a pose comprime com a válvula.
                        let path: Vec<Vec3> = (0..=90)
                            .map(|k| {
                                let t = k as f32 / 90.0;
                                let a = t * TAU * 5.5;
                                Vec3::new(0.0115 * a.cos(), t * SPRING_LENGTH, 0.0115 * a.sin())
                            })
                            .collect();
                        m.sweep(&path, |_| 0.0016, 7);
                    });
                }
            }
        }
        // Correia dentada em volta das três polias.
        self.add(Role::Moving, Motion::Belt, RUBBER, |m| {
            let circle = |c: Vec3, r: f32| {
                (0..64).map(move |k| {
                    let a = TAU * k as f32 / 64.0;
                    Vec2::new(c.z + r * a.cos(), c.y + r * a.sin())
                })
            };
            let hull = |extra: f32| {
                convex_hull(
                    circle(cam_center(-1.0), 0.049 + extra)
                        .chain(circle(cam_center(1.0), 0.049 + extra))
                        .chain(circle(Vec3::ZERO, 0.0245 + extra))
                        .collect(),
                )
            };
            let (inner, outer) = (hull(0.0004), hull(0.0045));
            belt(m, &inner, &outer, [0.310, 0.330]);
        });
    }

    fn intake(&mut self) {
        use Motion::Fixed;
        self.add(Role::Casing, Fixed, ALUMINUM, |m| {
            for i in 0..6 {
                let (c, d) = throttle_center(i);
                let path = spline(&[Vec3::new(cylinder_x(i), 0.231, -0.0865), Vec3::new(cylinder_x(i), 0.240, -0.120), c - d * 0.018], 6);
                hollow(m, &path, 0.027, 0.0225);
                hollow(m, &[c + d * 0.018, c + d * 0.045, c + d * 0.072], 0.027, 0.0225);
            }
            // Plenum: tubo grande com fundo arredondado.
            let path: Vec<Vec3> = (0..=24).map(|k| Vec3::new(-0.285 + 0.570 * k as f32 / 24.0, 0.300, -0.292)).collect();
            let shape = |r: f32| move |t: f32| r * (1.0 - (2.0 * t - 1.0).abs().powi(14) * 0.35);
            m.sweep(&path, shape(0.054), 36);
            let inner: Vec<Vec3> = path.iter().map(|p| Vec3::new(p.x * 0.985, p.y, p.z)).collect();
            m.cavity(|m| m.sweep(&inner, shape(0.050), 36));
        });
        // Corpos das seis borboletas individuais.
        self.add(Role::Casing, Fixed, DARK_STEEL, |m| {
            for i in 0..6 {
                let (c, d) = throttle_center(i);
                m.ring(c - d * 0.018, d, 0.0227, 0.031, 0.036, 36);
                m.cylinder(c - Vec3::X * 0.040, Vec3::X, 0.006, 0.010, 12);
            }
        });
        for i in 0..6 {
            self.add(Role::Moving, Motion::Throttle(i), GOLD, |m| {
                m.cylinder(Vec3::Y * -0.0008, Vec3::Y, 0.0222, 0.0016, 32);
                m.cylinder(Vec3::X * -0.036, Vec3::X, 0.003, 0.072, 10);
            });
        }
        // Tubo de pressão: dos dois compressores, pela frente, até o plenum.
        self.add(Role::Casing, Fixed, ALUMINUM, |m| {
            let path = spline(
                &[
                    Vec3::new(0.235, 0.215, 0.215),
                    Vec3::new(0.330, 0.330, 0.190),
                    Vec3::new(0.385, 0.405, 0.070),
                    Vec3::new(0.385, 0.405, -0.120),
                    Vec3::new(0.350, 0.345, -0.260),
                    Vec3::new(0.270, 0.300, -0.292),
                ],
                12,
            );
            hollow(m, &path, 0.030, 0.027);
            let rear = spline(
                &[Vec3::new(-0.055, 0.215, 0.215), Vec3::new(0.040, 0.262, 0.215), Vec3::new(0.160, 0.250, 0.222), Vec3::new(0.245, 0.225, 0.215)],
                10,
            );
            hollow(m, &rear, 0.024, 0.021);
        });
    }

    fn exhaust(&mut self) {
        for bank in 0..2 {
            let t = turbo_center(bank);
            let inlet = t + Vec3::new(0.0, 0.060, -0.030);
            // Coletor 3-em-1 do banco.
            self.add(Role::Casing, Motion::Exhaust, MANIFOLD, |m| {
                for k in 0..3 {
                    let x = cylinder_x(bank * 3 + k);
                    m.cuboid(Vec3::new(x - 0.034, 0.210, 0.0865), Vec3::new(x + 0.034, 0.252, 0.095), 0.004);
                    let path = spline(
                        &[
                            Vec3::new(x, 0.231, 0.094),
                            Vec3::new(x + (inlet.x - x) * 0.12, 0.234, 0.135),
                            Vec3::new(x + (inlet.x - x) * 0.70, 0.225, 0.172),
                            inlet,
                        ],
                        9,
                    );
                    hollow(m, &path, 0.0215, 0.0180);
                }
            });
            // Carcaça da turbina (quente) e caixa do compressor (fria).
            self.add(Role::Casing, Motion::Exhaust, MANIFOLD, |m| {
                volute(m, t, 0.040, 0.013, 0.025, PI * 0.35);
                m.ring(t - Vec3::X * 0.016, Vec3::X, 0.029, 0.046, 0.032, 40);
                // Downpipe.
                let path = spline(
                    &[t - Vec3::X * 0.014, t - Vec3::X * 0.050, t + Vec3::new(-0.078, -0.050, 0.004), t + Vec3::new(-0.085, -0.200, 0.0), t + Vec3::new(-0.130, -0.285, -0.020)],
                    10,
                );
                hollow(m, &path, 0.031, 0.028);
            });
            self.add(Role::Casing, Motion::Fixed, ALUMINUM, |m| {
                let c = t + Vec3::X * 0.075;
                volute(m, c, 0.043, 0.011, 0.024, PI * 1.35);
                m.ring(c - Vec3::X * 0.014, Vec3::X, 0.030, 0.048, 0.024, 40);
                // Boca de admissão do compressor.
                m.lathe(c, Vec3::X, &[(0.0255, 0.004), (0.036, 0.004), (0.033, 0.018), (0.034, 0.040), (0.038, 0.046), (0.034, 0.047), (0.0255, 0.036), (0.0255, 0.004)], 40);
                // Saída até o tubo de pressão.
                let out = spline(&[c + Vec3::new(0.0, 0.040, -0.010), c + Vec3::new(0.020, 0.062, -0.004), Vec3::new(c.x + 0.045, 0.215, t.z)], 8);
                hollow(m, &out, 0.022, 0.019);
            });
            self.add(Role::Casing, Motion::Fixed, IRON, |m| {
                m.ring(t + Vec3::X * 0.017, Vec3::X, 0.008, 0.027, 0.044, 32);
            });
            // Rotores, no referencial do eixo.
            self.add(Role::Attached, Motion::Rotor(bank), STEEL, |m| {
                m.cylinder(Vec3::X * -0.014, Vec3::X, 0.0045, 0.112, 14);
                wheel(m, 0.066, 0.100, 0.0245, 0.0165, 12);
            });
            self.add(Role::Attached, Motion::Rotor(bank), MANIFOLD, |m| {
                wheel(m, 0.012, -0.014, 0.0275, 0.021, 11);
            });
        }
    }

    fn gas(&mut self) {
        for i in 0..6 {
            // Altura unitária: a pose estica do pistão até a câmara.
            self.add(Role::Gas, Motion::Gas(i), mat([1.0; 3], 0.0, 1.0), |m| {
                m.lathe(Vec3::ZERO, Vec3::Y, &[(0.0, 0.0), (0.0424, 0.0), (0.0424, 0.92), (0.030, 0.98), (0.0, 1.0)], 40);
            });
        }
    }

    /// Monta a cena para um estado do motor.
    pub fn pose(&self, state: &EngineState, animation: &Animation) -> Vec<Instance> {
        self.parts.iter().map(|part| pose_part(part, state, animation)).collect()
    }
}

/// Tubo com parede: sólido por fora, cavidade por dentro.
fn hollow(m: &mut MeshBuilder, path: &[Vec3], outer: f32, inner: f32) {
    m.sweep(path, |_| outer, 24);
    m.cavity(|m| m.sweep(path, |_| inner, 24));
}

/// Caracol: tubo em volta do eixo x com raio crescente.
fn volute(m: &mut MeshBuilder, c: Vec3, radius: f32, r0: f32, r1: f32, start: f32) {
    let path: Vec<Vec3> = (0..=48)
        .map(|k| {
            let t = k as f32 / 48.0;
            let a = start - t * TAU * 0.96;
            let r = radius + r0 + (r1 - r0) * t * 0.6;
            c + Vec3::new(0.0, r * a.sin(), r * a.cos())
        })
        .collect();
    m.sweep(&path, |t| r0 + (r1 - r0) * t, 20);
    m.cavity(|m| m.sweep(&path, |t| (r0 + (r1 - r0) * t) * 0.82, 20));
}

fn gear(m: &mut MeshBuilder, x: f32, y: f32, z: f32, radius: f32, teeth: usize, width: f32) {
    let depth = (TAU * radius / teeth as f32 * 0.35).min(0.003);
    let outline: Vec<Vec2> = (0..teeth * 4)
        .map(|k| {
            let a = TAU * (k as f32 + 0.5) / (teeth * 4) as f32;
            let r = if k % 4 < 2 { radius } else { radius - depth };
            Vec2::new(z + r * a.cos(), y + r * a.sin())
        })
        .collect();
    m.extrude(Axis::X, &outline, Vec2::new(z, y), [x, x + width], 0.0, [true; 2]);
}

/// Rotor radial: cubo cônico e pás torcidas (`back` = lado do disco).
fn wheel(m: &mut MeshBuilder, back: f32, front: f32, outer: f32, eye: f32, blades: usize) {
    let length = front - back;
    let axis = Vec3::X * length.signum();
    let l = length.abs();
    m.lathe(Vec3::X * back, axis, &[(0.0, 0.0), (outer, 0.0), (outer, 0.0012), (outer * 0.45, l * 0.35), (0.0065, l * 0.9), (0.0, l)], 32);
    for b in 0..blades {
        let base = TAU * b as f32 / blades as f32;
        const N: usize = 7;
        let at = |k: usize, tip: bool, thick: f32| {
            let t = k as f32 / N as f32;
            let r_hub = outer * (1.0 - t) + 0.0068 * t;
            let r_tip = outer * (1.0 - t).powi(3) + eye * (1.0 - (1.0 - t).powi(3));
            let h = 0.001 + (l * 0.88 - 0.001) * t.powf(1.5);
            let r = if tip { r_tip } else { r_hub.min(r_tip * 0.98) };
            let h = if tip { h + (l * 0.25) * (1.0 - t) } else { h * 0.8 };
            let a = base + 0.9 * t * t + thick / r.max(0.005);
            Vec3::X * back + axis * h + Vec3::new(0.0, r * a.cos(), r * a.sin())
        };
        for k in 0..N {
            for (thick, sign) in [(-0.0004, -1.0), (0.0004, 1.0)] {
                let p = [at(k, false, thick), at(k, true, thick), at(k + 1, true, thick), at(k + 1, false, thick)];
                let mut n = (p[1] - p[0]).cross(p[3] - p[0]).normalize_or_zero();
                let around = Vec3::new(0.0, -p[0].z, p[0].y);
                if n.dot(around) * sign < 0.0 {
                    n = -n;
                }
                m.quad(p, [n; 4]);
            }
        }
    }
}

fn belt(m: &mut MeshBuilder, inner: &[Vec2], outer: &[Vec2], x: [f32; 2]) {
    // Os dois contornos têm os mesmos ângulos: refaz por projeção radial.
    let center = Vec2::new(0.0, 0.2);
    let sample = |hull: &[Vec2], a: f32| {
        let d = Vec2::new(a.cos(), a.sin());
        for i in 0..hull.len() {
            let (p, q) = (hull[i] - center, hull[(i + 1) % hull.len()] - center);
            let (cp, cq) = (d.perp_dot(p), d.perp_dot(q));
            if cp <= 0.0 && cq > 0.0 {
                let hit = p + (q - p) * (-cp / (cq - cp));
                if hit.dot(d) > 0.0 {
                    return center + hit;
                }
            }
        }
        center
    };
    const N: usize = 360;
    let ring: Vec<(Vec2, Vec2)> = (0..=N)
        .map(|k| {
            let a = TAU * (k % N) as f32 / N as f32;
            (sample(inner, a), sample(outer, a))
        })
        .collect();
    let mut along = 0.0;
    for k in 0..N {
        let ((ia, oa), (ib, ob)) = (ring[k], ring[k + 1]);
        let step = oa.distance(ob);
        let e = (ob - oa).normalize_or_zero();
        let n = Axis::X.direction(Vec2::new(e.y, -e.x));
        let first = m.vertices.len();
        let p = |v: Vec2, x: f32| Vec3::new(x, v.y, v.x);
        m.quad([p(oa, x[0]), p(ob, x[0]), p(ob, x[1]), p(oa, x[1])], [n; 4]);
        m.quad([p(ia, x[0]), p(ib, x[0]), p(ib, x[1]), p(ia, x[1])], [-n; 4]);
        m.quad([p(ia, x[0]), p(ib, x[0]), p(ob, x[0]), p(oa, x[0])], [Vec3::NEG_X; 4]);
        m.quad([p(ia, x[1]), p(ib, x[1]), p(ob, x[1]), p(oa, x[1])], [Vec3::X; 4]);
        for (j, vertex) in m.vertices[first..].iter_mut().enumerate() {
            vertex.along = along + if matches!(j % 4, 1 | 2) { step } else { 0.0 };
        }
        along += step;
    }
}

fn smooth(x: f32, a: f32, b: f32) -> f32 {
    let t = ((x - a) / (b - a)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Cor aproximada de corpo quente para a chama e o coletor.
fn heat_color(kelvin: f32) -> Vec3 {
    let t = smooth(kelvin, 800.0, 2_600.0);
    Vec3::new(1.0, 0.10 + 0.62 * t, 0.02 + 0.30 * t * t)
}

fn pose_part(part: &Part, state: &EngineState, animation: &Animation) -> Instance {
    let crank = state.cylinders[0].cycle_angle_deg.to_radians() as f32;
    // O virabrequim gira horário visto da frente.
    let spin = |angle: f32| Mat4::from_rotation_x(-angle);
    let cycle = |i: usize| state.cylinders[i].cycle_angle_deg;
    let pin_y = |i: usize| piston_position_m(cycle(i).to_radians()) as f32;
    let lift = |i: usize, side: f32| {
        let phi = cycle(i);
        MAX_LIFT
            * if side < 0.0 {
                valve_lift(phi, INTAKE_OPEN_DEG, INTAKE_CLOSE_DEG)
            } else {
                valve_lift(phi, EXHAUST_OPEN_DEG, EXHAUST_CLOSE_DEG)
            } as f32
    };
    let along_valve = |i: usize, side: f32, dx: f32, offset: f32| {
        Mat4::from_rotation_translation(
            Quat::from_rotation_arc(Vec3::Y, valve_axis(side)),
            valve_seat(i, side, dx) + valve_axis(side) * offset,
        )
    };

    let mut color = Vec3::from(part.material.color);
    let mut alpha = 1.0;
    let mut glow = Vec4::ZERO;
    let mut emission = 0.0;
    let mut kind = match part.role {
        Role::Moving => 0.0,
        Role::Casing => 1.0,
        Role::Attached => 2.0,
        Role::Gas => 3.0,
    };
    let model = match part.motion {
        Motion::Fixed => Mat4::IDENTITY,
        Motion::Crank => spin(crank),
        Motion::Belt => {
            kind = 4.0;
            glow.w = animation.belt;
            Mat4::IDENTITY
        }
        Motion::Piston(i) => Mat4::from_translation(Vec3::new(cylinder_x(i), pin_y(i), 0.0)),
        Motion::Rod(i) => {
            let a = cycle(i).to_radians() as f32;
            let big_end = Vec3::new(cylinder_x(i), R * a.cos(), -R * a.sin());
            let small_end = Vec3::new(cylinder_x(i), pin_y(i), 0.0);
            let d = small_end - big_end;
            Mat4::from_translation(big_end) * Mat4::from_rotation_x(d.z.atan2(d.y))
        }
        Motion::Valve(i, side, dx) => along_valve(i, side, dx, -lift(i, side)),
        Motion::Bucket(i, side, dx) => along_valve(i, side, dx, VALVE_LENGTH - lift(i, side)),
        Motion::Spring(i, side, dx) => {
            let squeeze = 1.0 - lift(i, side) / SPRING_LENGTH;
            along_valve(i, side, dx, VALVE_LENGTH - 0.012 - SPRING_LENGTH) * Mat4::from_scale(Vec3::new(1.0, squeeze, 1.0))
        }
        Motion::Lobe(i, side, dx) => {
            let peak = if side < 0.0 {
                (INTAKE_OPEN_DEG + INTAKE_CLOSE_DEG) / 2.0
            } else {
                (EXHAUST_OPEN_DEG + EXHAUST_CLOSE_DEG) / 2.0
            };
            let down = -valve_axis(side);
            let toward_valve = down.z.atan2(down.y);
            let turn = ((cycle(i) - peak) / 2.0).to_radians() as f32;
            let c = cam_center(side);
            Mat4::from_translation(Vec3::new(cylinder_x(i) + dx, c.y, c.z))
                * Mat4::from_rotation_x(toward_valve - turn)
        }
        Motion::CamShaft(side) => Mat4::from_translation(cam_center(side)) * spin(crank / 2.0),
        Motion::Spark(i) => {
            let since = (cycle(i) - 702.0).rem_euclid(720.0);
            let lit = since < 14.0 && state.cylinders[i].is_burning();
            emission = if lit { 14.0 } else { 0.0 };
            glow = Vec4::new(0.65, 0.82, 1.0, 0.0);
            let size = if lit { 1.0 } else { 0.0 };
            Mat4::from_translation(Vec3::new(cylinder_x(i), DECK + DOME - 0.006, 0.0))
                * Mat4::from_scale(Vec3::splat(size))
        }
        Motion::Gas(i) => {
            let c = &state.cylinders[i];
            let bottom = pin_y(i) + CROWN - 0.001;
            let top = DECK + DOME + 0.001;
            let kelvin = c.temperature_k as f32;
            let burning = if c.is_burning() { 1.0 } else { 0.0 };
            let density = smooth(c.pressure_pa as f32 / 1e5, 0.2, 30.0);
            let burned = smooth(c.burned_fraction as f32, 0.25, 0.9);
            let hot = smooth(kelvin, 700.0, 2_300.0);
            // Azul: mistura fresca. Laranja: queima. Cinza: gás queimado.
            let fresh = Vec3::new(0.10, 0.38, 0.95);
            let spent = Vec3::new(0.36, 0.30, 0.27).lerp(heat_color(kelvin), hot);
            color = fresh.lerp(spent, burned.max(burning * hot));
            alpha = 0.16 + 0.34 * density + 0.30 * hot * burned;
            emission = hot * (0.5 * burned + 2.6 * burning * density);
            glow = heat_color(kelvin).extend(0.0);
            Mat4::from_translation(Vec3::new(cylinder_x(i), bottom, 0.0))
                * Mat4::from_scale(Vec3::new(1.0, (top - bottom).max(0.001), 1.0))
        }
        Motion::Throttle(i) => {
            let (c, d) = throttle_center(i);
            let open = state.pedal.max(state.idle_opening) as f32 * 85.0_f32.to_radians();
            Mat4::from_translation(c) * Mat4::from_rotation_x(d.z.atan2(d.y) + open + 0.06)
        }
        Motion::Rotor(i) => Mat4::from_translation(turbo_center(i)) * spin(animation.rotor_angle[i]),
        Motion::ClutchDisc => {
            Mat4::from_translation(Vec3::X * (-0.012 * animation.clutch_pedal)) * spin(animation.output_angle)
        }
        Motion::Exhaust => {
            emission = 0.30 * animation.manifold_heat;
            glow = Vec4::new(1.0, 0.10, 0.012, 0.0);
            Mat4::IDENTITY
        }
    };
    Instance {
        model,
        color: color.extend(alpha),
        material: Vec4::new(part.material.metal, part.material.rough, emission, kind),
        glow,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::engine::Engine;
    use sim_core::DriverInput;

    fn volume(model: &EngineModel, part: &Part) -> f32 {
        let v = &model.mesh.vertices;
        model.mesh.indices[part.range.start as usize..part.range.end as usize]
            .chunks(3)
            .map(|t| {
                let [a, b, c] = [t[0], t[1], t[2]].map(|i| v[i as usize].position);
                a.dot(b.cross(c)) / 6.0
            })
            .sum()
    }

    #[test]
    fn solids_face_outward() {
        let model = EngineModel::new();
        for (i, part) in model.parts.iter().enumerate() {
            let v = volume(&model, part);
            assert!(v > 0.0, "peça {i} com volume {v}");
        }
    }

    #[test]
    fn vertices_are_finite() {
        let model = EngineModel::new();
        assert!(model.mesh.vertices.iter().all(|v| v.position.is_finite() && v.normal.length() > 0.5));
    }

    #[test]
    fn piston_never_hits_the_head_or_an_open_valve() {
        let model = EngineModel::new();
        let mut engine = Engine::default();
        for _ in 0..2_000 {
            engine.step(DriverInput::default());
            for i in 0..6 {
                let c = &engine.state.cylinders[i];
                let phi = c.cycle_angle_deg;
                let crown = piston_position_m(phi.to_radians()) as f32 + CROWN;
                assert!(crown < DECK);
                for (side, open, close) in
                    [(-1.0, INTAKE_OPEN_DEG, INTAKE_CLOSE_DEG), (1.0, EXHAUST_OPEN_DEG, EXHAUST_CLOSE_DEG)]
                {
                    let lift = MAX_LIFT * valve_lift(phi, open, close) as f32;
                    let face = valve_seat(i, side, 0.0185) - valve_axis(side) * lift;
                    let lowest = face.y - 0.017 * VALVE_TILT.sin();
                    assert!(lowest > crown - 0.004, "válvula do cil. {} a {phi:.0}°", i + 1);
                }
            }
        }
        assert_eq!(model.pose(&engine.state, &Animation::default()).len(), model.parts.len());
    }
}
