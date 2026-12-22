//! Geradores de malha. Toda peça é um sólido fechado; uma cavidade é um
//! sólido fechado com as normais para dentro. Assim o corte funciona só com
//! o plano no shader: face de trás visível = metal serrado.

use bytemuck::{Pod, Zeroable};
use glam::{Vec2, Vec3};
use std::f32::consts::{PI, TAU};
use std::ops::Range;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct Vertex {
    pub position: Vec3,
    pub normal: Vec3,
    /// Distância ao longo da peça (dentes da correia).
    pub along: f32,
}

#[derive(Default)]
pub struct MeshBuilder {
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u32>,
    start: usize,
}

/// Direção de extrusão de um contorno 2D.
#[derive(Clone, Copy)]
pub enum Axis {
    /// Contorno em (z, y), extrudado em x.
    X,
    /// Contorno em (x, z), extrudado em y.
    Y,
}

impl Axis {
    /// Direção 2D do contorno levada ao espaço.
    pub fn direction(self, d: Vec2) -> Vec3 {
        self.place(d, 0.0)
    }

    fn place(self, p: Vec2, h: f32) -> Vec3 {
        match self {
            Self::X => Vec3::new(h, p.y, p.x),
            Self::Y => Vec3::new(p.x, h, p.y),
        }
    }
}

impl MeshBuilder {
    /// Fecha a peça atual e devolve a faixa de índices dela.
    pub fn finish(&mut self) -> Range<u32> {
        let range = self.start as u32..self.indices.len() as u32;
        self.start = self.indices.len();
        range
    }

    fn push(&mut self, position: Vec3, normal: Vec3, along: f32) -> u32 {
        self.vertices.push(Vertex { position, normal: normal.normalize_or_zero(), along });
        self.vertices.len() as u32 - 1
    }

    /// Triângulo com a ordem dos vértices corrigida pelas normais.
    fn triangle(&mut self, a: u32, b: u32, c: u32) {
        let [va, vb, vc] = [a, b, c].map(|i| self.vertices[i as usize]);
        let face = (vb.position - va.position).cross(vc.position - va.position);
        if face.length_squared() < 1e-18 {
            return;
        }
        if face.dot(va.normal + vb.normal + vc.normal) >= 0.0 {
            self.indices.extend([a, b, c]);
        } else {
            self.indices.extend([a, c, b]);
        }
    }

    pub fn quad(&mut self, p: [Vec3; 4], n: [Vec3; 4]) {
        let v: [u32; 4] = std::array::from_fn(|i| self.push(p[i], n[i], 0.0));
        self.triangle(v[0], v[1], v[2]);
        self.triangle(v[0], v[2], v[3]);
    }

    /// Inverte as normais do que foi criado desde `from`: vira cavidade.
    pub fn invert_since(&mut self, from: usize) {
        for vertex in &mut self.vertices[from..] {
            vertex.normal = -vertex.normal;
        }
        // A ordem é refeita junto para manter "frente" = lado do ar.
        let first = self.indices.iter().rposition(|&i| (i as usize) < from).map_or(0, |i| i + 1);
        for t in self.indices[first..].chunks_mut(3) {
            t.swap(1, 2);
        }
    }

    /// Extrusão de contorno estrelado (visto de `center`), com chanfro.
    /// `caps` diz se fecha o início e o fim.
    pub fn extrude(
        &mut self,
        axis: Axis,
        outline: &[Vec2],
        center: Vec2,
        range: [f32; 2],
        bevel: f32,
        caps: [bool; 2],
    ) {
        let n = outline.len();
        let area: f32 = (0..n).map(|i| outline[i].perp_dot(outline[(i + 1) % n])).sum();
        let side = area.signum();
        let edge_normal = |i: usize| {
            let e = outline[(i + 1) % n] - outline[i];
            Vec2::new(e.y, -e.x).normalize_or_zero() * side
        };
        // Normal suave só onde o canto é aberto.
        let corner = |vertex: usize, edge: usize| {
            let (prev, next) = (edge_normal((vertex + n - 1) % n), edge_normal(vertex));
            if prev.dot(next) > 0.75 { (prev + next).normalize() } else { edge_normal(edge) }
        };
        let inset: Vec<Vec2> = (0..n)
            .map(|i| {
                let m = (edge_normal((i + n - 1) % n) + edge_normal(i)).normalize_or_zero();
                outline[i] - m * bevel
            })
            .collect();
        let up = axis.place(Vec2::ZERO, 1.0);
        let flat = |v: Vec2| axis.place(v, 0.0);
        let [h0, h1] = range;
        let b0 = if caps[0] { bevel } else { 0.0 };
        let b1 = if caps[1] { bevel } else { 0.0 };
        for i in 0..n {
            let j = (i + 1) % n;
            let (ni, nj) = (flat(corner(i, i)), flat(corner(j, i)));
            let (pi, pj) = (outline[i], outline[j]);
            self.quad(
                [
                    axis.place(pi, h0 + b0),
                    axis.place(pj, h0 + b0),
                    axis.place(pj, h1 - b1),
                    axis.place(pi, h1 - b1),
                ],
                [ni, nj, nj, ni],
            );
            for (cap, h, b, sign) in [(caps[0], h0, b0, -1.0), (caps[1], h1, b1, 1.0)] {
                if !cap {
                    continue;
                }
                let (qi, qj) = (inset[i], inset[j]);
                if b > 0.0 {
                    self.quad(
                        [
                            axis.place(pi, h - sign * b),
                            axis.place(pj, h - sign * b),
                            axis.place(qj, h),
                            axis.place(qi, h),
                        ],
                        [ni + up * sign, nj + up * sign, nj + up * sign, ni + up * sign],
                    );
                }
                let (qi, qj) = if b > 0.0 { (qi, qj) } else { (pi, pj) };
                let a = self.push(axis.place(center, h), up * sign, 0.0);
                let c = self.push(axis.place(qi, h), up * sign, 0.0);
                let d = self.push(axis.place(qj, h), up * sign, 0.0);
                self.triangle(a, c, d);
            }
        }
    }

    /// Superfície de revolução em torno de um eixo que passa em `origin`.
    /// Perfil em (raio, altura); o lado de fora fica à direita de quem anda.
    pub fn lathe(&mut self, origin: Vec3, axis: Vec3, profile: &[(f32, f32)], sides: usize) {
        let axis = axis.normalize();
        let u = axis.any_orthonormal_vector();
        let w = axis.cross(u);
        for pair in profile.windows(2) {
            let ((r0, h0), (r1, h1)) = (pair[0], pair[1]);
            let (nr, nh) = (h1 - h0, r0 - r1);
            for s in 0..sides {
                let at = |k: usize| {
                    let a = TAU * k as f32 / sides as f32;
                    u * a.cos() + w * a.sin()
                };
                let (a, b) = (at(s), at(s + 1));
                let p = |d: Vec3, r: f32, h: f32| origin + d * r + axis * h;
                let n = |d: Vec3| d * nr + axis * nh;
                self.quad([p(a, r0, h0), p(b, r0, h0), p(b, r1, h1), p(a, r1, h1)], [n(a), n(b), n(b), n(a)]);
            }
        }
    }

    pub fn cylinder(&mut self, origin: Vec3, axis: Vec3, radius: f32, length: f32, sides: usize) {
        let b = (radius * 0.12).min(length * 0.2);
        self.lathe(
            origin,
            axis,
            &[(0.0, 0.0), (radius - b, 0.0), (radius, b), (radius, length - b), (radius - b, length), (0.0, length)],
            sides,
        );
    }

    /// Anel maciço de seção retangular.
    pub fn ring(&mut self, origin: Vec3, axis: Vec3, inner: f32, outer: f32, length: f32, sides: usize) {
        self.lathe(
            origin,
            axis,
            &[(inner, 0.0), (outer, 0.0), (outer, length), (inner, length), (inner, 0.0)],
            sides,
        );
    }

    /// Tubo maciço ao longo de um caminho, raio variável, pontas fechadas.
    pub fn sweep(&mut self, path: &[Vec3], radius: impl Fn(f32) -> f32, sides: usize) {
        let n = path.len();
        let tangent = |i: usize| (path[(i + 1).min(n - 1)] - path[i.saturating_sub(1)]).normalize();
        let mut side = tangent(0).any_orthonormal_vector();
        let mut previous: Option<Vec<u32>> = None;
        let mut along = 0.0;
        for i in 0..n {
            let t = tangent(i);
            side = (side - t * side.dot(t)).normalize();
            let up = t.cross(side);
            if i > 0 {
                along += path[i].distance(path[i - 1]);
            }
            let r = radius(i as f32 / (n - 1) as f32);
            let ring: Vec<u32> = (0..=sides)
                .map(|s| {
                    let a = TAU * s as f32 / sides as f32;
                    let d = side * a.cos() + up * a.sin();
                    self.push(path[i] + d * r, d, along)
                })
                .collect();
            if let Some(last) = &previous {
                for s in 0..sides {
                    self.triangle(last[s], last[s + 1], ring[s + 1]);
                    self.triangle(last[s], ring[s + 1], ring[s]);
                }
            }
            if i == 0 || i == n - 1 {
                let normal = if i == 0 { -t } else { t };
                let c = self.push(path[i], normal, 0.0);
                for s in 0..sides {
                    let [a, b] = [ring[s], ring[s + 1]]
                        .map(|v| self.vertices[v as usize].position)
                        .map(|p| self.push(p, normal, 0.0));
                    self.triangle(c, a, b);
                }
            }
            previous = Some(ring);
        }
    }

    /// Placa retangular com furo redondo em `hole`; `skirts` liga as paredes
    /// externas dos lados (-u, +u, -v, +v). Fecha as duas faces.
    #[allow(clippy::too_many_arguments)]
    pub fn plate_with_hole(
        &mut self,
        axis: Axis,
        hole: Vec2,
        radius: f32,
        min: Vec2,
        max: Vec2,
        range: [f32; 2],
        skirts: [bool; 4],
    ) {
        let ring = hole_ring(hole, min, max, 48);
        let up = axis.place(Vec2::ZERO, 1.0);
        for i in 0..ring.len() {
            let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
            let (ca, cb) = (hole + a.0 * radius, hole + b.0 * radius);
            for (h, n) in [(range[0], -up), (range[1], up)] {
                self.quad([axis.place(ca, h), axis.place(cb, h), axis.place(b.1, h), axis.place(a.1, h)], [n; 4]);
            }
            let (na, nb) = (-axis.place(a.0, 0.0), -axis.place(b.0, 0.0));
            self.quad(
                [axis.place(ca, range[0]), axis.place(cb, range[0]), axis.place(cb, range[1]), axis.place(ca, range[1])],
                [na, nb, nb, na],
            );
            self.skirt(axis, a.1, b.1, min, max, range, skirts);
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn skirt(&mut self, axis: Axis, a: Vec2, b: Vec2, min: Vec2, max: Vec2, range: [f32; 2], on: [bool; 4]) {
        let walls = [
            (a.x, b.x, min.x, Vec2::NEG_X),
            (a.x, b.x, max.x, Vec2::X),
            (a.y, b.y, min.y, Vec2::NEG_Y),
            (a.y, b.y, max.y, Vec2::Y),
        ];
        for ((pa, pb, wall, normal), on) in walls.into_iter().zip(on) {
            if on && (pa - wall).abs() < 1e-5 && (pb - wall).abs() < 1e-5 {
                let n = axis.place(normal, 0.0);
                self.quad(
                    [axis.place(a, range[0]), axis.place(b, range[0]), axis.place(b, range[1]), axis.place(a, range[1])],
                    [n; 4],
                );
            }
        }
    }

    /// Célula do cabeçote: bloco com câmara em cúpula escavada por baixo.
    pub fn head_cell(&mut self, center_x: f32, radius: f32, half: Vec2, y: [f32; 2], dome: f32, ends: [bool; 2]) {
        let c = Vec2::new(center_x, 0.0);
        let (min, max) = (c - half, c + half);
        let ring = hole_ring(c, min, max, 48);
        for i in 0..ring.len() {
            let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
            let place = |p: Vec2, h: f32| Axis::Y.place(p, h);
            let (ca, cb) = (c + a.0 * radius, c + b.0 * radius);
            self.quad([place(ca, y[0]), place(cb, y[0]), place(b.1, y[0]), place(a.1, y[0])], [Vec3::NEG_Y; 4]);
            let v = [place(c, y[1]), place(a.1, y[1]), place(b.1, y[1])].map(|p| self.push(p, Vec3::Y, 0.0));
            self.triangle(v[0], v[1], v[2]);
            const RINGS: usize = 6;
            for k in 0..RINGS {
                let at = |d: Vec2, k: usize| {
                    let t = k as f32 / RINGS as f32;
                    let slope = 2.0 * dome * t / radius;
                    let p = place(c + d * radius * t, y[0] + dome * (1.0 - t * t));
                    (p, -(Vec3::Y + Vec3::new(d.x, 0.0, d.y) * slope))
                };
                let q = [at(a.0, k), at(b.0, k), at(b.0, k + 1), at(a.0, k + 1)];
                self.quad(q.map(|v| v.0), q.map(|v| v.1));
            }
            self.skirt(Axis::Y, a.1, b.1, min, max, y, [ends[0], ends[1], true, true]);
        }
    }

    pub fn cuboid(&mut self, min: Vec3, max: Vec3, bevel: f32) {
        let outline = rounded_rect(Vec2::new(min.z, min.y), Vec2::new(max.z, max.y), bevel, 2);
        let center = Vec2::new((min.z + max.z) / 2.0, (min.y + max.y) / 2.0);
        self.extrude(Axis::X, &outline, center, [min.x, max.x], bevel, [true; 2]);
    }

    pub fn cavity(&mut self, build: impl FnOnce(&mut Self)) {
        let from = self.vertices.len();
        build(self);
        self.invert_since(from);
    }
}

/// Pontos ao redor de um furo: direção e projeção no retângulo externo.
fn hole_ring(hole: Vec2, min: Vec2, max: Vec2, sides: usize) -> Vec<(Vec2, Vec2)> {
    let mut angles: Vec<f32> = (0..sides).map(|i| TAU * i as f32 / sides as f32 - PI).collect();
    for corner in [min, max, Vec2::new(min.x, max.y), Vec2::new(max.x, min.y)] {
        let d = corner - hole;
        angles.push(d.y.atan2(d.x));
    }
    angles.sort_by(f32::total_cmp);
    angles
        .into_iter()
        .map(|a| {
            let d = Vec2::new(a.cos(), a.sin());
            let limit = |d: f32, lo: f32, hi: f32| {
                if d > 1e-6 { hi / d } else if d < -1e-6 { lo / d } else { f32::MAX }
            };
            let t = limit(d.x, min.x - hole.x, max.x - hole.x)
                .min(limit(d.y, min.y - hole.y, max.y - hole.y));
            (d, (hole + d * t).clamp(min, max))
        })
        .collect()
}

pub fn rounded_rect(min: Vec2, max: Vec2, radius: f32, steps: usize) -> Vec<Vec2> {
    let r = radius.max(1e-4);
    let corners = [
        (Vec2::new(max.x - r, max.y - r), 0.0),
        (Vec2::new(min.x + r, max.y - r), 0.25),
        (Vec2::new(min.x + r, min.y + r), 0.5),
        (Vec2::new(max.x - r, min.y + r), 0.75),
    ];
    let mut out = Vec::new();
    for (c, turn) in corners {
        for i in 0..=steps {
            let a = TAU * (turn + 0.25 * i as f32 / steps as f32);
            out.push(c + Vec2::new(a.cos(), a.sin()) * r);
        }
    }
    out
}

/// Contorno polar `r(ângulo)`.
pub fn polar(sides: usize, radius: impl Fn(f32) -> f32) -> Vec<Vec2> {
    (0..sides)
        .map(|i| {
            let a = TAU * i as f32 / sides as f32 - PI;
            Vec2::new(a.sin(), a.cos()) * radius(a)
        })
        .collect()
}

/// Curva Catmull-Rom passando pelos pontos.
pub fn spline(points: &[Vec3], steps: usize) -> Vec<Vec3> {
    let n = points.len();
    let mut out = vec![points[0]];
    for i in 0..n - 1 {
        let p1 = points[i];
        let p2 = points[i + 1];
        let p0 = if i == 0 { p1 * 2.0 - p2 } else { points[i - 1] };
        let p3 = if i + 2 < n { points[i + 2] } else { p2 * 2.0 - p1 };
        for s in 1..=steps {
            let t = s as f32 / steps as f32;
            out.push(
                0.5 * (p1 * 2.0
                    + (p2 - p0) * t
                    + (p0 * 2.0 - p1 * 5.0 + p2 * 4.0 - p3) * t * t
                    + (p1 * 3.0 - p0 - p2 * 3.0 + p3) * t * t * t),
            );
        }
    }
    out
}

/// Fecho convexo (contorno da correia em volta das polias).
pub fn convex_hull(mut points: Vec<Vec2>) -> Vec<Vec2> {
    points.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
    let half = |iter: &mut dyn Iterator<Item = Vec2>| {
        let mut out: Vec<Vec2> = Vec::new();
        for p in iter {
            while out.len() > 1 {
                let (a, b) = (out[out.len() - 2], out[out.len() - 1]);
                if (b - a).perp_dot(p - b) > 0.0 {
                    break;
                }
                out.pop();
            }
            out.push(p);
        }
        out.pop();
        out
    };
    let mut hull = half(&mut points.iter().copied());
    hull.extend(half(&mut points.iter().rev().copied()));
    hull
}
