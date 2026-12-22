struct Uniforms {
    view_projection: mat4x4<f32>,
    inverse: mat4x4<f32>,
    eye: vec4<f32>,
    cut: vec4<f32>,
    mode: vec4<f32>,
};

@group(0) @binding(0) var<uniform> u: Uniforms;

struct PartOutput {
    @builtin(position) clip: vec4<f32>,
    @location(0) world: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) along: f32,
    @location(3) color: vec4<f32>,
    @location(4) material: vec4<f32>,
    @location(5) glow: vec4<f32>,
};

@vertex
fn vs_part(
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) along: f32,
    @location(3) m0: vec4<f32>,
    @location(4) m1: vec4<f32>,
    @location(5) m2: vec4<f32>,
    @location(6) m3: vec4<f32>,
    @location(7) color: vec4<f32>,
    @location(8) material: vec4<f32>,
    @location(9) glow: vec4<f32>,
) -> PartOutput {
    let model = mat4x4<f32>(m0, m1, m2, m3);
    let world = model * vec4<f32>(position, 1.0);
    var out: PartOutput;
    out.clip = u.view_projection * world;
    out.world = world.xyz;
    out.normal = (model * vec4<f32>(normal, 0.0)).xyz;
    out.along = along;
    out.color = color;
    out.material = material;
    out.glow = glow;
    return out;
}

// Estúdio: teto claro, duas faixas de luz e chão escuro. Serve de reflexo.
fn studio(d: vec3<f32>, rough: f32) -> vec3<f32> {
    let soft = 0.10 + rough * 0.9;
    let sky = mix(vec3<f32>(0.030, 0.034, 0.042), vec3<f32>(0.34, 0.38, 0.44), smoothstep(-0.5, 1.0, d.y));
    let key = smoothstep(0.80 - soft * 0.7, 0.96, dot(d, normalize(vec3<f32>(0.55, 0.75, 0.55))));
    let rim = smoothstep(0.80 - soft * 0.7, 0.97, dot(d, normalize(vec3<f32>(-0.75, 0.35, -0.45))));
    let strip = smoothstep(0.18 + soft * 0.4, 0.02, abs(d.y - 0.42)) * smoothstep(-0.2, 0.6, d.z);
    let strength = 1.0 - rough * 0.72;
    return sky
        + (vec3<f32>(2.7, 2.55, 2.35) * key + vec3<f32>(0.75, 1.0, 1.4) * rim + vec3<f32>(0.75) * strip) * strength;
}

fn shade(p: vec3<f32>, n: vec3<f32>, base: vec3<f32>, metal: f32, rough: f32) -> vec3<f32> {
    let v = normalize(u.eye.xyz - p);
    let nv = max(dot(n, v), 0.02);
    let f0 = mix(vec3<f32>(0.04), base, metal);
    let fresnel = f0 + (max(vec3<f32>(1.0 - rough), f0) - f0) * pow(1.0 - nv, 5.0);
    var diffuse = mix(vec3<f32>(0.09, 0.09, 0.10), vec3<f32>(0.42, 0.45, 0.50), n.y * 0.5 + 0.5);
    var specular = vec3<f32>(0.0);
    var directions = array<vec3<f32>, 2>(vec3<f32>(0.55, 0.75, 0.55), vec3<f32>(-0.75, 0.35, -0.45));
    var powers = array<vec3<f32>, 2>(vec3<f32>(1.9, 1.8, 1.65), vec3<f32>(0.45, 0.58, 0.80));
    let a2 = pow(max(rough, 0.12), 4.0);
    for (var i = 0; i < 2; i++) {
        let l = normalize(directions[i]);
        let h = normalize(l + v);
        let nl = max(dot(n, l), 0.0);
        let nh = max(dot(n, h), 0.0);
        let d = nh * nh * (a2 - 1.0) + 1.0;
        diffuse += powers[i] * nl;
        specular += powers[i] * nl * a2 / (3.14159 * d * d) * 0.25;
    }
    let reflected = studio(reflect(-v, n), rough);
    return base * diffuse * (1.0 - metal * 0.85) + fresnel * (reflected + specular);
}

fn finish(color: vec3<f32>) -> vec3<f32> {
    // Curva ACES aproximada e gama; o egui espera cor já codificada.
    let c = color * 0.56;
    let mapped = (c * (2.51 * c + 0.03)) / (c * (2.43 * c + 0.59) + 0.14);
    return pow(clamp(mapped, vec3<f32>(0.0), vec3<f32>(1.0)), vec3<f32>(1.0 / 2.2));
}

fn is_kind(value: f32, kind: f32) -> bool {
    return abs(value - kind) < 0.5;
}

@fragment
fn fs_solid(in: PartOutput, @builtin(front_facing) front: bool) -> @location(0) vec4<f32> {
    let kind = in.material.w;
    let casing = is_kind(kind, 1.0);
    let sliced = u.mode.x > 0.5 && (casing || is_kind(kind, 2.0));
    if (sliced && dot(u.cut.xyz, in.world) > u.cut.w) {
        discard;
    }
    if (sliced && casing && !front) {
        // Metal serrado: o raio entrou no sólido pelo plano. Calcula o ponto
        // no plano para a hachura ficar colada nele.
        let ray = in.world - u.eye.xyz;
        let t = (u.cut.w - dot(u.cut.xyz, u.eye.xyz)) / dot(u.cut.xyz, ray);
        let p = u.eye.xyz + ray * t;
        let s = (p.x + p.y + p.z) * 220.0;
        let width = fwidth(s) + 0.05;
        let line = smoothstep(0.32 + width, 0.32, abs(fract(s) - 0.5));
        let tint = mix(in.color.rgb, vec3<f32>(0.62, 0.13, 0.07), 0.62) + vec3<f32>(0.05, 0.02, 0.015);
        let light = 0.75 + 0.25 * smoothstep(-0.2, 0.35, p.y);
        return vec4<f32>(finish(tint * mix(0.66, 1.0, line) * light * 1.7), 1.0);
    }
    var n = normalize(in.normal);
    if (!front) {
        n = -n;
    }
    var base = in.color.rgb;
    if (is_kind(kind, 4.0)) {
        // Dentes da correia correndo com a física.
        let tooth = smoothstep(0.35, 0.5, abs(fract((in.along - in.glow.w) / 0.008) - 0.5) * 2.0);
        base = mix(base * 0.5, base * 2.6, tooth);
    }
    let lit = shade(in.world, n, base, in.material.x, in.material.y);
    return vec4<f32>(finish(lit + in.glow.rgb * in.material.z), 1.0);
}

@fragment
fn fs_glass(in: PartOutput, @builtin(front_facing) front: bool) -> @location(0) vec4<f32> {
    var n = normalize(in.normal);
    if (!front) {
        n = -n;
    }
    let v = normalize(u.eye.xyz - in.world);
    let edge = pow(1.0 - abs(dot(n, v)), 2.5);
    if (is_kind(in.material.w, 3.0)) {
        // Gás: só a face da frente conta, senão a cor dobra.
        if (!front) {
            discard;
        }
        let alpha = clamp(in.color.a * (0.75 + 0.5 * edge), 0.0, 0.92);
        let color = in.color.rgb * 0.75 + in.glow.rgb * in.material.z;
        return vec4<f32>(finish(color) * alpha, alpha);
    }
    let alpha = 0.018 + 0.20 * edge;
    let color = mix(in.color.rgb, vec3<f32>(0.45, 0.68, 0.95), 0.75) + in.glow.rgb * in.material.z;
    return vec4<f32>(finish(color) * alpha, alpha);
}

struct BackgroundOutput {
    @builtin(position) clip: vec4<f32>,
    @location(0) ndc: vec2<f32>,
};

@vertex
fn vs_background(@builtin(vertex_index) i: u32) -> BackgroundOutput {
    let p = vec2<f32>(f32((i << 1u) & 2u), f32(i & 2u)) * 2.0 - 1.0;
    var out: BackgroundOutput;
    out.clip = vec4<f32>(p, 1.0, 1.0);
    out.ndc = p;
    return out;
}

// Piso de oficina com sombra de contato e fundo em degradê.
@fragment
fn fs_background(in: BackgroundOutput) -> @location(0) vec4<f32> {
    let far = u.inverse * vec4<f32>(in.ndc, 1.0, 1.0);
    let ray = normalize(far.xyz / far.w - u.eye.xyz);
    let wall = mix(vec3<f32>(0.026, 0.029, 0.035), vec3<f32>(0.070, 0.078, 0.092), smoothstep(-0.3, 0.6, ray.y));
    let floor_y = -0.185;
    let t = (floor_y - u.eye.y) / ray.y;
    var color = wall * 1.5;
    if (t > 0.0) {
        let p = u.eye.xyz + ray * t;
        let fade = exp(-dot(p.xz, p.xz) * 0.55);
        let d = abs(p.xz) - vec2<f32>(0.28, 0.09);
        let shadow = 1.0 - 0.78 * exp(-7.0 * length(max(d, vec2<f32>(0.0))));
        color = mix(wall * 1.5, vec3<f32>(0.17, 0.175, 0.19) * shadow, fade);
    }
    return vec4<f32>(finish(color), 1.0);
}
