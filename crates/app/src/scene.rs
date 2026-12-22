//! Desenho 3D do motor dentro do painel do egui (wgpu).

use crate::engine_model::{EngineModel, Instance, Role};
use crate::mesh::Vertex;
use bytemuck::{Pod, Zeroable};
use eframe::egui;
use eframe::egui_wgpu::{self, wgpu};
use glam::{Mat4, Vec3, Vec4};
use std::ops::Range;
use std::sync::Arc;
use wgpu::util::DeviceExt as _;

pub const DEPTH_BITS: u8 = 32;
pub const MSAA_SAMPLES: u16 = 4;

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum ViewMode {
    Closed,
    Cut,
    XRay,
}

impl ViewMode {
    pub const ALL: [(Self, &'static str); 3] =
        [(Self::Closed, "Fechado"), (Self::Cut, "Cortado"), (Self::XRay, "Raio-X")];

    pub fn next(self) -> Self {
        match self {
            Self::Closed => Self::Cut,
            Self::Cut => Self::XRay,
            Self::XRay => Self::Closed,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum CutAxis {
    /// Ao longo do motor: os seis cilindros de uma vez.
    Along,
    /// Atravessado: válvulas, dutos e comandos de um cilindro.
    Across,
}

#[derive(Clone, Copy)]
pub struct Camera {
    pub yaw: f32,
    pub pitch: f32,
    pub distance: f32,
    pub target: Vec3,
}

impl Default for Camera {
    fn default() -> Self {
        Self { yaw: 0.72, pitch: 0.30, distance: 1.55, target: Vec3::new(0.0, 0.10, 0.0) }
    }
}

impl Camera {
    pub fn orbit(&mut self, dx: f32, dy: f32) {
        self.yaw -= dx;
        self.pitch = (self.pitch + dy).clamp(-1.35, 1.45);
    }

    pub fn zoom(&mut self, factor: f32) {
        self.distance = (self.distance * factor).clamp(0.30, 4.0);
    }

    pub fn pan(&mut self, dx: f32, dy: f32) {
        let forward = -self.offset().normalize();
        let right = forward.cross(Vec3::Y).normalize();
        let up = right.cross(forward);
        self.target += (up * dy - right * dx) * self.distance;
        self.target = self.target.clamp(Vec3::splat(-0.5), Vec3::splat(0.5));
    }

    fn offset(&self) -> Vec3 {
        Vec3::new(
            self.pitch.cos() * self.yaw.sin(),
            self.pitch.sin(),
            self.pitch.cos() * self.yaw.cos(),
        ) * self.distance
    }

    fn eye(&self) -> Vec3 {
        self.target + self.offset()
    }

    fn view_projection(&self, aspect: f32) -> Mat4 {
        // Em janela estreita, abre o campo para o motor continuar inteiro.
        let fov = 2.0 * ((0.31_f32).tan() * (1.35 / aspect).max(1.0)).atan();
        Mat4::perspective_rh(fov, aspect, 0.03, 12.0) * Mat4::look_at_rh(self.eye(), self.target, Vec3::Y)
    }
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct Uniforms {
    view_projection: Mat4,
    inverse: Mat4,
    eye: Vec4,
    /// Normal do plano de corte; descarta onde `dot(normal, p) > w`.
    cut: Vec4,
    /// x = corte ligado, y = raio-X.
    mode: Vec4,
}

struct Draw {
    range: Range<u32>,
    role: Role,
}

struct Renderer {
    background: wgpu::RenderPipeline,
    solid: wgpu::RenderPipeline,
    glass: wgpu::RenderPipeline,
    bind_group: wgpu::BindGroup,
    uniforms: wgpu::Buffer,
    vertices: wgpu::Buffer,
    indices: wgpu::Buffer,
    instances: wgpu::Buffer,
    draws: Vec<Draw>,
}

/// Cria os recursos de GPU. Sem isso a vista 3D não desenha nada.
pub fn install(state: &egui_wgpu::RenderState, model: &EngineModel) {
    let renderer = Renderer::new(&state.device, state.target_format, model);
    state.renderer.write().callback_resources.insert(renderer);
}

impl Renderer {
    fn new(device: &wgpu::Device, format: wgpu::TextureFormat, model: &EngineModel) -> Self {
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("motor"),
            source: wgpu::ShaderSource::Wgsl(include_str!("scene.wgsl").into()),
        });
        let uniforms = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("motor: câmera"),
            size: size_of::<Uniforms>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("motor"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });
        let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("motor"),
            layout: &layout,
            entries: &[wgpu::BindGroupEntry { binding: 0, resource: uniforms.as_entire_binding() }],
        });
        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("motor"),
            bind_group_layouts: &[&layout],
            push_constant_ranges: &[],
        });
        let vertex_layout = [
            wgpu::VertexBufferLayout {
                array_stride: size_of::<Vertex>() as u64,
                step_mode: wgpu::VertexStepMode::Vertex,
                attributes: &wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32],
            },
            wgpu::VertexBufferLayout {
                array_stride: size_of::<Instance>() as u64,
                step_mode: wgpu::VertexStepMode::Instance,
                attributes: &wgpu::vertex_attr_array![
                    3 => Float32x4, 4 => Float32x4, 5 => Float32x4, 6 => Float32x4,
                    7 => Float32x4, 8 => Float32x4, 9 => Float32x4
                ],
            },
        ];
        let pipeline = |vertex: &str, fragment: &str, buffers: &[wgpu::VertexBufferLayout<'_>], write_depth: bool| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(fragment),
                layout: Some(&pipeline_layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: vertex,
                    compilation_options: Default::default(),
                    buffers,
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: fragment,
                    compilation_options: Default::default(),
                    targets: &[Some(wgpu::ColorTargetState {
                        format,
                        blend: Some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING),
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                }),
                // Sem descarte de faces: a face de trás É o metal serrado.
                primitive: wgpu::PrimitiveState::default(),
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: wgpu::TextureFormat::Depth32Float,
                    depth_write_enabled: write_depth,
                    depth_compare: wgpu::CompareFunction::LessEqual,
                    stencil: Default::default(),
                    bias: Default::default(),
                }),
                multisample: wgpu::MultisampleState { count: u32::from(MSAA_SAMPLES), ..Default::default() },
                multiview: None,
                cache: None,
            })
        };
        let buffer = |label, contents: &[u8], usage| {
            device.create_buffer_init(&wgpu::util::BufferInitDescriptor { label: Some(label), contents, usage })
        };
        Self {
            background: pipeline("vs_background", "fs_background", &[], false),
            solid: pipeline("vs_part", "fs_solid", &vertex_layout, true),
            glass: pipeline("vs_part", "fs_glass", &vertex_layout, false),
            bind_group,
            uniforms,
            vertices: buffer("motor: vértices", bytemuck::cast_slice(&model.mesh.vertices), wgpu::BufferUsages::VERTEX),
            indices: buffer("motor: índices", bytemuck::cast_slice(&model.mesh.indices), wgpu::BufferUsages::INDEX),
            instances: device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("motor: poses"),
                size: (model.parts.len() * size_of::<Instance>()) as u64,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            }),
            draws: model.parts.iter().map(|p| Draw { range: p.range.clone(), role: p.role }).collect(),
        }
    }
}

pub struct SceneFrame {
    pub camera: Camera,
    pub mode: ViewMode,
    pub cut_axis: CutAxis,
    pub cut_position: f32,
    pub instances: Vec<Instance>,
}

/// Agenda o desenho do motor em `rect`.
pub fn paint(ui: &egui::Ui, rect: egui::Rect, frame: SceneFrame) {
    let aspect = rect.width() / rect.height().max(1.0);
    let view_projection = frame.camera.view_projection(aspect);
    let normal = match frame.cut_axis {
        CutAxis::Along => Vec3::Z,
        CutAxis::Across => Vec3::X,
    };
    let flag = |on: bool| if on { 1.0 } else { 0.0 };
    let uniforms = Uniforms {
        view_projection,
        inverse: view_projection.inverse(),
        eye: frame.camera.eye().extend(1.0),
        cut: normal.extend(frame.cut_position),
        mode: Vec4::new(flag(frame.mode == ViewMode::Cut), flag(frame.mode == ViewMode::XRay), 0.0, 0.0),
    };
    ui.painter().add(egui_wgpu::Callback::new_paint_callback(
        rect,
        SceneCallback { uniforms, xray: frame.mode == ViewMode::XRay, instances: Arc::new(frame.instances) },
    ));
}

struct SceneCallback {
    uniforms: Uniforms,
    xray: bool,
    instances: Arc<Vec<Instance>>,
}

impl egui_wgpu::CallbackTrait for SceneCallback {
    fn prepare(
        &self,
        _device: &wgpu::Device,
        queue: &wgpu::Queue,
        _screen: &egui_wgpu::ScreenDescriptor,
        _encoder: &mut wgpu::CommandEncoder,
        resources: &mut egui_wgpu::CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        if let Some(r) = resources.get::<Renderer>() {
            queue.write_buffer(&r.uniforms, 0, bytemuck::bytes_of(&self.uniforms));
            queue.write_buffer(&r.instances, 0, bytemuck::cast_slice(&self.instances));
        }
        Vec::new()
    }

    fn paint(
        &self,
        _info: egui::PaintCallbackInfo,
        pass: &mut wgpu::RenderPass<'static>,
        resources: &egui_wgpu::CallbackResources,
    ) {
        let Some(r) = resources.get::<Renderer>() else { return };
        pass.set_bind_group(0, &r.bind_group, &[]);
        pass.set_pipeline(&r.background);
        pass.draw(0..3, 0..1);
        pass.set_vertex_buffer(0, r.vertices.slice(..));
        pass.set_vertex_buffer(1, r.instances.slice(..));
        pass.set_index_buffer(r.indices.slice(..), wgpu::IndexFormat::Uint32);
        // Opacos primeiro; carcaça de vidro (raio-X) e gás por último.
        for (pipeline, transparent) in [(&r.solid, false), (&r.glass, true)] {
            pass.set_pipeline(pipeline);
            for (i, draw) in r.draws.iter().enumerate() {
                let is_glass = draw.role == Role::Gas || (self.xray && draw.role == Role::Casing);
                if is_glass == transparent {
                    pass.draw_indexed(draw.range.clone(), 0, i as u32..i as u32 + 1);
                }
            }
        }
    }
}
