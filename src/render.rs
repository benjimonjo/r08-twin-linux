//! Draws the scene with OpenGL inside the egui window.
use crate::camera::{Projector, plate::OVERLAYS};
use crate::kinematics::{Joints, forward};
use crate::model::{self, Vertex, View};
use eframe::glow::{self, HasContext};
use nalgebra::Matrix4;
use std::sync::{Arc, Once};

static DEPTH_FAILED: Once = Once::new();

pub struct Scene {
    pub view: View,
    pub joints: Joints,
    /// Target pose, drawn translucent: joints and colour.
    pub ghost: Option<(Joints, [f32; 3])>,
    pub objects: Vec<Vertex>,
    /// The sheet over the turntable, in its frame, and a number that changes with it.
    pub sheet: (Arc<Vec<Vertex>>, u64),
    pub axes: bool,
    /// Where the robot can reach, as a wireframe.
    pub reach: bool,
    /// Over a camera's picture: no floor or steel plate, and the robot, objects and tarp see-through in one colour.
    pub see_through: bool,
    /// How opaque the twin is over a camera's picture, 0 to 0.95 (1 would draw it in its own colours).
    pub twin_alpha: f32,
    /// Draw the robot and its tarp; off, only the objects (and the target, axes) are drawn.
    pub robot: bool,
    /// The camera whose picture is laid on the models and the ground, and the aspect of the scene it shows.
    pub picture: Option<(crate::camera::Fit, f64)>,
}

/// How opaque the twin is over a camera's picture unless set, and its one colour there, so that it stands out from the
/// yellow robot.
pub const SEE_THROUGH: f32 = 0.45;
const TWIN: [f32; 3] = [0.25, 0.85, 1.0];

const VERTEX: &str = "#version 330
uniform mat4 mvp; uniform mat4 model;
layout(location=0) in vec3 in_pos; layout(location=1) in vec3 in_nrm; layout(location=2) in vec3 in_col;
out vec3 v_pos; out vec3 v_nrm; out vec3 v_col;
void main(){
  vec4 p = model*vec4(in_pos,1.0);
  v_pos=p.xyz; v_nrm=mat3(model)*in_nrm; v_col=in_col; gl_Position=mvp*p;
}";
const FRAGMENT: &str = "#version 330
uniform vec3 eye; uniform vec3 light; uniform vec4 tint; uniform float lit;
// A camera's picture laid on what it sees: 1 on the models, 2 on the ground, where nothing else is drawn.
uniform int project;
uniform sampler2D picture; uniform sampler2D seen_depth;
uniform mat3 cam_turn; uniform vec3 cam_at; uniform vec2 cam_scale; uniform float cam_bend;
uniform mat4 cam_depth; uniform vec2 cam_range; uniform vec4 panels[PANELS];
in vec3 v_pos; in vec3 v_nrm; in vec3 v_col;
out vec4 f_col;

// Whether something is nearer the camera than depth z, at this spot of its depth picture.
float hidden(vec2 at, float z){
  float d = texture(seen_depth, at).r * 2.0 - 1.0;
  float first = 2.0*cam_range.x*cam_range.y / (cam_range.y + cam_range.x - d*(cam_range.y - cam_range.x));
  return z > first + 0.04 ? 1.0 : 0.0;
}

// The picture's colour here, and how far it counts: not where the camera cannot see, or only along the surface.
vec4 projected(vec3 n){
  vec3 c = cam_turn * (v_pos - cam_at);
  if (c.z < cam_range.x) return vec4(0.0);
  vec2 a = c.xy / c.z;
  float bend = cam_bend * dot(a, a);
  // Further out a bent lens folds back on itself.
  if (3.0*bend < -0.9) return vec4(0.0);
  vec2 uv = 0.5 + cam_scale * a * (1.0 + bend);
  if (any(lessThan(uv, vec2(0.0))) || any(greaterThan(uv, vec2(1.0)))) return vec4(0.0);
  for (int i = 0; i < PANELS; i++)
    if (all(greaterThanEqual(uv, panels[i].xy)) && all(lessThan(uv, panels[i].zw))) return vec4(0.0);
  vec4 q = cam_depth * vec4(v_pos, 1.0);
  vec2 at = q.xy / q.w * 0.5 + 0.5;
  float hide = hidden(at, c.z);
  if (project == 2) {
    // The twin is a few pixels off the real arm: that much round it is left out too, or its edge lies on the ground.
    vec2 off = vec2(0.006, 0.008);
    for (int i = 0; i < 8; i++) {
      float t = float(i) * 0.7853982;
      hide = max(hide, hidden(at + off * vec2(cos(t), sin(t)), c.z));
    }
  }
  float along = abs(dot(n, normalize(cam_at - v_pos)));
  return vec4(texture(picture, uv).rgb, (1.0 - hide) * smoothstep(0.02, 0.10, along));
}

void main(){
  if (lit < 0.5) { f_col = vec4(v_col, 1.0); return; }
  vec3 n = normalize(v_nrm);
  if (project == 2) {
    vec4 p = projected(n);
    // Fading out towards the end of the ground.
    float a = p.a * (1.0 - smoothstep(5.0, 6.0, length(v_pos.xy)));
    f_col = vec4(p.rgb, 1.0) * a;
    return;
  }
  vec3 te = normalize(eye - v_pos);
  vec3 facing = dot(n, te) < 0.0 ? -n : n;
  float lam = clamp(dot(facing, light), 0.0, 1.0);
  float spec = pow(clamp(dot(facing, normalize(light + te)), 0.0, 1.0), 26.0) * 0.22;
  float shade = 0.24 + 0.74*lam + 0.16*(0.5 + 0.5*facing.z);
  // tint.a = 1: own colour, opaque. Less: tint colour at that opacity, or own colour if tint.r is below 0.
  vec3 base = tint.a < 1.0 && tint.r >= 0.0 ? tint.rgb : v_col;
  vec3 own = base*shade + vec3(spec);
  if (project == 1) {
    vec4 p = projected(n);
    own = mix(own, p.rgb, p.a);
  }
  f_col = vec4(own, 1.0) * tint.a;
}";

/// How many pixels the depth of what a camera sees first is across and down.
const DEPTH_SIZE: i32 = 2048;

struct Mesh {
    vao: glow::VertexArray,
    vbo: glow::Buffer,
    len: i32,
}

pub struct Renderer {
    program: glow::Program,
    links: Vec<Mesh>,
    floor: Mesh,
    plate: Mesh,
    axes: Mesh,
    /// Made the first time it is shown: working it out takes a moment.
    reach: Option<Mesh>,
    objects: Mesh,
    sheet: Mesh,
    sheet_version: Option<u64>,
    /// What a camera's picture is laid on besides the models.
    ground: Mesh,
    /// How far what the camera sees first is from it, made the first time a picture is laid on the models.
    depth: Option<(glow::Framebuffer, glow::Texture)>,
}

fn bytes(v: &[Vertex]) -> &[u8] {
    // SAFETY: Vertex is repr(C) and made of f32 only, so it has no padding and any bytes are readable.
    unsafe { std::slice::from_raw_parts(v.as_ptr().cast(), std::mem::size_of_val(v)) }
}

unsafe fn upload(gl: &glow::Context, v: &[Vertex]) -> Result<Mesh, String> {
    unsafe {
        let (vao, vbo) = (gl.create_vertex_array()?, gl.create_buffer()?);
        gl.bind_vertex_array(Some(vao));
        gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo));
        gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, bytes(v), glow::STATIC_DRAW);
        for i in 0..3 {
            gl.enable_vertex_attrib_array(i);
            gl.vertex_attrib_pointer_f32(i, 3, glow::FLOAT, false, size_of::<Vertex>() as i32, i as i32 * 12);
        }
        gl.bind_vertex_array(None);
        Ok(Mesh { vao, vbo, len: v.len() as i32 })
    }
}

/// A framebuffer that keeps only depth, and its texture.
unsafe fn depth_target(gl: &glow::Context) -> Result<(glow::Framebuffer, glow::Texture), String> {
    unsafe {
        let (buffer, texture) = (gl.create_framebuffer()?, gl.create_texture()?);
        gl.bind_texture(glow::TEXTURE_2D, Some(texture));
        gl.tex_image_2d(
            glow::TEXTURE_2D,
            0,
            glow::DEPTH_COMPONENT24 as i32,
            DEPTH_SIZE,
            DEPTH_SIZE,
            0,
            glow::DEPTH_COMPONENT,
            glow::UNSIGNED_INT,
            glow::PixelUnpackData::Slice(None),
        );
        for (what, value) in [
            (glow::TEXTURE_MIN_FILTER, glow::NEAREST),
            (glow::TEXTURE_MAG_FILTER, glow::NEAREST),
            (glow::TEXTURE_WRAP_S, glow::CLAMP_TO_EDGE),
            (glow::TEXTURE_WRAP_T, glow::CLAMP_TO_EDGE),
        ] {
            gl.tex_parameter_i32(glow::TEXTURE_2D, what, value as i32);
        }
        gl.bind_texture(glow::TEXTURE_2D, None);
        let before = gl.get_parameter_framebuffer(glow::DRAW_FRAMEBUFFER_BINDING);
        gl.bind_framebuffer(glow::FRAMEBUFFER, Some(buffer));
        gl.framebuffer_texture_2d(glow::FRAMEBUFFER, glow::DEPTH_ATTACHMENT, glow::TEXTURE_2D, Some(texture), 0);
        gl.draw_buffer(glow::NONE);
        gl.read_buffer(glow::NONE);
        let state = gl.check_framebuffer_status(glow::FRAMEBUFFER);
        gl.bind_framebuffer(glow::FRAMEBUFFER, before);
        if state == glow::FRAMEBUFFER_COMPLETE {
            return Ok((buffer, texture));
        }
        gl.delete_framebuffer(buffer);
        gl.delete_texture(texture);
        Err(format!("no depth picture: {state:#x}"))
    }
}

impl Renderer {
    pub fn new(gl: &glow::Context) -> Result<Self, String> {
        unsafe {
            let program = gl.create_program()?;
            let fragment = FRAGMENT.replace("PANELS", &OVERLAYS.len().to_string());
            for (kind, src) in [(glow::VERTEX_SHADER, VERTEX), (glow::FRAGMENT_SHADER, fragment.as_str())] {
                let s = gl.create_shader(kind)?;
                gl.shader_source(s, src);
                gl.compile_shader(s);
                if !gl.get_shader_compile_status(s) {
                    return Err(gl.get_shader_info_log(s));
                }
                gl.attach_shader(program, s);
            }
            gl.link_program(program);
            if !gl.get_program_link_status(program) {
                return Err(gl.get_program_info_log(program));
            }

            Ok(Self {
                program,
                links: model::robot_parts().iter().map(|p| upload(gl, p)).collect::<Result<_, _>>()?,
                floor: upload(gl, &model::floor_lines())?,
                plate: upload(gl, &model::steel_plate())?,
                axes: upload(gl, &model::axis_lines())?,
                reach: None,
                objects: upload(gl, &[])?,
                sheet: upload(gl, &[])?,
                sheet_version: None,
                ground: upload(gl, &model::ground())?,
                depth: None,
            })
        }
    }

    /// Work out what camera `lens` sees first, with the robot at `frames`, and set the program up to lay its picture on
    /// the models. Leaves the program in use.
    unsafe fn look_from_camera(
        &mut self,
        gl: &glow::Context,
        lens: &Projector,
        frames: &[Matrix4<f64>],
        first: &Matrix4<f64>,
        picture: glow::Texture,
    ) -> Result<(), String> {
        unsafe {
            if self.depth.is_none() {
                self.depth = Some(depth_target(gl)?);
            }
            let Some((buffer, depth)) = self.depth else { return Ok(()) };
            let at = |n: &str| gl.get_uniform_location(self.program, n);
            let matrix = |n: &str, m: &Matrix4<f64>| {
                gl.uniform_matrix_4_f32_slice(at(n).as_ref(), false, m.cast::<f32>().as_slice());
            };
            // egui draws into a part of its own framebuffer.
            let before = gl.get_parameter_framebuffer(glow::DRAW_FRAMEBUFFER_BINDING);
            let mut port = [0; 4];
            gl.get_parameter_i32_slice(glow::VIEWPORT, &mut port);
            let clipped = gl.is_enabled(glow::SCISSOR_TEST);

            gl.use_program(Some(self.program));
            gl.bind_framebuffer(glow::FRAMEBUFFER, Some(buffer));
            gl.viewport(0, 0, DEPTH_SIZE, DEPTH_SIZE);
            gl.disable(glow::SCISSOR_TEST);
            gl.disable(glow::CULL_FACE);
            gl.disable(glow::BLEND);
            gl.enable(glow::DEPTH_TEST);
            gl.depth_func(glow::LESS);
            gl.depth_mask(true);
            gl.clear(glow::DEPTH_BUFFER_BIT);
            gl.uniform_1_f32(at("lit").as_ref(), 0.0);
            gl.uniform_1_i32(at("project").as_ref(), 0);
            matrix("mvp", &lens.depth);
            let draw = |m: &Mesh, place: &Matrix4<f64>| {
                matrix("model", place);
                gl.bind_vertex_array(Some(m.vao));
                gl.draw_arrays(glow::TRIANGLES, 0, m.len);
            };
            self.links.iter().zip(frames).for_each(|(link, frame)| draw(link, frame));
            draw(&self.sheet, first);
            draw(&self.objects, &Matrix4::identity());

            gl.bind_framebuffer(glow::FRAMEBUFFER, before);
            gl.viewport(port[0], port[1], port[2], port[3]);
            if clipped {
                gl.enable(glow::SCISSOR_TEST);
            }

            matrix("cam_depth", &lens.depth);
            gl.uniform_matrix_3_f32_slice(at("cam_turn").as_ref(), false, lens.turn.cast::<f32>().as_slice());
            let [x, y, z] = [lens.at.x, lens.at.y, lens.at.z].map(|v| v as f32);
            gl.uniform_3_f32(at("cam_at").as_ref(), x, y, z);
            gl.uniform_2_f32(at("cam_scale").as_ref(), lens.scale[0] as f32, lens.scale[1] as f32);
            gl.uniform_1_f32(at("cam_bend").as_ref(), lens.bend as f32);
            gl.uniform_2_f32(at("cam_range").as_ref(), lens.range[0] as f32, lens.range[1] as f32);
            let panels = OVERLAYS.map(|p| p.map(|v| v as f32));
            gl.uniform_4_f32_slice(at("panels").as_ref(), panels.as_flattened());
            for (unit, name, texture) in [(0, "picture", picture), (1, "seen_depth", depth)] {
                gl.uniform_1_i32(at(name).as_ref(), unit);
                gl.active_texture(glow::TEXTURE0 + unit as u32);
                gl.bind_texture(glow::TEXTURE_2D, Some(texture));
            }
            gl.active_texture(glow::TEXTURE0);
            Ok(())
        }
    }

    /// Draw into the current viewport. egui restores its own OpenGL state afterwards. `texture` is the picture for
    /// [`Scene::picture`].
    pub fn paint(&mut self, gl: &glow::Context, scene: &Scene, texture: Option<glow::Texture>) {
        unsafe {
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.objects.vbo));
            gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, bytes(&scene.objects), glow::STREAM_DRAW);
            self.objects.len = scene.objects.len() as i32;
            let (sheet, version) = &scene.sheet;
            if self.sheet_version != Some(*version) {
                gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.sheet.vbo));
                gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, bytes(sheet), glow::STREAM_DRAW);
                (self.sheet.len, self.sheet_version) = (sheet.len() as i32, Some(*version));
            }
            let fk = forward(&scene.joints);
            let frames = model::part_frames(&fk);
            let mut projecting = false;
            if let (Some((fit, aspect)), Some(picture)) = (&scene.picture, texture) {
                let lens = fit.projector(*aspect);
                match self.look_from_camera(gl, &lens, &frames, &fk.frames[1], picture) {
                    Ok(()) => projecting = true,
                    // Said once, not at every picture: without it the scene is drawn as it is without a camera.
                    Err(e) => DEPTH_FAILED.call_once(|| eprintln!("The picture cannot be laid on the models: {e}")),
                }
            }
            let at = |n: &str| gl.get_uniform_location(self.program, n);
            let model_at = at("model");
            let set_model = |m: &Matrix4<f64>| {
                gl.uniform_matrix_4_f32_slice(model_at.as_ref(), false, m.cast::<f32>().as_slice());
            };
            let draw = |m: &Mesh, mode: u32| {
                gl.bind_vertex_array(Some(m.vao));
                gl.draw_arrays(mode, 0, m.len);
            };
            let project = |on: i32| gl.uniform_1_i32(at("project").as_ref(), if projecting { on } else { 0 });
            gl.use_program(Some(self.program));
            gl.enable(glow::DEPTH_TEST);
            gl.depth_func(glow::LESS);
            gl.depth_mask(true);
            gl.disable(glow::CULL_FACE);
            gl.disable(glow::BLEND);
            gl.clear(glow::DEPTH_BUFFER_BIT);
            project(0);

            let v3 = |n: &str, v: nalgebra::Vector3<f64>| {
                gl.uniform_3_f32(at(n).as_ref(), v.x as f32, v.y as f32, v.z as f32);
            };
            gl.uniform_matrix_4_f32_slice(at("mvp").as_ref(), false, scene.view.mvp().cast::<f32>().as_slice());
            v3("eye", scene.view.eye);
            v3("light", scene.view.light());
            gl.uniform_4_f32(at("tint").as_ref(), 0.0, 0.0, 0.0, 1.0);

            if !scene.see_through {
                gl.uniform_1_f32(at("lit").as_ref(), 0.0);
                // Under the ground when a picture is laid on that: the grid shows where the camera does not see.
                let down = if projecting { model::GROUND - 0.005 } else { 0.0 };
                set_model(&Matrix4::new_translation(&nalgebra::Vector3::new(0.0, 0.0, down)));
                draw(&self.floor, glow::LINES);
                set_model(&Matrix4::identity());
                if scene.reach {
                    if self.reach.is_none() {
                        self.reach = upload(gl, &crate::reach::lines()).ok();
                    }
                    if let Some(reach) = &self.reach {
                        draw(reach, glow::LINES);
                    }
                }
            }

            gl.uniform_1_f32(at("lit").as_ref(), 1.0);
            if projecting {
                project(2);
                gl.enable(glow::BLEND);
                gl.blend_func(glow::ONE, glow::ONE_MINUS_SRC_ALPHA);
                gl.depth_mask(false);
                set_model(&Matrix4::identity());
                draw(&self.ground, glow::TRIANGLES);
                gl.depth_mask(true);
                gl.disable(glow::BLEND);
                project(1);
            }
            if !scene.see_through {
                set_model(&Matrix4::identity());
                draw(&self.plate, glow::TRIANGLES);
            }
            let draw_robot = |frames: &[Matrix4<f64>]| {
                for (link, frame) in self.links.iter().zip(frames) {
                    set_model(frame);
                    draw(link, glow::TRIANGLES);
                }
            };
            let solid = || {
                if self.objects.len > 0 {
                    set_model(&Matrix4::identity());
                    draw(&self.objects, glow::TRIANGLES);
                }
                if scene.robot {
                    draw_robot(&frames);
                    set_model(&fk.frames[1]);
                    draw(&self.sheet, glow::TRIANGLES);
                }
            };
            if scene.see_through {
                // Depth first, so only the nearest surface shows over the picture, then see-through in one colour.
                gl.color_mask(false, false, false, false);
                solid();
                gl.color_mask(true, true, true, true);
                gl.depth_func(glow::LEQUAL);
                gl.enable(glow::BLEND);
                gl.blend_func(glow::ONE, glow::ONE_MINUS_SRC_ALPHA);
                gl.uniform_4_f32(at("tint").as_ref(), TWIN[0], TWIN[1], TWIN[2], scene.twin_alpha.clamp(0.0, 0.95));
                solid();
                gl.disable(glow::BLEND);
                gl.depth_func(glow::LESS);
                gl.uniform_4_f32(at("tint").as_ref(), 0.0, 0.0, 0.0, 1.0);
            } else {
                solid();
            }
            project(0);
            if let Some((q, c)) = &scene.ghost {
                let frames = model::part_frames(&forward(q));
                gl.uniform_4_f32(at("tint").as_ref(), c[0], c[1], c[2], 0.45);
                // Slightly behind the real arm, so parts that have not moved keep their own colour.
                gl.enable(glow::POLYGON_OFFSET_FILL);
                gl.polygon_offset(2.0, 8.0);
                // Depth first, so only the nearest surface shows and overlapping parts do not add up.
                gl.color_mask(false, false, false, false);
                draw_robot(&frames);
                gl.color_mask(true, true, true, true);
                gl.depth_func(glow::LEQUAL);
                gl.enable(glow::BLEND);
                gl.blend_func(glow::ONE, glow::ONE_MINUS_SRC_ALPHA);
                draw_robot(&frames);
                gl.disable(glow::POLYGON_OFFSET_FILL);
            }
            if scene.axes {
                // At the spike's tip, last and in front of everything, so neither the tool nor the target hides them.
                gl.disable(glow::BLEND);
                gl.disable(glow::DEPTH_TEST);
                gl.uniform_4_f32(at("tint").as_ref(), 0.0, 0.0, 0.0, 1.0);
                gl.uniform_1_f32(at("lit").as_ref(), 0.0);
                set_model(&Matrix4::new_translation(&fk.tip));
                draw(&self.axes, glow::LINES);
            }

            if projecting {
                gl.active_texture(glow::TEXTURE1);
                gl.bind_texture(glow::TEXTURE_2D, None);
                gl.active_texture(glow::TEXTURE0);
                gl.bind_texture(glow::TEXTURE_2D, None);
            }
            gl.bind_vertex_array(None);
            gl.depth_func(glow::LESS);
            gl.disable(glow::DEPTH_TEST);
        }
    }
}
