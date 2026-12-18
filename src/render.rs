//! Draws the scene with OpenGL inside the egui window.
use crate::kinematics::{Joints, forward};
use crate::model::{self, Vertex, View};
use eframe::glow::{self, HasContext};
use nalgebra::Matrix4;
use std::sync::Arc;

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
    /// Camera calibration for geometric projection of camera image into 3D space.
    pub camera_projection: Option<crate::camera::Fit>,
    /// Raw camera frame (BGRA) for texture upload during paint callback.
    pub camera_frame: Option<(u32, u32, Vec<u8>)>,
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
in vec3 v_pos; in vec3 v_nrm; in vec3 v_col;
out vec4 f_col;
void main(){
  if (lit < 0.5) { f_col = vec4(v_col, 1.0); return; }
  vec3 n = normalize(v_nrm);
  vec3 te = normalize(eye - v_pos);
  if (dot(n, te) < 0.0) n = -n;
  float lam = clamp(dot(n, light), 0.0, 1.0);
  float spec = pow(clamp(dot(n, normalize(light + te)), 0.0, 1.0), 26.0) * 0.22;
  float shade = 0.24 + 0.74*lam + 0.16*(0.5 + 0.5*n.z);
  // tint.a = 1: own colour, opaque. Less: tint colour at that opacity, or own colour if tint.r is below 0.
  vec3 base = tint.a < 1.0 && tint.r >= 0.0 ? tint.rgb : v_col;
  f_col = vec4(base*shade + vec3(spec), 1.0) * tint.a;
}";

/// Textured shader for camera projection
const TEXTURED_VERTEX: &str = "#version 330
uniform mat4 mvp; uniform mat4 model;
layout(location=0) in vec3 in_pos;
layout(location=1) in vec2 in_uv;
out vec2 v_uv;
void main(){
  v_uv = in_uv;
  gl_Position = mvp * model * vec4(in_pos, 1.0);
}";

const TEXTURED_FRAGMENT: &str = "#version 330
uniform sampler2D texture_unit;
in vec2 v_uv;
out vec4 f_col;
void main(){
  f_col = texture(texture_unit, v_uv);
}";

struct Mesh {
    vao: glow::VertexArray,
    vbo: glow::Buffer,
    len: i32,
}

/// Textured mesh for camera projection (position + UV coordinates)
struct TexturedMesh {
    vao: glow::VertexArray,
    len: i32,
}

pub struct Renderer {
    program: glow::Program,
    textured_program: glow::Program,
    links: Vec<Mesh>,
    floor: Mesh,
    plate: Mesh,
    axes: Mesh,
    /// Made the first time it is shown: working it out takes a moment.
    reach: Option<Mesh>,
    objects: Mesh,
    sheet: Mesh,
    sheet_version: Option<u64>,
    /// Camera projection mesh (will be created when texture is available)
    projection_mesh: Option<TexturedMesh>,
    camera_texture: Option<glow::Texture>,
    overlay_quad: Option<TexturedMesh>,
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

impl Renderer {
    pub fn new(gl: &glow::Context) -> Result<Self, String> {
        unsafe {
            let program = gl.create_program()?;
            for (kind, src) in [(glow::VERTEX_SHADER, VERTEX), (glow::FRAGMENT_SHADER, FRAGMENT)] {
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

            // Create textured program for camera projection
            let textured_program = gl.create_program()?;
            for (kind, src) in [(glow::VERTEX_SHADER, TEXTURED_VERTEX), (glow::FRAGMENT_SHADER, TEXTURED_FRAGMENT)] {
                let s = gl.create_shader(kind)?;
                gl.shader_source(s, src);
                gl.compile_shader(s);
                if !gl.get_shader_compile_status(s) {
                    return Err(gl.get_shader_info_log(s));
                }
                gl.attach_shader(textured_program, s);
            }
            gl.link_program(textured_program);
            if !gl.get_program_link_status(textured_program) {
                return Err(gl.get_program_info_log(textured_program));
            }

            Ok(Self {
                program,
                textured_program,
                links: model::robot_parts().iter().map(|p| upload(gl, p)).collect::<Result<_, _>>()?,
                floor: upload(gl, &model::floor_lines())?,
                plate: upload(gl, &model::steel_plate())?,
                axes: upload(gl, &model::axis_lines())?,
                reach: None,
                objects: upload(gl, &[])?,
                sheet: upload(gl, &[])?,
                sheet_version: None,
                projection_mesh: None,
                camera_texture: None,
                overlay_quad: None,
            })
        }
    }

    /// Create a fullscreen quad for overlay mode (draws camera image as background)
    pub fn create_overlay_quad(&mut self, gl: &glow::Context) -> Result<(), String> {
        unsafe {
            // Fullscreen quad in clip space (-1 to 1), with UV coordinates
            // Format: [x, y, z, u, v] per vertex = 5 floats = 20 bytes per vertex
            let vertices: Vec<f32> = vec![
                // Position (x, y, z) and UV (u, v)
                -1.0, -1.0, 0.0, 0.0, 1.0, // Bottom left
                1.0, -1.0, 0.0, 1.0, 1.0, // Bottom right
                1.0, 1.0, 0.0, 1.0, 0.0, // Top right
                -1.0, 1.0, 0.0, 0.0, 0.0, // Top left
            ];

            let vao = gl.create_vertex_array()?;
            gl.bind_vertex_array(Some(vao));

            let vbo = gl.create_buffer()?;
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo));

            // Convert f32 slice to u8 bytes (already in unsafe block)
            let byte_slice: &[u8] = std::slice::from_raw_parts(vertices.as_ptr().cast::<u8>(), vertices.len() * 4);
            gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, byte_slice, glow::STATIC_DRAW);

            // Position attribute (location 0): 3 floats starting at offset 0
            gl.enable_vertex_attrib_array(0);
            gl.vertex_attrib_pointer_f32(0, 3, glow::FLOAT, false, 20, 0);

            // UV attribute (location 1): 2 floats starting at offset 12
            gl.enable_vertex_attrib_array(1);
            gl.vertex_attrib_pointer_f32(1, 2, glow::FLOAT, false, 20, 12);

            gl.bind_vertex_array(None);

            // Store as TexturedMesh since we're using textured program
            self.overlay_quad = Some(TexturedMesh { vao, len: 6 });
            Ok(())
        }
    }

    /// Create a textured quad mesh for camera projection at the specified position and orientation
    pub fn create_projection_mesh(&mut self, gl: &glow::Context, fit: &crate::camera::Fit) -> Result<(), String> {
        unsafe {
            // Create vertices for a quad in 3D space with UV coordinates
            // Position the quad at the camera's location, facing its viewing direction
            let rotation = nalgebra::Rotation3::new(nalgebra::Vector3::from(fit.turn));
            let m = rotation.matrix();
            let (right, down, ahead) = (m.row(0).transpose(), m.row(1).transpose(), m.row(2).transpose());

            // Create a quad 1 unit in front of the camera
            let cam_pos = nalgebra::Vector3::from(fit.at);
            let size = 1.0;

            // Four corners of the quad in camera space, transformed to world space
            let v0 = cam_pos + ahead * size - right * (size / 2.0) - down * (size / 2.0);
            let v1 = cam_pos + ahead * size + right * (size / 2.0) - down * (size / 2.0);
            let v2 = cam_pos + ahead * size + right * (size / 2.0) + down * (size / 2.0);
            let v3 = cam_pos + ahead * size - right * (size / 2.0) + down * (size / 2.0);

            // Corners with UV coordinates: [x, y, z, u, v]
            let corners: [[f32; 5]; 4] = [
                [v0.x as f32, v0.y as f32, v0.z as f32, 0.0, 0.0], // bottom-left
                [v1.x as f32, v1.y as f32, v1.z as f32, 1.0, 0.0], // bottom-right
                [v2.x as f32, v2.y as f32, v2.z as f32, 1.0, 1.0], // top-right
                [v3.x as f32, v3.y as f32, v3.z as f32, 0.0, 1.0], // top-left
            ];

            // Two triangles, as draw_arrays takes them: the shared corners twice.
            let vertices = [0, 1, 2, 2, 3, 0].map(|i: usize| corners[i]);

            let (vao, vbo) = (gl.create_vertex_array()?, gl.create_buffer()?);
            gl.bind_vertex_array(Some(vao));
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo));

            // Upload vertex data (position + UV)
            let data: Vec<u8> = vertices.iter().flat_map(|v| v.iter().flat_map(|f| f.to_le_bytes())).collect();
            gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, &data, glow::STATIC_DRAW);

            // Position attribute (location 0): 3 floats
            gl.enable_vertex_attrib_array(0);
            gl.vertex_attrib_pointer_f32(0, 3, glow::FLOAT, false, 20, 0);

            // UV attribute (location 1): 2 floats
            gl.enable_vertex_attrib_array(1);
            gl.vertex_attrib_pointer_f32(1, 2, glow::FLOAT, false, 20, 12);

            gl.bind_vertex_array(None);

            self.projection_mesh = Some(TexturedMesh { vao, len: vertices.len() as i32 });
            Ok(())
        }
    }

    /// Upload camera image texture from raw RGBA data
    pub fn upload_camera_texture(
        &mut self,
        gl: &glow::Context,
        width: u32,
        height: u32,
        data: &[u8],
    ) -> Result<(), String> {
        unsafe {
            let texture = if let Some(tex) = self.camera_texture { tex } else { gl.create_texture()? };

            gl.bind_texture(glow::TEXTURE_2D, Some(texture));
            gl.tex_image_2d(
                glow::TEXTURE_2D,
                0,
                glow::RGBA as i32,
                width as i32,
                height as i32,
                0,
                glow::RGBA,
                glow::UNSIGNED_BYTE,
                glow::PixelUnpackData::Slice(Some(data)),
            );
            gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_MIN_FILTER, glow::LINEAR as i32);
            gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_MAG_FILTER, glow::LINEAR as i32);
            gl.bind_texture(glow::TEXTURE_2D, None);

            self.camera_texture = Some(texture);
            Ok(())
        }
    }

    /// Draw into the current viewport. egui restores its own OpenGL state afterwards.
    pub fn paint(&mut self, gl: &glow::Context, scene: &Scene) {
        unsafe {
            // Draw camera overlay background first (before closures that borrow self)
            // Only in overlay mode: see_through is true and camera_projection is None
            if scene.see_through && scene.camera_projection.is_none() && scene.camera_frame.is_some() {
                if let Some((w, h, rgba_data)) = &scene.camera_frame {
                    let _ = self.upload_camera_texture(gl, *w, *h, rgba_data);

                    // Create overlay quad if needed
                    if self.overlay_quad.is_none() {
                        let _ = self.create_overlay_quad(gl);
                    }

                    // Draw fullscreen textured quad with camera image
                    if let (Some(mesh), Some(texture)) = (&self.overlay_quad, self.camera_texture) {
                        gl.use_program(Some(self.textured_program));

                        // Disable depth test and culling for overlay background
                        gl.disable(glow::DEPTH_TEST);
                        gl.disable(glow::CULL_FACE);

                        // Set up MVP matrix (identity for fullscreen quad in clip space)
                        let identity: nalgebra::Matrix4<f64> = nalgebra::Matrix4::identity();
                        let mvp_at = gl.get_uniform_location(self.textured_program, "mvp");
                        gl.uniform_matrix_4_f32_slice(mvp_at.as_ref(), false, identity.cast::<f32>().as_slice());

                        // Bind texture and set texture unit
                        let tex_at = gl.get_uniform_location(self.textured_program, "texture_unit");
                        gl.active_texture(glow::TEXTURE0);
                        gl.bind_texture(glow::TEXTURE_2D, Some(texture));
                        gl.uniform_1_i32(tex_at.as_ref(), 0);

                        gl.bind_vertex_array(Some(mesh.vao));
                        gl.draw_arrays(glow::TRIANGLES, 0, mesh.len);
                        gl.bind_texture(glow::TEXTURE_2D, None);

                        // Re-enable depth test for twin rendering
                        gl.enable(glow::DEPTH_TEST);
                    }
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
            gl.use_program(Some(self.program));
            gl.enable(glow::DEPTH_TEST);
            gl.depth_func(glow::LESS);
            gl.depth_mask(true);
            gl.disable(glow::CULL_FACE);
            gl.disable(glow::BLEND);
            gl.clear(glow::DEPTH_BUFFER_BIT);

            let v3 = |n: &str, v: nalgebra::Vector3<f64>| {
                gl.uniform_3_f32(at(n).as_ref(), v.x as f32, v.y as f32, v.z as f32);
            };
            gl.uniform_matrix_4_f32_slice(at("mvp").as_ref(), false, scene.view.mvp().cast::<f32>().as_slice());
            v3("eye", scene.view.eye);
            v3("light", scene.view.light());
            gl.uniform_4_f32(at("tint").as_ref(), 0.0, 0.0, 0.0, 1.0);

            if !scene.see_through {
                gl.uniform_1_f32(at("lit").as_ref(), 0.0);
                set_model(&Matrix4::identity());
                draw(&self.floor, glow::LINES);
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
            if !scene.see_through {
                set_model(&Matrix4::identity());
                draw(&self.plate, glow::TRIANGLES);
            }
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.objects.vbo));
            gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, bytes(&scene.objects), glow::STREAM_DRAW);
            self.objects.len = scene.objects.len() as i32;
            let (sheet, version) = &scene.sheet;
            if self.sheet_version != Some(*version) {
                gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.sheet.vbo));
                gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, bytes(sheet), glow::STREAM_DRAW);
                (self.sheet.len, self.sheet_version) = (sheet.len() as i32, Some(*version));
            }
            let draw_robot = |q: &Joints| {
                for (link, frame) in self.links.iter().zip(&model::part_frames(&forward(q))) {
                    set_model(frame);
                    draw(link, glow::TRIANGLES);
                }
            };
            let fk = forward(&scene.joints);
            let solid = || {
                if self.objects.len > 0 {
                    set_model(&Matrix4::identity());
                    draw(&self.objects, glow::TRIANGLES);
                }
                if scene.robot {
                    draw_robot(&scene.joints);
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
            if let Some((q, c)) = &scene.ghost {
                gl.uniform_4_f32(at("tint").as_ref(), c[0], c[1], c[2], 0.45);
                // Slightly behind the real arm, so parts that have not moved keep their own colour.
                gl.enable(glow::POLYGON_OFFSET_FILL);
                gl.polygon_offset(2.0, 8.0);
                // Depth first, so only the nearest surface shows and overlapping parts do not add up.
                gl.color_mask(false, false, false, false);
                draw_robot(q);
                gl.color_mask(true, true, true, true);
                gl.depth_func(glow::LEQUAL);
                gl.enable(glow::BLEND);
                gl.blend_func(glow::ONE, glow::ONE_MINUS_SRC_ALPHA);
                draw_robot(q);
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

            // Render camera projection as textured quad at camera position if enabled
            if let Some(camera_fit) = &scene.camera_projection {
                // Upload camera frame texture if available
                if let Some((w, h, rgba_data)) = &scene.camera_frame {
                    let _ = self.upload_camera_texture(gl, *w, *h, rgba_data);
                }

                // Create projection mesh if needed
                if self.projection_mesh.is_none() {
                    let _ = self.create_projection_mesh(gl, camera_fit);
                }

                if let (Some(mesh), Some(texture)) = (&self.projection_mesh, self.camera_texture) {
                    // Switch to textured program
                    gl.use_program(Some(self.textured_program));

                    // Set up MVP matrix
                    let mvp_at = gl.get_uniform_location(self.textured_program, "mvp");
                    gl.uniform_matrix_4_f32_slice(mvp_at.as_ref(), false, scene.view.mvp().cast::<f32>().as_slice());

                    let model_at = gl.get_uniform_location(self.textured_program, "model");
                    let identity: nalgebra::Matrix4<f64> = nalgebra::Matrix4::identity();
                    gl.uniform_matrix_4_f32_slice(model_at.as_ref(), false, identity.cast::<f32>().as_slice());

                    // Bind texture
                    let tex_at = gl.get_uniform_location(self.textured_program, "texture_unit");
                    gl.active_texture(glow::TEXTURE0);
                    gl.bind_texture(glow::TEXTURE_2D, Some(texture));
                    gl.uniform_1_i32(tex_at.as_ref(), 0);

                    // Enable blending for transparency
                    gl.enable(glow::BLEND);
                    gl.blend_func(glow::SRC_ALPHA, glow::ONE_MINUS_SRC_ALPHA);

                    // Draw the textured quad
                    gl.bind_vertex_array(Some(mesh.vao));
                    gl.draw_arrays(glow::TRIANGLES, 0, mesh.len);

                    gl.disable(glow::BLEND);
                    gl.bind_texture(glow::TEXTURE_2D, None);

                    // Switch back to main program
                    gl.use_program(Some(self.program));
                }
            }

            gl.bind_vertex_array(None);
            gl.depth_func(glow::LESS);
            gl.disable(glow::DEPTH_TEST);
        }
    }
}
