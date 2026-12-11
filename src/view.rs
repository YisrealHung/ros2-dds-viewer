//! 2D top-down map view: layers, TF-correct drawing, pan/zoom/rotate and the
//! pose-picking tools.

use std::collections::HashMap;
use std::sync::Arc;

use egui::{
    Align2, Color32, ColorImage, FontId, Mesh, Pos2, Rect, Sense, Shape, Stroke, TextureHandle,
    TextureOptions, Ui, Vec2, epaint::Vertex,
};

use crate::colors::MapLayer;
use crate::dds::{GridMap, MapPatch, Pose2};
use crate::tf::{Iso3, TfTree};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tool {
    None,
    InitialPose,
    Goal,
    AddWaypoint,
}

impl Tool {
    pub fn label(self) -> &'static str {
        match self {
            Tool::None => crate::tr!("無（左鍵拖曳可平移）", "none (left-drag pans)"),
            Tool::InitialPose => "2D Pose Estimate",
            Tool::Goal => "Nav2 Goal",
            Tool::AddWaypoint => crate::tr!("新增巡航點", "add waypoint"),
        }
    }
}

pub struct MapTexture {
    pub frame_id: String,
    pub resolution: f32,
    pub width: u32,
    pub height: u32,
    pub origin: Iso3,
    texture: TextureHandle,
    /// Texture is downsampled by this factor (maps larger than the GPU limit).
    downsample: u32,
}

impl MapTexture {
    fn new(ctx: &egui::Context, name: &str, g: &GridMap) -> Self {
        let max_side = ctx.input(|i| i.max_texture_side) as u32;
        let factor = g.width.max(g.height).div_ceil(max_side).max(1);
        let image = if factor == 1 {
            ColorImage::from_rgba_unmultiplied([g.width as usize, g.height as usize], &g.rgba)
        } else {
            let (w, h) = (g.width.div_ceil(factor), g.height.div_ceil(factor));
            let mut px = Vec::with_capacity((w * h * 4) as usize);
            for y in 0..h {
                for x in 0..w {
                    let i = (((y * factor).min(g.height - 1) * g.width
                        + (x * factor).min(g.width - 1))
                        * 4) as usize;
                    px.extend_from_slice(&g.rgba[i..i + 4]);
                }
            }
            ColorImage::from_rgba_unmultiplied([w as usize, h as usize], &px)
        };
        MapTexture {
            frame_id: g.frame_id.clone(),
            resolution: g.resolution,
            width: g.width,
            height: g.height,
            origin: g.origin,
            texture: ctx.load_texture(name, image, TextureOptions::NEAREST),
            downsample: factor,
        }
    }

    fn apply_patch(&mut self, p: &MapPatch) -> bool {
        if self.downsample != 1 || p.x + p.width > self.width || p.y + p.height > self.height {
            return false;
        }
        let img =
            ColorImage::from_rgba_unmultiplied([p.width as usize, p.height as usize], &p.rgba);
        self.texture
            .set_partial([p.x as usize, p.y as usize], img, TextureOptions::NEAREST);
        true
    }

    pub fn size_m(&self) -> (f64, f64) {
        (
            self.width as f64 * self.resolution as f64,
            self.height as f64 * self.resolution as f64,
        )
    }
}

#[derive(Default)]
pub struct Layers {
    pub static_map: Option<MapTexture>,
    pub global_costmap: Option<MapTexture>,
    pub local_costmap: Option<MapTexture>,
    pub scan: Option<(String, Vec<[f32; 2]>)>,
    pub footprint: Option<(String, Vec<[f32; 2]>)>,
    pub paths: HashMap<&'static str, (String, Vec<[f32; 2]>)>,
}

impl Layers {
    pub fn set_map(&mut self, ctx: &egui::Context, g: &Arc<GridMap>) {
        let (slot, name) = match g.layer {
            MapLayer::Static => (&mut self.static_map, "static_map"),
            MapLayer::GlobalCostmap => (&mut self.global_costmap, "global_costmap"),
            MapLayer::LocalCostmap => (&mut self.local_costmap, "local_costmap"),
        };
        *slot = Some(MapTexture::new(ctx, name, g));
    }

    pub fn patch_static(&mut self, p: &MapPatch) -> bool {
        self.static_map.as_mut().is_some_and(|m| m.apply_patch(p))
    }

    /// Global plan if available, otherwise whichever other path arrived.
    fn best_path(&self) -> Option<&(String, Vec<[f32; 2]>)> {
        ["/plan", "/received_global_plan", "/path"]
            .iter()
            .find_map(|t| self.paths.get(t))
    }
}

pub struct Visibility {
    pub grid: bool,
    pub static_map: bool,
    pub global_costmap: bool,
    pub local_costmap: bool,
    pub footprint: bool,
    pub path: bool,
    pub scan: bool,
}

impl Default for Visibility {
    fn default() -> Self {
        Visibility {
            grid: true,
            static_map: true,
            global_costmap: false,
            local_costmap: true,
            footprint: true,
            path: true,
            scan: true,
        }
    }
}

/// Result of a completed pose pick, in the fixed frame.
pub struct Picked {
    pub tool: Tool,
    pub pose: Pose2,
}

pub struct MapView {
    pub fixed_frame: String,
    center: [f64; 2],
    /// Pixels per meter.
    scale: f64,
    /// View rotation (radians, counter-clockwise).
    rot: f64,
    pick_start: Option<[f64; 2]>,
    pick_yaw: f64,
    needs_fit: bool,
    rect: Rect,
}

impl Default for MapView {
    fn default() -> Self {
        MapView {
            fixed_frame: "map".into(),
            center: [0.0, 0.0],
            scale: 40.0,
            rot: 0.0,
            pick_start: None,
            pick_yaw: 0.0,
            needs_fit: true,
            rect: Rect::NOTHING,
        }
    }
}

struct Proj {
    center: [f64; 2],
    scale: f64,
    cos: f64,
    sin: f64,
    origin: Pos2,
}

impl Proj {
    fn to_screen(&self, x: f64, y: f64) -> Pos2 {
        let (dx, dy) = (x - self.center[0], y - self.center[1]);
        let rx = dx * self.cos - dy * self.sin;
        let ry = dx * self.sin + dy * self.cos;
        Pos2::new(
            self.origin.x + (rx * self.scale) as f32,
            self.origin.y - (ry * self.scale) as f32,
        )
    }
    fn to_world(&self, p: Pos2) -> [f64; 2] {
        let rx = (p.x - self.origin.x) as f64 / self.scale;
        let ry = -(p.y - self.origin.y) as f64 / self.scale;
        // inverse rotation
        let dx = rx * self.cos + ry * self.sin;
        let dy = -rx * self.sin + ry * self.cos;
        [dx + self.center[0], dy + self.center[1]]
    }
}

impl MapView {
    pub fn request_fit(&mut self) {
        self.needs_fit = true;
    }

    fn proj(&self) -> Proj {
        Proj {
            center: self.center,
            scale: self.scale,
            cos: self.rot.cos(),
            sin: self.rot.sin(),
            origin: self.rect.center(),
        }
    }

    fn fit_to(&mut self, tf: &TfTree, map: &MapTexture) {
        let (w, h) = map.size_m();
        let Some(t) = tf.lookup(&self.fixed_frame, &map.frame_id) else {
            return;
        };
        let c = t.compose(&map.origin).apply([w / 2.0, h / 2.0, 0.0]);
        self.center = [c[0], c[1]];
        let fit = (self.rect.width() as f64 / w).min(self.rect.height() as f64 / h) * 0.9;
        if fit.is_finite() && fit > 0.0 {
            self.scale = fit.clamp(2.0, 2000.0);
        }
        self.rot = 0.0;
        self.needs_fit = false;
    }

    /// Draws everything and handles input. Returns a completed pick, if any.
    #[allow(clippy::too_many_arguments)]
    pub fn show(
        &mut self,
        ui: &mut Ui,
        tf: &TfTree,
        layers: &Layers,
        vis: &Visibility,
        show_dynamic: bool,
        tool: Tool,
        waypoints: &[Pose2],
        hud: &str,
    ) -> Option<Picked> {
        let rect = ui.available_rect_before_wrap();
        let response = ui.allocate_rect(rect, Sense::click_and_drag());
        self.rect = rect;
        if self.needs_fit
            && let Some(m) = &layers.static_map
        {
            self.fit_to(tf, m);
        }

        let picked = self.handle_input(ui, &response, tool);
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 0.0, Color32::from_rgb(16, 18, 23));
        let proj = self.proj();
        let mut missing_tf: Vec<String> = Vec::new();
        let mut lookup = |frame: &str| -> Option<Iso3> {
            let r = tf.lookup(&self.fixed_frame, frame);
            if r.is_none() && !missing_tf.iter().any(|f| f == frame) {
                missing_tf.push(frame.to_owned());
            }
            r
        };

        if vis.grid {
            self.draw_grid(&painter, &proj);
        }
        if vis.static_map
            && let Some(m) = &layers.static_map
            && let Some(t) = lookup(&m.frame_id)
        {
            draw_map(&painter, &proj, &t, m);
        }

        if show_dynamic {
            for (on, map) in [
                (vis.global_costmap, &layers.global_costmap),
                (vis.local_costmap, &layers.local_costmap),
            ] {
                if let (true, Some(m)) = (on, map)
                    && let Some(t) = lookup(&m.frame_id)
                {
                    draw_map(&painter, &proj, &t, m);
                }
            }
            if vis.path
                && let Some((frame, pts)) = layers.best_path()
                && let Some(t) = lookup(frame)
            {
                let line: Vec<Pos2> = pts.iter().map(|p| xf(&proj, &t, p[0], p[1])).collect();
                if line.len() >= 2 {
                    painter.add(Shape::line(
                        line,
                        Stroke::new(3.0, Color32::from_rgb(40, 230, 80)),
                    ));
                }
            }
            if vis.scan
                && let Some((frame, pts)) = &layers.scan
                && let Some(t) = lookup(frame)
            {
                let r = (self.scale as f32 * 0.025).clamp(1.5, 4.0);
                for p in pts {
                    painter.circle_filled(
                        xf(&proj, &t, p[0], p[1]),
                        r,
                        Color32::from_rgb(255, 225, 20),
                    );
                }
            }
            if vis.footprint
                && let Some((frame, pts)) = &layers.footprint
                && pts.len() >= 3
                && let Some(t) = lookup(frame)
            {
                let poly: Vec<Pos2> = pts.iter().map(|p| xf(&proj, &t, p[0], p[1])).collect();
                painter.add(Shape::convex_polygon(
                    poly,
                    Color32::from_rgba_unmultiplied(155, 206, 193, 60),
                    Stroke::new(2.0, Color32::from_rgb(155, 206, 193)),
                ));
            }
            // Robot axes
            let base = ["base_link", "base_footprint"]
                .into_iter()
                .find_map(|f| tf.lookup(&self.fixed_frame, f));
            if let Some(t) = base {
                let o = xf3(&proj, &t, 0.0, 0.0);
                painter.line_segment(
                    [o, xf3(&proj, &t, 0.3, 0.0)],
                    Stroke::new(3.0, Color32::from_rgb(255, 90, 90)),
                );
                painter.line_segment(
                    [o, xf3(&proj, &t, 0.0, 0.3)],
                    Stroke::new(3.0, Color32::from_rgb(120, 220, 140)),
                );
            }
        }

        self.draw_waypoints(&painter, &proj, waypoints);
        if let Some(s) = self.pick_start {
            let color = match tool {
                Tool::InitialPose => Color32::from_rgb(60, 220, 100),
                Tool::Goal => Color32::from_rgb(255, 120, 80),
                _ => Color32::from_rgb(0, 210, 255),
            };
            draw_arrow(&painter, &proj, s[0], s[1], self.pick_yaw, 1.0, color);
        }

        // HUD
        let (frame, scale, rot) = (&self.fixed_frame, self.scale, self.rot.to_degrees());
        let mut text = crate::tr!(
            format!("Fixed Frame: {frame} | 縮放 {scale:.0} px/m | 旋轉 {rot:.0}°\n{hud}"),
            format!("Fixed Frame: {frame} | zoom {scale:.0} px/m | rotation {rot:.0}°\n{hud}")
        );
        if !missing_tf.is_empty() {
            let missing = missing_tf.join(", ");
            text.push_str(&crate::tr!(
                format!("\n⚠ 找不到 TF：{missing} → {frame}"),
                format!("\n⚠ No TF: {missing} → {frame}")
            ));
        }
        painter.text(
            rect.left_top() + Vec2::new(10.0, 8.0),
            Align2::LEFT_TOP,
            text,
            FontId::monospace(12.0),
            Color32::from_rgb(185, 195, 215),
        );
        painter.text(
            rect.left_bottom() + Vec2::new(10.0, -8.0),
            Align2::LEFT_BOTTOM,
            crate::tr!(
                "滾輪：縮放 ｜ 右鍵/中鍵拖曳：平移 ｜ Shift+左鍵拖曳：旋轉 ｜ F：重置視角",
                "Wheel: zoom | Right/middle drag: pan | Shift+left drag: rotate | F: reset view"
            ),
            FontId::proportional(12.0),
            Color32::from_rgb(120, 128, 145),
        );
        picked
    }

    fn handle_input(&mut self, ui: &Ui, resp: &egui::Response, tool: Tool) -> Option<Picked> {
        use egui::PointerButton::*;
        let proj = self.proj();
        let (scroll, shift) = ui.input(|i| (i.smooth_scroll_delta.y, i.modifiers.shift));

        if resp.hovered()
            && scroll != 0.0
            && let Some(hp) = resp.hover_pos()
        {
            let before = proj.to_world(hp);
            self.scale = (self.scale * (scroll as f64 * 0.0025).exp()).clamp(2.0, 2000.0);
            let after = self.proj().to_world(hp);
            self.center[0] += before[0] - after[0];
            self.center[1] += before[1] - after[1];
        }
        if resp.hovered()
            && ui.input(|i| i.key_pressed(egui::Key::F))
            && !ui.ctx().egui_wants_keyboard_input()
        {
            self.needs_fit = true;
        }

        // Rotate with shift + primary drag (only when no tool is active).
        if resp.dragged_by(Primary) && shift && tool == Tool::None {
            self.rot += resp.drag_delta().x as f64 * 0.01;
        }
        // Pan: secondary / middle, or primary when no tool is active.
        let pan = resp.dragged_by(Secondary)
            || resp.dragged_by(Middle)
            || (resp.dragged_by(Primary) && tool == Tool::None && !shift);
        if pan {
            let d = resp.drag_delta();
            let a = self.proj().to_world(rect_center(self.rect));
            let b = self.proj().to_world(rect_center(self.rect) + d);
            self.center[0] -= b[0] - a[0];
            self.center[1] -= b[1] - a[1];
        }

        if tool == Tool::None {
            self.pick_start = None;
            return None;
        }
        // Pose picking: press = position, drag = heading, release = done.
        if resp.drag_started_by(Primary)
            && let Some(p) = resp.interact_pointer_pos()
        {
            self.pick_start = Some(proj.to_world(p));
            self.pick_yaw = 0.0;
        }
        if let (Some(s), true) = (self.pick_start, resp.dragged_by(Primary))
            && let Some(p) = resp.interact_pointer_pos()
        {
            let w = proj.to_world(p);
            if (w[0] - s[0]).hypot(w[1] - s[1]) > 0.05 {
                self.pick_yaw = (w[1] - s[1]).atan2(w[0] - s[0]);
            }
        }
        if resp.drag_stopped_by(Primary)
            && let Some(s) = self.pick_start.take()
        {
            return Some(Picked {
                tool,
                pose: Pose2 {
                    x: s[0],
                    y: s[1],
                    yaw: self.pick_yaw,
                },
            });
        }
        if resp.clicked_by(Primary)
            && let Some(p) = resp.interact_pointer_pos()
        {
            let w = proj.to_world(p);
            self.pick_start = None;
            return Some(Picked {
                tool,
                pose: Pose2 {
                    x: w[0],
                    y: w[1],
                    yaw: 0.0,
                },
            });
        }
        None
    }

    fn draw_grid(&self, painter: &egui::Painter, proj: &Proj) {
        let corners = [
            self.rect.left_top(),
            self.rect.right_top(),
            self.rect.left_bottom(),
            self.rect.right_bottom(),
        ]
        .map(|p| proj.to_world(p));
        let minx = corners
            .iter()
            .map(|c| c[0])
            .fold(f64::MAX, f64::min)
            .floor();
        let maxx = corners.iter().map(|c| c[0]).fold(f64::MIN, f64::max).ceil();
        let miny = corners
            .iter()
            .map(|c| c[1])
            .fold(f64::MAX, f64::min)
            .floor();
        let maxy = corners.iter().map(|c| c[1]).fold(f64::MIN, f64::max).ceil();
        let step = if self.scale < 8.0 { 10.0 } else { 1.0 };
        if (maxx - minx) / step > 400.0 || (maxy - miny) / step > 400.0 {
            return;
        }
        let stroke = Stroke::new(1.0, Color32::from_rgb(38, 42, 52));
        let mut x = (minx / step).floor() * step;
        while x <= maxx {
            painter.line_segment([proj.to_screen(x, miny), proj.to_screen(x, maxy)], stroke);
            x += step;
        }
        let mut y = (miny / step).floor() * step;
        while y <= maxy {
            painter.line_segment([proj.to_screen(minx, y), proj.to_screen(maxx, y)], stroke);
            y += step;
        }
        // Fixed-frame origin
        painter.line_segment(
            [proj.to_screen(0.0, 0.0), proj.to_screen(1.0, 0.0)],
            Stroke::new(1.5, Color32::from_rgb(120, 60, 60)),
        );
        painter.line_segment(
            [proj.to_screen(0.0, 0.0), proj.to_screen(0.0, 1.0)],
            Stroke::new(1.5, Color32::from_rgb(60, 120, 70)),
        );
    }

    fn draw_waypoints(&self, painter: &egui::Painter, proj: &Proj, wps: &[Pose2]) {
        let pts: Vec<Pos2> = wps.iter().map(|w| proj.to_screen(w.x, w.y)).collect();
        for pair in pts.windows(2) {
            painter.line_segment(
                [pair[0], pair[1]],
                Stroke::new(1.5, Color32::from_rgba_unmultiplied(0, 210, 255, 160)),
            );
        }
        for (i, w) in wps.iter().enumerate() {
            draw_arrow(
                painter,
                proj,
                w.x,
                w.y,
                w.yaw,
                0.6,
                Color32::from_rgb(255, 200, 0),
            );
            painter.circle(
                pts[i],
                11.0,
                Color32::from_rgb(0, 150, 220),
                Stroke::new(2.0, Color32::WHITE),
            );
            painter.text(
                pts[i],
                Align2::CENTER_CENTER,
                format!("{}", i + 1),
                FontId::proportional(12.0),
                Color32::WHITE,
            );
        }
    }
}

fn rect_center(r: Rect) -> Pos2 {
    r.center()
}

/// Transform a 2D point from a layer frame into screen space.
fn xf(proj: &Proj, t: &Iso3, x: f32, y: f32) -> Pos2 {
    xf3(proj, t, x as f64, y as f64)
}

fn xf3(proj: &Proj, t: &Iso3, x: f64, y: f64) -> Pos2 {
    let p = t.apply([x, y, 0.0]);
    proj.to_screen(p[0], p[1])
}

fn draw_map(painter: &egui::Painter, proj: &Proj, fixed_from_frame: &Iso3, m: &MapTexture) {
    let (w, h) = m.size_m();
    let t = fixed_from_frame.compose(&m.origin);
    let corners = [
        (0.0, 0.0, [0.0, 0.0]),
        (w, 0.0, [1.0, 0.0]),
        (w, h, [1.0, 1.0]),
        (0.0, h, [0.0, 1.0]),
    ];
    let mut mesh = Mesh::with_texture(m.texture.id());
    for (x, y, uv) in corners {
        mesh.vertices.push(Vertex {
            pos: xf3(proj, &t, x, y),
            uv: Pos2::new(uv[0], uv[1]),
            color: Color32::WHITE,
        });
    }
    mesh.add_triangle(0, 1, 2);
    mesh.add_triangle(0, 2, 3);
    painter.add(Shape::mesh(mesh));
}

fn draw_arrow(
    painter: &egui::Painter,
    proj: &Proj,
    x: f64,
    y: f64,
    yaw: f64,
    len: f64,
    color: Color32,
) {
    let a = proj.to_screen(x, y);
    let b = proj.to_screen(x + len * yaw.cos(), y + len * yaw.sin());
    painter.circle(a, 9.0, color.gamma_multiply(0.25), Stroke::new(2.0, color));
    painter.arrow(a, b - a, Stroke::new(3.0, color));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn projection_roundtrip_with_rotation() {
        let proj = Proj {
            center: [3.0, -2.0],
            scale: 25.0,
            cos: 0.7f64.cos(),
            sin: 0.7f64.sin(),
            origin: Pos2::new(400.0, 300.0),
        };
        let s = proj.to_screen(5.5, 1.25);
        let w = proj.to_world(s);
        assert!(
            (w[0] - 5.5).abs() < 1e-3 && (w[1] - 1.25).abs() < 1e-3,
            "{w:?}"
        );
    }

    #[test]
    fn y_axis_points_up_on_screen() {
        let proj = Proj {
            center: [0.0, 0.0],
            scale: 10.0,
            cos: 1.0,
            sin: 0.0,
            origin: Pos2::new(0.0, 0.0),
        };
        assert!(proj.to_screen(0.0, 1.0).y < proj.to_screen(0.0, 0.0).y);
    }
}
