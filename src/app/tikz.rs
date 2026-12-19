use std::{collections::HashMap, fs::File, io::Write};

use egui::{Color32, Pos2, Rect, Shape, emath::RectTransform, epaint::TextShape};
use itertools::Itertools;

use crate::geo;

/// returns `nr` encoded in big-endian base 26 with each digit being a big alphabet character
/// and with `prefix` in front.
pub fn to_unique_str(mut nr: usize, prefix: u8) -> String {
    const ALPHABET_LEN: usize = 26;
    const ALPHABET: [u8; ALPHABET_LEN] = *b"ABCDEFGHIJKLMNOPQRSTUVWXYZ";
    let mut digits = Vec::new();
    loop {
        digits.push(ALPHABET[nr % ALPHABET_LEN]);
        nr /= ALPHABET_LEN;
        if nr == 0 {
            // we usually expect nr to be smaller than 26^2 => all strings get same length
            if digits.len() == 1 {
                digits.push(ALPHABET[0]);
            }
            digits.push(prefix);
            digits.reverse();
            return String::from_utf8(digits).unwrap();
        }
    }
}

type StrMap = HashMap<&'static str, &'static str>;

pub fn sorted_names<'a, K, I>(names: I) -> Vec<(&'a K, &'a String)>
where
    I: Iterator<Item = (&'a K, &'a String)>,
{
    let order = |(_, name): &(&'a K, &'a String)| (name.len(), &name[..]);
    names.sorted_by_key(order).collect()
}

struct TikzPicture {
    file_name: std::path::PathBuf,
    header: String,
    content: String,
    color_names: HashMap<[u8; 4], String>,
    position_names: HashMap<[i64; 2], (Pos2, String)>,
    text_replacements: StrMap,
    to_tikz: RectTransform,
    border: geo::BoundedRect,
}

impl TikzPicture {
    fn color_name(&mut self, color: Color32) -> String {
        let color_array = color.to_array();
        let new_index = self.color_names.len();
        let create = || to_unique_str(new_index, b'c');
        self.color_names.entry(color_array).or_insert_with(create).clone()
    }

    fn transformed_pos_name(&mut self, screen_pos: Pos2) -> String {
        let pos = self.to_tikz.transform_pos(screen_pos);
        let pos_array = <[f32; 2]>::from(pos).map(|x| (x * 10_000.0) as i64);
        let new_index = self.position_names.len();
        let create = || (pos, to_unique_str(new_index, b'p'));
        self.position_names.entry(pos_array).or_insert_with(create).1.clone()
    }

    fn add_command(&mut self, line: &str) {
        self.content.push_str("    ");
        self.content.push_str(line);
        self.content.push('\n');
    }

    fn coord_scale(&self) -> f32 {
        let scale = self.to_tikz.scale();
        debug_assert!((scale.x - scale.y).abs() / scale.x < 1e-4);
        scale.x
    }

    fn width_scale(&self) -> f32 {
        let coord_scale = self.coord_scale();
        coord_scale * 30.0
    }

    /// `clip_rect` is assumed to be in egui's screen coordinates.
    /// egui has the origin in the left upper corner with the y-axis pointing down.
    /// tikz has the origin in the left lower corner with the y-axis pointing up.
    /// we use `clip_rect` to find the transformation to get us from egui to tikz coordinates.
    fn new(
        file_name: std::path::PathBuf,
        header: String,
        clip_rect: Rect,
        text_replacements: StrMap,
    ) -> Self {
        let is_comment = |line: &str| {
            let trimmed = line.trim();
            trimmed.starts_with('%') || trimmed.is_empty()
        };
        assert!(header.split('\n').all(is_comment));
        let tikz_rect = {
            let x_range = egui::Rangef::new(0.0, 8.0);
            let y_range = egui::Rangef::new(0.0, 8.0 / clip_rect.aspect_ratio());
            Rect::from_x_y_ranges(x_range, y_range)
        };
        let border = geo::BoundedRect::from_rect(clip_rect);
        Self {
            file_name,
            header,
            content: String::new(),
            color_names: HashMap::new(),
            position_names: HashMap::new(),
            to_tikz: RectTransform::from_to(clip_rect, tikz_rect),
            text_replacements,
            border,
        }
    }

    fn add_shapes(&mut self, shapes: &[Shape]) {
        let coord_scale = self.coord_scale();
        let text_scale = |t: &TextShape| {
            let font_size = t.galley.job.sections[0].format.font_id.size;
            font_size * coord_scale * 2.0
        };
        for shape in shapes {
            match shape {
                Shape::Circle(c) => {
                    let mid = self.transformed_pos_name(c.center);
                    let r = c.radius * coord_scale;
                    let thickness = c.stroke.width * self.width_scale();

                    let has_fill = c.fill.a() != 0;
                    let has_stroke = c.stroke.color.a() != 0 && c.stroke.width != 0.0;
                    if has_fill && has_stroke {
                        let stroke_color = self.color_name(c.stroke.color);
                        let fill_color = self.color_name(c.fill);
                        self.add_command(&format!(
                            "\\filldraw[color={stroke_color}, fill={fill_color}, line width={thickness:.6}] ({mid}) circle ({r:.6});",
                        ));
                    } else if has_fill {
                        let fill_color = self.color_name(c.fill);
                        self.add_command(
                            &format!("\\fill[{fill_color}] ({mid}) circle ({r:.6});",),
                        );
                    } else if has_stroke {
                        let stroke_color = self.color_name(c.stroke.color);
                        self.add_command(&format!(
                            "\\draw[{stroke_color}, line width={thickness:.6}] ({mid}) circle ({r:.6});",
                        ));
                    }
                },
                Shape::LineSegment { points, stroke } => {
                    let points = geo::line_from_to(points[0], points[1]);
                    if let Some(points) = self.border.trim(points) {
                        let points: [_; 2] = points.into();
                        let a = self.transformed_pos_name(points[0]);
                        let b = self.transformed_pos_name(points[1]);

                        let color = self.color_name(stroke.color);
                        let thickness = stroke.width * self.width_scale();
                        self.add_command(&format!(
                            "\\draw[color={color}, line width={thickness:.6}] ({a}) -- ({b});",
                        ));
                    }
                },
                Shape::Text(t) => {
                    let original_text: &str = &t.galley.job.text;
                    let content = if let Some(tt) = self.text_replacements.get(original_text) {
                        tt
                    } else {
                        original_text
                    };
                    let text_center_screen = t.pos + 0.5 * t.galley.size();
                    let pos = self.transformed_pos_name(text_center_screen);
                    let scale = text_scale(t);
                    let color = self.color_name(t.override_text_color.unwrap_or(t.fallback_color));
                    self.add_command(&format!(
                        "\\node[color={color}, scale={scale:.6}] at ({pos}) {{{content}}};"
                    ));
                },
                Shape::Path(ps) => {
                    let color = self.color_name(ps.fill);
                    let mut command = format!("\\fill[{color}] ");
                    let mut sep = "";
                    for &point in &ps.points {
                        let pos = self.transformed_pos_name(point);
                        command += &format!("{sep}({pos})");
                        sep = " -- ";
                    }
                    command += match ps.closed {
                        true => " -- cycle;",
                        false => ";",
                    };
                    self.add_command(&command);
                },
                s => {
                    self.add_command(&format!("% can't draw \"{s:?}\""));
                },
            }
        }
    }
}

impl Drop for TikzPicture {
    fn drop(&mut self) {
        let mut file = match File::create(&self.file_name) {
            Ok(f) => f,
            Err(e) => {
                println!("{e}");
                return;
            },
        };
        let mut write = |data: &str| file.write_all(data.as_bytes()).ok();
        write(&self.header);
        write("\\begin{tikzpicture}\n");
        {
            let colors = sorted_names(self.color_names.iter());
            for ([r, g, b, _], name) in colors {
                write(&format!(
                    "  \\definecolor{{{name}}}{{RGB}}{{{r},{g},{b}}}\n"
                ));
            }
        }
        write(&format!(
            "  \\begin{{scope}}[yscale=-1,yshift={}]\n",
            self.to_tikz.from().height() * self.coord_scale()
        ));
        {
            let positions = sorted_names(self.position_names.values().map(|(a, b)| (a, b)));
            for (Pos2 { x, y }, name) in positions {
                write(&format!("    \\coordinate ({name}) at ({x:.6},{y:.6});\n"));
            }
        }
        write(&self.content);
        write("  \\end{scope}\n");
        write("\\end{tikzpicture}\n");
    }
}

pub fn draw_to_file(
    file_name: std::path::PathBuf,
    header: String,
    content: &egui::Painter,
    clip: Rect,
    replace: StrMap,
) {
    let mut pic = TikzPicture::new(file_name, header, clip, replace);
    let mut all_visible_shapes = Vec::new();
    content.for_each_shape(|clipped| {
        let bounding_box = clipped.shape.visual_bounding_rect();
        if clip.intersects(bounding_box) {
            all_visible_shapes.push(clipped.shape.clone());
        }
    });
    pic.add_shapes(&all_visible_shapes);
}
