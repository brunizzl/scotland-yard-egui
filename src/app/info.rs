use std::collections::VecDeque;
use std::io::Write;

use itertools::{Itertools, izip};

use strum::IntoEnumIterator;

use egui::{Checkbox, Color32, ComboBox, Label, Ui, Vec2};

use crate::geo::Pos3;
use crate::graph::{
    self, Automorphism, EdgeList, Embedding3D, SymGroup, SymmetryGroup, bruteforce as bf,
};

use super::{
    DrawContext, NATIVE, add_disabled_drag_value, add_drag_value,
    bruteforce_state::BruteforceComputationState,
    cam::Camera3D,
    character::{self, Character, CharactersStyle},
    color, load_or,
    manual_markers::{ManualMarkerOptions, ManualMarkers},
    map,
    style::Style,
};

#[derive(
    Clone, Copy, PartialEq, Eq, Debug, serde::Deserialize, serde::Serialize, strum_macros::EnumIter,
)]
pub enum VertexColorInfo {
    None,
    NearNodes,
    ConvexHull,
    ConvexHullBorder,
    SafeOutside,
    SafeBoundary,
    Escape1,
    Escape2,
    Escape2Grid,
    EscapeConeGrid,
    Escape3Grid,
    Escape23Grid,
    BruteForceRes,
    MinCopDist,
    MaxCopDist,
    AnyCopDist,
    RobberDist,
    RobberCone,
    VertexEquivalenceClasses,
    RobberVertexClass, //equivalence class of the robbers vertices
    CopsRotatedToEquivalence,
    CopsVoronoi,
    Fog,
    Debugging,
    SpecificVertex,
}

impl VertexColorInfo {
    const fn description(self) -> &'static str {
        match self {
            Self::None => "no automatically computed vertex subsets are shown",
            Self::NearNodes => "every vertex closer to the robber than to the closest cop",
            Self::ConvexHull => {
                "a vertex subset X is convex, if for every x, y in X hold that \
                all vertices v on a shortest path from x to y are also in X. \n\
                the convex hull of the police positions is the smallest convex set containing every police position. \n\
                note: the convex hull algorithm is only an approximation on most graph glasses (but fast)"
            },
            Self::ConvexHullBorder => {
                "vertices in convex hull with at least one neighbor outside hull.\
                because these vertices are not interesting in isolation, \
                they are only shown when correctly connected to paths / a circle"
            },
            Self::SafeOutside => {
                "all vertices outside convex hull with distance >= 2 to closest cop"
            },
            Self::SafeBoundary => {
                "all vertices in boundary of convex hull with distance >= 2 to closest cop"
            },
            Self::Escape1 => {
                "every vertex inside convex hull that is closer to a vertex outside the hull \
                than to the closest cop is to this vertex outside"
            },
            Self::Escape2 => {
                "we assume for every cop pair, that only one can move each round. \
                we further assume that the convex hull is continuous. \
                marked are the vertices in the convex hull, that the robber can escape from under thes assumptions."
            },
            Self::Escape2Grid => "variant of Escape2 requiring (cut open or toroidal) grids",
            Self::EscapeConeGrid => {
                "(requires grids) vertices from which a safe cone extends. \
                e.g. the cone has distance >= 2 to the closest cop."
            },
            Self::Escape3Grid => {
                "(requires grids) vertices that allow an escape to an intersection of two cones"
            },
            Self::Escape23Grid => "(requires grids) union of escape options 2 and 3",
            Self::BruteForceRes => {
                "every vertex the bruteforce algorithm computed to be safe for the robber to move to, \
                given the cops just moved to their current positions."
            },
            Self::MinCopDist | Self::MaxCopDist | Self::AnyCopDist => {
                "shown distance can be adjusted if this option is selected."
            },
            Self::RobberDist => "all vertices with configured distance to the robber.",
            Self::RobberCone => {
                "(requires grids) an infinite cone starting at the robber position with selected directions"
            },
            Self::VertexEquivalenceClasses => {
                "shows orbits of automorphisms stored with the current graph.\n\
                note: automorphisms are only computed for some graph shapes."
            },
            Self::RobberVertexClass => {
                "all vertices in same orbit (in the stored automorphism subgroup) as the robber position.\n\
                note: automorphisms are only computed for some graph shapes."
            },
            Self::CopsRotatedToEquivalence => "cop state mapped to the representative cop state",
            Self::CopsVoronoi => {
                "vertices with multiple (roughly) closest cops. number of cops from opaque to transparent:\n\
                - three cops exact\n\
                - three Cops ca. (two exact and one +1 oder one exact and two +1)\n\
                - two Cops exact, no third +1\n\
                - two Cops ca. (one exakt and one +1)"
            },
            Self::Fog => {
                "visualisation of robber rules set to \"fog\": all pieces work together to clean the graph from fog.\n\
                a cleaning round ends with the robber ending his move.\n\
                start with manual markers as fog: this option is selected + [shift] + [T]"
            },
            Self::Debugging => "surprise information",
            Self::SpecificVertex => {
                "the vertex with the specified index. only relevant for debugging."
            },
        }
    }

    const fn name_str(self) -> &'static str {
        match self {
            Self::None => "None",
            Self::NearNodes => "Closer to Robber",
            Self::ConvexHull => "Convex Hull of Cops",
            Self::ConvexHullBorder => "Boundary of Convex Hull",
            Self::SafeOutside => "Winning Outside",
            Self::SafeBoundary => "Winning Stage I",
            Self::Escape1 => "Winning Stage II",
            Self::Escape2 => "Winning Proximity",
            Self::Escape2Grid => "Winning Direction (Grid)",
            Self::EscapeConeGrid => "Winning Cones (Grid)",
            Self::Escape3Grid => "Winning Dilemma (Grid)",
            Self::Escape23Grid => "Winning Cones + Dilemma (Grid)",
            Self::BruteForceRes => "Bruteforce Robber Strategy",
            Self::MinCopDist => "Minimum Cop Distance",
            Self::MaxCopDist => "Maximum Cop Distance",
            Self::AnyCopDist => "Every Cop Distance",
            Self::RobberDist => "Robber Distance",
            Self::RobberCone => "Cone at Robber (Grid)",
            Self::VertexEquivalenceClasses => "Orbits (from Automorphisms)",
            Self::RobberVertexClass => "Robber Orbit",
            Self::CopsRotatedToEquivalence => "Representative Cop State",
            Self::CopsVoronoi => "Cops Voronoi",
            Self::Fog => "Fog",
            Self::Debugging => "Debugging",
            Self::SpecificVertex => "Singe Vertex",
        }
    }

    fn selectable_with(self, map: &map::Map) -> bool {
        use graph::{Shape, Wrap};
        let shape = map.shape();
        match self {
            VertexColorInfo::Escape2Grid | VertexColorInfo::EscapeConeGrid => {
                matches!(shape, Shape::TriangGrid(_, _) | Shape::SquareGrid(_, _))
            },
            VertexColorInfo::Escape3Grid
            | VertexColorInfo::Escape23Grid
            | VertexColorInfo::RobberCone => matches!(shape, Shape::TriangGrid(_, Wrap(false))),
            VertexColorInfo::RobberVertexClass | VertexColorInfo::VertexEquivalenceClasses => {
                matches!(map.data().sym_group(), SymGroup::Explicit(_))
            },
            VertexColorInfo::CopsRotatedToEquivalence => {
                !matches!(map.data().sym_group(), SymGroup::None(_))
            },
            // show the remaining options all the time
            _ => true,
        }
    }
}

#[derive(Clone, Copy, PartialEq, serde::Deserialize, serde::Serialize, strum_macros::EnumIter)]
pub enum VertexSymbolInfo {
    None,
    Indices,
    RobberAdvantage,
    Escape2,
    Escape2Grid,
    EscapeConeGrid,
    Escape3Grid,
    Escape23Grid,
    MinCopDist,
    MaxCopDist,
    RobberDist,
    RobberDistAvoidCops,
    VertexEquivalenceClass,
    BruteforceCopMoves,
    BruteforceRobberEnergy,
    BruteforceCopsEnergyRobberTime,
    Debugging,
}

impl VertexSymbolInfo {
    const fn description(self) -> &'static str {
        match self {
            Self::None => "no symbols are shown",
            Self::Indices => "mostly used in debugging",
            Self::RobberAdvantage => "helper to compute Winning Stage II",
            Self::Escape2 => {
                "every pair of cops guarding a section of the convex hull boundary has a name in { 0 .. 9, A .. }. \
                the marker lists all pairs, which cannot prevent the robber walking through between them."
            },
            Self::Escape2Grid => {
                "(requires grids) arrows corresponding to vertices marked in Winning Direction"
            },
            Self::EscapeConeGrid => {
                "(requires grids) arrows corresponding to vertices marked in Winning Cones"
            },
            Self::Escape23Grid => {
                "(requires grids) combines arrows from Winning Direction and Winning Dilemma"
            },
            Self::Escape3Grid => {
                "(requires grids) arrows corresponding to vertices marked in Winning Dilemma"
            },
            Self::MinCopDist => "distance to closest cop",
            Self::MaxCopDist => "distance to furthest cop",
            Self::VertexEquivalenceClass => "index of orbit under stored automorphism (sub) group",
            Self::RobberDist => "distance from each vertex to the robber",
            Self::RobberDistAvoidCops => "length of shortest cop-free route to robber",
            Self::BruteforceCopMoves => {
                "(requires a bruteforce cop strategy result) if cops follow the bruteforce strategy, \
                the robber is captured after at most this number of additional moves."
            },
            Self::BruteforceRobberEnergy => {
                "robber has a winning strategy, if he ends his move on a vertex with \
                number at most as high as the leftover bank after the move."
            },
            Self::BruteforceCopsEnergyRobberTime => {
                "shown relative to the current robber position. If robber moves to a vertex, \
                he has as many rounds left to live, as shown at that position. \
                Note: setting \"Bruteforce Cop Moves\" shows the same data indepentent from robber position, \
                but for a fixed energy level."
            },
            Self::Debugging => "surprise information",
        }
    }

    const fn name_str(self) -> &'static str {
        match self {
            Self::None => "None",
            Self::Indices => "Vertex Indices",
            Self::RobberAdvantage => "Marker Winning Stage II",
            Self::Escape2 => "Marker Winning Proximity",
            Self::Escape2Grid => "Winning Direction (Grid)",
            Self::EscapeConeGrid => "Winning Cones (Grid)",
            Self::Escape3Grid => "Winning Dilemma (Grid)",
            Self::Escape23Grid => "Winning Cones + Dilemma (Grid)",
            Self::MinCopDist => "Minimum Cop Distance",
            Self::MaxCopDist => "Maximum Cop Distance",
            Self::VertexEquivalenceClass => "Orbit Index",
            Self::RobberDist => "Robber Distance",
            Self::RobberDistAvoidCops => "Robber Distance avoid Cops",
            Self::BruteforceCopMoves => "Bruteforce Cop Moves",
            Self::BruteforceCopsEnergyRobberTime => "Bruteforce Cops Robber Time",
            Self::BruteforceRobberEnergy => "Bruteforce Robber Energy",
            Self::Debugging => "Debugging",
        }
    }

    fn selectable_with(self, map: &map::Map) -> bool {
        use graph::{Shape, Wrap};
        let shape = map.shape();
        match self {
            VertexSymbolInfo::Escape2Grid | VertexSymbolInfo::EscapeConeGrid => {
                matches!(shape, Shape::TriangGrid(_, _) | Shape::SquareGrid(_, _))
            },
            VertexSymbolInfo::Escape3Grid | VertexSymbolInfo::Escape23Grid => {
                matches!(shape, Shape::TriangGrid(_, Wrap(false)))
            },
            VertexSymbolInfo::VertexEquivalenceClass => {
                matches!(map.data().sym_group(), SymGroup::Explicit(_))
            },
            // show the remaining options all the time
            _ => true,
        }
    }
}

#[derive(Clone, Copy, PartialEq, serde::Deserialize, serde::Serialize)]
struct Options {
    vertex_style: Style<1>,
    automatic_marker_style: Style<1>,
    number_style: Style<0>,
    character_style: CharactersStyle,
    manual: ManualMarkerOptions,

    /// currently selected one at index 0
    last_selected_vertex_color_infos: [VertexColorInfo; 7],
    /// currently selected one at index 0
    last_selected_vertex_number_infos: [VertexSymbolInfo; 7],

    //these are only used, when the respective VertexColorInfo(s) is/are active
    /// determines cop dist marked in VertexColorInfo::{Max/Min/Any}CopDist
    marked_cop_dist: isize,
    /// determines dist marked in [`VertexColorInfo::RobberDist`]
    marked_robber_dist: isize,
    /// see [`VertexColorInfo::SpecificVertex`]
    specific_shown_vertex: usize,
    /// the last two bits are always zero, therefore valid value for [`crate::graph::grid::Dirs`]
    shown_escape_directions: u8,
    /// escpected in `0..=32`. if 0, all bits are shown, else just the chosen one
    shown_u32_bit: isize,

    draw_vertices: bool,
    show_cop_strat: bool,
    show_manual_marker_window: bool,
}

const DEFAULT_OPTIONS: Options = Options {
    vertex_style: Style::new(&[Color32::GRAY]),
    automatic_marker_style: Style::new(&[color::GREEN]),
    number_style: Style::new(&[]),
    character_style: CharactersStyle::DEFAULT,
    manual: ManualMarkerOptions {
        sizes: [1.0; 8],
        colors: color::HAND_PICKED_MARKER_COLORS,
        shown: u8::MAX,
        layers: [0; 8],
    },

    marked_cop_dist: 10,
    marked_robber_dist: 10,
    specific_shown_vertex: 0,
    shown_escape_directions: 63,
    shown_u32_bit: 0,

    last_selected_vertex_color_infos: [VertexColorInfo::None; 7],
    last_selected_vertex_number_infos: [VertexSymbolInfo::None; 7],

    draw_vertices: false,
    show_cop_strat: false,
    show_manual_marker_window: false,
};

impl Default for Options {
    fn default() -> Self {
        DEFAULT_OPTIONS
    }
}

impl Options {
    pub fn vertex_color_info(&self) -> VertexColorInfo {
        self.last_selected_vertex_color_infos[0]
    }

    pub fn vertex_number_info(&self) -> VertexSymbolInfo {
        self.last_selected_vertex_number_infos[0]
    }

    fn draw_drag_value(&mut self, ui: &mut Ui, draw_color_val: bool) {
        enum ShownValue {
            None,
            MarkedCopDist,
            MarkedRobberDist,
            VertexIndex,
            DirectionBits,
            U32Bits,
        }
        let val = if draw_color_val {
            match self.vertex_color_info() {
                VertexColorInfo::MinCopDist
                | VertexColorInfo::MaxCopDist
                | VertexColorInfo::AnyCopDist => ShownValue::MarkedCopDist,
                VertexColorInfo::RobberDist => ShownValue::MarkedRobberDist,
                VertexColorInfo::SpecificVertex => ShownValue::VertexIndex,
                VertexColorInfo::Escape2Grid
                | VertexColorInfo::EscapeConeGrid
                | VertexColorInfo::RobberCone => ShownValue::DirectionBits,
                VertexColorInfo::Escape3Grid | VertexColorInfo::Escape2 => ShownValue::U32Bits,
                _ => ShownValue::None,
            }
        } else {
            match self.vertex_number_info() {
                VertexSymbolInfo::Escape2Grid
                | VertexSymbolInfo::Escape3Grid
                | VertexSymbolInfo::EscapeConeGrid
                | VertexSymbolInfo::Escape23Grid => ShownValue::DirectionBits,
                _ => ShownValue::None,
            }
        };
        match val {
            ShownValue::MarkedCopDist => {
                add_drag_value(ui, &mut self.marked_cop_dist, "dist ⬌", 0..=1000, 1);
            },
            ShownValue::MarkedRobberDist => {
                add_drag_value(ui, &mut self.marked_robber_dist, "dist ⬌", 0..=1000, 1);
            },
            ShownValue::VertexIndex => {
                ui.horizontal(|ui| {
                    ui.add(egui::DragValue::new(&mut self.specific_shown_vertex));
                    ui.label("index");
                });
            },
            ShownValue::DirectionBits => {
                let mut shown = crate::graph::grid::Dirs(self.shown_escape_directions);
                ui.horizontal(|ui| {
                    if ui.button(" « ").clicked() {
                        shown = shown.rotate_left_hex();
                    }
                    ui.add(egui::DragValue::new(&mut shown.0).range(0..=63).binary(6, true));
                    if ui.button(" » ").clicked() {
                        shown = shown.rotate_right_hex();
                    }
                    ui.label("directions").on_hover_text(
                        "directions are stored as bitset. \
                        bits for directions e₃ and -e₃ are ignored on the quad-grid.",
                    );
                });
                self.shown_escape_directions = shown.0;
            },
            ShownValue::U32Bits => {
                ui.horizontal(|ui| {
                    if ui.button(" - ").clicked() {
                        self.shown_u32_bit = isize::max(self.shown_u32_bit - 1, 0);
                    }
                    ui.add(
                        egui::DragValue::new(&mut self.shown_u32_bit)
                            .range(0..=32)
                            .custom_formatter(|x, _| {
                                if x == 0.0 {
                                    "all".to_string()
                                } else {
                                    x.to_string()
                                }
                            }),
                    );
                    if ui.button(" + ").clicked() {
                        self.shown_u32_bit = isize::min(self.shown_u32_bit + 1, 32);
                    }
                    ui.label("component");
                });
            },
            ShownValue::None => {
                add_disabled_drag_value(ui);
            },
        }
    }

    #[must_use]
    pub fn draw_menu(&mut self, ui: &mut Ui, map: &map::Map) -> bool {
        let mut menu_change = false;
        ui.collapsing("Vertex Information", |ui| {
            //obv. whether to draw vertices or not has no influence over any actual information -> no need to update menu change
            ui.horizontal(|ui| {
                ui.add(Checkbox::new(&mut self.draw_vertices, "Vertices"))
                    .on_hover_text("map shape \"Custom\" always shows vertices.");
                self.vertex_style.draw_options(ui, &[Color32::GRAY]);
            });

            ui.add_space(8.0);
            ui.add(Checkbox::new(&mut self.show_cop_strat, "Police Strategy"))
                .on_hover_text(
                    "If a bruteforce police strategy was computed for the current game parameters, \
                    the optimal police moves from the current state are shown as arrows.",
                );

            ui.add_space(8.0);
            ui.horizontal(|ui| {
                ui.label("Marker:");
                self.automatic_marker_style.draw_options(ui, &[color::GREEN]);
            });
            let color_info_text = format!(
                "{}\n\nrotate through last markers with [Q] + [1]/[2]/[3]/[4]",
                self.vertex_color_info().description(),
            );
            ComboBox::from_id_salt(&self.last_selected_vertex_color_infos as *const _)
                .selected_text(self.vertex_color_info().name_str())
                .show_ui(ui, |ui| {
                    super::style::close_options_menu();

                    let mut curr = self.vertex_color_info();
                    for val in VertexColorInfo::iter() {
                        let mut text = egui::RichText::new(val.name_str());
                        if !val.selectable_with(map) {
                            text = text.weak();
                        }
                        ui.radio_value(&mut curr, val, text).on_hover_text(val.description());
                    }
                    if curr != self.vertex_color_info() {
                        let infos = &mut self.last_selected_vertex_color_infos;
                        let new_pos =
                            infos.iter().position(|&i| i == curr).unwrap_or(infos.len() - 1);
                        infos[..=new_pos].rotate_right(1);
                        debug_assert!(!infos.contains(&curr) || infos[0] == curr);
                        infos[0] = curr;

                        menu_change = true;
                    }
                })
                .response
                .on_hover_text(color_info_text);
            self.draw_drag_value(ui, true);

            ui.add_space(8.0);
            ui.horizontal(|ui| {
                ui.label("Symbols:");
                self.number_style.draw_options(ui, &[]);
            });
            let symbol_info_text = format!(
                "{}\n\nrotate through last symbols with [W] + [1]/[2]/[3]/[4]",
                self.vertex_number_info().description(),
            );
            ComboBox::from_id_salt(&self.last_selected_vertex_number_infos as *const _)
                .selected_text(self.vertex_number_info().name_str())
                .show_ui(ui, |ui| {
                    super::style::close_options_menu();

                    let mut curr = self.vertex_number_info();
                    for val in VertexSymbolInfo::iter() {
                        let mut text = egui::RichText::new(val.name_str());
                        if !val.selectable_with(map) {
                            text = text.weak();
                        }
                        ui.radio_value(&mut curr, val, text).on_hover_text(val.description());
                    }
                    if curr != self.vertex_number_info() {
                        let infos = &mut self.last_selected_vertex_number_infos;
                        let new_pos =
                            infos.iter().position(|&i| i == curr).unwrap_or(infos.len() - 1);
                        infos[..=new_pos].rotate_right(1);
                        debug_assert!(!infos.contains(&curr) || infos[0] == curr);
                        infos[0] = curr;

                        menu_change = true;
                    }
                })
                .response
                .on_hover_text(symbol_info_text);
            self.draw_drag_value(ui, false);
        });

        menu_change
    }
}

#[derive(Debug, PartialEq, Eq, Clone, Copy)]
pub enum MouseTool {
    Drag,
    Draw,
    Erase,
    Paintbucket,
    /// only useful for custom graphs
    AddVertex,
    /// only useful for custom graphs. change the position in space of an existing vertex.
    /// acts menu-wise just as variant of [`Self::AddVertex`].
    DragVertex(Option<usize>),
    /// only useful for custom graphs.
    /// `.0` remembers whether [ctrl] is pressed.
    /// `.1` is the first vertex of a partially constructed edge.
    AddEdge(bool, Option<usize>),
}

impl MouseTool {
    pub fn symbol(self) -> &'static str {
        match self {
            MouseTool::Drag => " ♟ ",
            MouseTool::Draw => " ✏ ",
            MouseTool::Erase => " 📗 ",
            MouseTool::Paintbucket => " 💦 ",
            MouseTool::AddVertex => " ±v ",
            MouseTool::DragVertex(_) => panic!("this is menu-wise only a subvariant of AddVertex."),
            MouseTool::AddEdge(_, _) => " ±e ",
        }
    }

    fn same_tool(self, other: Self) -> bool {
        match (self, other) {
            (Self::AddEdge(_, _), Self::AddEdge(_, _)) => true,
            (Self::AddVertex | Self::DragVertex(_), Self::AddVertex | Self::DragVertex(_)) => true,
            _ => self == other,
        }
    }

    fn what(self) -> &'static str {
        match self {
            MouseTool::Drag => "move pieces ([E] + [1])",
            MouseTool::Draw => {
                "draw ([E] + [2])\n\
                regardless of the currently selected tool,\n\
                the vertex closest to the mouse cursor can be\n\
                added to the active layer with [m] or removed with [n]."
            },
            MouseTool::Erase => {
                "erase ([E] + [3])\n\
                regardless of the currently selected tool,\n\
                the vertex closest to the mouse cursor can be\n\
                added to the active layer with [m] or removed with [n]."
            },
            MouseTool::Paintbucket => {
                "paint bucket ([E] + [4])\n\
                different color layers don't interact with each other.\n\
                clicking on a marked component removes the component."
            },
            MouseTool::AddVertex => {
                "add vertex to graph ([E] + [5])\n\
                [shift] + [click] removes vertex.\n\
                [ctrl] + dragging with left mouse button moves vertex"
            },
            MouseTool::DragVertex(_) => panic!("this is menu-wise only a subvariant of AddVertex."),
            MouseTool::AddEdge(_, _) => {
                "add edge to graph ([E] + [6])\n\
                [shift] + [click] removes edge.\n\
                [ctrl] + repeated [click] for chaining edges."
            },
        }
    }

    pub fn used_for_drawing(&self) -> bool {
        [Self::Draw, Self::Erase, Self::Paintbucket].contains(self)
    }

    pub fn used_for_building(&self) -> bool {
        matches!(
            self,
            Self::AddVertex | Self::AddEdge(_, _) | Self::DragVertex(_)
        )
    }

    pub fn tools_for(shape: &graph::Shape) -> &[Self] {
        if matches!(shape, graph::Shape::Custom(_)) {
            &const {
                [
                    MouseTool::Drag,
                    MouseTool::Draw,
                    MouseTool::Erase,
                    MouseTool::Paintbucket,
                    MouseTool::AddVertex,
                    MouseTool::AddEdge(false, None),
                ]
            }
        } else {
            &const {
                [
                    MouseTool::Drag,
                    MouseTool::Draw,
                    MouseTool::Erase,
                    MouseTool::Paintbucket,
                ]
            }
        }
    }

    /// input is old self, result new one. updating stored information must be done elsewhere
    pub fn draw_buttons(self, map_shape: &graph::Shape, ui: &mut Ui) -> Self {
        let mut new = self;
        let buttons = Self::tools_for(map_shape);
        ui.horizontal(|ui| {
            for &t in buttons {
                let button = egui::Button::new(t.symbol()).selected(self.same_tool(t));
                if ui.add(button).on_hover_text(t.what()).clicked() {
                    new = t;
                }
            }
        });
        new
    }
}

pub struct Info {
    pub tool: MouseTool,

    ///remembers all vertices currently colored by `VertexColorInfo` of `self.options`
    currently_marked: Vec<bool>,

    //state kept for each node in map
    cop_hull_data: graph::CopsHull,
    escapable: graph::EscapableNodes,
    escapable_grid: graph::EscapableDirections,
    dilemma: graph::DilemmaNodes,
    fog_state: graph::fog::GameSates,

    /// elementwise minimum of `.distance` of active cops in `self.characters`
    min_cop_dist: Vec<isize>,
    /// elementwise maximum of `.distance` of active cops in `self.characters`
    max_cop_dist: Vec<isize>,
    /// the distance of each vertex to the current robber position, except cop vertices must be avoided.
    robber_dist_avoid_cops: Vec<isize>,
    /// outside hull interieur == -min_cop_dist, then expanded into interieur via [`EdgeList::calc_distances_to`]
    /// the robber can escape lazy cops on a continuous hull, if cop_advantage on robber's position is <= -2
    /// as a cop's position has value 0 and a cops neighbors value >= -1.
    /// as it turns out, values <= -2 are found at exactly those vertices,
    /// which are contained in "winning stage II vertices" defined in the thesis.
    cop_advantage: Vec<isize>,
    pub manual_markers: ManualMarkers,

    /// this is only used as intermediary variable during computations.
    /// to not reallocate between frames/ algorithms, the storage is kept and passed to where needed.
    pub queue: VecDeque<usize>,

    pub characters: character::State,

    options: Options,
    frame_number: usize,
    last_change_frame: usize,

    worker: BruteforceComputationState,

    take_tikz_screenshot: bool,
    take_cetz_screenshot: bool,
    screenshot_name: String,
    last_screenshot: Option<String>,
}

mod storage_keys {
    pub const OPTIONS: &str = "app::info::options";
    pub const CHARACTERS: &str = "app::info::characters";
    pub const MARKED_MANUALLY: &str = "app::info::manually_marked";
}

impl Default for Info {
    fn default() -> Self {
        Self {
            tool: MouseTool::Drag,
            currently_marked: Vec::new(),

            cop_hull_data: graph::CopsHull::new(),
            escapable: graph::EscapableNodes::new(),
            escapable_grid: graph::EscapableDirections::new(),
            dilemma: graph::DilemmaNodes::new(),
            fog_state: graph::fog::GameSates::new(),
            min_cop_dist: Vec::new(),
            max_cop_dist: Vec::new(),
            robber_dist_avoid_cops: Vec::new(),
            cop_advantage: Vec::new(),
            manual_markers: ManualMarkers::new(),

            queue: VecDeque::new(),

            characters: character::State::new(),
            options: DEFAULT_OPTIONS,
            last_change_frame: 0,
            frame_number: 0,

            worker: BruteforceComputationState::new(),

            take_tikz_screenshot: false,
            take_cetz_screenshot: false,
            screenshot_name: String::new(),
            last_screenshot: None,
        }
    }
}

impl Info {
    pub fn save(&mut self, storage: &mut dyn eframe::Storage) {
        use storage_keys::*;
        eframe::set_value(storage, OPTIONS, &self.options);
        eframe::set_value(storage, CHARACTERS, &self.characters);
        let rle_manually = crate::rle::encode(self.manual_markers.curr());
        eframe::set_value(storage, MARKED_MANUALLY, &rle_manually);
    }

    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        use storage_keys::*;
        let characters = load_or(cc.storage, CHARACTERS, character::State::new);
        let rle_manually = load_or(cc.storage, MARKED_MANUALLY, Vec::new);
        let marked_manually = crate::rle::decode(&rle_manually);
        let options = load_or(cc.storage, OPTIONS, || DEFAULT_OPTIONS);

        Self {
            tool: MouseTool::Drag,
            currently_marked: Vec::new(),

            cop_hull_data: graph::CopsHull::new(),
            escapable: graph::EscapableNodes::new(),
            escapable_grid: graph::EscapableDirections::new(),
            dilemma: graph::DilemmaNodes::new(),
            fog_state: graph::fog::GameSates::new(),
            min_cop_dist: Vec::new(),
            max_cop_dist: Vec::new(),
            robber_dist_avoid_cops: Vec::new(),
            cop_advantage: Vec::new(),
            manual_markers: ManualMarkers::new_init(marked_manually),

            queue: VecDeque::new(),

            characters,
            options,
            last_change_frame: 0,
            frame_number: 0,

            worker: BruteforceComputationState::new(),

            take_tikz_screenshot: false,
            take_cetz_screenshot: false,
            screenshot_name: String::new(),
            last_screenshot: None,
        }
    }

    pub fn register_change_now(&mut self) {
        self.last_change_frame = self.frame_number;
    }

    pub fn draw_menu(&mut self, ui: &mut Ui, map: &map::Map, cam: &Camera3D) {
        let options_changed = self.options.draw_menu(ui, map);

        //everything going on here happens on a nother thread -> no need to recompute our data
        //-> no need to log wether something changed
        let fog_sol = {
            let game_type = self.characters.game_type(map);
            self.worker.draw_menu(game_type, ui)
        };
        if let Some(sol) = fog_sol {
            self.characters.load_fog_cleaning_sequence(map, sol);
            self.fog_state.reset();
            let vis = sol.visibility as isize;
            let speed = sol.fog_speed;
            self.fog_state.update(map.edges(), &self.characters, vis, speed);
        }

        let characters_changed = self.characters.draw_menu(
            ui,
            &mut self.options.character_style,
            map,
            cam,
            &mut self.queue,
        ) || fog_sol.is_some();
        if characters_changed {
            self.tool = MouseTool::Drag;
        }
        if options_changed || characters_changed {
            self.register_change_now();
        }

        ui.collapsing("📷 Screenshots", |ui| {
            if NATIVE {
                ui.horizontal(|ui| {
                    ui.label("Name: ");
                    ui.text_edit_singleline(&mut self.screenshot_name);
                });
            }
            ui.horizontal(|ui| {
                ui.label("Take Screenshot: ");
                self.take_tikz_screenshot = ui.button("TikZ").clicked();
                self.take_cetz_screenshot = ui.button("CeTZ").clicked();
            });
            if let Some(last) = &self.last_screenshot {
                crate::app::menu_button_closing_outside(ui, "view last screenshot", |ui| {
                    egui::ScrollArea::vertical().show(ui, |ui| {
                        let mono = egui::RichText::from(last).monospace();
                        let label = egui::Label::new(mono);
                        ui.add(label.wrap_mode(egui::TextWrapMode::Extend));
                    });
                });
            } else {
                ui.add_enabled(false, egui::Button::new("view last screenshot"));
            }
            ui.add_space(5.0);
        });
    }

    fn change_tool_to(&mut self, new: MouseTool) {
        if new != self.tool && new.used_for_drawing() {
            self.options.show_manual_marker_window = true;
        }
        self.tool = new;
    }

    pub fn draw_mouse_tool_controls(&mut self, ui: &mut Ui, map_shape: &graph::Shape) {
        let custom_shape = matches!(map_shape, graph::Shape::Custom(_));
        if !custom_shape && !self.tool.used_for_drawing() {
            self.tool = MouseTool::Drag;
        }
        let new = self.tool.draw_buttons(map_shape, ui);
        self.change_tool_to(new);
    }

    pub fn draw_windows(&mut self, ctx: &egui::Context) {
        let automatic_shown = self.options.vertex_color_info() != VertexColorInfo::None;
        let mut new_tool = self.tool;
        egui::Window::new("Manual Markers")
            .open(&mut self.options.show_manual_marker_window)
            .constrain_to(ctx.content_rect())
            .auto_sized()
            .show(ctx, |ui| {
                new_tool = new_tool.draw_buttons(&graph::Shape::SingleVertex, ui);
                self.manual_markers.draw_selection_window_contents(
                    ui,
                    &mut self.options.manual,
                    automatic_shown,
                    &self.currently_marked,
                );
            });
        self.change_tool_to(new_tool);
    }

    fn police_strat<'a>(&'a self, map: &map::Map) -> Option<bf::CopStrategyRef<'a>> {
        let game_type = self.characters.game_type(map);
        self.worker.police_strat_for(&game_type)
    }

    fn update_min_cop_dist(&mut self, edges: &EdgeList) {
        let mut min_cop_dist = std::mem::take(&mut self.min_cop_dist);
        min_cop_dist.clear();
        min_cop_dist.resize(edges.nr_vertices(), isize::MAX);
        let mut active_cops = self.characters.active_cops();
        if let Some(cop) = active_cops.next() {
            min_cop_dist.clone_from_slice(cop.dists());
        }
        for cop in active_cops {
            for (this, curr_min) in izip!(cop.dists(), &mut min_cop_dist) {
                if this < curr_min {
                    *curr_min = *this;
                }
            }
        }
        self.min_cop_dist = min_cop_dist;
    }

    fn update_max_cop_dist(&mut self, edges: &EdgeList) {
        let mut max_cop_dist = std::mem::take(&mut self.max_cop_dist);
        max_cop_dist.clear();
        max_cop_dist.resize(edges.nr_vertices(), isize::MIN);
        let mut active_cops = self.characters.active_cops();
        if let Some(cop) = active_cops.next() {
            max_cop_dist.clone_from_slice(cop.dists());
        }
        for cop in active_cops {
            for (this, curr_max) in izip!(cop.dists(), &mut max_cop_dist) {
                if this > curr_max {
                    *curr_max = *this;
                }
            }
        }
        self.max_cop_dist = max_cop_dist;
    }

    fn update_robber_dist_avoid_cops(&mut self, edges: &EdgeList) {
        let dists = &mut self.robber_dist_avoid_cops;
        dists.clear();
        dists.resize(edges.nr_vertices(), isize::MAX);

        let Some(robber) = self.characters.active_robber() else {
            return;
        };
        let robber_v = robber.last_resting_vertex();
        let active_cops = self.characters.active_cops().map(Character::vertex).collect_vec();

        self.queue.clear();
        self.queue.push_back(robber_v);
        dists[robber_v] = 0;
        let select = |v, dists: &[_], new_dist| !active_cops.contains(&v) && dists[v] > new_dist;
        edges.calc_distances_to_with(dists, select, &mut self.queue);
    }

    /// this is not a direct implementation of the characterisation of
    /// "winning stage II vertices" given in the thesis,
    /// but instead an equilavent formulation which gives rise to a linear time algorithm:
    /// the function `f: vertices -> N` is computed as follows.
    ///
    /// ```compile_fail (this is pseudocode)
    /// f(v) := if not v in cop hull interior {
    ///     -min dist(v, cop) over all cops
    /// } else {
    ///     (min f(u) over all u neighbors of v) + 1
    /// }
    /// ```
    fn update_cop_advantage(&mut self, edges: &EdgeList) {
        assert_eq!(edges.nr_vertices(), self.cop_hull_data.hull().len());
        assert_eq!(edges.nr_vertices(), self.min_cop_dist.len());

        self.cop_advantage.clear();
        self.cop_advantage.resize(edges.nr_vertices(), isize::MAX);
        self.queue.clear();

        let iter = izip!(
            0..,
            self.cop_hull_data.hull(),
            self.cop_advantage.iter_mut(),
            self.min_cop_dist.iter(),
        );
        for (v, &hull, adv, &cop_dist) in iter {
            if hull.on_boundary() {
                self.queue.push_back(v);
            }
            if !hull.in_interieur() {
                *adv = -cop_dist;
            }
        }
        edges.calc_distances_to(&mut self.queue, &mut self.cop_advantage);
    }

    fn update_convex_cop_hull(&mut self, con: &DrawContext<'_>) {
        debug_assert_eq!(con.positions.len(), self.min_cop_dist.len());
        // the vertex furthest from any cop may be a bad guess for a vertex outside the cops convex hull,
        // but only if the cops are really spread out.
        let Some((furthest_vertex, _)) =
            izip!(0.., &self.min_cop_dist).max_by_key(|(_, dist)| **dist)
        else {
            return;
        };

        self.cop_hull_data.update(
            self.characters.cops(),
            con.edges,
            &mut self.queue,
            std::slice::from_ref(&furthest_vertex),
            &self.min_cop_dist,
        );
    }

    fn update_escapable(&mut self, con: &DrawContext<'_>) {
        self.escapable.update(
            con.map.shape(),
            self.characters.cops(),
            &self.cop_hull_data,
            con.edges,
            &mut self.queue,
        );
    }

    fn update_escapable_grid(&mut self, con: &DrawContext<'_>) {
        let active_cops = self.characters.active_cops().collect_vec();
        self.escapable_grid.update(
            con.map.data(),
            &mut self.queue,
            &self.cop_hull_data,
            &active_cops,
        );
    }

    fn update_dilemma(&mut self, con: &DrawContext<'_>) {
        self.dilemma.update(
            con.edges,
            self.cop_hull_data.hull(),
            &self.escapable_grid,
            &mut self.queue,
            self.characters.active_cops(),
        );
    }

    fn update_fog(&mut self, con: &DrawContext<'_>, fog_params: bf::FogParams) {
        self.fog_state.update(
            con.edges,
            &self.characters,
            fog_params.visibility as isize,
            fog_params.fog_speed,
        );
    }

    pub fn adjust_to_new_map(&mut self, map: &Embedding3D) {
        for ch in self.characters.all_mut() {
            ch.adjust_to_new_map(map, &mut self.queue);
        }

        let nr_vertices = map.nr_vertices();
        if self.manual_markers.curr().len() != nr_vertices {
            self.characters.forget_move_history();
            self.manual_markers.update_len(nr_vertices, map.shape());
        }
        self.register_change_now();
    }

    /// recomputes everything
    pub fn definitely_update(&mut self, con: &DrawContext<'_>, fog_params: bf::FogParams) {
        self.update_min_cop_dist(con.edges);
        self.update_max_cop_dist(con.edges);
        self.update_convex_cop_hull(con);
        self.update_escapable(con);
        self.update_escapable_grid(con);
        self.update_dilemma(con);
        self.update_cop_advantage(con.edges);
        self.update_fog(con, fog_params);
        self.update_robber_dist_avoid_cops(con.edges);
    }

    /// recomputes only things currently shown or required by things currently shown
    /// and only if something relevant (e.g. a cop's position) changed
    fn maybe_update(&mut self, con: &DrawContext<'_>, fog_params: bf::FogParams) {
        use VertexColorInfo as Color;
        use VertexSymbolInfo as Symbol;

        let nr_vertices = con.edges.nr_vertices();
        let cop_moved = self.characters.cop_changed;
        let character_moved = self.characters.robber_changed || cop_moved;

        let color = self.options.vertex_color_info();
        let symbol = self.options.vertex_number_info();
        let show_debug = matches!(color, Color::Debugging) || matches!(symbol, Symbol::Debugging);

        debug_assert_eq!(self.cop_advantage.len(), nr_vertices);
        let update_cop_advantage = show_debug
            || matches!(color, Color::Escape1)
            || matches!(symbol, Symbol::RobberAdvantage);

        debug_assert_eq!(self.escapable.escapable().len(), nr_vertices);
        let update_escapable =
            show_debug || matches!(color, Color::Escape2) || matches!(symbol, Symbol::Escape2);

        debug_assert_eq!(self.dilemma.overlap.len(), nr_vertices);
        let update_dilemma = show_debug
            || matches!(color, Color::Escape3Grid | Color::Escape23Grid)
            || matches!(symbol, Symbol::Escape3Grid | Symbol::Escape23Grid);

        debug_assert_eq!(self.escapable_grid.esc_directions.len(), nr_vertices);
        let update_esc_grid = show_debug
            || update_dilemma
            || matches!(
                color,
                Color::Escape2Grid | Color::Escape2 | Color::EscapeConeGrid
            )
            || matches!(
                symbol,
                Symbol::Escape2Grid | Symbol::Escape2 | Symbol::EscapeConeGrid
            );

        debug_assert_eq!(self.cop_hull_data.hull().len(), nr_vertices);
        let update_hull = show_debug
            || update_cop_advantage
            || update_escapable
            || update_esc_grid
            || matches!(
                color,
                Color::SafeOutside
                    | Color::SafeBoundary
                    | Color::ConvexHull
                    | Color::ConvexHullBorder
            );

        debug_assert_eq!(self.min_cop_dist.len(), nr_vertices);
        let update_min_cop_dist = show_debug
            || update_hull
            || update_dilemma
            || matches!(
                color,
                Color::MinCopDist | Color::NearNodes | Color::CopsVoronoi
            )
            || symbol == Symbol::MinCopDist;

        debug_assert_eq!(self.max_cop_dist.len(), nr_vertices);
        let update_max_cop_dist = show_debug
            || self.options.vertex_number_info() == Symbol::MaxCopDist
            || color == Color::MaxCopDist;

        let update_robber_dist_avoid_cops = symbol == Symbol::RobberDistAvoidCops
            || symbol == Symbol::BruteforceCopsEnergyRobberTime
            || (color == Color::BruteForceRes
                && matches!(
                    self.characters.robber_rules(),
                    bf::DynRobberRules::Energy(_)
                ));

        if cop_moved && update_max_cop_dist {
            self.update_max_cop_dist(con.edges);
        }
        if cop_moved && update_min_cop_dist {
            self.update_min_cop_dist(con.edges);
        }
        if cop_moved && update_hull {
            self.update_convex_cop_hull(con);
        }
        if cop_moved && update_escapable {
            self.update_escapable(con);
        }
        if cop_moved && update_esc_grid {
            self.update_escapable_grid(con);
        }
        if cop_moved && update_dilemma {
            self.update_dilemma(con);
        }
        if cop_moved && update_cop_advantage {
            self.update_cop_advantage(con.edges);
        }
        if character_moved && self.options.vertex_color_info() == Color::Fog {
            self.update_fog(con, fog_params);
        }
        if character_moved && update_robber_dist_avoid_cops {
            self.update_robber_dist_avoid_cops(con.edges);
        }
    }

    fn take_screenshot(&mut self, con: &DrawContext<'_>) {
        if !self.take_tikz_screenshot && !self.take_cetz_screenshot {
            return;
        }
        let is_tikz = self.take_tikz_screenshot;
        let header = {
            let shape = con.map.shape().variant_string();
            let res = con.map.shape().resolution();
            let color_info = self.options.vertex_color_info().name_str();
            let number_info = self.options.vertex_number_info().name_str();
            let cam_x = con.cam().position.x;
            let cam_y = con.cam().position.y;
            let angle = con.cam().z_angle();
            let zoom = con.cam().zoom;

            let vertex_str = |c: &Character| c.vertex().to_string();
            let active_police_vertices = {
                let active = self.characters.active_cops();
                let vertices = active.map(vertex_str).collect_vec();
                let nr_seps = vertices.len().saturating_sub(1);
                let seps = std::iter::repeat_n(", ".to_string(), nr_seps);
                String::from_iter(vertices.into_iter().interleave(seps))
            };
            let inactive_police_vertices = {
                let inactive = self.characters.cops().iter().filter(|c| !c.is_active());
                let vertices = inactive.map(vertex_str).collect_vec();
                let nr_seps = vertices.len().saturating_sub(1);
                let seps = std::iter::repeat_n(", ".to_string(), nr_seps);
                String::from_iter(vertices.into_iter().interleave(seps))
            };
            let robber_vertex =
                self.characters.all().next().map_or("<None>".to_string(), vertex_str);

            let comment = if is_tikz { "% " } else { "//" };
            format!(
                "\n\
                {comment} shape: {shape}\n\
                {comment} resolution: {res}\n\
                {comment} shown vertex set: {color_info}\n\
                {comment} shown vertex symbols: {number_info}\n\
                {comment} camera position: ({cam_x}, {cam_y}) angle: {angle} zoom: {zoom}\n\
                {comment} aktive cop positions: [{active_police_vertices}]\n\
                {comment} inactive cop positions: [{inactive_police_vertices}]\n\
                {comment} robber position: {robber_vertex}\n\
                \n\
                \n"
            )
        };

        use super::{cetz::CetzPicture, tikz::TikzPicture};
        let mut screenshot = String::new();
        if is_tikz {
            let emoji_map = character::emojis_as_latex_commands();
            let tikz = TikzPicture::draw(header, &con.painter, *con.screen(), emoji_map);
            tikz.write_into(&mut screenshot);
        } else {
            let cetz = CetzPicture::draw(header, &con.painter, *con.screen());
            cetz.write_into(&mut screenshot);
        };
        self.last_screenshot = Some(screenshot);

        if !NATIVE {
            return;
        }

        let file_name = {
            let name = &self.screenshot_name[..];
            let file_end = if is_tikz { "tex" } else { "typ" };
            if name.is_empty() {
                use chrono::{Datelike, Local, Timelike};
                let now = Local::now();
                let date = now.date_naive();
                let date_str = format!("{}-{}-{}", date.year(), date.month(), date.day());
                let time = now.time();
                let time_str = format!("{}-{}-{}", time.hour(), time.minute(), time.second());
                std::path::PathBuf::from(format!("screenshots/{date_str}--{time_str}.{file_end}"))
            } else {
                std::path::PathBuf::from(format!("screenshots/{name}.{file_end}",))
            }
        };
        let mut file = match std::fs::File::create(&file_name) {
            Ok(f) => f,
            Err(e) => {
                println!("{e}");
                return;
            },
        };
        let raw_bytes = self.last_screenshot.as_ref().unwrap().as_bytes();
        file.write_all(raw_bytes).ok();
    }

    #[must_use]
    fn process_shortcuts(&mut self, ui: &mut Ui, con: &DrawContext<'_>) -> bool {
        enum Action {
            Undo,
            Redo,
            OptimalStep,
            PatternMove,
            None,
        }
        let consume_shortcut = || {
            use crate::app::shortcuts::*;
            ui.input_mut(|info| match () {
                () if info.consume_shortcut(&UNDO) => Action::Undo,
                () if info.consume_shortcut(&REDO) => Action::Redo,
                () if info.consume_shortcut(&DO_PATTERN_MOVE) => Action::PatternMove,
                () if info.consume_shortcut(&DO_OPTIMAL_MOVE) => Action::OptimalStep,
                _ => Action::None,
            })
        };
        if self.tool == MouseTool::Drag {
            match consume_shortcut() {
                Action::Undo => {
                    self.characters.undo_move(con.edges, con.positions, &mut self.queue)
                },
                Action::Redo => {
                    self.characters.redo_move(con.edges, con.positions, &mut self.queue)
                },
                Action::PatternMove => {
                    self.characters
                        .continue_move_pattern(con.edges, con.positions, &mut self.queue)
                },
                Action::OptimalStep => {
                    let game_type = self.characters.game_type(con.map);
                    if let Some(strat) = self.worker.police_strat_for(&game_type) {
                        self.characters.make_optimal_step(strat, con, &mut self.queue);
                    }
                },
                _ => return false,
            };
            return true;
        } else if self.tool.used_for_drawing() {
            match consume_shortcut() {
                Action::Undo => self.manual_markers.undo(),
                Action::Redo => self.manual_markers.redo(),
                _ => {},
            }
        } else {
            // this is handled in Map::modify_custom_graph,
            // because there we can still modify the graph.
            debug_assert!(self.tool.used_for_building());
        }
        false
    }

    pub fn process_general_input(&mut self, ui: &mut Ui, con: &DrawContext<'_>) {
        use egui::{Key, PointerButton};
        let tool = self.tool;
        let mut change = false;
        change |= self.process_shortcuts(ui, con);

        let held_key = ui.input(|info| {
            if info.key_pressed(Key::F3) {
                self.characters.show_allowed_next_steps ^= true;
            }
            if info.key_pressed(Key::F4) {
                self.characters.show_past_steps ^= true;
            }

            let pointer_pos = info.pointer.latest_pos()?;
            if !con.response.contains_pointer() {
                return None;
            }

            if info.key_pressed(Key::F2) {
                let (v, dist) = con.find_closest_vertex(pointer_pos);
                if dist <= 25.0 * con.scale {
                    if !self.characters.remove_cop_at_vertex(v) {
                        self.characters.new_character_at(pointer_pos, &con.cam);
                    }
                    change = true;
                }
            }

            let mouse_down = info.pointer.button_down(PointerButton::Primary);
            if tool == MouseTool::Draw && mouse_down || info.key_pressed(Key::M) {
                self.manual_markers.add_at(pointer_pos, con);
            }
            if tool == MouseTool::Erase && mouse_down || info.key_pressed(Key::N) {
                self.manual_markers.remove_at(pointer_pos, con);
            }
            if tool == MouseTool::Paintbucket
                && info.pointer.button_released(PointerButton::Primary)
            {
                self.manual_markers.paint_bucket_at(pointer_pos, con, &mut self.queue);
            }

            if self.options.vertex_color_info() == VertexColorInfo::Fog
                && info.modifiers.shift
                && info.key_pressed(Key::T)
            {
                let active_mask = 1u8 << self.manual_markers.active_bit;
                let is_colored = |&marker: &u8| (marker & active_mask) != 0;
                let new_fog = self.manual_markers.curr().iter().map(is_colored);
                self.fog_state.set_to(new_fog);
            }

            const NUMS: [Key; 8] = {
                use egui::Key::*;
                [Num1, Num2, Num3, Num4, Num5, Num6, Num7, Num8]
            };
            if info.key_down(Key::Q) {
                for (n, &key) in izip!(2.., &NUMS[..6]) {
                    if info.key_pressed(key) {
                        self.options.last_selected_vertex_color_infos[..n].rotate_right(1);
                        change = true;
                    }
                }
                return Some(Key::Q);
            }
            if info.key_down(Key::W) {
                for (n, &key) in izip!(2.., &NUMS[..6]) {
                    if info.key_pressed(key) {
                        self.options.last_selected_vertex_number_infos[..n].rotate_right(1);
                        change = true;
                    }
                }
                return Some(Key::W);
            }
            if info.key_down(Key::F) {
                for (n, key) in izip!(0.., NUMS) {
                    if info.key_pressed(key) {
                        self.manual_markers.active_bit = n;
                    }
                }
                return Some(Key::F);
            }
            if info.key_down(Key::E) {
                let tools = MouseTool::tools_for(con.map.shape());
                let keys = &NUMS[..tools.len()];
                for (&new_tool, &key) in izip!(tools, keys) {
                    if info.key_pressed(key) {
                        if new_tool == tool && new_tool == MouseTool::Drag {
                            self.options.show_manual_marker_window ^= true;
                        }
                        self.change_tool_to(new_tool);
                    }
                }
                return Some(Key::E);
            }
            None
        });

        if let Some(key) = held_key {
            let id = egui::Id::unique((&self.options as *const _, "tooltip-fast-switch"));
            let anchor = if ui.input(|info| info.pointer.has_pointer()) {
                egui::PopupAnchor::Pointer
            } else {
                egui::PopupAnchor::Position(ui.ctx().content_rect().center())
            };
            egui::Tooltip::always_open(ui.ctx().clone(), ui.layer_id(), id, anchor).show(|ui| {
                let opts = &self.options;
                let add_nonwrapped = |ui: &mut Ui, txt| {
                    ui.add(Label::new(txt).extend());
                };
                match key {
                    Key::Q => {
                        let last_infos = &opts.last_selected_vertex_color_infos;
                        for (n, info) in izip!(0.., last_infos) {
                            let s = info.name_str();
                            if n == 0 {
                                add_nonwrapped(ui, s.to_string());
                                ui.separator();
                            } else {
                                add_nonwrapped(ui, format!("{n}: {s}"));
                            }
                        }
                    },
                    Key::W => {
                        let last_infos = &opts.last_selected_vertex_number_infos;
                        for (n, info) in izip!(0.., last_infos) {
                            let s = info.name_str();
                            if n == 0 {
                                add_nonwrapped(ui, s.to_string());
                                ui.separator();
                            } else {
                                add_nonwrapped(ui, format!("{n}: {s}"));
                            }
                        }
                    },
                    Key::F => {
                        const SIZE: Vec2 = Vec2::new(28.0, 14.0); //14.0 is default text size
                        for (n, &c) in izip!(1.., &opts.manual.colors) {
                            ui.horizontal(|ui| {
                                add_nonwrapped(ui, format!("{n}: "));
                                egui::color_picker::show_color(ui, c, SIZE);
                                if n - 1 == self.manual_markers.active_bit {
                                    add_nonwrapped(ui, String::from("⬅"));
                                }
                            });
                        }
                    },
                    Key::E => {
                        ui.add(Label::new(egui::RichText::new(tool.symbol()).size(30.0)).extend());
                    },
                    _ => unreachable!(),
                }
            });
        }
        if change {
            self.register_change_now();
        }
    }

    fn draw_vertices(&self, con: &DrawContext<'_>) {
        if !self.options.draw_vertices && !con.map.shape().is_pure_custom() {
            return;
        }
        let size = 4.0 * con.scale * self.options.vertex_style.size;
        let color = self.options.vertex_style.colors[0];
        for (&vis, &pos) in izip!(con.visible, con.positions) {
            if vis {
                let draw_pos = con.cam().transform(pos);
                let marker_circle = egui::Shape::circle_filled(draw_pos, size, color);
                con.painter.add(marker_circle);
            }
        }
    }

    fn draw_green_circles(&mut self, ui: &Ui, con: &DrawContext<'_>) {
        let dark = ui.global_style().visuals.dark_mode;
        let colors = if dark {
            &color::DARK_MARKER_COLORS_F32
        } else {
            &color::BRIGHT_MARKER_COLORS_F32
        };
        let u32_mask = if self.options.shown_u32_bit > 0 {
            1u32 << (self.options.shown_u32_bit - 1)
        } else {
            u32::MAX
        };

        self.currently_marked.clear();
        self.currently_marked.resize(con.edges.nr_vertices(), false);
        let utils_iter = izip!(&mut self.currently_marked, con.positions, con.visible);

        let size = 12.0 * self.options.automatic_marker_style.size * con.scale;
        let draw_circle_at = |pos, color| {
            let draw_pos = con.cam().transform(pos);
            let marker_circle = egui::Shape::circle_filled(draw_pos, size, color);
            con.painter.add(marker_circle);
        };
        macro_rules! draw_if {
            ($cond:expr, $util:expr, $f_color:expr) => {
                if $cond {
                    let (re, &pos, &vis) = $util;
                    *re = true;
                    if vis {
                        let color = $f_color;
                        draw_circle_at(pos, color());
                    }
                }
            };
            ($cond:expr, $util:expr) => {
                let c = self.options.automatic_marker_style.colors[0];
                draw_if!($cond, $util, || c);
            };
        }
        match self.options.vertex_color_info() {
            VertexColorInfo::NearNodes => {
                if let Some(r) = self.characters.active_robber() {
                    for (r_dist, c_dist, util) in izip!(r.dists(), &self.min_cop_dist, utils_iter) {
                        draw_if!(r_dist < c_dist, util);
                    }
                }
            },
            VertexColorInfo::ConvexHull => {
                for (&in_hull, util) in izip!(self.cop_hull_data.hull(), utils_iter) {
                    draw_if!(in_hull.contained(), util);
                }
            },
            VertexColorInfo::ConvexHullBorder => {
                let color = self.options.automatic_marker_style.colors[0];
                for segment in self.cop_hull_data.safe_boundary_parts() {
                    for &v in segment {
                        self.currently_marked[v] = true;
                        if con.visible[v] {
                            draw_circle_at(con.positions[v], color);
                        }
                    }
                }
            },
            VertexColorInfo::Escape1 => {
                for (&adv, &hull, util) in
                    izip!(&self.cop_advantage, self.cop_hull_data.hull(), utils_iter)
                {
                    draw_if!(hull.contained() && adv < -1, util);
                }
            },
            VertexColorInfo::RobberDist => {
                if let Some(r) = self.characters.active_robber() {
                    let bnd = self.options.marked_robber_dist;
                    for (&dist, util) in izip!(r.dists(), utils_iter) {
                        draw_if!(dist == bnd, util);
                    }
                }
            },
            VertexColorInfo::MinCopDist => {
                for (&dist, util) in izip!(&self.min_cop_dist, utils_iter) {
                    draw_if!(dist == self.options.marked_cop_dist, util);
                }
            },
            VertexColorInfo::MaxCopDist => {
                for (&dist, util) in izip!(&self.max_cop_dist, utils_iter) {
                    draw_if!(dist == self.options.marked_cop_dist, util);
                }
            },
            VertexColorInfo::AnyCopDist => {
                let active_dists =
                    self.characters.active_cops().map(Character::dists).collect_vec();
                for (v, util) in izip!(0.., utils_iter) {
                    let mut any_picked = false;
                    let picked = active_dists.iter().map(|d| {
                        let res = d[v] == self.options.marked_cop_dist;
                        any_picked |= res;
                        res
                    });
                    //caution: don't evaluate color lazily, else `any_picked` is always false.
                    let color = color::blend_picked(colors, picked);
                    draw_if!(any_picked, util, || color);
                }
            },
            VertexColorInfo::Escape2 => {
                let escs = if self.escapable_grid.graph.represents_current_map {
                    &self.escapable_grid.esc_components[..]
                } else {
                    self.escapable.escapable()
                };
                for (&esc, util) in izip!(escs, utils_iter) {
                    let masked_esc = esc & u32_mask;
                    let color = || color::u32_marker_color(masked_esc, colors);
                    draw_if!(masked_esc != 0, util, color);
                }
            },
            VertexColorInfo::Escape2Grid => {
                let sat = if dark { 750 } else { 350 };
                let colors = color::sample_color_wheel::<6>(sat, 4);
                let shown = self.options.shown_escape_directions;
                for (&esc, util) in izip!(&self.escapable_grid.esc_directions, utils_iter) {
                    let esc_shown = esc.0 & shown;
                    let color = || color::u8_marker_color(esc_shown, &colors);
                    draw_if!(esc_shown != 0, util, color);
                }
            },
            VertexColorInfo::EscapeConeGrid => {
                let sat = if dark { 750 } else { 350 };
                let colors = color::sample_color_wheel::<6>(sat, 4);
                let shown = self.options.shown_escape_directions;
                for (&esc_cone, &esc, &h, util) in izip!(
                    &self.escapable_grid.cone_esc_directions,
                    &self.escapable_grid.esc_directions,
                    self.cop_hull_data.hull(),
                    utils_iter
                ) {
                    let esc_shown = (if h.contained() { esc_cone.0 } else { esc.0 }) & shown;
                    let color = || color::u8_marker_color(esc_shown, &colors);
                    draw_if!(esc_shown != 0, util, color);
                }
            },
            VertexColorInfo::Escape3Grid => {
                for (&esc, util) in izip!(&self.dilemma.dilemma_regions, utils_iter) {
                    let masked_esc = esc & u32_mask;
                    let color = || color::u32_marker_color(masked_esc, colors);
                    draw_if!(masked_esc != 0, util, color);
                }
            },
            VertexColorInfo::Escape23Grid => {
                let sat = if dark { 750 } else { 350 };
                let colors = color::sample_color_wheel::<6>(sat, 4);
                let shown = self.options.shown_escape_directions;
                for (&esc, util) in izip!(&self.dilemma.all_dirs, utils_iter) {
                    let esc_shown = esc.0 & shown;
                    let color = || color::u8_marker_color(esc_shown, &colors);
                    draw_if!(esc_shown != 0, util, color);
                }
            },
            VertexColorInfo::BruteForceRes => {
                use bf::Outcome::RobberWins;
                let game_type = self.characters.game_type(con.map);
                if let Some(RobberWins(data)) = self.worker.robber_strat_for(&game_type)
                    && let Some(cops) = self.characters.raw_cops()
                {
                    let safe_vertices = data.safe_vertices(cops);
                    for (safe, util) in izip!(safe_vertices, utils_iter) {
                        draw_if!(safe, util);
                    }
                } else if let Some(data) = &self.worker.energy_strat_for(&game_type)
                    && let Some(cops) = self.characters.raw_cops()
                    && let Some(bank) = self.characters.maybe_curr_robber_energy()
                {
                    let params = self.characters.energy_params();
                    let safe_vertices = data.safe_vertex_energies(cops);
                    let dists = &self.robber_dist_avoid_cops;
                    for (required_bank, &dist, util) in izip!(safe_vertices, dists, utils_iter) {
                        let route_cost = (dist as usize).saturating_mul(params.energy_per_step);
                        let bank_left = bank.checked_sub(route_cost);
                        draw_if!(Some(required_bank as usize) <= bank_left, util);
                    }
                }
            },
            VertexColorInfo::VertexEquivalenceClasses => {
                if let SymGroup::Explicit(equiv) = con.sym_group() {
                    for (&repr, &pos, &vis) in
                        izip!(equiv.vertex_representatives(), con.positions, con.visible)
                    {
                        if vis {
                            //every (visible) vertex is marked, no need to record this.
                            let color = colors[repr % colors.len()].into();
                            draw_circle_at(pos, color);
                        }
                    }
                }
            },
            VertexColorInfo::RobberVertexClass => {
                if let (Some(r), SymGroup::Explicit(sym)) =
                    (self.characters.active_robber(), con.sym_group())
                {
                    let v0 = r.vertex();
                    for auto in sym.all_automorphisms() {
                        let sym_v = auto.apply_forward(v0);
                        self.currently_marked[sym_v] = true;
                        if con.visible[sym_v] {
                            let sym_pos = con.positions[sym_v];
                            draw_circle_at(sym_pos, self.options.automatic_marker_style.colors[0]);
                        }
                    }
                }
            },
            VertexColorInfo::CopsRotatedToEquivalence => {
                if let Some(mut cops) = self.characters.raw_cops() {
                    let rotated = con.sym_group().to_representative(&mut cops);
                    for &v in &rotated[..] {
                        self.currently_marked[v] = true;
                        let pos = con.positions[v];
                        if con.visible[v] {
                            draw_circle_at(pos, self.options.automatic_marker_style.colors[0]);
                        } else {
                            //only draw half size
                            let draw_pos = con.cam().transform(pos);
                            let marker_circle = egui::Shape::circle_filled(
                                draw_pos,
                                con.scale * 3.0,
                                self.options.automatic_marker_style.colors[0],
                            );
                            con.painter.add(marker_circle);
                        }
                    }
                }
            },
            VertexColorInfo::RobberCone => {
                if let Some(g) = graph::grid::GridGraph::try_from(con.map.data())
                    && let Some(r) = self.characters.active_robber()
                {
                    let robber_coords = g.coordinates_of(r.vertex());
                    let shown = graph::grid::Dirs(self.options.shown_escape_directions);
                    for (v, util) in izip!(0.., utils_iter) {
                        let v_coords = g.coordinates_of(v);
                        let dirs_to_v = (v_coords - robber_coords).dirs(g.norm);
                        draw_if!(shown.intersection(dirs_to_v) == dirs_to_v, util);
                    }
                }
            },
            VertexColorInfo::Debugging => {
                //for &v in self.escapable.inner_connecting_line() {
                //    if con.visible[v] {
                //        self.currently_marked[v] = true;
                //        let pos = con.positions[v];
                //        draw_circle_at(pos, self.options.automatic_marker_color);
                //    }
                //}
                //if let Some(g) = graph::grid::GridGraph::try_from(con.map.data()) {
                //    if let Some(r) = self.characters.active_robber() {
                //        let v = g.coordinates_of(r.vertex());
                //        for (dist, color) in izip!(0.., color::HAND_PICKED_MARKER_COLORS) {
                //            for nxy in g.dist_neighbors_of(v, dist) {
                //                let n = g.index_of(nxy);
                //                if con.visible[n] {
                //                    draw_circle_at(con.positions[n], color);
                //                }
                //            }
                //        }
                //    }
                //}
                for (&esc, util) in izip!(&self.dilemma.overlap, utils_iter) {
                    let color = || color::u32_marker_color(esc, colors);
                    draw_if!(esc != 0, util, color);
                }
            },
            VertexColorInfo::SafeOutside => {
                for (&in_hull, &dist, util) in izip!(
                    self.cop_hull_data.hull(),
                    self.cop_hull_data.dist_to_hull(),
                    utils_iter
                ) {
                    draw_if!(in_hull.outside() && dist >= 2, util);
                }
            },
            VertexColorInfo::SafeBoundary => {
                for (&in_hull, &dist, util) in
                    izip!(self.cop_hull_data.hull(), &self.min_cop_dist, utils_iter)
                {
                    draw_if!(in_hull.on_boundary() && dist >= 2, util);
                }
            },
            VertexColorInfo::CopsVoronoi => {
                let active_dists =
                    self.characters.active_cops().map(Character::dists).collect_vec();

                let base_color = self.options.automatic_marker_style.colors[0];
                let color_3exact = base_color;
                let color_3about = base_color.gamma_multiply(0.85);
                let color_2exact = base_color.gamma_multiply(0.6);
                let color_2about = base_color.gamma_multiply(0.3);
                let choose_color = |w| match w {
                    w if w >= 300 => color_3exact,
                    w if w >= 201 => color_3about,
                    200 => color_2exact,
                    w if w >= 102 => color_3about,
                    _ => color_2about,
                };

                for (v, &min_dist, util) in izip!(0.., &self.min_cop_dist, utils_iter) {
                    // sometimes the change from region "owned" by one cop to region
                    // "owned" by the next happens between vertices.
                    // thus we also look for near misses.
                    let weight: usize = active_dists
                        .iter()
                        .map(|d| match d[v] {
                            n if n == min_dist => 100,
                            n if n == min_dist + 1 => 1,
                            _ => 0,
                        })
                        .sum();
                    draw_if!(weight > 100, util, || choose_color(weight));
                }
            },
            VertexColorInfo::Fog => {
                if let Some(fog) = self.fog_state.curr_fog() {
                    for (&foggy, util) in izip!(fog, utils_iter) {
                        draw_if!(foggy, util);
                    }
                }
            },
            VertexColorInfo::SpecificVertex => {
                if let Some(&pos) = con.positions.get(self.options.specific_shown_vertex) {
                    draw_circle_at(pos, self.options.automatic_marker_style.colors[0]);
                }
            },
            VertexColorInfo::None => {},
        }
    }

    fn draw_numbers(&self, ui: &Ui, con: &DrawContext<'_>) {
        use graph::grid::Dirs;

        let font = egui::FontId::proportional(12.0 * self.options.number_style.size * con.scale);
        let color = if ui.global_style().visuals.dark_mode {
            color::WHITE
        } else {
            color::BLACK
        };
        let draw_text_at = |pos: Pos3, txt: String| {
            if !txt.is_empty() {
                let screen_pos = con.cam().transform(pos);
                let align = egui::Align2::CENTER_CENTER;
                con.painter.text(screen_pos, align, txt, font.clone(), color);
            }
        };
        macro_rules! draw {
            ($iter:expr, $is_shown:expr) => {
                for (val, &pos, &vis) in izip!($iter, con.positions, con.visible) {
                    if vis && $is_shown(&val) {
                        draw_text_at(pos, val.to_string());
                    }
                }
            };
            ($iter:expr) => {
                let show = |_: &_| true;
                draw!($iter, show);
            };
        }
        let draw_isize_slice = |numbers: &[isize]| {
            let show = |&&num: &&_| num != isize::MAX;
            draw!(numbers, show);
        };
        let draw_arrows = |directions: &[Dirs], mask: Dirs| {
            if let Some(g) = graph::grid::GridGraph::try_from(con.map.data()) {
                if g.side_len() < 3 {
                    return;
                }
                let stroke_dirs = {
                    let v0_xy = graph::grid::Coords { x: 1, y: 1 };
                    let v0 = g.unchecked_index_of(v0_xy);
                    let v0_pos = con.cam().transform(con.positions[v0]);
                    g.norm
                        .unit_directions()
                        .iter()
                        .map(|&dir| {
                            let neigh = g.unchecked_index_of(v0_xy + dir);
                            let neigh_pos = con.cam().transform(con.positions[neigh]);
                            (neigh_pos - v0_pos) * 0.35
                        })
                        .collect_vec()
                };
                let stroke_size = 1.85 * con.scale;
                let stroke = egui::Stroke::new(stroke_size, color);
                for (v, &val, &vis) in izip!(0.., directions, con.visible) {
                    let shown_val = val.intersection(mask);
                    if vis && shown_val.nonempty() {
                        let v_pos = con.cam().transform(con.positions[v]);
                        for (mask, &dir) in izip!(Dirs::unit_bits(g.norm), &stroke_dirs) {
                            if mask.intersection(shown_val).nonempty() {
                                super::add_arrow(&con.painter, v_pos, dir, stroke, 2.0);
                            }
                        }
                    }
                }
            }
        };

        match self.options.vertex_number_info() {
            VertexSymbolInfo::Indices => {
                draw!(0..);
            },
            VertexSymbolInfo::BruteforceCopMoves => {
                if let Some(strat) = self.police_strat(con.map)
                    && let Some(cops) = self.characters.raw_cops()
                {
                    let bank = self.characters.maybe_curr_robber_energy().unwrap_or(0);
                    let show = |&m: &_| m != bf::INF_TIME;
                    draw!(strat.times_for(cops, bank), show);
                }
            },
            VertexSymbolInfo::BruteforceCopsEnergyRobberTime => {
                if let Some(strat) = self.police_strat(con.map)
                    && let Some(bank) = self.characters.maybe_curr_robber_energy()
                    && let Some(cops) = self.characters.raw_cops()
                    && let bf::DynRobberRules::Energy(params) = self.characters.robber_rules()
                {
                    let dist_avoid = &self.robber_dist_avoid_cops;
                    for (v, &robber_dist, &pos, &vis) in
                        izip!(0.., dist_avoid, con.positions, con.visible)
                    {
                        let remaining_energy = (robber_dist as usize)
                            .checked_mul(params.energy_per_step)
                            .and_then(|used| bank.checked_sub(used));

                        if vis && let Some(rem_energy) = remaining_energy {
                            let ttl_sym = match strat.time_for(cops, rem_energy, v) {
                                bf::INF_TIME => "♾️".to_string(),
                                ttl => ttl.to_string(),
                            };
                            draw_text_at(pos, ttl_sym);
                        }
                    }
                }
            },
            VertexSymbolInfo::BruteforceRobberEnergy => {
                let game_type = self.characters.game_type(con.map);
                if let Some(strat) = self.worker.energy_strat_for(&game_type)
                    && let Some(cops) = self.characters.raw_cops()
                {
                    let show = |&m: &_| m != bf::INF_ENERGY;
                    draw!(strat.safe_vertex_energies(cops), show);
                }
            },
            VertexSymbolInfo::Debugging => {
                //draw!(self.escapable.owners());
                //draw_arrows(&self.dilemma.shadow_dirs, Dirs(u8::MAX));
                //draw_arrows(&self.escapable_grid.strong_esc_directions, Dirs(u8::MAX));
                let show = |&&num: &&_| num != isize::MIN;
                draw!(&self.dilemma.energy, show);
            },
            VertexSymbolInfo::Escape2 => {
                let escs = if self.escapable_grid.graph.represents_current_map {
                    &self.escapable_grid.esc_components[..]
                } else {
                    self.escapable.escapable()
                };
                draw!(escs.iter().map(|&x| -> String {
                    const NAMES: [char; 32] = [
                        '0', '1', '2', '3', '4', '5', '6', '7', '8', '9', 'A', 'B', 'C', 'D', 'E',
                        'F', 'G', 'H', 'I', 'J', 'K', 'L', 'M', 'N', 'O', 'P', 'Q', 'R', 'S', 'T',
                        'U', 'V',
                    ];
                    izip!(NAMES, 0..)
                        .filter_map(|(name, i)| ((1u32 << i) & x != 0).then_some(name))
                        .collect()
                }));
            },
            VertexSymbolInfo::Escape2Grid => {
                let mask = self.options.shown_escape_directions;
                let directions = &self.escapable_grid.esc_directions;
                draw_arrows(directions, Dirs(mask));
            },
            VertexSymbolInfo::EscapeConeGrid => {
                let mask = self.options.shown_escape_directions;
                let combined = izip!(
                    &self.escapable_grid.cone_esc_directions,
                    &self.escapable_grid.esc_directions,
                    self.cop_hull_data.hull()
                )
                .map(|(&cone, &esc, &h)| if h.contained() { cone } else { esc })
                .collect_vec();
                draw_arrows(&combined, Dirs(mask));
            },
            VertexSymbolInfo::Escape3Grid => {
                let mask = self.options.shown_escape_directions;
                let directions = &self.dilemma.dilemma_dirs;
                draw_arrows(directions, Dirs(mask));
            },
            VertexSymbolInfo::Escape23Grid => {
                let mask = self.options.shown_escape_directions;
                let combined = izip!(
                    &self.dilemma.dilemma_dirs,
                    &self.escapable_grid.esc_directions
                )
                .map(|(&a, &b)| a.union(b))
                .collect_vec();
                draw_arrows(&combined, Dirs(mask));
            },
            VertexSymbolInfo::MaxCopDist => {
                draw_isize_slice(&self.max_cop_dist);
            },
            VertexSymbolInfo::MinCopDist => {
                draw_isize_slice(&self.min_cop_dist);
            },
            VertexSymbolInfo::RobberAdvantage => {
                draw_isize_slice(&self.cop_advantage);
            },
            VertexSymbolInfo::RobberDist => {
                if let Some(r) = self.characters.active_robber() {
                    draw_isize_slice(r.dists());
                }
            },
            VertexSymbolInfo::RobberDistAvoidCops => {
                draw_isize_slice(&self.robber_dist_avoid_cops);
            },
            VertexSymbolInfo::VertexEquivalenceClass => {
                if let SymGroup::Explicit(e) = con.sym_group() {
                    draw!(e.vertex_representatives());
                }
            },
            VertexSymbolInfo::None => {},
        }
    }

    fn draw_best_cop_moves(&self, con: &DrawContext<'_>) {
        if !self.options.show_cop_strat {
            return;
        }
        let Some(strat) = self.police_strat(con.map) else {
            return;
        };
        let Some((best_cop_moves, cops_rs)) = self.characters.best_cop_moves(strat, con) else {
            return;
        };
        for neigh_cops in best_cop_moves {
            let arrow_stroke = {
                // add some randomness to arrow color to distinguish different movement options.
                let hash = neigh_cops.iter().fold(0, |a, b| a ^ b);
                let delta = ((hash | (hash >> 6) | (hash >> 12)) as u8) & 0b111111;
                let color = Color32::from_rgba_unmultiplied(100 + delta, 100 - delta, 255, 200);
                let width = con.scale * 2.5;
                egui::Stroke { width, color }
            };
            for (&rs_v, &next_v) in izip!(&*cops_rs, &*neigh_cops) {
                if rs_v == next_v || !con.visible[rs_v] || !con.visible[next_v] {
                    continue;
                }
                let arrow_start = con.vertex_draw_pos(rs_v);
                let arrow_dir = con.vertex_draw_pos(next_v) - arrow_start;
                super::add_arrow(&con.painter, arrow_start, arrow_dir, arrow_stroke, 3.0);
            }
        }
    }

    fn choose_pointer_symbol(&self, ctx: &egui::Context, con: &DrawContext<'_>) {
        if con.response.contains_pointer() {
            let icon = match self.tool {
                MouseTool::Drag => egui::CursorIcon::Default,
                MouseTool::Draw | MouseTool::Erase | MouseTool::Paintbucket => {
                    egui::CursorIcon::Crosshair
                },
                MouseTool::AddVertex => egui::CursorIcon::Copy,
                MouseTool::DragVertex(_) => egui::CursorIcon::Move,
                MouseTool::AddEdge(_, None) => egui::CursorIcon::Grab,
                MouseTool::AddEdge(_, Some(_)) => egui::CursorIcon::Grabbing,
            };
            ctx.set_cursor_icon(icon);
        }
    }

    pub fn update_and_draw(&mut self, ui: &mut Ui, con: &mut DrawContext<'_>) {
        self.choose_pointer_symbol(ui.ctx(), con);
        self.process_general_input(ui, con);
        if self.last_change_frame == self.frame_number {
            self.definitely_update(con, self.characters.fog_params());
        } else {
            self.maybe_update(con, self.characters.fog_params());
        }
        self.characters.robber_changed = false;
        self.characters.cop_changed = false;

        // draw toroidal graphs multiple times
        // maybe todo: consider skewed torus?
        use graph::{Shape, Wrap};
        let (dx, dy, indices) = if matches!(
            con.map.shape(),
            Shape::TriangGrid(_, Wrap(true)) | Shape::SquareGrid(_, Wrap(true))
        ) {
            let res = con.map.shape().resolution();
            let length_to_wrap = res as f32;
            let dx = length_to_wrap * (con.positions[0] - con.positions[1]);
            let dy = length_to_wrap * (con.positions[0] - con.positions[res]);
            let indices: &[_] = match res {
                0..=20 => &[-3, -2, -1, 0, 1, 2, 3],
                21..=50 => &[-2, -1, 0, 1, 2],
                51..=100 => &[-1, 0, 1],
                _ => &[0],
            };
            (dx, dy, indices)
        } else {
            use crate::geo::Vec3;
            let indices: &[_] = &[0];
            (Vec3::ZERO, Vec3::ZERO, indices)
        };

        for (&ix, &iy) in itertools::iproduct!(indices, indices) {
            let (ch_style, drag) = if ix == 0 && iy == 0 {
                // only the "real" repetition is interactable
                // note: this is required unless we want to tell the characters which repetition they are drawn in.
                (self.options.character_style, self.tool == MouseTool::Drag)
            } else {
                // make clear, that these characters are just "ghosts" and non-interactable
                let mut colors = self.options.character_style.0.colors;
                colors.iter_mut().for_each(|c| *c = c.gamma_multiply(0.75));
                let size = self.options.character_style.0.size;
                (CharactersStyle(Style { colors, size }), false)
            };
            let offset = (ix as f32) * dx + (iy as f32) * dy;
            con.cam.shift_world_by(offset);

            self.draw_vertices(con);
            self.draw_green_circles(ui, con);
            self.manual_markers.draw(con, &self.options.manual);
            self.characters.draw_tails(&ch_style, con);
            let draw_all_steps = self.options.vertex_color_info() == VertexColorInfo::Fog;
            self.characters
                .draw_allowed_next_steps(&ch_style, con, draw_all_steps);
            self.draw_best_cop_moves(con);
            self.draw_numbers(ui, con);
            self.characters
                .update_and_draw(ui, &ch_style, con, drag, &mut self.queue);

            con.cam.shift_world_by(-offset);
        }

        self.take_screenshot(con);

        self.frame_number += 1;
    }
}
