use std::collections::BTreeSet;

use bool_csr::BoolCSR;
use itertools::{Itertools, izip};
use smallvec::{SmallVec, smallvec};

use crate::geo::{self, Pos3, Vec3, pos3, vec3};

use crate::graph::*;

mod equivalence;
pub use equivalence::*;

pub mod grid;

mod bidirectional_range;
use bidirectional_range::*;

mod convex_hull;
use convex_hull::*;

pub mod fog;

fn is_small(x: f32) -> bool {
    x.abs() < 1e-4
}

/// connects the closest vertices to have edges,
/// assumes all connected vertices to have same respective distances.
fn edges_from_uniform_positions(positions: &[Pos3]) -> Edges {
    debug_assert!(positions.len() >= 4); //can't make a hull of 3 points in 3d

    let neighbor_vertex_dist = {
        let dist_v0 = |&v: &Pos3| (v - positions[0]).length();
        positions[1..].iter().map(dist_v0).fold(f32::MAX, f32::min)
    };
    let related = positions.iter().map(|&p1| {
        positions.iter().enumerate().filter_map(move |(i, &p2)| {
            is_small((p1 - p2).length() - neighbor_vertex_dist).then_some(i)
        })
    });
    let nr_edges = related.clone().map(|neighs| neighs.count()).sum();
    Edges::from_iter(related, nr_edges)
}

fn normalize_positions(positions: &mut [Pos3]) {
    //makes only sense if graph is centered around origin
    debug_assert!(Pos3::average(positions.iter().copied()).to_vec3().length() < 1e-4);
    for p in positions {
        *p = p.to_vec3().normalized().to_pos3();
    }
}

fn sort_neigbors(edges: &mut Edges, positions: &[Pos3]) {
    for v1 in 0..edges.nr_vertices() {
        let neighs = edges.raw_neighbors_mut_of(v1);
        let p1 = positions[v1];

        let diff = |&i2: &crate::graph::edges::Vertex| {
            let v2 = i2.get();
            let p2 = positions[v2];
            p2 - p1
        };
        let order_floats = |f1: f32, f2: f32| {
            if f1 < f2 {
                std::cmp::Ordering::Less
            } else if f1 > f2 {
                std::cmp::Ordering::Greater
            } else {
                std::cmp::Ordering::Equal
            }
        };
        let order_dirs = |d1: Vec3, d2: Vec3| {
            let cmp_x = order_floats(d1.x, d2.x);
            if cmp_x.is_ne() {
                return cmp_x;
            }
            let cmp_y = order_floats(d1.y, d2.y);
            if cmp_y.is_ne() {
                return cmp_y;
            }
            order_floats(d1.z, d2.z)
        };

        neighs.sort_by(|n1, n2| order_dirs(diff(n1), diff(n2)));
    }
}

/// to improve positioning of characters when switching to a 2d embedding,
/// the embedding sits outside the x-y plane.
pub const Z_OFFSET_2D: f32 = 0.5;

pub struct Embedding3D {
    /// all vertices are expected to lie on this surface.
    surface: ConvexHull,

    shape: Shape,

    /// maps edges of surface to the sequence of vertex indices of self.vertices dividing that edge
    /// (beginning and end vertices have the same index in self.vertices and self.surface.vertex_positions)
    /// Vec is indexed by surface.vertex_neighbors.edge_direction_index
    edge_dividing_vertices: Vec<BidirectionalRange>,
    /// indexed by surface's face index
    inner_vertices: Vec<std::ops::Range<usize>>,

    /// position of each vertex
    vertices: Vec<Pos3>,
    /// neighbors of each vertex
    edges: Edges,

    sym_group: SymGroup,
}

impl Embedding3D {
    fn uses_surface(&self) -> bool {
        !self.surface.vertices.is_empty()
    }

    pub fn shape(&self) -> &Shape {
        &self.shape
    }

    pub fn shape_mut(&mut self) -> &mut Shape {
        &mut self.shape
    }

    pub fn edges(&self) -> &Edges {
        &self.edges
    }

    pub fn into_parts(self) -> (BoolCSR, SymGroup) {
        (BoolCSR::build_from(&self.edges), self.sym_group)
    }

    pub fn nr_vertices(&self) -> usize {
        debug_assert_eq!(self.vertices.len(), self.edges.nr_vertices());
        self.vertices.len()
    }

    pub fn positions(&self) -> &[Pos3] {
        &self.vertices
    }

    pub fn sym_group(&self) -> &SymGroup {
        &self.sym_group
    }

    #[inline(always)]
    fn add_vertex(&mut self, pos: Pos3) -> usize {
        let new_index = self.nr_vertices();
        self.vertices.push(pos);
        self.edges.add_isolated_vertex(6);
        new_index
    }

    fn subdivide_surface_with_triangles(
        surface: ConvexHull,
        divisions: usize,
        is_platonic: bool,
        shape: Shape,
    ) -> Self {
        let mut vertices = surface.vertices.clone();
        let mut edges = Edges::new_independent_set(6, vertices.len());
        let mut edge_dividing_vertices =
            vec![BidirectionalRange::uninitialized(); surface.edges.edge_index_supremum()];
        let mut inner_vertices = Vec::new();

        let scaled_dir = |p1, p2| (p2 - p1) / ((divisions + 1) as f32);
        surface.edges.for_each_edge(|v2, v1| {
            debug_assert!(v1 < v2); //every edge is only iterated over in one direction
            let p1 = vertices[v1];
            let p2 = vertices[v2];
            let dir = scaled_dir(p1, p2);
            let fst_inner_edge_vertex = vertices.len();
            for steps in 1..=divisions {
                let p = p1 + (steps as f32) * dir;
                let v = edges.add_isolated_vertex(6);
                debug_assert_eq!(v, vertices.len());
                vertices.push(p);
            }
            let inner = BidirectionalRange::new_forward(fst_inner_edge_vertex, vertices.len());
            let fw_edge = surface.edges.directed_index(v1, v2);
            let bw_edge = surface.edges.directed_index(v2, v1);
            debug_assert!(edge_dividing_vertices[fw_edge].is_uninitialized());
            debug_assert!(edge_dividing_vertices[bw_edge].is_uninitialized());
            edge_dividing_vertices[fw_edge] = inner;
            edge_dividing_vertices[bw_edge] = inner.reversed();
            use std::iter::once;
            edges.add_path_edges(once(v1).chain(inner).chain(once(v2)));
        });
        assert_eq!(vertices.len(), edges.nr_vertices());

        for face in surface.faces.iter_rows() {
            let &[v1, v2, v3] = face else {
                panic!();
            };
            let fst_inner_face_vertex = vertices.len();
            let edge_1_2_index = surface.edges.directed_index(v1, v2);
            let edge_1_3_index = surface.edges.directed_index(v1, v3);
            let edge_2_3_index = surface.edges.directed_index(v2, v3);
            let edge_1_2 = edge_dividing_vertices[edge_1_2_index];
            let edge_1_3 = edge_dividing_vertices[edge_1_3_index];
            let edge_2_3 = edge_dividing_vertices[edge_2_3_index];

            let mut last_levels_nodes = vec![v1];
            let p1 = vertices[v1];
            let p2 = vertices[v2];
            let p3 = vertices[v3];
            let dir_1_2 = scaled_dir(p1, p2);
            let dir_2_3 = scaled_dir(p2, p3);
            if divisions > 0 {
                for (bd_1_2, bd_2_3, level) in itertools::izip!(edge_1_2, edge_1_3, 1..) {
                    let level_start_pos = p1 + (level as f32) * dir_1_2;
                    let mut this_levels_nodes = vec![bd_1_2];
                    let nr_inner_nodes = level - 1;
                    for node in 1..=nr_inner_nodes {
                        let node_pos = level_start_pos + (node as f32) * dir_2_3;
                        let node_index = edges.add_isolated_vertex(6);
                        debug_assert_eq!(node_index, vertices.len());
                        vertices.push(node_pos);
                        this_levels_nodes.push(node_index);
                    }
                    this_levels_nodes.push(bd_2_3);
                    //connect level to itself
                    edges.add_path_edges(this_levels_nodes.iter().copied());
                    //connect level to previous level
                    //note: this differs from GraphDrawing::triangulated_regular_polygon, because we
                    //  dont know how often we see an ico-edge as one of edge_1_2 and edge_2_3.
                    //to not add existing connections, we connected the divided ico edges already when
                    //  they where constructed.
                    //level 1: none      2: /\     3: /\/\     4: /\/\/\       ...
                    let window = &this_levels_nodes[1..(this_levels_nodes.len() - 1)];
                    edges.add_path_edges(
                        last_levels_nodes.iter().interleave(window.iter()).copied(),
                    );

                    last_levels_nodes = this_levels_nodes;
                }
            }
            //connect last inner level to upper edge, e.g. edge_2_3
            edges.add_path_edges(last_levels_nodes.into_iter().interleave(edge_2_3));

            let faces_inner = fst_inner_face_vertex..(vertices.len());
            inner_vertices.push(faces_inner);
        }

        let sym_group = SymGroup::new_none(vertices.len());

        sort_neigbors(&mut edges, &vertices);
        let mut res = Self {
            surface,
            shape,
            edge_dividing_vertices,
            inner_vertices,
            vertices,
            edges,
            sym_group,
        };
        if is_platonic
            && let Some(expl) = ExplicitClasses::new_for_subdivided_platonic(&res, divisions)
        {
            res.sym_group = SymGroup::Explicit(expl);
        }
        res
    }

    fn new_subdivided_icosahedron(divisions: Resolution) -> Self {
        let ico = ConvexHull::new_icosahedron();
        let shape = Shape::Icosahedron(divisions);
        Self::subdivide_surface_with_triangles(ico, divisions.0, true, shape)
    }

    fn new_subdivided_subdivided_icosahedron(d1: usize, d2: usize, shape: Shape) -> Self {
        let ico = ConvexHull::new_subdivided_icosahedron(d1);
        Self::subdivide_surface_with_triangles(ico, d2, false, shape)
    }

    fn new_subdivided_tetrahedron(divisions: Resolution) -> Self {
        let tet = ConvexHull::new_tetrahedron();
        let shape = Shape::Tetrahedron(divisions);
        Self::subdivide_surface_with_triangles(tet, divisions.0, true, shape)
    }

    fn new_subdivided_octahedron(divisions: Resolution) -> Self {
        let oct = ConvexHull::new_octahedron();
        let shape = Shape::Octahedron(divisions);
        Self::subdivide_surface_with_triangles(oct, divisions.0, true, shape)
    }

    /// face_info stores circumference in .0 and weather to make the inner vertices of given face type visible in .1
    fn embed_archimedian_solid(
        mut vertices: Vec<Pos3>,
        mut edges: Edges,
        face_info: &[(usize, bool)],
        shape: Shape,
    ) -> (Self, Vec<Vec<usize>>) {
        //vertices should be centered around origin (among other things...)
        debug_assert!(Pos3::average(vertices.iter().copied()).to_vec3().length() < 1e-4);
        //all visible face inner thingies must be at the start, because of how the data structure works
        debug_assert!(face_info.iter().tuple_windows().all(|((_, a), (_, b))| a >= b));

        let mut faces = Vec::new();
        let mut hull = ConvexHull {
            vertices: vertices.clone(),
            edges: edges.clone(),
            face_normals: Vec::new(),
            faces: BoolCSR::new(),
            dual_edges: Edges::new(), //caution: needs to be set to correct values at end
        };
        for &(circumference, _) in face_info {
            debug_assert!(circumference > 2);
            let new_faces = find_all_circles(&edges, circumference).into_iter().collect_vec();
            debug_assert!(new_faces.iter().all(|f| f.len() == circumference));
            faces.push(new_faces);
        }

        fn direct_triangle(pos: &[Pos3], [v1, v2, v3]: [usize; 3]) -> [usize; 3] {
            let p1 = pos[v1].to_vec3();
            let p2 = pos[v2].to_vec3();
            let p3 = pos[v3].to_vec3();
            if Vec3::cross(p1, p2).dot(p3) < 0.0 {
                [v2, v1, v3]
            } else {
                [v1, v2, v3]
            }
        }

        for (faces, &(_, triangulate)) in faces.iter_mut().zip(face_info) {
            for face in faces.iter_mut() {
                let compute_normal = |vs: &[Pos3], v1, v2, v3| {
                    let p1: Pos3 = vs[v1];
                    let p2: Pos3 = vs[v2];
                    let p3: Pos3 = vs[v3];
                    let dir1_2 = p2 - p1;
                    let dir1_3 = p3 - p1;
                    let normal = Vec3::cross(dir1_2, dir1_3).normalized();
                    if normal.dot(p1.to_vec3()) > 0.0 {
                        normal
                    } else {
                        -normal
                    }
                };

                {
                    // enforce consistent direction in face
                    let [v1, v2, v3, ..] = face[..] else {
                        panic!();
                    };
                    face[0..3].clone_from_slice(&direct_triangle(&hull.vertices, [v1, v2, v3]));
                }
                //order face s.t. neighboring vertices in graph are neighbors in face
                'find_swap: for i in 2..face.len() {
                    let last_v = face[i - 2];
                    for j in (i - 1)..face.len() {
                        if edges.neighbors_of(last_v).contains(&face[j]) {
                            face.swap(i - 1, j);
                            continue 'find_swap;
                        }
                    }
                    panic!();
                }
                if triangulate {
                    let center = Pos3::average(face.iter().map(|&v| hull.vertices[v]));
                    vertices.push(center);
                    edges.add_isolated_vertex(6);
                    hull.vertices.push(center);
                    let center_v = hull.edges.add_isolated_vertex(6);
                    for (v1, v2) in face.iter().copied().circular_tuple_windows() {
                        debug_assert!(edges.neighbors_of(v1).contains(&v2));
                        hull.edges.add_edge(v1, center_v);
                        edges.add_edge(v1, center_v);
                        let tri = direct_triangle(&hull.vertices, [center_v, v1, v2]);
                        hull.face_normals
                            .push(compute_normal(&hull.vertices, center_v, v1, v2));
                        hull.faces.add_row(tri);
                    }
                } else {
                    let [v1, v2, v3, ..] = face[..] else {
                        panic!();
                    };
                    hull.face_normals.push(compute_normal(&hull.vertices, v1, v2, v3));
                    hull.faces.add_row(face.iter().copied());
                }
            }
        }

        let hull_dual_edges = ConvexHull::discover_dual(&hull.faces);
        hull.dual_edges = hull_dual_edges;

        let edge_dividing_vertices =
            vec![BidirectionalRange::uninitialized(); hull.edges.edge_index_supremum()];
        let inner_vertices = vec![0..0; hull.face_normals.len()];
        let sym_group = SymGroup::new_none(vertices.len());

        sort_neigbors(&mut edges, &vertices);
        let res = Self {
            surface: hull,
            shape,
            edge_dividing_vertices,
            inner_vertices,
            vertices,
            edges,
            sym_group,
        };
        (res, faces.join(&Vec::new()))
    }

    fn football_vertices() -> Vec<Pos3> {
        let phi = (1.0 + f32::sqrt(5.0)) / 2.0;
        #[allow(unused_parens)]
        let mut vertices = vec![
            pos3(0.0, 1.0, 3.0 * phi),
            pos3(0.0, 1.0, -3.0 * phi),
            pos3(0.0, -1.0, 3.0 * phi),
            pos3(0.0, -1.0, -3.0 * phi),
            pos3(3.0 * phi, 0.0, 1.0),
            pos3(3.0 * phi, 0.0, -1.0),
            pos3(-3.0 * phi, 0.0, 1.0),
            pos3(-3.0 * phi, 0.0, -1.0),
            pos3(1.0, 3.0 * phi, 0.0),
            pos3(1.0, -3.0 * phi, 0.0),
            pos3(-1.0, 3.0 * phi, 0.0),
            pos3(-1.0, -3.0 * phi, 0.0),
            pos3(1.0, (2.0 + phi), 2.0 * phi),
            pos3(1.0, (2.0 + phi), -2.0 * phi),
            pos3(1.0, -(2.0 + phi), 2.0 * phi),
            pos3(1.0, -(2.0 + phi), -2.0 * phi),
            pos3(-1.0, (2.0 + phi), 2.0 * phi),
            pos3(-1.0, (2.0 + phi), -2.0 * phi),
            pos3(-1.0, -(2.0 + phi), 2.0 * phi),
            pos3(-1.0, -(2.0 + phi), -2.0 * phi),
            pos3(2.0 * phi, 1.0, (2.0 + phi)),
            pos3(2.0 * phi, 1.0, -(2.0 + phi)),
            pos3(2.0 * phi, -1.0, (2.0 + phi)),
            pos3(2.0 * phi, -1.0, -(2.0 + phi)),
            pos3(-2.0 * phi, 1.0, (2.0 + phi)),
            pos3(-2.0 * phi, 1.0, -(2.0 + phi)),
            pos3(-2.0 * phi, -1.0, (2.0 + phi)),
            pos3(-2.0 * phi, -1.0, -(2.0 + phi)),
            pos3((2.0 + phi), 2.0 * phi, 1.0),
            pos3((2.0 + phi), 2.0 * phi, -1.0),
            pos3((2.0 + phi), -2.0 * phi, 1.0),
            pos3((2.0 + phi), -2.0 * phi, -1.0),
            pos3(-(2.0 + phi), 2.0 * phi, 1.0),
            pos3(-(2.0 + phi), 2.0 * phi, -1.0),
            pos3(-(2.0 + phi), -2.0 * phi, 1.0),
            pos3(-(2.0 + phi), -2.0 * phi, -1.0),
            pos3(phi, 2.0, (2.0 * phi + 1.0)),
            pos3(phi, 2.0, -(2.0 * phi + 1.0)),
            pos3(phi, -2.0, (2.0 * phi + 1.0)),
            pos3(phi, -2.0, -(2.0 * phi + 1.0)),
            pos3(-phi, 2.0, (2.0 * phi + 1.0)),
            pos3(-phi, 2.0, -(2.0 * phi + 1.0)),
            pos3(-phi, -2.0, (2.0 * phi + 1.0)),
            pos3(-phi, -2.0, -(2.0 * phi + 1.0)),
            pos3((2.0 * phi + 1.0), phi, 2.0),
            pos3((2.0 * phi + 1.0), phi, -2.0),
            pos3((2.0 * phi + 1.0), -phi, 2.0),
            pos3((2.0 * phi + 1.0), -phi, -2.0),
            pos3(-(2.0 * phi + 1.0), phi, 2.0),
            pos3(-(2.0 * phi + 1.0), phi, -2.0),
            pos3(-(2.0 * phi + 1.0), -phi, 2.0),
            pos3(-(2.0 * phi + 1.0), -phi, -2.0),
            pos3(2.0, (2.0 * phi + 1.0), phi),
            pos3(2.0, (2.0 * phi + 1.0), -phi),
            pos3(2.0, -(2.0 * phi + 1.0), phi),
            pos3(2.0, -(2.0 * phi + 1.0), -phi),
            pos3(-2.0, (2.0 * phi + 1.0), phi),
            pos3(-2.0, (2.0 * phi + 1.0), -phi),
            pos3(-2.0, -(2.0 * phi + 1.0), phi),
            pos3(-2.0, -(2.0 * phi + 1.0), -phi),
        ];
        normalize_positions(&mut vertices);
        vertices
    }

    /// turns each edge into a path of length `nr_subdivisions + 1`,
    /// e.g. `graph.subdivide_all_edges(0)` does nothing
    /// this assumes, that `self.surface` contains the full graph of `self` so far,
    /// especially no edge of `self.surface` may already be divided.
    ///
    /// if not `update_faces`, only edge and vertex information is updated,
    /// not things like the convex hull where the graph is embedded on etc.
    fn subdivide_all_edges(&mut self, nr_subdivisions: usize, update_faces: bool) {
        if nr_subdivisions == 0 {
            return;
        }
        let nr_og_vertices = self.nr_vertices();
        if update_faces {
            assert!(self.surface.nr_vertices() >= self.nr_vertices());
            debug_assert!(self.surface.vertices[..self.nr_vertices()] == self.vertices[..]);
        }

        let mut v1_neighbors = Vec::new();
        for v1 in 0..nr_og_vertices {
            v1_neighbors.clear();
            v1_neighbors.extend(self.edges.neighbors_of(v1));
            for &v2 in &v1_neighbors {
                if v2 < nr_og_vertices {
                    // if v2 < v1, then v2 would have been visited first and the edge to v1 would have been cut.
                    debug_assert!(v2 > v1);
                    let pos1 = self.vertices[v1];
                    let pos2 = self.vertices[v2];
                    let step = (pos2 - pos1) / (nr_subdivisions as f32 + 1.0);
                    self.edges.remove_edge(v1, v2);
                    let mut curr = v1;
                    let fst_inner = self.vertices.len();
                    for i in 1..=nr_subdivisions {
                        let next = self.add_vertex(pos1 + (i as f32) * step);
                        self.edges.add_edge(curr, next);
                        curr = next;
                    }
                    self.edges.add_edge(curr, v2);

                    if !update_faces {
                        continue;
                    }

                    let inner_end = curr + 1;
                    let inner = BidirectionalRange::new_forward(fst_inner, inner_end);
                    let fw_edge = self.surface.edges.directed_index(v1, v2);
                    let bw_edge = self.surface.edges.directed_index(v2, v1);
                    debug_assert!(self.edge_dividing_vertices[fw_edge].is_uninitialized());
                    debug_assert!(self.edge_dividing_vertices[bw_edge].is_uninitialized());
                    self.edge_dividing_vertices[fw_edge] = inner;
                    self.edge_dividing_vertices[bw_edge] = inner.reversed();
                }
            }
        }
        sort_neigbors(&mut self.edges, &self.vertices);
        self.sym_group = SymGroup::new_none(self.vertices.len());
    }

    /// all vertices with distance <= `n` become neighbors (except no vertex is neighbor of itself).
    ///
    /// note: the symmetry is kept (or increased, but we ignore this possibility) by this operation.
    fn edge_pow(&mut self, n: usize) {
        self.edges = self.edges.pow(n);
    }

    /// custom subdivision of graph described in Fabian Hamann's masters thesis.
    pub fn new_subdivided_football(divisions: Resolution, show_hex_mid: bool) -> Self {
        let vertices = Self::football_vertices();
        let edges = edges_from_uniform_positions(&vertices);
        debug_assert_eq!(vertices.len(), 60);
        debug_assert_eq!(edges.count_directed_edges(), 180);

        let face_info = [(6, show_hex_mid), (5, false)];
        let shape = if show_hex_mid {
            Shape::FabianHamann(divisions)
        } else {
            Shape::Football(divisions)
        };
        let (mut res, _faces) = Self::embed_archimedian_solid(vertices, edges, &face_info, shape);
        res.subdivide_all_edges(divisions.0, true);
        res
    }

    fn dodecahedron_vertices() -> Vec<Pos3> {
        let a = 1.0;
        let p = (1.0 + f32::sqrt(5.0)) / 2.0;
        let d = 2.0 / (1.0 + f32::sqrt(5.0));
        let mut vs = vec![
            pos3(a, a, a),
            pos3(a, a, -a),
            pos3(a, -a, a),
            pos3(a, -a, -a),
            pos3(-a, a, a),
            pos3(-a, a, -a),
            pos3(-a, -a, a),
            pos3(-a, -a, -a),
            pos3(0.0, p, d),
            pos3(0.0, p, -d),
            pos3(0.0, -p, d),
            pos3(0.0, -p, -d),
            pos3(d, 0.0, p),
            pos3(d, 0.0, -p),
            pos3(-d, 0.0, p),
            pos3(-d, 0.0, -p),
            pos3(p, d, 0.0),
            pos3(p, -d, 0.0),
            pos3(-p, d, 0.0),
            pos3(-p, -d, 0.0),
        ];
        normalize_positions(&mut vs);
        vs
    }

    fn new_subdivided_dodecahedron(
        divisions: Resolution,
        show_divisions: bool,
        triangulate: bool,
    ) -> Self {
        let vertices = Self::dodecahedron_vertices();
        let edges = edges_from_uniform_positions(&vertices);
        let face_info = [(5, show_divisions || triangulate)];
        let shape = || Shape::Dodecahedron(divisions);

        let (mut res, _faces) = Self::embed_archimedian_solid(vertices, edges, &face_info, shape());
        if triangulate {
            res.surface.normalize_positions();
            res = Self::subdivide_surface_with_triangles(res.surface, divisions.0, false, shape());
        } else {
            res.subdivide_all_edges(divisions.0, true);
        }
        res
    }

    /// u and v are assumed to be vertices in self.surface
    fn subdivided_edge(&self, u: usize, v: usize) -> BidirectionalRange {
        let edge_index = self.surface.edges.directed_index(u, v);
        self.edge_dividing_vertices[edge_index]
    }

    fn new_subdivided_cube(divisions: Resolution) -> Self {
        let p = 1.0;
        let n = -1.0;
        let mut vertices = vec![
            pos3(p, p, p),
            pos3(p, p, n),
            pos3(p, n, p),
            pos3(p, n, n),
            pos3(n, p, p),
            pos3(n, p, n),
            pos3(n, n, p),
            pos3(n, n, n),
        ];
        normalize_positions(&mut vertices);
        let edges = edges_from_uniform_positions(&vertices);
        let face_info = [(4, false)];
        let shape = Shape::Cube(divisions);
        let (mut res, faces) = Self::embed_archimedian_solid(vertices, edges, &face_info, shape);
        res.subdivide_all_edges(divisions.0, true);

        // add inner vertices
        res.inner_vertices.clear();
        let nr_divs = divisions.0;
        for face in faces {
            let [v1, v2, v3, v4] = face[..] else {
                panic!();
            };
            debug_assert!(res.surface.edges.has_path(&face));
            debug_assert!(res.surface.edges.has_edge(v1, v4));
            if nr_divs == 0 {
                let nr = res.nr_vertices();
                res.inner_vertices.push(nr..nr);
                continue;
            }
            let corner = res.vertices[v1];
            let scale = 1.0 / (nr_divs as f32 + 1.0);
            let dir_a = scale * (res.vertices[v2] - corner);
            let dir_b = scale * (res.vertices[v4] - corner);

            let start = res.nr_vertices();
            for ia in 1..=nr_divs {
                for ib in 1..=nr_divs {
                    res.edges.add_isolated_vertex(4);
                    res.vertices.push(corner + (ia as f32) * dir_a + (ib as f32) * dir_b);
                }
            }
            let end = res.nr_vertices();
            res.inner_vertices.push(start..end);

            let index = |ia, ib| start + ia * nr_divs + ib;

            let edge_12 = res.subdivided_edge(v1, v2);
            let edge_43 = res.subdivided_edge(v4, v3);
            for (ia, start_a, end_a) in izip!(0.., edge_12, edge_43) {
                res.edges.add_edge(index(ia, 0), start_a);
                res.edges.add_edge(index(ia, nr_divs - 1), end_a);
                for (ib1, ib2) in (0..nr_divs).tuple_windows() {
                    res.edges.add_edge(index(ia, ib1), index(ia, ib2));
                }
            }
            let edge_23 = res.subdivided_edge(v2, v3);
            let edge_14 = res.subdivided_edge(v1, v4);
            for (ib, start_b, end_b) in izip!(0.., edge_14, edge_23) {
                res.edges.add_edge(index(0, ib), start_b);
                res.edges.add_edge(index(nr_divs - 1, ib), end_b);
                for (ia1, ia2) in (0..nr_divs).tuple_windows() {
                    res.edges.add_edge(index(ia1, ib), index(ia2, ib));
                }
            }
        }
        let sym = ExplicitClasses::new_for_subdivided_platonic(&res, nr_divs);
        res.sym_group = SymGroup::Explicit(sym.unwrap());
        res
    }

    fn new_skewed_torus(dx: isize, dy: isize) -> Self {
        assert!(isize::max(dx, dy) >= 2);
        assert!(isize::min(dx, dy) >= 0);
        let scale = 1.0 / (f32::sqrt((dx * dx + dy * dy) as f32) + 1.0);
        let x_step = scale * vec3(1.0, 0.0, 0.0);
        let y_step = scale * vec3(-0.5, f32::sqrt(3.0) / 2.0, 0.0);

        let mut vertices = Vec::new();
        let mut vertex_indices = std::collections::HashMap::<grid::Coords, usize>::new();
        let t = equivalence::skewed_torus::Torus6::new(dx, dy);
        for x_thesis in (-dy)..dx {
            for y_thesis in (0..(dx + 2 * dy)).rev() {
                if t.normalize(x_thesis, y_thesis) == (x_thesis, y_thesis) {
                    let coords = grid::Coords { x: x_thesis, y: -y_thesis };
                    vertex_indices.insert(coords, vertices.len());
                    let pos = (coords.x as f32) * x_step + (coords.y as f32) * y_step;
                    vertices.push(pos.to_pos3());
                }
            }
        }
        {
            let avg_pos = Pos3::average(vertices.iter().copied());
            let offset = pos3(0.0, 0.0, Z_OFFSET_2D) - avg_pos;
            for v in &mut vertices {
                *v += offset;
            }
        }

        let nr_vertices = vertices.len();
        let mut edges = Edges::new_independent_set(6, nr_vertices);
        for (&coords, &v1) in &vertex_indices {
            for neigh in t.neighbors_of(coords) {
                let &v2 = vertex_indices.get(&neigh).unwrap();
                edges.add_directed_edge(v1, v2);
            }
        }
        debug_assert!({
            for v in 0..nr_vertices {
                debug_assert_eq!(edges.neighbors_of(v).count(), 6);
            }
            true
        });
        if dy == 0 {
            assert_eq!(dx * dx, nr_vertices as isize);
        }

        sort_neigbors(&mut edges, &vertices);
        Self {
            surface: ConvexHull::empty(),
            shape: Shape::TriangTorusSkewed(dx, dy),
            edge_dividing_vertices: Vec::new(),
            inner_vertices: Vec::new(),
            vertices,
            edges,
            // note: we could convert `t` to an explicit representation here.
            // the only reason not to do it is that this takes O(nr_vertices^2) time,
            // while the rest of the function takes only O(nr_vertices^2).
            sym_group: SymGroup::new_none(nr_vertices),
        }
    }

    /// rendered flat as two subdivided equilateral triangles.
    /// if wrap: connect the left and right sides and the top and bottom sides.
    /// this is topologically a torus.
    fn new_subdivided_triangle_grid(Resolution(len): Resolution, wrap: Wrap) -> Self {
        assert!(len >= 2);
        let nr_vertices = len * len;
        let mut vertices = Vec::with_capacity(nr_vertices);
        let mut edges = Edges::new_independent_set(6, nr_vertices);
        let this = grid::GridGraph::new(len, grid::Norm::Hex, wrap.0);

        let scale = 1.0 / (len as f32 + 1.0);
        let x_step = scale * vec3(1.0, 0.0, 0.0);
        let y_step = scale * vec3(-0.5, f32::sqrt(3.0) / 2.0, 0.0);
        let corner = pos3(-0.25, -f32::sqrt(3.0) / 4.0, Z_OFFSET_2D);
        for x in 0..(len as isize) {
            for y in 0..(len as isize) {
                let pos = corner + (x as f32) * x_step + (y as f32) * y_step;
                vertices.push(pos);

                let vxy = grid::Coords { x, y };
                let v = this.unchecked_index_of(vxy);
                debug_assert_eq!(v + 1, vertices.len());
                for n in this.neighbor_indices_of(vxy) {
                    if len > 2 || !edges.has_directed_edge(v, n) {
                        edges.add_directed_edge(v, n);
                    }
                }
            }
        }

        let sym_group = match wrap {
            Wrap(true) => SymGroup::Torus6(torus::TorusSymmetry6::new(nr_vertices)),
            Wrap(false) => SymGroup::new_none(nr_vertices),
        };
        sort_neigbors(&mut edges, &vertices);
        Self {
            surface: ConvexHull::empty(),
            shape: Shape::TriangGrid(Resolution(len), wrap),
            edge_dividing_vertices: Vec::new(),
            inner_vertices: Vec::new(),
            vertices,
            edges,
            sym_group,
        }
    }

    /// rendered flat as one large subdivided square.
    /// if wrap: connect the left and right sides and the top and bottom sides.
    /// this is topologically a torus.
    fn new_subdivided_squares_grid(Resolution(len): Resolution, wrap: Wrap) -> Self {
        assert!(len >= 2);
        let nr_vertices = len * len;
        let mut vertices = Vec::with_capacity(nr_vertices);
        let mut edges = Edges::new_independent_set(6, nr_vertices);
        let this = grid::GridGraph::new(len, grid::Norm::Quad, wrap.0);

        let scale = 1.0 / (len as f32 + 1.0);
        let x_step = scale * vec3(1.0, 0.0, 0.0);
        let y_step = scale * vec3(0.0, 1.0, 0.0);
        let corner = pos3(-0.5, -0.5, Z_OFFSET_2D);
        for x in 0..(len as isize) {
            for y in 0..(len as isize) {
                let pos = corner + (x as f32) * x_step + (y as f32) * y_step;
                vertices.push(pos);

                let vxy = grid::Coords { x, y };
                let v = this.unchecked_index_of(vxy);
                debug_assert_eq!(v + 1, vertices.len());
                for n in this.neighbor_indices_of(vxy) {
                    if len > 2 || !edges.has_directed_edge(v, n) {
                        edges.add_directed_edge(v, n);
                    }
                }
            }
        }

        let sym_group = match wrap {
            Wrap(true) => SymGroup::Torus4(torus::TorusSymmetry4::new(nr_vertices)),
            Wrap(false) => SymGroup::new_none(nr_vertices),
        };
        sort_neigbors(&mut edges, &vertices);
        Self {
            surface: ConvexHull::empty(),
            shape: Shape::SquareGrid(Resolution(len), wrap),
            edge_dividing_vertices: Vec::new(),
            inner_vertices: Vec::new(),
            vertices,
            edges,
            sym_group,
        }
    }

    fn new_2d_triangulated_regular_polygon(divisions: Resolution, sides: usize) -> Self {
        let surface_positions = Vec::from_iter({
            let center = std::iter::once(pos3(0.0, 0.0, Z_OFFSET_2D));
            let corners = (0..sides).map(|i| {
                let angle = std::f32::consts::TAU * ((i as f32 + 0.5) / (sides as f32) + 0.25);
                pos3(angle.cos(), angle.sin(), Z_OFFSET_2D)
            });
            center.chain(corners)
        });

        let mut surface_edges = Edges::new_independent_set(sides, sides + 1);
        for (v1, v2) in (1..(sides + 1)).circular_tuple_windows() {
            surface_edges.add_edge(0, v1);
            surface_edges.add_edge(v1, v2);
        }

        let surface = ConvexHull::new_from_triangulation(surface_positions, surface_edges);
        let shape = Shape::RegularPolygon2D(divisions, sides);
        let mut res = Self::subdivide_surface_with_triangles(surface, divisions.0, false, shape);
        sort_neigbors(&mut res.edges, &res.vertices);
        res
    }

    pub fn new_single_vertex() -> Self {
        let mut as_2d = super::Embedding2D::default();
        as_2d.add_vertex(egui::Pos2::new(0.0, 0.0));
        Self::from_2d(as_2d, Shape::SingleVertex)
    }

    fn add_subdivided_edge(&mut self, v1: usize, v2: usize, nr_subdivisions: usize) {
        let mut last_idx = v1;
        if nr_subdivisions > 0 {
            let p1 = self.vertices[v1];
            let p2 = self.vertices[v2];
            let step = (p2 - p1) / (nr_subdivisions + 1) as f32;
            let mut last_pos = p1;
            for _ in 1..=nr_subdivisions {
                let curr_pos = last_pos + step;
                let curr_idx = self.add_vertex(curr_pos);
                self.edges.add_edge(last_idx, curr_idx);
                (last_pos, last_idx) = (curr_pos, curr_idx);
            }
        }
        self.edges.add_edge(last_idx, v2);
    }

    /// turns self into a graph that we assume inshallah to be cleanable by one
    /// visibility-1 cleaner from speed-1 fog iff the orinal graph has a hamilton path between `ends`.
    /// see [`shape::BuildStep::FogTestHamPath`] or [`shape::BuildStep::FogTestIsGonnected`], which
    /// ends the construction a bit earlier, turning the test for the hamiltion path into a test if the graph is connected.
    /// note: a shortest route will still walk a hamilton path if it exists.
    fn tranform_to_fog_hamilton_path_test(
        &mut self,
        ends: Option<[usize; 2]>,
        with_fuse: bool,
        visibility: usize,
    ) {
        if self.positions().is_empty() {
            return;
        }
        // most edges the cleaner doesn't cross are subdivided into this many parts.
        let nr_subdivs = visibility.saturating_sub(1);

        let og_nr_vertices = self.nr_vertices();
        let og_nr_edges = self.edges.count_directed_edges() / 2;

        // (assuming visibility == 1), the fuse has twice the length of the original nr of vertices,
        // as the expected clearing route alternates between original vertices and edge_vertices.
        let fuse_len = 2 * og_nr_vertices + nr_subdivs;

        let (copies_off, copies_watcher_pos, fuse_watcher_pos, fuse_start, fuse_step) = {
            let mut og_bounding_box = egui::Rect::NOTHING;
            for pos in self.positions() {
                og_bounding_box.extend_with(pos.xy());
            }
            // let the region stretch a bit beyond the extreme vertices
            let size = f32::max(og_bounding_box.width(), og_bounding_box.height());
            og_bounding_box = og_bounding_box.expand(size / 4.0);

            let og_center = Pos3::from_xy_z(og_bounding_box.center(), Z_OFFSET_2D);
            let egui::Vec2 { x: dx, y: dy } = og_bounding_box.size();
            let copies_off = Vec3::new(dx, 0.0, 0.0);
            let copies_watcher_pos = og_center + Vec3::new(dx, dy * 0.8, 0.0);
            let fuse_watcher_pos = og_center + Vec3::new(0.0, dy * 0.8, 0.0);
            let fuse_start = fuse_watcher_pos + Vec3::new(-dx, dy * 0.5, 0.0);
            let fuse_step = Vec3::new(dx / (fuse_len as f32) * 2.0, 0.0, 0.0);
            (
                copies_off,
                copies_watcher_pos,
                fuse_watcher_pos,
                fuse_start,
                fuse_step,
            )
        };

        // add a copy for every original vertex
        let vertex_vertices = (0..og_nr_vertices)
            .map(|v| self.add_vertex(self.positions()[v] + copies_off))
            .collect_vec();
        debug_assert_eq!(self.nr_vertices(), 2 * og_nr_vertices);

        // add a vertex in between each original edge
        let edge_vertices = (self.nr_vertices()..).take(og_nr_edges).collect_vec();
        self.subdivide_all_edges(1, false);
        debug_assert_eq!(self.nr_vertices(), 2 * og_nr_vertices + og_nr_edges);
        if nr_subdivs > 0 {
            for &ev in &edge_vertices {
                self.vertices[ev] += copies_off;
            }
        }

        // connect the vertex copies to the original vertices
        for (og_v, &copy_v) in izip!(0..og_nr_vertices, &vertex_vertices) {
            self.edges.add_edge(og_v, copy_v);
        }

        // add the vertex observing all vertex copies + all edge vertices
        let copies_watcher = self.add_vertex(copies_watcher_pos);
        for &v in vertex_vertices.iter().chain(edge_vertices.iter()) {
            self.add_subdivided_edge(v, copies_watcher, nr_subdivs);
        }

        // turn original vertices into a clique (except the clique edges may be subdivided)
        for [u, v] in (0..og_nr_vertices).array_combinations() {
            self.add_subdivided_edge(u, v, nr_subdivs);
        }

        if !with_fuse {
            return;
        }

        // this vertex is meant to be used by the robber to exit fuse_watcher in the
        // beginning after clearing the fuse.
        let fuse_exit_pos = Pos3::average([copies_watcher_pos, fuse_watcher_pos]);
        let fuse_exit = self.add_vertex(fuse_exit_pos);

        // add the vertex part of the og clique that connects to the fuse
        let fuse_watcher = self.add_vertex(fuse_watcher_pos);
        for v in 0..og_nr_vertices {
            self.add_subdivided_edge(fuse_watcher, v, nr_subdivs);
        }
        self.edges.add_edge(fuse_watcher, fuse_exit);

        let fuse = (0..fuse_len)
            .map(|i| self.add_vertex(fuse_start + (i as f32) * fuse_step))
            .collect_vec();
        self.edges.add_path_edges(fuse.iter().copied());

        // the fuse is connected to fuse_watcher to allow clearing.
        // only the ends however are connected directly, to guarantee that clearing takes time.
        if let [fuse_start, fuse_inner @ .., fuse_end] = &fuse[..] {
            self.add_subdivided_edge(*fuse_start, fuse_watcher, nr_subdivs);
            self.add_subdivided_edge(*fuse_end, fuse_watcher, nr_subdivs);
            for (&inner_left, &inner_right) in fuse_inner.iter().tuple_windows() {
                let lpos = self.positions()[inner_left];
                let rpos = self.positions()[inner_right];
                // connector connects to two consecutive fuse vertices and to fuse_watcher.
                // this way the fuse can be cleared by alternating between fuse_watcher and the
                // connector vertices.
                // note that this only works, because fuse_start and fuse_end are connected to
                // fuse_watcher directly, thereby guaranteeing no seepage from the ends.
                let connector_pos = Pos3::average([fuse_watcher_pos, lpos, lpos, rpos, rpos]);
                let connector = self.add_vertex(connector_pos);
                self.add_subdivided_edge(connector, fuse_watcher, nr_subdivs);
                self.edges.add_edge(connector, inner_left);
                self.edges.add_edge(connector, inner_right);
            }
        }

        let &fuse_end = fuse.last().unwrap();
        self.edges.add_edge(fuse_end, copies_watcher);
        self.add_subdivided_edge(fuse_exit, copies_watcher, nr_subdivs);

        if let Some([ham_fst, ham_last]) = ends
            && usize::max(ham_fst, ham_last) < og_nr_vertices
        {
            self.edges.add_edge(vertex_vertices[ham_fst], fuse[0]);
            self.edges.add_edge(ham_last, fuse_exit);
        }
    }

    /// turns self into a graph that we assume inshallah to be cleanable by one
    /// cleaner from speed-1 fog iff the orinal graph has a hamilton path between `ends`.
    /// see also [`shape::BuildStep::FogTestHamPath`].
    fn tranform_to_fog_hamilton_path_test_sym(
        &mut self,
        ends: Option<[usize; 2]>,
        visibility: usize,
        slim_fuse: bool,
    ) {
        // assuming visibility 1, there are three kind of edges:
        // those that are there for the cleaner to walk over,
        // those for the fog to spread over and those for the cleaner to see across.
        // the ones the cleaner sees across are subdivided with additional inner vertices.
        // some subdivided edges may share some inner vertices,
        // because these inner vertices must be cleaned as well.
        let nr_subdivs = visibility.saturating_sub(1);

        let og_nr_vertices = self.nr_vertices();

        // the fuse has twice the length of the original nr of vertices,
        // as the expected clearing route alternates between original vertices and edge_vertices.
        let fuse_len = 2 * og_nr_vertices + 1;

        let (copies_off, (zl_pos, zr_pos), (vl_pos, vr_pos), fl_pos, fuse_step, diffuse_off) = {
            let mut og_bounding_box = egui::Rect::NOTHING;
            for pos in self.positions() {
                og_bounding_box.extend_with(pos.xy());
            }
            if self.positions().is_empty() {
                og_bounding_box.extend_with(egui::Pos2::ZERO);
            }
            // let the region stretch a bit beyond the extreme vertices
            let size = og_bounding_box.size().max_elem().max(0.5);
            og_bounding_box = og_bounding_box.expand(size / 4.0);

            let og_center = Pos3::from_xy_z(og_bounding_box.center(), Z_OFFSET_2D);
            let len = og_bounding_box.size().max_elem();

            let copies_off = Vec3::from_xy(0.0, -len);
            let zl_pos = og_center + Vec3::from_xy(-1.15 * len, -0.6 * len);
            let zr_pos = og_center + Vec3::from_xy(1.15 * len, -0.6 * len);
            let vl_pos = og_center + Vec3::from_xy(-1.05 * len, 0.25 * len);
            let vr_pos = og_center + Vec3::from_xy(1.05 * len, 0.25 * len);
            let fl_pos = og_center + Vec3::from_xy(-1.15 * len, len);
            let fuse_step = (2.3 * len / (fuse_len as f32 - 1.0).max(1.0)) * Vec3::X;
            let diffuse_offset = -0.2 * len * Vec3::Y;
            (
                copies_off,
                (zl_pos, zr_pos),
                (vl_pos, vr_pos),
                fl_pos,
                fuse_step,
                diffuse_offset,
            )
        };

        let vl = self.add_vertex(vl_pos);
        let vr = self.add_vertex(vr_pos);

        if let Some([u, v]) = ends {
            self.edges.add_edge(vl, u);
            self.edges.add_edge(vr, v);
        } else {
            // vl and vr are connected to every original vertex
            for v in 0..og_nr_vertices {
                self.edges.add_edge(v, vl);
                self.edges.add_edge(v, vr);
            }
        }
        // until now, the only added vertices are vl and vr
        // and the only added edges are those to vl and vr.
        let input_with_vl_vr = self.edges.clone();

        // add a copy for every original vertex
        let vertex_vertices = (0..og_nr_vertices)
            .map(|v| self.add_vertex(self.positions()[v] + copies_off))
            .collect_vec();

        let (vl_edge_vertices, vr_edge_vertices, og_edge_vertices) = {
            let mut vl_edge_vertices = Vec::new();
            let mut vr_edge_vertices = Vec::new();
            let mut og_edge_vertices = Vec::new();
            input_with_vl_vr.for_each_edge(|u, v| {
                self.edges.remove_edge(u, v);
                let edge_v_pos = Pos3::average([self.vertices[u], self.vertices[v]]);
                let edge_v = self.add_vertex(edge_v_pos);
                self.edges.add_edge(u, edge_v);
                self.edges.add_edge(v, edge_v);

                (if [u, v].contains(&vl) {
                    &mut vl_edge_vertices
                } else if [u, v].contains(&vr) {
                    &mut vr_edge_vertices
                } else {
                    &mut og_edge_vertices
                })
                .push(edge_v);
            });

            (vl_edge_vertices, vr_edge_vertices, og_edge_vertices)
        };

        // turn original vertices into a clique (except the clique edges may be subdivided)
        for [u, v] in (0..(og_nr_vertices + 2)).array_combinations() {
            self.add_subdivided_edge(u, v, nr_subdivs);
        }

        let zl = self.add_vertex(zl_pos);
        let zr = self.add_vertex(zr_pos);

        // connect the vertex copies to the original vertices and to vl and vr
        for (og_v, &copy_v) in izip!(0..(og_nr_vertices + 2), &vertex_vertices) {
            self.add_subdivided_edge(og_v, copy_v, nr_subdivs);
        }
        for &copy_v in &vertex_vertices {
            self.edges.add_edge(copy_v, zl);
            self.edges.add_edge(copy_v, zr);
        }

        // connect edge vertices to zl and zr
        for &v in itertools::chain!(&vl_edge_vertices, &og_edge_vertices) {
            self.add_subdivided_edge(v, zr, nr_subdivs);
        }
        for &v in itertools::chain!(&vr_edge_vertices, &og_edge_vertices) {
            self.add_subdivided_edge(v, zl, nr_subdivs);
        }

        let fuse = (0..fuse_len)
            .map(|i| self.add_vertex(fl_pos + (i as f32) * fuse_step))
            .collect_vec();
        self.edges.add_path_edges(fuse.iter().copied());
        let fr_pos = self.vertices[*fuse.last().unwrap()];

        self.edges.add_edge(*fuse.first().unwrap(), zl);
        self.edges.add_edge(*fuse.last().unwrap(), zr);

        if slim_fuse {
            let diffuse = if nr_subdivs == 0 {
                fuse.clone()
            } else {
                let step = (fr_pos - fl_pos) / (fuse_len as f32);
                let d0_pos = fl_pos + diffuse_off + 0.5 * step;
                let add_di = |i: usize| self.add_vertex(d0_pos + (i as f32) * step);
                (0..fuse_len).map(add_di).collect_vec()
            };
            for (&fi, &di) in izip!(&fuse, &diffuse) {
                self.edges.add_edge(vl, di);
                self.edges.add_edge(vr, di);
                if fi != di {
                    self.add_subdivided_edge(fi, di, nr_subdivs - 1);
                }
            }
        } else if let &[fl, ref fuse_inner @ .., fr] = &fuse[..] {
            // lift ends to same hight as the connector vertices,
            // as the ends kinda are connector vertices themselfs.
            self.vertices[fl] += diffuse_off;
            self.vertices[fr] += diffuse_off;

            if nr_subdivs != 0 {
                let end_watcher_pos = Pos3::average([fl_pos, fr_pos]) + 2.5 * diffuse_off;
                let end_watcher = self.add_vertex(end_watcher_pos);
                self.edges.add_edge(end_watcher, vl);
                self.edges.add_edge(end_watcher, vr);
                self.add_subdivided_edge(end_watcher, fl, nr_subdivs - 1);
                self.add_subdivided_edge(end_watcher, fr, nr_subdivs - 1);
            } else {
                self.edges.add_edge(fl, vl);
                self.edges.add_edge(fl, vr);
                self.edges.add_edge(fr, vl);
                self.edges.add_edge(fr, vr);
            }

            for (&il, &ir) in fuse_inner.iter().tuple_windows() {
                let diffuse_pos = self.vertices[il] + 0.5 * fuse_step + diffuse_off;
                let diffuse = self.add_vertex(diffuse_pos);
                self.edges.add_edge(diffuse, vl);
                self.edges.add_edge(diffuse, vr);
                self.add_subdivided_edge(diffuse, il, nr_subdivs);
                self.add_subdivided_edge(diffuse, ir, nr_subdivs);
            }
        }
    }

    /// note: this function will not update [`Self::shape`]. this must be done separately.
    pub fn extend_custom(&mut self, steps: &[shape::BuildStep]) {
        use shape::{BuildStep, HamTestVersion};
        for step in steps {
            let mut add_edge_between = |v1: usize, v2: usize| {
                if v1 != v2 && v1.max(v2) < self.nr_vertices() && !self.edges.has_edge(v1, v2) {
                    self.edges.add_edge(v1, v2);
                }
            };
            match step {
                &BuildStep::FogTestHamPath(ends, vis, HamTestVersion::Classic) => {
                    self.tranform_to_fog_hamilton_path_test(ends, true, vis);
                },
                &BuildStep::FogTestHamPath(ends, vis, HamTestVersion::Symmetric) => {
                    self.tranform_to_fog_hamilton_path_test_sym(ends, vis, false);
                },
                &BuildStep::FogTestHamPath(ends, vis, HamTestVersion::SymSmallFuse) => {
                    self.tranform_to_fog_hamilton_path_test_sym(ends, vis, true);
                },
                BuildStep::FogTestIsGonnected => {
                    self.tranform_to_fog_hamilton_path_test(None, false, 1);
                },
                &BuildStep::NeighNeighs(n) => {
                    self.edge_pow(n);
                },
                &BuildStep::SubdivEdges(n) => {
                    self.subdivide_all_edges(n, false);
                },
                &BuildStep::Vertex(_, pos) => {
                    self.add_vertex(shape::custom_to_float(pos).into());
                },
                &BuildStep::Edge(v1, v2) => {
                    add_edge_between(v1, v2);
                },
                BuildStep::CompleteBetween(xs, ys) => {
                    for (&x, &y) in itertools::iproduct!(xs, ys) {
                        add_edge_between(x, y);
                    }
                },
                BuildStep::Path(xs) => {
                    for (&x, &y) in xs.iter().tuple_windows() {
                        add_edge_between(x, y);
                    }
                },
                &BuildStep::DeleteEdge(v1, v2) => {
                    if self.edges.has_edge(v1, v2) {
                        self.edges.remove_edge(v1, v2);
                    }
                },
                &BuildStep::DeleteVertex(v) => {
                    if self.vertices.len() > v {
                        self.vertices.remove(v);
                        self.edges.remove_vertex(v);
                    }
                },
                &BuildStep::MoveVertex(v, dv) => {
                    if let Some(pos) = self.vertices.get_mut(v) {
                        *pos += shape::custom_to_float(dv).into();
                    }
                },
            }
        }

        // don't allow creation of the empty graph :o
        if self.nr_vertices() == 0 {
            self.add_vertex(Pos3::from_xy_z(egui::Pos2::ZERO, Z_OFFSET_2D));
        }

        let keep_symmetry = steps.iter().all(|s| matches!(s, BuildStep::NeighNeighs(_)));
        if !keep_symmetry {
            self.sym_group = SymGroup::new_none(self.vertices.len());
        }
    }

    fn new_custom(c: Box<shape::CustomBuild>) -> Self {
        let mut result = Self::new_map_from(c.basis.clone());
        result.extend_custom(&c.build_steps);
        result.shape = shape::Shape::Custom(c);
        result
    }

    /// draws all visible edges, updates `visible` while doing so.
    fn draw_visible_hull_edges(
        &self,
        to_screen: &geo::ToScreen,
        painter: &egui::Painter,
        stroke: egui::Stroke,
        visible: &mut [bool],
        draw_inner_fast: bool,
    ) {
        debug_assert!(
            !draw_inner_fast
                || matches!(
                    self.shape,
                    Shape::Octahedron(_)
                        | Shape::Tetrahedron(_)
                        | Shape::Icosahedron(_)
                        | Shape::InflatedIcosahedron(_, _)
                        | Shape::RegularPolygon2D(_, _)
                )
        );

        debug_assert!(self.uses_surface());
        debug_assert_eq!(visible.len(), self.nr_vertices());
        visible.iter_mut().for_each(|v| *v = false);

        let draw_line = |vertices: &[Pos3], v1, v2| {
            let edge = [to_screen.apply(vertices[v1]), to_screen.apply(vertices[v2])];
            let line = egui::Shape::LineSegment { points: edge, stroke };
            painter.add(line);
        };
        let iter = itertools::izip!(
            self.surface.face_normals.iter(),
            self.surface.faces.iter_rows(),
            self.inner_vertices.iter()
        );
        for (&normal, face, inner) in iter {
            if !to_screen.faces_camera(normal) {
                continue;
            }
            if !to_screen.face_maybe_visible(face.iter().map(|&v| self.vertices[v])) {
                continue;
            }

            //draw edges of self.surface
            for (&u, &v) in face.iter().circular_tuple_windows() {
                draw_line(&self.surface.vertices, u, v);

                //update vertex visibility
                visible[v] = true;
                self.subdivided_edge(u, v).for_each(|v| visible[v] = true);
            }
            inner.clone().for_each(|v| visible[v] = true);

            //draw inner edges
            //this dosn't draw each actual tiny edge, but instead all edges lying in
            //  one line at once.
            //note: updating the vertex visibility below results in this function overall
            //  still having the same O complexity, but combining edges this way yields
            //  smaller screenshots.
            if draw_inner_fast {
                let &[v1, v2, v3] = face else {
                    panic!();
                };
                let edge_1_2 = self.subdivided_edge(v1, v2);
                let edge_1_3 = self.subdivided_edge(v1, v3);
                let edge_2_3 = self.subdivided_edge(v2, v3);

                for (v1, v2) in edge_1_2.zip(edge_1_3) {
                    draw_line(&self.vertices, v1, v2);
                }
                for (v1, v2) in edge_2_3.zip(edge_1_3) {
                    draw_line(&self.vertices, v1, v2);
                }
                for (v1, v2) in edge_1_2.zip(edge_2_3.reversed()) {
                    draw_line(&self.vertices, v1, v2);
                }
            } else {
                // assumption: an inner vertex is only connected to other
                // inner vertices of same face or vertices on edges / corners of face
                let inner_edges = self.edges.neighbors().skip(inner.start);
                for (v, ns) in izip!(inner.clone(), inner_edges) {
                    for n in ns {
                        // only draw each edge in one direction, assume that edges
                        // to face edge / corner are to vertices with smaller index
                        debug_assert!(inner.contains(&n) || n < v);
                        if n < v {
                            draw_line(&self.vertices, v, n);
                        }
                    }
                }
            }
        }
    }

    fn draw_torus_edges(
        &self,
        to_screen: &geo::ToScreen,
        painter: &egui::Painter,
        stroke: egui::Stroke,
        draw_diagonals: bool,
    ) {
        debug_assert!(matches!(
            self.shape,
            Shape::TriangGrid(_, _) | Shape::SquareGrid(_, _)
        ));
        let nr_vs = self.nr_vertices();
        let side_len = f32::sqrt(nr_vs as f32) as usize;
        debug_assert_eq!(side_len * side_len, self.nr_vertices());

        let draw_line = |v1, v2| {
            let p1 = self.vertices[v1];
            let p2 = self.vertices[v2];
            let points = [to_screen.apply(p1), to_screen.apply(p2)];
            painter.add(egui::Shape::LineSegment { points, stroke });
        };

        // draw lines stored als blocks
        for block in 0..side_len {
            let block_start = block * side_len;
            let block_last = block_start + (side_len - 1);
            draw_line(block_start, block_last);
        }

        // draw lines stored at same offset in each block
        {
            let first_block_start = 0;
            let last_block_start = nr_vs - side_len;
            for off in 0..side_len {
                draw_line(first_block_start + off, last_block_start + off);
            }
        }

        if draw_diagonals {
            // only go up to snd-last vertex in both direction, as last is identical
            let first_block_rev = (0..(side_len - 1)).rev();
            let blocks_lasts = (1..side_len).map(|n| n * side_len + (side_len - 1));
            for (v1, v2) in izip!(first_block_rev, blocks_lasts) {
                draw_line(v1, v2);
            }

            // only go up to snd-last vertex in both direction, as last is identical
            // only start at snd vertex, as first is drawn above
            let last_block_rev = ((nr_vs - side_len + 1)..(nr_vs - 1)).rev();
            let blocks_firsts = (1..(side_len - 1)).map(|n| n * side_len);
            for (v1, v2) in izip!(last_block_rev, blocks_firsts) {
                draw_line(v1, v2);
            }
        }
    }

    fn draw_all_edges(
        &self,
        to_screen: &geo::ToScreen,
        painter: &egui::Painter,
        stroke: egui::Stroke,
    ) {
        self.edges.for_each_edge(|v1, v2| {
            let p1 = self.vertices[v1];
            let p2 = self.vertices[v2];
            let points = [to_screen.apply(p1), to_screen.apply(p2)];
            painter.add(egui::Shape::LineSegment { points, stroke });
        });
    }

    fn draw_short_edges(
        &self,
        to_screen: &geo::ToScreen,
        painter: &egui::Painter,
        stroke: egui::Stroke,
    ) {
        self.edges.for_each_edge(|v1, v2| {
            let p1 = self.vertices[v1];
            let p2 = self.vertices[v2];
            if (p1 - p2).length_sq() < 0.25 {
                let points = [to_screen.apply(p1), to_screen.apply(p2)];
                painter.add(egui::Shape::LineSegment { points, stroke });
            }
        });
    }

    fn draw_camera_facing_edges(
        &self,
        to_screen: &geo::ToScreen,
        painter: &egui::Painter,
        stroke: egui::Stroke,
        visible: &mut [bool],
    ) {
        let vis_end = -0.8;
        let screen_dist = |p: Pos3| to_screen.to_plane.signed_dist(p.to_vec3());
        for (p, vis) in izip!(&self.vertices, visible.iter_mut()) {
            *vis = screen_dist(*p) >= vis_end;
        }
        self.edges.for_each_edge(|v1, v2| {
            if !visible[v1] && !visible[v2] {
                return;
            }
            let p1 = self.vertices[v1];
            let p2 = self.vertices[v2];
            let points = [to_screen.apply(p1), to_screen.apply(p2)];

            let p_avg = Pos3::average([p1, p2]);
            let opacity = (screen_dist(p_avg).clamp(vis_end, 1.0) - vis_end) / (1.0 - vis_end);
            let mut stroke = stroke;
            stroke.color = stroke.color.gamma_multiply(opacity);

            painter.add(egui::Shape::LineSegment { points, stroke });
        });
    }

    pub fn draw_edges_and_update_visibility(
        &self,
        to_screen: &geo::ToScreen,
        painter: &egui::Painter,
        stroke: egui::Stroke,
        visible: &mut [bool],
    ) {
        let visible_needs_update = match &self.shape {
            Shape::Octahedron(_)
            | Shape::Tetrahedron(_)
            | Shape::Icosahedron(_)
            | Shape::InflatedIcosahedron(_, _)
            | Shape::RegularPolygon2D(_, _) => {
                self.draw_visible_hull_edges(to_screen, painter, stroke, visible, true);
                false
            },
            Shape::Cube(_)
            | Shape::FabianHamann(_)
            | Shape::Football(_)
            | Shape::Dodecahedron(_) => {
                self.draw_visible_hull_edges(to_screen, painter, stroke, visible, false);
                false
            },
            Shape::TriangGrid(_, wrap) | Shape::SquareGrid(_, wrap) => {
                let draw_diags = matches!(&self.shape, Shape::TriangGrid(_, _));
                self.draw_torus_edges(to_screen, painter, stroke, draw_diags);
                let make_all_visible = wrap.0;
                if make_all_visible {
                    visible.fill(true);
                }
                !make_all_visible
            },
            Shape::SingleVertex | Shape::Random2D(_, _) => {
                self.draw_all_edges(to_screen, painter, stroke);
                true
            },
            Shape::TriangTorusSkewed(_, _) => {
                self.draw_short_edges(to_screen, painter, stroke);
                true
            },
            Shape::Custom(_) | Shape::FromFile(_) => {
                if self.shape.is_3d() {
                    self.draw_camera_facing_edges(to_screen, painter, stroke, visible);
                    false
                } else {
                    self.draw_all_edges(to_screen, painter, stroke);
                    true
                }
            },
        };

        if visible_needs_update {
            debug_assert_eq!(visible.len(), self.nr_vertices());
            for (vis, &pos) in izip!(visible, self.positions()) {
                *vis = to_screen.pos_visible(pos);
            }
        }
    }

    pub fn find_global_minimum(&self, mut f: impl FnMut(usize, Pos3) -> f32) -> (usize, f32) {
        let pot = |v| f(v, self.vertices[v]);
        self.edges.find_global_minimum(pot)
    }

    pub fn from_2d(planar: Embedding2D, shape: Shape) -> Self {
        let (positions_2d, edges) = planar.into_parts();
        const Z: f32 = Z_OFFSET_2D;
        let vertices = positions_2d.iter().map(|p| pos3(p.x, p.y, Z)).collect_vec();
        let sym_group = SymGroup::new_none(vertices.len());
        Self {
            surface: ConvexHull::empty(),
            shape,
            edge_dividing_vertices: Vec::new(),
            inner_vertices: Vec::new(),
            vertices,
            edges,
            sym_group,
        }
    }

    pub fn new_map_from(shape: Shape) -> Self {
        let old_shape = if cfg!(debug_assertions) {
            shape.clone()
        } else {
            Shape::SingleVertex
        };

        let result = match shape {
            Shape::SingleVertex => Self::new_single_vertex(),
            Shape::Icosahedron(res) => Self::new_subdivided_icosahedron(res),
            Shape::Octahedron(res) => Self::new_subdivided_octahedron(res),
            Shape::Tetrahedron(res) => Self::new_subdivided_tetrahedron(res),
            Shape::InflatedIcosahedron(res, pressure) => {
                let res1 = usize::min(res.0, pressure);
                let res2 = if res1 == 0 {
                    res.0
                } else {
                    res.0.saturating_sub(1) / (res1 + 1)
                };
                Self::new_subdivided_subdivided_icosahedron(res1, res2, shape)
            },
            Shape::RegularPolygon2D(res, sides) => {
                Self::new_2d_triangulated_regular_polygon(res, sides)
            },
            Shape::Cube(res) => Self::new_subdivided_cube(res),
            Shape::Dodecahedron(res) => Self::new_subdivided_dodecahedron(res, false, false),
            Shape::Football(res) => Self::new_subdivided_football(res, false),
            Shape::FabianHamann(res) => Self::new_subdivided_football(res, true),
            Shape::Random2D(res, seed) => {
                Self::from_2d(super::random_triangulated(res.0, 8, seed), shape)
            },
            Shape::TriangGrid(res, w) => Self::new_subdivided_triangle_grid(res, w),
            Shape::SquareGrid(res, w) => Self::new_subdivided_squares_grid(res, w),
            Shape::TriangTorusSkewed(dx, dy) => Self::new_skewed_torus(dx, dy),
            Shape::Custom(c) => Self::new_custom(c),
            Shape::FromFile(ff) => shape::FromFile::build(ff),
        };
        debug_assert_eq!(result.shape, old_shape);
        result
    }

    /// returns all faces of [`Self::surface`], which are touched by `v`.
    /// (this means mostly one face, except two when on an edge and more if vertex is vertex of surface.)
    #[allow(dead_code)]
    pub fn faces_of(&self, v: usize) -> SmallVec<[usize; 5]> {
        let v_pos = self.vertices[v];
        let (closest_face, _) = self.surface.dual_edges.find_local_minimum(
            |face_i| {
                let face_mid = Pos3::average(
                    self.surface.faces[face_i].iter().map(|&v| self.surface.vertices[v]),
                );
                //assumes convexity (like so many other places)
                (face_mid - v_pos).length_sq()
            },
            0,
        );
        if self.inner_vertices[closest_face].contains(&v) {
            return smallvec![closest_face];
        }
        let face = &self.surface.faces[closest_face];
        if face.contains(&v) {
            // v is vertex of surface -> is corner of multiple faces
            let mut res = smallvec![closest_face];
            let mut last_face = usize::MAX;
            'next_face: loop {
                let curr_face = *res.last().unwrap();
                for next_face in self.surface.dual_edges.neighbors_of(curr_face) {
                    if next_face == last_face {
                        continue;
                    }
                    if next_face == closest_face {
                        break 'next_face;
                    }
                    if self.surface.faces[next_face].contains(&v) {
                        res.push(next_face);
                        last_face = curr_face;
                        continue 'next_face;
                    }
                }
                break;
            }
            return res;
        }
        for (&v1, &v2) in face.iter().circular_tuple_windows() {
            let edge_index = self.surface.edges.directed_index(v1, v2);
            let edge = self.edge_dividing_vertices[edge_index];
            if edge.clone().contains(&v) {
                let neigh_face = self
                    .surface
                    .dual_edges
                    .neighbors_of(closest_face)
                    .find(|&neigh_face| {
                        let neigh_face = &self.surface.faces[neigh_face];
                        neigh_face.contains(&v1) && neigh_face.contains(&v2)
                    })
                    .unwrap();
                return smallvec![closest_face, neigh_face];
            }
        }
        panic!()
    }
}

impl Default for Embedding3D {
    fn default() -> Self {
        Self::new_subdivided_icosahedron(Resolution(2))
    }
}

fn find_rest_of_circle(
    edges: &Edges,
    path: &mut Vec<usize>,
    circles: &mut Vec<Vec<usize>>,
    nr_left: usize,
) {
    debug_assert!(!path.is_empty());
    if nr_left == 0 {
        let first = *path.first().unwrap();
        let last = path.last().unwrap();
        if edges.neighbors_of(first).contains(last) {
            circles.push(path.clone());
        }
        return;
    }

    let curr = *path.last().unwrap();
    let last = if path.len() > 1 {
        path[path.len() - 2]
    } else {
        usize::MAX
    };
    for n in edges.neighbors_of(curr) {
        if n != last {
            path.push(n);
            find_rest_of_circle(edges, path, circles, nr_left - 1);
            path.pop();
        }
    }
}

fn find_all_circles_at(edges: &Edges, start: usize, circumference: usize) -> Vec<Vec<usize>> {
    if circumference < 3 {
        return Vec::new();
    }
    let mut res = Vec::new();
    for n in edges.neighbors_of(start) {
        let mut path = vec![start, n];
        let nr_left = circumference - path.len();
        find_rest_of_circle(edges, &mut path, &mut res, nr_left);
    }
    res
}

fn find_all_circles(edges: &Edges, circumference: usize) -> BTreeSet<Vec<usize>> {
    let mut res = BTreeSet::new();
    for v in 0..edges.nr_vertices() {
        let new_circles = find_all_circles_at(edges, v, circumference);
        for mut circle in new_circles {
            circle.sort();
            res.insert(circle);
        }
    }
    res
}
