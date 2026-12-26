use serde::{Deserialize, Serialize};

use crate::graph::MutGraph;

use super::{Graph, GraphView};

#[derive(Debug, Clone, Copy, PartialEq, PartialOrd, Eq, Ord, Serialize, Deserialize)]
#[repr(transparent)]
#[serde(transparent)]
pub struct Vertex(u32);

impl Vertex {
    pub const NONE: Self = Self(u32::MAX);

    pub const fn is_none(&self) -> bool {
        self.0 == u32::MAX
    }

    pub fn get(&self) -> usize {
        debug_assert!(!self.is_none());
        self.0 as usize
    }

    pub fn new(val: usize) -> Self {
        debug_assert!(val < u32::MAX as usize);
        Self(val as u32)
    }

    fn partition_empty(vs: &mut [Self]) -> u32 {
        let mut left = 0;
        let mut right = vs.len();
        while left != right {
            if !vs[left].is_none() {
                left += 1;
            } else {
                right -= 1;
                vs.swap(left, right);
            }
        }
        left as u32
    }
}

impl From<Vertex> for usize {
    fn from(value: Vertex) -> Self {
        debug_assert!(!value.is_none());
        value.0 as usize
    }
}

/// basically a variant of [`crate::graph::bool_csr::BoolCSR`],
/// but with the ability to keep buffers.
/// this stores for each vertex, which vertices it neighbors.
pub struct Edges {
    /// concatenation of neighbors for each vertex with possibly some buffer space in between
    flat_data: Vec<Vertex>,
    /// each vertex has half-open interval for range of neighbour indices into [`Self::flat_data`].
    /// for vertex `v`, the _allocated_ space in [`Self::flat_data`] for `v` starts at `self.ranges[v][0]`
    /// and ends at `self.ranges[v + 1][0]`.
    /// the _used_ space starts at `self.ranges[v][0]` as well, but ends at `self.ranges[v][1]`.
    ranges: Vec<[u32; 2]>,
}

fn usize_range([start, end]: &[u32; 2]) -> std::ops::Range<usize> {
    (*start as usize)..(*end as usize)
}

impl Clone for Edges {
    fn clone(&self) -> Self {
        self.clone_with_buffer(0)
    }
}

impl From<&super::EdgeList> for Edges {
    fn from(value: &super::EdgeList) -> Self {
        let nr_vertices = value.nr_vertices();
        let nr_directed_edges = value.count_entries();
        Self::with_capacity(nr_directed_edges, nr_vertices).extend(value.neighbors())
    }
}

#[allow(dead_code)]
impl Edges {
    pub fn new() -> Self {
        Self {
            flat_data: Vec::new(),
            ranges: vec![[0; 2]],
        }
    }

    pub fn used_space(&self) -> usize {
        self.flat_data.len()
    }

    pub fn add_vertex_buffered<I>(&mut self, neighs: I, buffer: usize) -> usize
    where
        I: IntoIterator<Item = usize>,
    {
        let vertex = self.nr_vertices();
        debug_assert_eq!([self.flat_data.len() as u32; 2], self.ranges[vertex]);

        self.flat_data.extend(neighs.into_iter().map(Vertex::new));
        self.ranges[vertex][1] = self.flat_data.len() as u32;
        self.flat_data.extend(std::iter::repeat_n(Vertex::NONE, buffer));
        self.ranges.push([self.flat_data.len() as u32; 2]);
        vertex
    }

    pub fn clone_with_buffer(&self, new_buffer: usize) -> Self {
        let nr_directed_edges = self.compute_nr_directed_edges();
        let new_len = nr_directed_edges + self.nr_vertices() * new_buffer;
        let mut new = Self::with_capacity(new_len, self.nr_vertices());
        for neighs in self.neighbors() {
            new.add_vertex_buffered(neighs, new_buffer);
        }
        debug_assert_eq!(new_len, new.flat_data.len());
        debug_assert_eq!(nr_directed_edges, new.compute_nr_directed_edges());
        new
    }

    pub fn grow(&mut self) {
        let nr_vertices = self.nr_vertices();
        let new_len = nr_vertices + self.degrees().map(|d| d * 2).sum::<usize>();
        let mut new_data = Vec::with_capacity(new_len);
        for range in &mut self.ranges[..nr_vertices] {
            let start = new_data.len();
            new_data.extend_from_slice(&self.flat_data[usize_range(range)]);
            let end = new_data.len();
            new_data.extend(std::iter::repeat_n(Vertex::NONE, 1 + end - start));
            *range = [start as u32, end as u32];
        }
        self.ranges[nr_vertices] = [new_data.len() as u32; 2];
        self.flat_data = new_data;
        debug_assert_eq!(new_len, self.flat_data.len());
        debug_assert_eq!(new_len, self.compute_nr_directed_edges() * 2 + nr_vertices);
    }

    pub fn raw_neighbors_of(&self, v: usize) -> &[Vertex] {
        debug_assert!(v < self.nr_vertices());
        &self.flat_data[usize_range(&self.ranges[v])]
    }

    pub fn raw_neighbors_mut_of(&mut self, v: usize) -> &mut [Vertex] {
        &mut self.flat_data[usize_range(&self.ranges[v])]
    }

    pub fn directed_index(&self, u: usize, v: usize) -> usize {
        self.neighbors_of(u)
            .position(|w| w == v)
            .map(|vi| self.ranges[u][0] as usize + vi)
            .unwrap()
    }

    pub fn all_valid_edge_indices(&self) -> Vec<bool> {
        self.flat_data.iter().map(|e| !e.is_none()).collect()
    }

    pub fn edge_at_index(&self, index: usize) -> (usize, usize) {
        let u = self.ranges.partition_point(|r| r[0] as usize <= index) - 1;
        (u, self.flat_data[index].get())
    }
}

impl GraphView for Edges {
    fn nr_vertices(&self) -> usize {
        self.ranges.len() - 1
    }

    fn neighbors(
        &self,
    ) -> impl ExactSizeIterator<Item = impl ExactSizeIterator<Item = usize> + Clone> + Clone {
        let flat_slice = |r| self.flat_data[usize_range(r)].iter().map(Vertex::get);
        self.ranges[..self.nr_vertices()].iter().map(flat_slice)
    }

    fn neighbors_of(&self, v: usize) -> impl ExactSizeIterator<Item = usize> + Clone {
        self.raw_neighbors_of(v).iter().map(Vertex::get)
    }

    fn has_directed_edge(&self, u: usize, v: usize) -> bool {
        self.raw_neighbors_of(u).contains(&Vertex::new(v))
    }

    fn degrees(&self) -> impl ExactSizeIterator<Item = usize> {
        let valid_range = &self.ranges[..self.nr_vertices()];
        valid_range.iter().map(|[a, b]| (b - a) as usize)
    }
}

impl Graph for Edges {
    fn with_capacity(nr_directed_edges: usize, nr_vertices: usize) -> Self {
        let flat_data = Vec::with_capacity(nr_directed_edges);
        let mut ranges = Vec::with_capacity(nr_vertices + 1);
        ranges.push([0; 2]);
        Self { flat_data, ranges }
    }

    fn add_vertex(&mut self, neighs: impl IntoIterator<Item = usize>) -> usize {
        let vertex = self.nr_vertices();
        debug_assert_eq!([self.flat_data.len() as u32; 2], self.ranges[vertex]);

        self.flat_data.extend(neighs.into_iter().map(Vertex::new));
        self.ranges[vertex][1] = self.flat_data.len() as u32;
        self.ranges.push([self.flat_data.len() as u32; 2]);
        vertex
    }

    fn raw_neighbors_of(&self, v: usize) -> &[impl Into<usize> + Copy] {
        self.raw_neighbors_of(v)
    }
}

impl MutGraph for Edges {
    fn add_isolated_vertex(&mut self, size_hint: usize) -> usize {
        self.add_vertex_buffered(std::iter::empty(), size_hint)
    }

    fn add_directed_edge(&mut self, u: usize, v: usize) {
        debug_assert!(
            !self.has_directed_edge(u, v),
            "why would u want to add an already existing edge?"
        );
        let stored_v = Vertex::new(v);
        loop {
            // w is vertex after u and there is space between -> use it.
            if let [[_, u_end], [w_start, _], ..] = &mut self.ranges[u..]
                && u_end < w_start
            {
                self.flat_data[*u_end as usize] = stored_v;
                *u_end += 1;
                break;
            }
            // w is vertex before u and there is space between -> use it.
            if let [.., [_, w_end], [u_start, _]] = &mut self.ranges[..=u]
                && w_end < u_start
            {
                *u_start -= 1;
                self.flat_data[*u_start as usize] = stored_v;
                break;
            }
            assert!(u < self.nr_vertices());
            // guarantees next iteration to exit
            self.grow();
        }
    }

    fn remove_directed_edge(&mut self, u: usize, v: usize) {
        debug_assert!(self.has_directed_edge(u, v));
        let index_uv = self.directed_index(u, v);
        self.flat_data[index_uv] = Vertex::NONE;
        Vertex::partition_empty(self.raw_neighbors_mut_of(u));
        self.ranges[u][1] -= 1;
    }

    fn remove_vertex(&mut self, v: usize) {
        debug_assert!(v < self.nr_vertices());
        for neigh in self.raw_neighbors_mut_of(v) {
            *neigh = Vertex::NONE;
        }
        self.ranges.remove(v);
        let stored_v = Vertex::new(v);
        for neigh in &mut self.flat_data {
            if *neigh == stored_v {
                *neigh = Vertex::NONE;
            } else if *neigh > stored_v && *neigh != Vertex::NONE {
                neigh.0 -= 1;
            }
        }
        let nr_vertices = self.nr_vertices();
        for range in &mut self.ranges[..nr_vertices] {
            let raw_neighs = &mut self.flat_data[usize_range(range)];
            range[1] = range[0] + Vertex::partition_empty(raw_neighs);
        }
    }
}

#[cfg(test)]
mod test {
    use super::*;
    use itertools::Itertools;

    #[test]
    fn use_buffer() {
        let original = [
            vec![1, 2, 3],
            vec![0, 2, 3],
            vec![0, 1],
            vec![0],
            vec![],
            vec![1],
        ];
        let mut edges = Edges::new().extend(original.clone());

        let nr_og_edges = edges.compute_nr_directed_edges();
        let degrees = [3, 3, 2, 1, 0, 1];
        assert_eq!(nr_og_edges, degrees.iter().sum());
        assert_eq!(nr_og_edges, edges.flat_data.len());
        assert_eq!(degrees[..], edges.degrees().collect_vec()[..]);

        edges.add_directed_edge(4, 0);
        edges.add_directed_edge(4, 1);
        edges.add_directed_edge(4, 2);
        edges.add_directed_edge(4, 3);
        assert_eq!(edges.compute_nr_directed_edges(), nr_og_edges + 4);
        assert_eq!([3, 3, 2, 1, 4, 1][..], edges.degrees().collect_vec()[..]);

        edges.add_directed_edge(4, 5);
        assert_eq!(edges.compute_nr_directed_edges(), nr_og_edges + 5);
        assert_eq!([3, 3, 2, 1, 5, 1][..], edges.degrees().collect_vec()[..]);

        edges = edges.clone_with_buffer(0);
        assert_eq!(edges.flat_data.len(), nr_og_edges + 5);
        assert_eq!(edges.compute_nr_directed_edges(), nr_og_edges + 5);
        assert_eq!([3, 3, 2, 1, 5, 1][..], edges.degrees().collect_vec()[..]);

        assert_eq!(edges.neighbors_of(0).collect_vec(), original[0]);
        assert_eq!(edges.neighbors_of(1).collect_vec(), original[1]);
        assert_eq!(edges.neighbors_of(2).collect_vec(), original[2]);
        assert_eq!(edges.neighbors_of(3).collect_vec(), original[3]);
        assert_eq!(edges.neighbors_of(4).collect_vec(), vec![2, 1, 0, 3, 5]);
        assert_eq!(edges.neighbors_of(5).collect_vec(), original[5]);
    }

    #[test]
    fn fill_allocated() {
        let mut edges = Edges::with_capacity(10, 4);
        assert_eq!(edges.compute_nr_directed_edges(), 0);

        for v in 0..10 {
            edges.add_isolated_vertex(4);
            for i in 0..4 {
                edges.add_directed_edge(v, (v + i) % 10);
            }
        }
        assert_eq!(
            edges.neighbors().map(|ns| ns.collect_vec()).collect_vec(),
            (0..10)
                .map(|v| (0..4).map(|i| (v + i) % 10).collect_vec())
                .collect_vec()
        );
        assert_eq!(edges.compute_nr_directed_edges(), 10 * 4);
        assert_eq!(edges.flat_data.len(), 10 * 4);
    }

    #[test]
    fn build_iteratively() {
        let mut edges = Edges::new();
        assert_eq!(edges.nr_vertices(), 0);
        edges.add_vertex([4, 1]);
        assert_eq!(edges.nr_vertices(), 1);
        edges.add_vertex([0, 2]);
        assert_eq!(edges.nr_vertices(), 2);
        edges.add_vertex([1, 3]);
        assert_eq!(edges.nr_vertices(), 3);
        edges.add_vertex([2, 4]);
        assert_eq!(edges.nr_vertices(), 4);
        edges.add_vertex([3, 0]);
        assert_eq!(edges.nr_vertices(), 5);

        for v in 0..5 {
            assert!(edges.has_edge(v, (v + 1) % 5));
            assert!(!edges.has_edge(v, (v + 2) % 5));
            assert!(!edges.has_edge(v, (v + 3) % 5));
            assert!(edges.has_edge(v, (v + 4) % 5));
        }
    }

    #[test]
    fn eq_edgelist() {
        use crate::graph::{Embedding3D, Resolution, Shape};
        let compare = |shape: Shape| {
            let graph = Embedding3D::new_map_from(shape);
            let list = graph.edges();
            let csr = Edges::from(list);
            list.for_each_edge(|u, v| assert!(csr.has_edge(u, v)));
            csr.for_each_edge(|u, v| assert!(list.has_edge(u, v)));
        };

        compare(Shape::Cube(Resolution(2)));
        compare(Shape::Dodecahedron(Resolution(3)));
        compare(Shape::RegularPolygon2D(Resolution(5), 5));
    }

    #[test]
    fn delete_parts() {
        let mut edges = Edges::new();
        let nr_vertices = 10;
        for v in 0..nr_vertices {
            edges.add_vertex([(v + nr_vertices - 1) % nr_vertices, (v + 1) % nr_vertices]);
        }
        assert_eq!(nr_vertices, edges.nr_vertices());
        assert_eq!(2 * nr_vertices, edges.compute_nr_directed_edges());
        assert!(edges.is_connected());
        assert!(edges.has_path(&[0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 0]));

        edges.remove_edge(0, 1);
        assert_eq!(nr_vertices, edges.nr_vertices());
        assert_eq!(2 * nr_vertices - 2, edges.compute_nr_directed_edges());
        assert!(edges.is_connected());

        edges.remove_vertex(4);
        assert_eq!(nr_vertices - 1, edges.nr_vertices());
        assert_eq!(2 * nr_vertices - 6, edges.compute_nr_directed_edges());
        assert!(!edges.is_connected());

        edges.add_edge(3, 4);
        assert_eq!(2 * nr_vertices - 4, edges.compute_nr_directed_edges());
        assert!(edges.is_connected());
        assert!(edges.has_path(&[1, 2, 3, 4, 5, 6, 7, 8, 0]));
    }
}
