use std::collections::VecDeque;

use itertools::Itertools;

use super::geo;

/// purpose build data structure for very regular neighbor relations.
/// the same space is kept for each node's neighbors. this is only efficient if most nodes have
/// close to the maximum graph degree. even a single outliar
/// with larger degree will greatly diminish the efficiency of this approach.
#[allow(dead_code)]
pub mod edgelist;

pub mod edges;
pub use edges::Edges;

/// 2D embeddings of planar graphs
pub mod planar;
pub use planar::*;

pub mod hull;
pub use hull::*;

/// convex 3D embeddings of planar graphs
pub mod planar3d;
pub use planar3d::*;

/// bruteforce algortithms to compute the lazy-cop number of a graph
pub mod bruteforce;

pub mod shape;
pub use shape::{Resolution, Shape, Wrap};

/// compressed sparse row matrix for bool entries, e.g. no actual value array exists
/// great to e.g. store neighbors in a sparse (for example planar) graph
pub mod bool_csr;

/// a finite graph with next to no assumptions on how it is stored.
/// vertices are passed as [`usize`].
/// unlike the traits [`Graph`] and [`MutGraph`] building on this base,
/// [`GraphView`] has no assumptions on how vertices are numbered.
pub trait GraphView {
    fn nr_vertices(&self) -> usize;

    /// for each vertex, enumerates the neighbors of this vertex
    fn neighbors(
        &self,
    ) -> impl ExactSizeIterator<Item = impl ExactSizeIterator<Item = usize> + Clone> + Clone;

    /// enumerates the neighbors of `v`
    fn neighbors_of(&self, v: usize) -> impl ExactSizeIterator<Item = usize> + Clone;

    fn has_directed_edge(&self, u: usize, v: usize) -> bool {
        self.neighbors_of(u).contains(&v)
    }

    /// assumes that graph is undirected.
    fn has_edge(&self, u: usize, v: usize) -> bool {
        let res = self.has_directed_edge(u, v);
        debug_assert_eq!(res, self.has_directed_edge(v, u));
        res
    }

    /// assumes that graph is undirected.
    fn has_path(&self, path: &[usize]) -> bool {
        path.iter().array_windows().all(|[&u, &v]| self.has_edge(u, v))
    }

    /// assumes undirected edges, iterates over every edge only in one direction,
    /// e.g. one can assume f is called with ordered parameters (fst <= snd)
    fn for_each_edge(&self, mut f: impl FnMut(usize, usize)) {
        for (u, neighs) in self.neighbors().enumerate() {
            for v in neighs {
                if v <= u {
                    f(u, v)
                }
            }
        }
    }

    /// for each vertex and in the same order iterated over by [`Self::neighbors`],
    /// returns how many neighbors this vertex has.
    fn degrees(&self) -> impl ExactSizeIterator<Item = usize> {
        self.neighbors().map(|ns| ns.len())
    }

    /// sum of all neighbor sizes
    fn count_directed_edges(&self) -> usize {
        self.degrees().sum()
    }

    /// maximum number of neighbors
    fn compute_max_degree(&self) -> usize {
        self.degrees().max().unwrap_or(0)
    }

    /// minimum number of neighbors
    #[allow(dead_code)]
    fn compute_min_degree(&self) -> usize {
        self.degrees().min().unwrap_or(usize::MAX)
    }

    /// everything in queue is starting point and expected to already have the correct distance
    fn calc_distances_to_with<F>(
        &self,
        distances: &mut [isize],
        mut select: F,
        queue: &mut VecDeque<usize>,
    ) where
        F: FnMut(usize, &[isize], isize) -> bool,
    {
        debug_assert_eq!(distances.len(), self.nr_vertices());
        let mut local_queue = std::mem::take(queue);
        while let Some(v) = local_queue.pop_front() {
            let new_dist = distances[v] + 1;
            for n in self.neighbors_of(v) {
                if select(n, distances, new_dist) {
                    distances[n] = new_dist;
                    local_queue.push_back(n);
                }
            }
        }
        *queue = local_queue;
    }

    /// everything in queue is starting point and expected to already have the correct distance
    fn calc_distances_to(&self, queue: &mut VecDeque<usize>, distances: &mut [isize]) {
        self.calc_distances_to_with(distances, |n, dists, new_dist| dists[n] > new_dist, queue)
    }

    /// paintbucket tool, all in queue are starting vertices, is_old decides if a color is changed to new
    /// and can therefore also access colors as snd parameter
    fn recolor_region_with<Color, F>(
        &self,
        new: Color,
        colors: &mut [Color],
        mut is_old: F,
        queue: &mut VecDeque<usize>,
    ) -> usize
    where
        Color: Eq + Clone + std::fmt::Debug,
        F: FnMut(usize, &[Color]) -> bool,
    {
        debug_assert_eq!(self.nr_vertices(), colors.len());
        let mut nr_colored = 0;
        let mut local_queue = std::mem::take(queue);
        while let Some(v) = local_queue.pop_front() {
            debug_assert_eq!(colors[v], new);
            for n in self.neighbors_of(v) {
                //seems redundant at first for the simple recolor_region case,
                //but prevents getting stuck in the case of old == new
                if colors[n] == new {
                    continue;
                }
                if is_old(n, colors) {
                    nr_colored += 1;
                    colors[n] = new.clone();
                    local_queue.push_back(n);
                }
            }
        }
        *queue = local_queue;
        nr_colored
    }

    fn recolor_with_init<'a, Color, F, I>(
        &self,
        new: Color,
        colors: &mut [Color],
        is_old: F,
        queue: &mut VecDeque<usize>,
        init: I,
    ) -> usize
    where
        Color: Eq + Clone + std::fmt::Debug,
        F: FnMut(usize, &[Color]) -> bool,
        I: IntoIterator<Item = &'a usize>,
    {
        debug_assert!(queue.is_empty());
        for &v in init {
            colors[v] = new.clone();
            queue.push_back(v);
        }
        self.recolor_region_with(new, colors, is_old, queue)
    }

    /// paintbucket tool, all in queue are starting vertices
    fn recolor_region<Color>(
        &self,
        (old, new): (Color, Color),
        colors: &mut [Color],
        queue: &mut VecDeque<usize>,
    ) -> usize
    where
        Color: Eq + Clone + std::fmt::Debug,
    {
        debug_assert_ne!(old, new); //technically not needed, but why would anyone want that?
        self.recolor_region_with(new, colors, |n, cs| cs[n] == old, queue)
    }

    /// walks the graph starting at `start_vertex`
    /// and always chosing the step with the largest decrease in function value.
    /// ends in a local minimum.
    fn find_local_minimum<T>(
        &self,
        mut potential: impl FnMut(usize) -> T,
        start_vertex: usize,
    ) -> (usize, T)
    where
        T: PartialOrd,
    {
        let mut nearest = start_vertex;
        let mut smallest_pot = potential(start_vertex);
        let mut maybe_neighbor_better = true;
        while maybe_neighbor_better {
            maybe_neighbor_better = false;
            for neigh in self.neighbors_of(nearest) {
                let neigh_pot = potential(neigh);
                if neigh_pot < smallest_pot {
                    nearest = neigh;
                    smallest_pot = neigh_pot;
                    maybe_neighbor_better = true;
                }
            }
        }
        (nearest, smallest_pot)
    }

    /// calls `potential` for _every_ vertex in the graph,
    /// returns an arbitrary vertex with minimum potential.
    fn find_global_minimum<T>(&self, mut potential: impl FnMut(usize) -> T) -> (usize, T)
    where
        T: PartialOrd,
    {
        let mut best = 0;
        let mut smallest_pot = potential(0);
        for v in 0..self.nr_vertices() {
            let v_pot = potential(v);
            if v_pot < smallest_pot {
                best = v;
                smallest_pot = v_pot;
            }
        }
        (best, smallest_pot)
    }

    /// tests if every vertex can be reached from vertex `0`.
    /// note: connectivity only follows for undirected graphs.
    fn is_connected(&self) -> bool {
        if self.nr_vertices() == 0 {
            return true;
        }
        let mut discovered = vec![false; self.nr_vertices()];
        discovered[0] = true;
        let mut stack = vec![0];
        while let Some(v) = stack.pop() {
            debug_assert!(discovered[v]);
            for neigh in self.neighbors_of(v) {
                if !discovered[neigh] {
                    discovered[neigh] = true;
                    stack.push(neigh);
                }
            }
        }
        discovered.into_iter().all(|x| x)
    }
}

/// an explicitly stored graph that can be build vertex by vertex, which all neighbors know when a new vertex is added.
/// a vertex is identified by it's [`usize`] index.
/// this trait requires the valid vertices to be the range `0..self.nr_vertices()`.
pub trait Graph: GraphView + Sized + Clone {
    /// creates an empty graph with space to expand without reallocating.
    /// the passed values are only hints.
    /// no guarantee on when a reallocation takes place is given.
    fn with_capacity(nr_directed_edges: usize, nr_vertices: usize) -> Self;

    /// adds a vertex with index [`GraphView::nr_vertices`]. This value is also returned.
    /// the passed neighbors are inserted at the new vertex.
    /// note: although we return the new vertex index for convenience, this is really fixed.
    /// otherwise it wouldn't make sense to pass in the neighbor indices.
    fn add_vertex(&mut self, neighs: impl IntoIterator<Item = usize>) -> usize;

    /// returns a reference to the underlying storage for all neighbors of `v`.
    /// every slice entry represents a valid neighbor.
    fn raw_neighbors_of(&self, v: usize) -> &[impl Into<usize> + Copy];

    /// usually called when `self` is an empty graph, maybe with some preallocated capacity.
    /// it is perfectly valid to deviate from the norm.
    fn extend(mut self, iter: impl IntoIterator<Item = impl IntoIterator<Item = usize>>) -> Self {
        for neighs in iter {
            self.add_vertex(neighs);
        }
        self
    }

    /// `nr_directed_edges` is a hint and has no guarantee to effect the function call in any specific manner.
    fn from_iter(
        iter: impl ExactSizeIterator<Item = impl IntoIterator<Item = usize>>,
        nr_directed_edges: usize,
    ) -> Self {
        Self::with_capacity(nr_directed_edges, iter.len()).extend(iter)
    }

    /// all vertices with distance <= `n` become neighbors (except no vertex is neighbor to itself).
    fn pow(&self, n: usize) -> Self {
        if n == 0 {
            let iter = std::iter::repeat_n(std::iter::empty(), self.nr_vertices());
            return Self::with_capacity(0, self.nr_vertices()).extend(iter);
        }
        let mut result = Vec::from_iter(self.neighbors().map(|ns| ns.collect_vec()));
        for _ in 1..n {
            for (v, ns) in itertools::izip!(0.., &mut result) {
                for ni in 0..ns.len() {
                    ns.extend(self.neighbors_of(ns[ni]));
                }
                ns.sort();
                ns.dedup();
                ns.retain(|&u| u != v);
            }
        }
        let nr_edges = result.iter().map(Vec::len).sum();
        Self::with_capacity(nr_edges, self.nr_vertices()).extend(result)
    }

    fn build_from<GV: GraphView>(view: &GV) -> Self {
        let nr_directed_edges = view.count_directed_edges();
        let nr_vertices = view.nr_vertices();
        Self::with_capacity(nr_directed_edges, nr_vertices).extend(view.neighbors())
    }
}

/// this graph can be build in any order and additionally allows delation of edges and vertices.
/// note: a vertex deletion shifts the indices of all vertices that come after it, as is required by [`Graph`].
pub trait MutGraph: Graph {
    #[allow(dead_code)]
    fn add_isolated_vertex(&mut self, size_hint: usize) -> usize;

    fn add_directed_edge(&mut self, u: usize, v: usize);

    fn remove_directed_edge(&mut self, u: usize, v: usize);

    /// note that this must shift down the indices of all larger vertices by one,
    /// as [`Graph`] assumes there are no gaps between vertex indices.
    fn remove_vertex(&mut self, v: usize);

    fn add_edge(&mut self, u: usize, v: usize) {
        self.add_directed_edge(u, v);
        self.add_directed_edge(v, u);
    }

    fn remove_edge(&mut self, u: usize, v: usize) {
        self.remove_directed_edge(u, v);
        self.remove_directed_edge(v, u);
    }

    fn add_path_edges(&mut self, path: impl Iterator<Item = usize>) {
        for (u, v) in path.tuple_windows() {
            self.add_edge(u, v);
        }
    }
}
