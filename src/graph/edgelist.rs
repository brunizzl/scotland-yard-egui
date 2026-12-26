use serde::{Deserialize, Serialize};
use std::iter::{ExactSizeIterator, Map};
use std::slice::{Chunks, Iter};

use super::{Graph, GraphView, MutGraph};

#[derive(Debug, Clone, Copy, PartialEq, PartialOrd, Eq, Ord, Serialize, Deserialize)]
#[repr(transparent)]
pub struct Index {
    val: u32,
}

impl Index {
    pub const fn new(x: usize) -> Self {
        Self { val: x as u32 }
    }

    pub const NONE: Index = Self::new(u32::MAX as usize);

    pub const fn is_none(&self) -> bool {
        self.val == Self::NONE.val
    }

    pub const fn get(&self) -> Option<usize> {
        if self.is_none() {
            None
        } else {
            Some(self.val as usize)
        }
    }
}

impl Default for Index {
    fn default() -> Self {
        Index::NONE
    }
}

impl From<usize> for Index {
    fn from(value: usize) -> Self {
        Self::new(value)
    }
}
impl From<Index> for usize {
    fn from(value: Index) -> Self {
        value.get().unwrap()
    }
}

fn find(xs: &mut [Index], y: Index) -> Option<&mut Index> {
    xs.iter_mut().find(|&&mut x| x == y)
}

fn next_unused(xs: &mut [Index]) -> Option<&mut Index> {
    find(xs, Index::NONE)
}

fn take_active(xs: &[Index]) -> Map<Iter<'_, Index>, fn(&Index) -> usize> {
    let end = xs.iter().position(Index::is_none).unwrap_or(xs.len());
    debug_assert!(xs[end..].iter().all(Index::is_none));
    xs[..end].iter().map(|n| n.val as usize)
}

/// works great if most vertices have degree close to the maximum degree, as every vertex
/// allocates the same space for potential neighbors
/// CAUTION: if only few vertices have close to the maximum degree (e.g. with one central vertex),
/// this structure is way worse than using a vector for each vertices' neighbors.
/// The more flexible approach is a use of [`crate::graph::bool_csr::BoolCSR`] to store edges.
#[derive(Clone, Serialize, Deserialize)]
pub struct EdgeList {
    next_shrink_check_len: usize,
    max_neighbors: usize,
    length: usize,
    entries: Vec<Index>,
}

impl EdgeList {
    /// upper bound for edge indices
    pub fn used_space(&self) -> usize {
        self.entries.len()
    }

    #[allow(dead_code)]
    pub fn max_neighbors(&self) -> usize {
        self.max_neighbors
    }

    pub fn compute_max_degree(&self) -> usize {
        self.neighbors().fold(0, |acc, neighs| usize::max(acc, neighs.len()))
    }

    pub fn compute_min_degree(&self) -> usize {
        self.neighbors()
            .fold(usize::MAX, |acc, neighs| usize::min(acc, neighs.len()))
    }

    pub fn new(max_neighbors: usize, length: usize) -> Self {
        let vec_len = max_neighbors * length;
        let entries = vec![Index::NONE; vec_len];
        let next_shrink_check_len = (length * 3) / 2 + 10;
        Self {
            next_shrink_check_len,
            max_neighbors,
            length,
            entries,
        }
    }

    pub fn empty() -> Self {
        Self::new(6, 0)
    }

    pub fn increase_capacity(&mut self, new_max_neighbors: usize) {
        debug_assert!(self.max_neighbors < new_max_neighbors);
        let new_vec_len = self.length * new_max_neighbors;
        let mut new_entries = vec![Index::NONE; new_vec_len];
        for v in 0..self.length {
            for i in 0..self.max_neighbors {
                let old_index = v * self.max_neighbors + i;
                let new_index = v * new_max_neighbors + i;
                new_entries[new_index] = self.entries[old_index];
            }
        }
        self.max_neighbors = new_max_neighbors;
        self.entries = new_entries;
    }

    pub fn maybe_shrink_capacity(&mut self, allowed_excess: usize) {
        let new_max_neighs = self.compute_max_degree() + allowed_excess;
        if new_max_neighs < self.max_neighbors {
            let mut old_start = 0;
            let mut old_end = self.max_neighbors;
            let mut new_start = 0;
            let mut new_end = new_max_neighs;
            for _v in 0..self.length {
                for (old_i, new_i) in (old_start..old_end).zip(new_start..new_end) {
                    self.entries[new_i] = self.entries[old_i];
                }
                old_start = old_end;
                old_end += self.max_neighbors;
                new_start = new_end;
                new_end += new_max_neighs;
            }
            self.max_neighbors = new_max_neighs;
            self.entries.truncate(new_max_neighs * self.length);
        }
    }

    /// keeps all edges the same, but adds space for edges of a new vertex
    /// returns index of that new vertex
    pub fn add_vertex(&mut self) -> usize {
        let new_index = self.length;
        let new_len = self.length + 1;
        if self.next_shrink_check_len <= new_len {
            self.maybe_shrink_capacity(2);
            self.next_shrink_check_len = (new_len * 3) / 2;
        }
        self.entries
            .resize(self.entries.len() + self.max_neighbors, Index::NONE);
        self.length = new_len;
        new_index
    }

    fn potential_neighbors(&self) -> Chunks<'_, Index> {
        debug_assert!(self.max_neighbors > 0 || self.entries.is_empty());
        self.entries.chunks(self.max_neighbors.max(1))
    }

    pub fn count_entries(&self) -> usize {
        self.neighbors().fold(0, |acc, neigh| acc + neigh.len())
    }

    pub fn potential_neighbors_mut(&mut self) -> std::slice::ChunksMut<'_, Index> {
        debug_assert!(self.max_neighbors > 0 || self.entries.is_empty());
        self.entries.chunks_mut(self.max_neighbors.max(1))
    }

    pub fn neighbors_mut(&mut self) -> impl ExactSizeIterator<Item = &mut [Index]> + '_ {
        self.potential_neighbors_mut().map(|chunk| {
            let end = chunk.iter().position(Index::is_none).unwrap_or(chunk.len());
            debug_assert!(chunk[end..].iter().all(Index::is_none));
            &mut chunk[..end]
        })
    }

    pub fn raw_neighbors_of(&self, v: usize) -> &[Index] {
        let start = self.max_neighbors * v;
        let storage_end = self.max_neighbors * (v + 1);
        let storage = &self.entries[start..storage_end];
        let logic_end = storage.iter().position(Index::is_none).unwrap_or(storage.len());
        &storage[..logic_end]
    }

    pub fn neighbors_mut_of(&mut self, v: usize) -> &mut [Index] {
        debug_assert!(v < self.length);
        let start = self.max_neighbors * v;
        let end = self.max_neighbors * (v + 1);
        &mut self.entries[start..end]
    }

    /// depends on self.max_neighbors
    pub fn directed_index(&self, v1: usize, v2: usize) -> usize {
        self.neighbors_of(v1)
            .position(|v| v == v2)
            .map(|v2_pos| {
                let v1_neighs_range_start = v1 * self.max_neighbors;
                v1_neighs_range_start + v2_pos
            })
            .unwrap()
    }

    pub fn all_valid_edge_indices(&self) -> Vec<bool> {
        self.entries.iter().map(|e| !e.is_none()).collect()
    }

    pub fn edge_at_index(&self, index: usize) -> (usize, usize) {
        let v1 = index / self.max_neighbors;
        let v2_pos = index % self.max_neighbors;
        let v2 = self.neighbors_of(v1).nth(v2_pos).unwrap();
        (v1, v2)
    }
} //impl EdgeList

impl GraphView for EdgeList {
    fn nr_vertices(&self) -> usize {
        self.length
    }

    fn neighbors(
        &self,
    ) -> impl ExactSizeIterator<Item = impl ExactSizeIterator<Item = usize> + Clone> + Clone {
        self.potential_neighbors().map(take_active)
    }

    fn neighbors_of(&self, v: usize) -> impl ExactSizeIterator<Item = usize> + Clone {
        debug_assert!(v < self.length);
        let start = self.max_neighbors * v;
        let storage_end = self.max_neighbors * (v + 1);
        take_active(&self.entries[start..storage_end])
    }
}

impl Graph for EdgeList {
    fn with_capacity(nr_directed_edges: usize, nr_vertices: usize) -> Self {
        let max_neighbors = usize::max(1, nr_directed_edges / nr_vertices);
        let entries_capacity = max_neighbors * nr_vertices;
        let entries = Vec::with_capacity(entries_capacity);
        let next_shrink_check_len = (nr_vertices * 3) / 2 + 10;
        Self {
            next_shrink_check_len,
            max_neighbors,
            length: 0,
            entries,
        }
    }

    fn add_vertex(&mut self, neighs: impl IntoIterator<Item = usize>) -> usize {
        let u = self.add_vertex();
        for v in neighs {
            self.add_directed_edge(u, v);
        }
        u
    }

    fn raw_neighbors_of(&self, v: usize) -> &[impl Into<usize> + Copy] {
        self.raw_neighbors_of(v)
    }
}

impl MutGraph for EdgeList {
    fn add_directed_edge(&mut self, v1: usize, v2: usize) {
        debug_assert!(
            !self.has_directed_edge(v1, v2),
            "why would u want to add an already existing edge?"
        );
        let i2 = Index::new(v2);
        loop {
            if let Some(e1) = next_unused(self.neighbors_mut_of(v1)) {
                *e1 = i2;
                break;
            }
            //guarantees next iteration to exit
            self.increase_capacity(self.max_neighbors + 2);
        }
    }

    fn add_isolated_vertex(&mut self, _size_hint: usize) -> usize {
        self.add_vertex()
    }

    fn remove_directed_edge(&mut self, u: usize, v: usize) {
        debug_assert!(self.has_directed_edge(u, v));
        if let Some(neigh) = find(self.neighbors_mut_of(u), Index::new(v)) {
            *neigh = Index::NONE;
        }
        //keep NONE at end
        self.neighbors_mut_of(u).sort();
    }

    fn remove_vertex(&mut self, v: usize) {
        // remove neighbors list of vertex
        {
            let removal_start = self.max_neighbors * v;
            let removal_range = removal_start..(removal_start + self.max_neighbors);
            if self.entries.len() < removal_range.end {
                return;
            }
            let mut i = 0;
            self.entries.retain(|_| {
                let remove = removal_range.contains(&i);
                i += 1;
                !remove
            });
            self.length -= 1;
        }
        // remove vertex mention in other neighbors + shift larger vertices down.
        for neighs in self.neighbors_mut() {
            for raw_neigh in neighs.iter_mut() {
                let neigh = raw_neigh.get().unwrap();
                if neigh == v {
                    *raw_neigh = Index::NONE;
                }
                if neigh > v {
                    raw_neigh.val -= 1;
                }
            }
            neighs.sort_unstable();
        }
    }
}
