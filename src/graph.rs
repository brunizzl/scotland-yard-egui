use super::geo;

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

/// close relative of bool_csr, except it allows incremental construction.
pub mod edges;
pub use edges::Edges;

/// abstractions that enable a data structure to look like a graph.
pub mod graph_traits;
pub use graph_traits::{Graph, GraphView, MutGraph};
