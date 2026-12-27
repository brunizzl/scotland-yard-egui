//! this module does the bruteforce computation part for [`crate::graph::planar3d::fog`].
//! there are no longer two parties (cops vs robber), but just a single cleaning party.
//! we say a graph is _m-visibility-k-cleanable_, if `k` cleaners with visibility `m` have
//! a strategy to remove all fog. should such a strategy exist, it will be found here.

use std::collections::{BinaryHeap, TryReserveError, VecDeque};

use itertools::{Itertools, izip};
use serde::{Deserialize, Serialize};

use crate::graph::Graph;

use super::RawCops as RawCleaners;
use super::fog_util::*;
use super::{CopRules, MAX_COPS, thread_manager};

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct FogParams {
    pub visibility: usize,
    pub fog_speed: isize,
    pub best_solution: bool,
}

impl FogParams {
    pub fn new(visibility: usize, fog_speed: isize, best_solution: bool) -> Self {
        Self {
            visibility,
            fog_speed,
            best_solution,
        }
    }
}

impl Default for FogParams {
    fn default() -> Self {
        Self::new(1, 1, true)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct PackedCleaners(usize);

impl PackedCleaners {
    pub fn from_raw(nr_vertices: usize, positions: &[usize]) -> Self {
        debug_assert!(positions.is_sorted());
        let mut result = 0;
        for &cleaner in positions.iter().rev() {
            result *= nr_vertices;
            debug_assert!(cleaner < nr_vertices);
            result += cleaner;
        }
        Self(result)
    }

    pub fn into_raw(mut self, nr_cleaners: usize, nr_vertices: usize) -> RawCleaners {
        let mut raw = RawCleaners::uninit(nr_cleaners);
        for i in 0..nr_cleaners {
            raw[i] = self.0 % nr_vertices;
            self.0 /= nr_vertices;
        }
        debug_assert!(raw.is_sorted());
        raw
    }
}

struct FogState {
    fog: Fog,
    prev: PackedCleaners,
}

/// this a a game state that has no information where it comes from.
/// -> only useful in combination whith [`FogState`]
#[derive(PartialEq, Eq)]
struct QueueEntry {
    fog: Fog,
    cleaners: PackedCleaners,
}

impl std::cmp::Ord for QueueEntry {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        // note: this is function is called when we are stored in a max-heap.
        // -> values that are larger should be better to investigate further.
        // -> smaller number of foggy vertices is good to prioritize.
        let nr_foggy = other.fog.count_foggy().cmp(&self.fog.count_foggy());
        let fog = other.fog.cmp(&self.fog);
        let cleaners = other.cleaners.cmp(&self.cleaners);

        // primarily oder by nr_foggy -> this speeds up the algorithm (if a solution exists).
        nr_foggy.then(fog).then(cleaners)
    }
}
impl std::cmp::PartialOrd for QueueEntry {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

pub struct FogSolution {
    /// nonempty <=> cleanable.
    pub sequence: Vec<PackedCleaners>,
    pub nr_vertices: usize,
    pub nr_cleaners: usize,
    pub visibility: usize,
    pub fog_speed: isize,
    /// if graph is cleanable with [`Self::sequence`],
    /// is it also cleanable with the reverse of [`Self::sequence`]?
    pub works_in_reverse: bool,
    /// assuming graph is cleanable, is [`Self::sequence`] a shortest possible sequence?
    pub is_best_solution: bool,
}

impl FogSolution {
    pub fn is_cleanable(&self) -> bool {
        !self.sequence.is_empty()
    }

    pub fn unpack(&self, packed: PackedCleaners) -> RawCleaners {
        packed.into_raw(self.nr_cleaners, self.nr_vertices)
    }

    pub fn iter_unpacked(&self) -> impl ExactSizeIterator<Item = RawCleaners> {
        assert!(self.is_cleanable());
        self.sequence.iter().map(|&cs| self.unpack(cs))
    }
}

trait Queue<T> {
    fn push(&mut self, new: T);
    fn pop(&mut self) -> Option<T>;
    fn try_reserve(&mut self, additional: usize) -> Result<(), TryReserveError>;
    fn len(&self) -> usize;
    const IS_FIFO: bool;
}
impl<T> Queue<T> for VecDeque<T> {
    fn push(&mut self, new: T) {
        self.push_back(new);
    }
    fn pop(&mut self) -> Option<T> {
        self.pop_front()
    }
    fn try_reserve(&mut self, additional: usize) -> Result<(), TryReserveError> {
        VecDeque::try_reserve(self, additional)
    }
    fn len(&self) -> usize {
        VecDeque::len(self)
    }
    const IS_FIFO: bool = true;
}
impl<T: Ord> Queue<T> for BinaryHeap<T> {
    fn push(&mut self, new: T) {
        BinaryHeap::push(self, new);
    }
    fn pop(&mut self) -> Option<T> {
        BinaryHeap::pop(self)
    }
    fn try_reserve(&mut self, additional: usize) -> Result<(), TryReserveError> {
        BinaryHeap::try_reserve(self, additional)
    }
    fn len(&self) -> usize {
        BinaryHeap::len(self)
    }
    const IS_FIFO: bool = false;
}

/// unlike for the other bruteforce algorithms, no care is taken to ensure that out-of-memory errors are caught.
/// this is because this algorithm is continuously allocating small chunks. first, this is very anoying to track
/// and second not even guaranteed to be recoverable if something goes wrong anyway.
fn compute_fog_strategy_impl<R: CopRules, Q: Queue<QueueEntry> + Default>(
    rules: R,
    params: FogParams,
    nr_cleaners: usize,
    edges: impl Graph,
    manager: &thread_manager::LocalManager,
) -> Result<FogSolution, String> {
    // if the queue keeps the order we inserted entries in,
    // we do a breath first search, so game states reached in fewer steps are handled first.
    // otherwise the priorisation is dependent on however the queue decides to do it.
    // in that other case, we can thus not guarantee to find a solution with the fewest possible steps.
    let find_best = Q::IS_FIFO;
    assert_eq!(find_best, params.best_solution);

    let FogParams {
        visibility,
        fog_speed,
        best_solution: _,
    } = params;

    if nr_cleaners > MAX_COPS {
        let msg = format!("computation can be performed for at most {MAX_COPS} cleaners.");
        return Err(msg);
    }
    let nr_vertices = edges.nr_vertices();
    if nr_vertices.checked_pow(nr_cleaners as u32).is_none() {
        return Err("cleanerpositions don't fit into usize.".to_string());
    }
    if nr_vertices == 0 {
        return Err("graph must be nonempty".to_string());
    }
    if !find_best && !edges.is_connected() {
        return Err("graph must be connected".to_string());
    }

    let mut sol = FogSolution {
        sequence: Vec::new(),
        nr_vertices,
        nr_cleaners,
        visibility,
        fog_speed,
        works_in_reverse: false,
        is_best_solution: find_best,
    };

    manager.update("initialise variables")?;
    // `visible.neighbors_of(v)` are all vertices in sight of a cleaner standing at vertex `v`.
    let visible = compute_near_vertices(&edges, visibility);

    let mut fog_step_data = FogStepComputation::new(&edges, &visible, fog_speed);

    // stores for each cleaner state, which interesting fog states are possible to reach.
    type States = std::collections::HashMap<PackedCleaners, Vec<FogState>>;
    let mut states = States::new();
    // stores each interesting game state with unexplored moves.
    let mut queue = Q::default();

    // enters an initial state into both states and queue.
    let add_initial = |unpacked: &RawCleaners, states: &mut States, queue: &mut Q| {
        let cleaners = PackedCleaners::from_raw(nr_vertices, unpacked);
        let fog = Fog::new_initial(unpacked, &visible);
        queue.push(QueueEntry { fog: fog.clone(), cleaners });
        states.insert(cleaners, vec![FogState { fog, prev: cleaners }]);
    };
    if find_best {
        // we want to find the best solution (e.g. shortest move sequence),
        // so we actually need to consider every possible initial state.
        let sym = crate::graph::NoSymmetry::new(nr_vertices);
        let positions = super::CopStates::new(&edges, &sym, nr_cleaners, manager)?;
        let nr_initial_states = positions.nr_states();
        if states.try_reserve(nr_initial_states).is_err() {
            return Err("not enough RAM for states.".to_string());
        }
        if queue.try_reserve(nr_initial_states).is_err() {
            return Err("not enough RAM for queue.".to_string());
        }
        for (i, position_index) in izip!(0.., positions.all_positions()) {
            if i % 4096 == 0 {
                let percent = 100.0 * (i as f32) / (nr_initial_states as f32);
                manager.update(format!("initialise cleaner states: {percent:.2}%"))?;
            }
            let initial_unpacked = positions.eager_unpack(position_index).sorted();
            add_initial(&initial_unpacked, &mut states, &mut queue);
        }
    } else {
        // we want to find a solution quickly and the graph is connected
        // -> it suffices to start with any arbitrary cleaner state and the other (needed ones)
        // are discovered in the main loop.
        let initial_unpacked = RawCleaners::from_iter(std::iter::repeat_n(0, nr_cleaners));
        add_initial(&initial_unpacked, &mut states, &mut queue);
    }

    // information for manager
    let mut most_cleaned_so_far = 0;
    let mut time_until_log_refresh: usize = 1;

    // the loop returns the first found cleaner state, that has an empty fog state associated with it.
    let final_packed_cleaners = loop {
        time_until_log_refresh -= 1;
        if time_until_log_refresh == 0 {
            let len = queue.len();
            manager.update(format!(
                "compute cleaning strategy: {len} in queue, \
                max {most_cleaned_so_far}/{nr_vertices} vertices cleaned"
            ))?;
            time_until_log_refresh = 1_000;
        }

        let Some(curr) = queue.pop() else {
            debug_assert!(!sol.is_cleanable());
            return Ok(sol);
        };
        let curr_nr_foggy = curr.fog.count_foggy();
        most_cleaned_so_far = most_cleaned_so_far.max(nr_vertices - curr_nr_foggy);
        if curr_nr_foggy == 0 {
            break curr.cleaners;
        }

        let curr_cleaners = sol.unpack(curr.cleaners);
        let all_raw_next_cleaners = rules.raw_cop_moves_from(&edges, curr_cleaners);

        for next_cleaners in all_raw_next_cleaners.map(RawCleaners::sorted) {
            let next_fog = fog_step_data.compute_step(&curr.fog, &next_cleaners);
            let next_packed_cleaners = PackedCleaners::from_raw(nr_vertices, &next_cleaners);

            debug_assert!(!find_best || states.contains_key(&next_packed_cleaners));
            // don't actually initialize the fog states, because this is done below anyway.
            let next_states = states.entry(next_packed_cleaners).or_default();
            // next_fog is only interesting if we don't already know that we can reach
            // a fog state with (at least) all the vertices cleaned in next_fog also cleaned.
            if next_states.iter().any(|old| old.fog.is_subset_of(&next_fog)) {
                continue;
            }
            // the new state is pushed to the back. -> if we compute the shortest solution,
            //   next_states is ordered by in how many rounds the states can be reached.
            next_states.push(FogState {
                fog: next_fog.clone(),
                prev: curr.cleaners,
            });
            queue.push(QueueEntry {
                fog: next_fog,
                cleaners: next_packed_cleaners,
            });
        }
    };
    drop(queue);

    manager.update("write solution")?;
    let mut reversed_sequence = vec![final_packed_cleaners];
    let mut curr_packed_cleaners = final_packed_cleaners;
    let is_cleaned = |state: &&FogState| state.fog.count_foggy() == 0;
    let mut curr_state = states[&final_packed_cleaners].iter().find(is_cleaned).unwrap();
    loop {
        let prev_packed_cleaners = curr_state.prev;
        let curr_cleaners = sol.unpack(curr_packed_cleaners);
        if curr_state.fog == Fog::new_initial(&curr_cleaners, &visible) {
            debug_assert!(!find_best || curr_packed_cleaners == prev_packed_cleaners);
            break;
        }
        assert_ne!(curr_packed_cleaners, prev_packed_cleaners);
        reversed_sequence.push(prev_packed_cleaners);

        let is_prev_fog = |state: &&FogState| {
            fog_step_data.compute_step(&state.fog, &curr_cleaners) == curr_state.fog
        };
        // note that if we find a best solution,
        // the fog states of a fixed cleaner state are stored in chronological order.
        // we thus take the earliest state with consistent fog.
        let prev_state = states[&prev_packed_cleaners].iter().find(is_prev_fog).unwrap();

        curr_packed_cleaners = prev_packed_cleaners;
        curr_state = prev_state;
    }

    sol.sequence = reversed_sequence;
    sol.works_in_reverse = verify_sequence(&rules, &sol, &edges).is_ok();
    // actually store sequence in correct order
    sol.sequence.reverse();
    verify_sequence(&rules, &sol, &edges)?;

    Ok(sol)
}

/// if a strategy exists, an unspecified working strategy is returned.
pub fn compute_fog_strategy<R: CopRules>(
    rules: R,
    params: FogParams,
    nr_cleaners: usize,
    edges: impl Graph,
    manager: &thread_manager::LocalManager,
) -> Result<FogSolution, String> {
    if params.best_solution {
        type Q = VecDeque<QueueEntry>;
        compute_fog_strategy_impl::<R, Q>(rules, params, nr_cleaners, edges, manager)
    } else {
        type Q = BinaryHeap<QueueEntry>;
        compute_fog_strategy_impl::<R, Q>(rules, params, nr_cleaners, edges, manager)
    }
}

/// tries to walk the solution and fails if something fishy happens while doing so.
fn verify_sequence<R: CopRules>(
    rules: &R,
    sol: &FogSolution,
    edges: &impl Graph,
) -> Result<(), String> {
    if !sol.is_cleanable() {
        return Err("strategy doesn't exist".to_string());
    };
    assert_eq!(sol.nr_vertices, edges.nr_vertices());
    let visible = compute_near_vertices(edges, sol.visibility);
    let fog_spread = compute_near_vertices(edges, sol.fog_speed as usize);

    let mut fog_step_data = FogStepComputation::new(edges, &visible, sol.fog_speed);

    let mut sequence = sol.iter_unpacked();
    let mut prev_cleaners = sequence.next().unwrap();
    let mut prev_fog = Fog::new_initial(&prev_cleaners, &visible);
    for curr_cleaners in sequence {
        if !rules
            .raw_cop_moves_from(edges, prev_cleaners)
            .map(RawCleaners::sorted)
            .contains(&curr_cleaners)
        {
            return Err(format!(
                "cannot reach {curr_cleaners:?} from {prev_cleaners:?} within one round.",
            ));
        }
        let curr_fog = fog_step_data.compute_step(&prev_fog, &curr_cleaners);
        for v in 0..sol.nr_vertices {
            let v_close_to_fog = fog_spread.neighbors_of(v).any(|n| prev_fog.is_foggy_at(n));
            if curr_fog.is_foggy_at(v) && !v_close_to_fog {
                return Err("fog moves too fast.".to_string());
            }
            let v_visible = curr_cleaners.iter().any(|&c| visible.neighbors_of(c).contains(&v));
            if prev_fog.is_foggy_at(v) && !curr_fog.is_foggy_at(v) && !v_visible {
                return Err("fog vanishes unseen.".to_string());
            }
        }
        prev_fog = curr_fog;
        prev_cleaners = curr_cleaners;
    }

    let still_foggy = (0..sol.nr_vertices)
        .filter(|&v| prev_fog.is_foggy_at(v))
        .collect_vec();
    if !still_foggy.is_empty() {
        return Err(format!(
            "these vertices {still_foggy:?} are foggy at the end."
        ));
    }
    Ok(())
}

#[cfg(test)]
mod test {
    use crate::graph::Edges;
    use crate::graph::MutGraph;

    use super::*;

    fn compute_best(
        edges: impl Graph + Clone,
        vis: usize,
        speed: isize,
        nr_cleaners: usize,
    ) -> Result<FogSolution, String> {
        let rules = super::super::GeneralEagerCops(u32::MAX);
        let (_, manager) = thread_manager::build_managers();
        let any_params = FogParams::new(vis, speed, false);
        let best_params = FogParams::new(vis, speed, true);
        let any = compute_fog_strategy(rules, any_params, nr_cleaners, edges.clone(), &manager)?;
        let best = compute_fog_strategy(rules, best_params, nr_cleaners, edges.clone(), &manager)?;
        assert_eq!(any.is_cleanable(), best.is_cleanable());
        assert!(best.sequence.len() <= any.sequence.len());
        Ok(best)
    }

    fn general_cleaning_number(
        edges: impl Graph + Clone,
        vis: usize,
        speed: isize,
    ) -> Result<usize, String> {
        for nr_cleaners in 1.. {
            if compute_best(edges.clone(), vis, speed, nr_cleaners)?.is_cleanable() {
                return Ok(nr_cleaners);
            }
        }
        unreachable!()
    }

    #[test]
    fn test_cleaning_numbers() {
        let circle = |n: usize| -> Edges {
            let edges = (0..n).map(|v| [(v + n - 1) % n, (v + n + 1) % n].into_iter());
            Edges::from_iter(edges, 2 * n)
        };
        let complete = |n: usize| -> Edges {
            let edges = (0..n).map(|v| (0..v).chain((v + 1)..n));
            Edges::from_iter(edges, 2 * n)
        };
        fn cleaning_number(edges: impl Graph + Clone, vis: usize) -> Result<usize, String> {
            general_cleaning_number(edges, vis, 1)
        }

        assert_eq!(cleaning_number(circle(5), 0), Ok(2));
        assert_eq!(cleaning_number(circle(5), 1), Ok(2));
        assert_eq!(cleaning_number(circle(5), 2), Ok(1));
        assert_eq!(cleaning_number(circle(25), 2), Ok(2));
        assert_eq!(cleaning_number(circle(25), 11), Ok(2));
        assert_eq!(cleaning_number(circle(25), 12), Ok(1));
        assert_eq!(cleaning_number(complete(4), 0), Ok(2));
        assert_eq!(cleaning_number(complete(5), 0), Ok(3));
        assert_eq!(cleaning_number(complete(6), 0), Ok(3));
        assert_eq!(cleaning_number(complete(10), 1), Ok(1));

        // example was found by alexander. this exposed a (now fixed) bug
        let complete_with_rings = |n: usize| -> Edges {
            let mut edges = complete(n);
            let ring_a = (0..(n + 1)).map(|_| edges.add_isolated_vertex(3)).collect_vec();
            let ring_b = (0..(n + 1)).map(|_| edges.add_isolated_vertex(3)).collect_vec();
            for ring in [&ring_a, &ring_b] {
                edges.add_path_edges(ring.iter().copied().chain(Some(ring[0])));
            }
            for (i, va, vb) in izip!(0.., ring_a, ring_b) {
                edges.add_edge(va, i % n);
                edges.add_edge(vb, (i + n / 2) % n);
            }
            edges
        };
        for n in 6..12 {
            let strat = compute_best(complete_with_rings(n), 1, 1, 1).unwrap();
            assert!(strat.is_cleanable());
            assert!(strat.sequence.len() >= 6 * (n - 2));
            assert!(strat.sequence.len() <= 6 * n);
        }

        use crate::graph::{Resolution, Shape, planar3d::Embedding3D};
        let from_shape = |shape| Embedding3D::new_map_from(shape).into_parts().0;
        assert_eq!(
            cleaning_number(from_shape(Shape::triang_grid(Resolution(4))), 1),
            Ok(1)
        );
        // one cleaner guards a fixed edge, the other cleaners walk the six remaining vertices in parallel.
        assert_eq!(
            cleaning_number(from_shape(Shape::Cube(Resolution(0))), 0),
            Ok(3)
        );
        // two cleaners at opposing sides already see most vertices without moving
        assert_eq!(
            cleaning_number(from_shape(Shape::Icosahedron(Resolution(1))), 2),
            Ok(2)
        );

        // cleaning numbers for higher fog speeds (all these are independent of speed)
        assert_eq!(general_cleaning_number(circle(5), 0, 2), Ok(2));
        assert_eq!(general_cleaning_number(circle(5), 0, 100), Ok(2));
        assert_eq!(general_cleaning_number(circle(5), 1, 2), Ok(2));
        assert_eq!(general_cleaning_number(circle(5), 1, 100), Ok(2));
        assert_eq!(general_cleaning_number(circle(5), 2, 2), Ok(1));
        assert_eq!(general_cleaning_number(circle(5), 2, 100), Ok(1));
        assert_eq!(general_cleaning_number(circle(25), 2, 2), Ok(2));
        assert_eq!(general_cleaning_number(circle(25), 2, 100), Ok(2));
        // increasing speed increases cleaning number
        assert_eq!(
            general_cleaning_number(complete_with_rings(10), 1, 2),
            Ok(2)
        );
    }
}
