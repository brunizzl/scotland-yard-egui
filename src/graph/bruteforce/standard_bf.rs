//! this file implements the bruteforce algorithms for the "usual" game.
//! this means the rules have freedom to decide how the police can move,
//! but the robber is allowed to move either 0 or 1 steps per round.

use crate::graph::{Automorphism, ExplicitAutomorphism, ExplicitClasses, Graph, SymmetryGroup};

use super::*;

#[derive(Serialize, Deserialize)]
pub struct RobberWinData {
    #[serde(deserialize_with = "deserialize_explicit")]
    pub symmetry: ExplicitClasses,
    pub safe: SafeRobberPositions,
    pub cop_moves: CopStates,
}

/// the field [`RobberWinData::symmetry`] changed type to [`ExplicitClasses`] from [`SymGroup`].
/// we thus want both versions to be correctly deserialized.
pub fn deserialize_explicit<'de, D>(deserializer: D) -> Result<ExplicitClasses, D::Error>
where
    D: serde::Deserializer<'de>,
{
    //SymGroup::deserialize(deserializer).map(|s| ExplicitClasses::from(s))
    #[derive(Deserialize)]
    #[serde(untagged)]
    enum ExplicitAsMaybeEnum {
        Enum(SymGroup),
        Direct(ExplicitClasses),
    }

    Ok(match ExplicitAsMaybeEnum::deserialize(deserializer)? {
        ExplicitAsMaybeEnum::Enum(e) => e.into(),
        ExplicitAsMaybeEnum::Direct(expl) => expl,
    })
}

impl RobberWinData {
    /// does all the automorphism stuff for one and just returns for each map vertex wether it is safe,
    /// given the passed cop state.
    pub fn safe_vertices(&self, mut cops: RawCops) -> impl ExactSizeIterator<Item = bool> {
        let (autos, cop_positions) = self.cop_moves.pack(&self.symmetry, &mut cops);
        let safe_vertices = self.safe.robber_safe_when(cop_positions);
        autos[0].forward().map(|v| safe_vertices[v])
    }
}

#[derive(Serialize, Deserialize)]
pub enum Outcome {
    /// stores for how many cops result was computed and for a graph over how many vertices of what shape
    CopsWin,
    RobberWins(RobberWinData),
}

/// algorithm 2.2 of Fabian Hamann's masters thesis.
///
/// idea: store for each cop configuration and each vertex of the game map, if this vertex is safe for the robber to be on.
/// (this storage is [`SafeRobberPositions::safe`]).
///
/// start with every vertex marked as safe, that is not a cop's position and not a neighbor of a cop's position.
/// put every cop state in the queue to update.
///
/// for any cop state `c`:
/// if the cops can arrive at `c` in a single move (e.g. all positions except one are identical and that one neighbors the old position),
/// the robber was only safe on a vertex with respect to a previous cop state `c'`, if he can move to a vertex marked as safe for `c`.
///
/// thus the main loop of the algorithm takes a cop state `c` out of the queue,
/// marks the neighborhood of the vertices marked safe for state `c` as *"safe should the cops move to `c`"* and goes though all
/// potential previous cop states `c'`. a vertex will now lose it's safety status w.r.t. `c'`, if it is not also contained
/// in the freshly marked neighborhood of the vertices marked safe for state `c`.
/// should at least one vertex lose it's safe status for cop configuration `c'`, we need to test cop states `c''` which could turn into `c'`
/// via a single move. hence `c'` is entered into the queue.
///
/// the whole thing is somewhat more complicated by the fact, that neighboring cop states `c` and `c'` may not both be stored in the same
/// rotation. therefore one needs to constantly rotate between the two.
pub fn compute_safe_robber_positions<R, G, S>(
    rules: R,
    nr_cops: usize,
    edges: G,
    sym: S,
    manager: &thread_manager::LocalManager,
) -> Result<Outcome, String>
where
    R: CopRules,
    G: Graph,
    S: SymmetryGroup + Serialize,
{
    if nr_cops == 0 {
        return Err("at least one cop must be on the graph.".to_owned());
    }
    if nr_cops > MAX_COPS {
        return Err(format!(
            "computation can only be performed for up to {MAX_COPS} many cops."
        ));
    }

    manager.update("list police positions")?;
    let cop_states = CopStates::new(&edges, &sym, nr_cops, manager)?;

    manager.update("aquire storage for robber strategy function")?;
    let Some(mut f) = SafeRobberPositions::new(edges.nr_vertices(), &cop_states) else {
        return Err("not enough RAM (robber strategy function too large)".to_owned());
    };

    manager.update("aquire storage for queue")?;
    let Some(mut queue) = RobberStratQueue::new(&cop_states) else {
        return Err("not enoug RAM (initial queue too long)".to_owned());
    };

    let max_degree_less_than_nr_cops = edges.compute_max_degree() < nr_cops;

    for (i, index) in izip!(0.., cop_states.all_positions()) {
        if i % 4096 == 0 {
            let percent = 100.0 * (i as f32) / (cop_states.nr_states() as f32);
            let msg = format!("initialise robber strategy function: {percent:.2}%");
            manager.update(msg)?;
        }

        // test round trip
        debug_assert!({
            let mut unpacked = cop_states.eager_unpack(index);
            let (_, packed) = cop_states.pack(&sym, &mut unpacked);
            debug_assert_eq!(index, packed);
            true
        });

        //line 2
        let robber_range = f.robber_indices_at(index);
        for v in rules.vertices_in_reach(&edges, cop_states.unpack(index)) {
            f.mark_robber_at(robber_range.at(v), false);
        }

        // special case treatment: if nr cops is larger than nr neighbors of vertex,
        // vertex is not marked cop win and all neighbors are marked, then the robber has lost.
        // This is, because at least one cop is uninvolved in the current stalemate
        // and can come and capture the robber.
        // note: this is REALLY conservative and assumes no cop can guard two of
        // the robber's neighbors at once. only in this case however will this procedure
        // be of advantage.
        if max_degree_less_than_nr_cops {
            for (v, mut neighs) in izip!(0.., edges.neighbors()) {
                let safe_at = |v| f.robber_safe_at(robber_range.at(v));
                if safe_at(v) && neighs.all(|n| !safe_at(n)) {
                    f.mark_robber_at(robber_range.at(v), false);
                }
            }
        }
    }

    let nr_map_vertices = edges.nr_vertices();
    //if the current game state has cop configuration `curr`, this contains all robber positions that
    //where safe last game state, given that the cops move to `curr`.
    let mut safe_should_cops_move_to_curr = vec![false; nr_map_vertices];
    //intersection of `safe_should_cops_move_to_curr` and the vertices previously marked as safe for gamestate bevor curr
    let mut f_temp = vec![false; nr_map_vertices];

    //lines 4 + 5
    let mut time_until_log_refresh: usize = 1;
    while let Some(curr_cop_positions) = queue.pop() {
        time_until_log_refresh -= 1;
        if time_until_log_refresh == 0 {
            let nr_safe = f.robber_safe_when(curr_cop_positions).count_ones();
            manager.update(format!(
                "compute robber strategy:\n{:.2}% in queue ({}), round {}, {:.2}% safe",
                100.0 * (queue.len() as f32) / (cop_states.nr_states() as f32),
                queue.len(),
                queue.rounds_complete(),
                100.0 * (nr_safe as f32) / (nr_map_vertices as f32),
            ))?;
            time_until_log_refresh = 10_000;
        }

        //line 6
        for (safe_before, safe_now) in izip!(
            &mut safe_should_cops_move_to_curr,
            f.robber_safe_when(curr_cop_positions)
        ) {
            *safe_before = *safe_now;
        }
        for (v, safe_now) in izip!(0.., f.robber_safe_when(curr_cop_positions)) {
            if *safe_now {
                for n in edges.neighbors_of(v) {
                    safe_should_cops_move_to_curr[n] = true;
                }
            }
        }

        //line 7
        for (neigh_rotations, rotated_neigh_cop_positions) in
            rules.cop_moves_from(&cop_states, &edges, &sym, curr_cop_positions)
        {
            //if it only takes a single move to go from curr_cop_positions to rotated_neigh_cop_positions, so
            //should the other direction.
            debug_assert!(
                rules
                    .cop_moves_from(&cop_states, &edges, &sym, rotated_neigh_cop_positions)
                    .any(|(_, pos)| pos == curr_cop_positions)
            );
            debug_assert!(!neigh_rotations.is_empty());

            let mut f_neighbor_changed_some_rotation = false;
            for neigh_rotate in neigh_rotations {
                //line 8
                let mut f_neighbor_changed_this_rotation = false;
                //guarantee that rotations do the right thing
                debug_assert!(
                    !R::IS_LAZY || {
                        let mut unpacked_curr = cop_states.eager_unpack(curr_cop_positions);
                        //all positions of current cop configuration.
                        let mut moved_cop_pos = usize::MAX;
                        for rotated_neigh_pos in cop_states.unpack(rotated_neigh_cop_positions) {
                            let unrotated = neigh_rotate.apply_backward(rotated_neigh_pos);
                            let rerotated = neigh_rotate.apply_forward(unrotated);
                            debug_assert_eq!(rerotated, rotated_neigh_pos);
                            //if the neighbor configuration's position is found in curr configuration,
                            //remove entry from curr configuration.
                            if let Some(i) = unpacked_curr.iter().position(|&c| c == unrotated) {
                                unpacked_curr[i] = usize::MAX;
                            } else {
                                //position is not found -> that must have been the cop that moved.
                                //remember for later.
                                debug_assert!(moved_cop_pos == usize::MAX);
                                moved_cop_pos = unrotated;
                            }
                        }
                        //now only the curr position of the cop which just moved there should be left in unpacked_curr.
                        debug_assert!(moved_cop_pos != usize::MAX);
                        unpacked_curr.iter().all(|&c| {
                            c == usize::MAX || edges.neighbors_of(c).contains(&moved_cop_pos)
                        })
                    }
                );

                for (v, marked_safe_for_neigh) in izip!(
                    neigh_rotate.backward(),
                    f.robber_safe_when(rotated_neigh_cop_positions)
                ) {
                    f_neighbor_changed_this_rotation |=
                        *marked_safe_for_neigh && !safe_should_cops_move_to_curr[v];
                    f_temp[v] = *marked_safe_for_neigh && safe_should_cops_move_to_curr[v];
                }

                //line 9
                if f_neighbor_changed_this_rotation {
                    f_neighbor_changed_some_rotation = true;
                    //line 10
                    let range = f.robber_indices_at(rotated_neigh_cop_positions);
                    for (v, &val) in izip!(neigh_rotate.forward(), &f_temp) {
                        f.mark_robber_at(range.at(v), val);
                    }
                }
            }
            //if we changed the robber win function for some rotation, it is irrelevant which rotation caused the change.
            //we thus only enqueue each neighbor up to once, not up to once per our rotation.
            if f_neighbor_changed_some_rotation {
                //line 11
                queue.push(rotated_neigh_cop_positions);
            }

            //lines 13 + 14 + 15
            if f.robber_safe_when(rotated_neigh_cop_positions).not_any() {
                //it is redundant to return `f` (or `cop_moves`), because no vertex would be marked anyway.
                return Ok(Outcome::CopsWin);
            }
        }
    }

    let result = RobberWinData {
        symmetry: sym.into_enum().into(),
        safe: f,
        cop_moves: cop_states,
    };
    debug_assert!(verify_continuity_robber(rules, &result, &edges, manager).is_ok());

    Ok(Outcome::RobberWins(result))
}

/// [`data.safe`] is called continuous, if it is Lipschitz-continuous with constant 1,
/// where the distance measurement is the Haussdorff distance induced by the graph distance function.
///
/// Said differently: for every move the police can take, if the robber's vertex is currently marked safe,
/// the robber must be neighboring a safe vertex next move.
/// Further: there must exist a safe vertex for every police arrangement.
pub fn verify_continuity_robber(
    rules: impl CopRules,
    data: &RobberWinData,
    edges: &impl Graph,
    manager: &thread_manager::LocalManager,
) -> Result<(), String> {
    // logging things
    let nr_configs = data.cop_moves.nr_states();
    let mut i_config = 0;
    let mut time_until_log_refresh = 1;
    let log_refresh_interval = (nr_configs / 10_000).clamp(1000, 100_000);

    let nr_map_vertices = data.cop_moves.nr_map_vertices();
    let mut safe_should_cops_move_to_curr = vec![false; nr_map_vertices];
    for cops_index in data.cop_moves.all_positions() {
        let cops = data.cop_moves.eager_unpack(cops_index);
        // logging things
        time_until_log_refresh -= 1;
        i_config += 1;
        if time_until_log_refresh == 0 {
            let done_percent = (i_config as f64) / (nr_configs as f64) * 100.0;
            manager.update(format!("verify continuity: {done_percent:.2}%"))?;
            time_until_log_refresh = log_refresh_interval;
        }

        let mut some_safe = false;
        safe_should_cops_move_to_curr.fill(false);
        for (v, neighs, safe) in izip!(
            0..,
            edges.neighbors(),
            data.safe.robber_safe_when(cops_index)
        ) {
            if *safe {
                some_safe = true;
                safe_should_cops_move_to_curr[v] = true;
                for n in neighs {
                    safe_should_cops_move_to_curr[n] = true;
                }
            }
        }

        // verify some safe vertex exists for every cop arrangement
        if !some_safe {
            return Err(format!(
                "robber is not safe when cops are placed at {cops:?}.",
            ));
        }

        // verify for every possible previous cop arrangement,
        // a vertex marked safe there still has a safe neighbor here (safe neighbors precomputed).
        for cops_neighs in rules.raw_cop_moves_from(edges, cops) {
            for (v, &safe_before_curr, safe_last_move) in izip!(
                0..,
                &safe_should_cops_move_to_curr,
                data.safe_vertices(cops_neighs)
            ) {
                if safe_last_move && !safe_before_curr {
                    return Err(format!(
                        "robber strategy is non-continuouse at vertex {v},\
                        when cops move from {cops_neighs:?} to {cops:?}."
                    ));
                }
            }
        }
    }

    Ok(())
}

pub type UTime = u8;
pub const INF_TIME: UTime = UTime::MAX;

/// for each cop configuration in [`CopStates`] this struct stores for each map vertex,
/// how many more moves the police need at most to catch the robber.
#[derive(Serialize, Deserialize, PartialEq, Eq)]
pub struct TimeToWin {
    time: BTreeMap<usize, Vec<UTime>>,
    nr_map_vertices: usize,
}

impl TimeToWin {
    /// returns [`Self`] if enough memory is available
    pub fn new(nr_map_vertices: usize, cop_states: &CopStates) -> Option<Self> {
        let mut time = BTreeMap::new();
        for (&fst_index, indices) in &cop_states.configurations {
            let nr_entries = indices.len().checked_mul(nr_map_vertices)?;

            let mut data = Vec::new();
            data.try_reserve(nr_entries).ok()?;
            data.resize(nr_entries, INF_TIME);
            let old = time.insert(fst_index, data);
            debug_assert!(old.is_none());
        }

        Some(Self { time, nr_map_vertices })
    }

    pub fn nr_map_vertices(&self) -> usize {
        self.nr_map_vertices
    }

    /// clones self, except because these values can be absurdly large,
    /// we take caution to not crash the program on allocation failure.
    pub fn try_clone(&self) -> Option<Self> {
        let mut time = BTreeMap::new();
        let nr_map_vertices = self.nr_map_vertices;
        for (&fst_index, old_data) in &self.time {
            let mut new_data = Vec::new();
            new_data.try_reserve_exact(old_data.len()).ok()?;
            new_data.resize(old_data.len(), 0);
            new_data.clone_from_slice(old_data);

            let old = time.insert(fst_index, new_data);
            debug_assert!(old.is_none());
        }
        let new = Self { time, nr_map_vertices };
        debug_assert!(&new == self);
        Some(new)
    }
}

impl std::ops::Index<CompactCopsIndex> for TimeToWin {
    type Output = [UTime];
    /// returns current number for each vertex in graph given cops placed like `index`
    fn index(&self, index: CompactCopsIndex) -> &Self::Output {
        let start = index.rest_index * self.nr_map_vertices();
        let stop = start + self.nr_map_vertices();
        &self.time.get(&index.fst_index).unwrap()[start..stop]
    }
}
impl std::ops::IndexMut<CompactCopsIndex> for TimeToWin {
    /// returns current number for each vertex in graph given cops placed like `index`
    fn index_mut(&mut self, index: CompactCopsIndex) -> &mut Self::Output {
        let start = index.rest_index * self.nr_map_vertices();
        let stop = start + self.nr_map_vertices();
        &mut self.time.get_mut(&index.fst_index).unwrap()[start..stop]
    }
}

/// unifies some functionality of [`CopStrategy`] and [`EnergyCopStrat`].
#[derive(Clone, Copy)]
pub struct CopStrategyRef<'a> {
    pub symmetry: &'a ExplicitClasses,
    pub cop_states: &'a CopStates,
    pub time_to_win: &'a [TimeToWin],
}

impl<'a> CopStrategyRef<'a> {
    #[inline(always)]
    fn at(&self, mut cops: RawCops, bank: usize) -> (&'a ExplicitAutomorphism, &'a [UTime]) {
        let (autos, cop_positions) = self.cop_states.pack(self.symmetry, &mut cops);
        let time_index = bank.min(self.time_to_win.len() - 1);
        let time_left = &self.time_to_win[time_index][cop_positions];
        (autos[0], time_left)
    }
    /// the equivalent of [`RobberWinData::safe_vertices`]
    pub fn times_for(self, cops: RawCops, bank: usize) -> impl ExactSizeIterator<Item = UTime> {
        let (auto, time_left) = self.at(cops, bank);
        auto.forward().map(|v| time_left[v])
    }
    #[inline(always)]
    pub fn time_for(self, cops: RawCops, bank: usize, robber_v: usize) -> UTime {
        let (auto, time_left) = self.at(cops, bank);
        time_left[auto.apply_forward(robber_v)]
    }
}

#[derive(Serialize, Deserialize)]
pub struct CopStrategy {
    #[serde(deserialize_with = "deserialize_explicit")]
    pub symmetry: ExplicitClasses,
    pub time_to_win: TimeToWin,
    pub cop_moves: CopStates,
    pub max_moves: usize,
    /// selection of at most 20 cop configurations
    /// where there is a vertex which let's the robber loose in maximal many moves
    #[serde(skip)] // marked skip to stay backwards compatible.
    pub extreme_positions: Vec<Vec<usize>>,
    pub cops_win: bool,
}

impl CopStrategy {
    /// values not stored because that would break the format are computed here
    pub fn compute_serde_skipped(&mut self) {
        if self.extreme_positions.is_empty() {
            let max_moves = self.max_moves as UTime;
            for index in self.cop_moves.all_positions() {
                if self.time_to_win[index].contains(&max_moves) {
                    self.extreme_positions
                        .push(self.cop_moves.unpack(index).collect_vec());
                    if self.extreme_positions.len() == 20 {
                        break;
                    }
                }
            }
        }
    }

    pub fn as_ref<'a>(&'a self) -> CopStrategyRef<'a> {
        CopStrategyRef {
            symmetry: &self.symmetry,
            cop_states: &self.cop_moves,
            time_to_win: std::slice::from_ref(&self.time_to_win),
        }
    }

    /// the equivalent of [`RobberWinData::safe_vertices`]
    pub fn times_for(&self, cops: RawCops) -> impl ExactSizeIterator<Item = UTime> {
        self.as_ref().times_for(cops, 0)
    }
}

pub fn compute_cop_strategy<R, G, S>(
    rules: R,
    nr_cops: usize,
    edges: G,
    sym: S,
    manager: &thread_manager::LocalManager,
) -> Result<CopStrategy, String>
where
    R: CopRules,
    G: Graph,
    S: SymmetryGroup + Serialize,
{
    if nr_cops == 0 {
        return Err("at least one cop must be on the graph.".to_owned());
    }
    if nr_cops > MAX_COPS {
        return Err(format!(
            "computation can only be performed for up to {MAX_COPS} many cops."
        ));
    }

    manager.update("list police positions")?;
    let cop_states = CopStates::new(&edges, &sym, nr_cops, manager)?;

    manager.update("aquire storage for cop strategy function")?;
    let Some(mut time_to_win) = TimeToWin::new(edges.nr_vertices(), &cop_states) else {
        return Err("not enoug RAM (cop strategy function too large)".to_owned());
    };

    manager.update("aquire storage for queue")?;
    let Some(mut queue) = CopStratQueue::new(&cop_states) else {
        return Err("not enoug RAM (initial queue too long)".to_owned());
    };

    manager.update("initialise queue")?;
    for (i, cops_index) in izip!(0.., cop_states.all_positions()) {
        if i % 4096 == 0 {
            manager.recieve()?;
        }

        let times_at_cops = &mut time_to_win[cops_index];
        for v in rules.vertices_in_reach(&edges, cop_states.unpack(cops_index)) {
            times_at_cops[v] = 0;
        }
    }

    let nr_map_vertices = edges.nr_vertices();
    //if the current game state has cop configuration `curr`, this contains the time for cops to win
    //for each possible robber position, given that the cops move to `curr`.
    let mut times_should_cops_move_to_curr = vec![INF_TIME; nr_map_vertices];

    let mut time_until_log_refresh: usize = 1;
    while let Some(curr_cop_positions) = queue.pop() {
        time_until_log_refresh -= 1;
        if time_until_log_refresh == 0 {
            manager.update(format!(
                "compute cop strategy:\n{:.2}% in queue ({}), max {}",
                100.0 * (queue.len() as f32) / (cop_states.nr_states() as f32),
                queue.len(),
                queue.curr_limit()
            ))?;
            time_until_log_refresh = 2000;
        }

        {
            let curr_times = &time_to_win[curr_cop_positions];
            let mut curr_is_at_max = false;
            for (v, neighs) in izip!(0.., edges.neighbors()) {
                let max_neigh_time = neighs.fold(curr_times[v], |acc, n| acc.max(curr_times[n]));
                let (new_time, at_max) = queue.clamp_successor(max_neigh_time)?;
                times_should_cops_move_to_curr[v] = new_time;
                curr_is_at_max |= at_max;
            }
            if curr_is_at_max {
                queue.mark_as_at_max(curr_cop_positions);
            }
        }

        for (autos_prev_to_repr, prev_cops_repr) in
            rules.cop_moves_from(&cop_states, &edges, &sym, curr_cop_positions)
        {
            let mut prev_time_changed = false;
            for auto_prev_to_repr in autos_prev_to_repr {
                for (v, prev_time) in izip!(
                    auto_prev_to_repr.backward(),
                    &mut time_to_win[prev_cops_repr]
                ) {
                    let to_curr_time = times_should_cops_move_to_curr[v];
                    if *prev_time > to_curr_time {
                        debug_assert_eq!(*prev_time, INF_TIME);
                        debug_assert_eq!(to_curr_time, queue.curr_limit() - 1);
                        prev_time_changed = true;
                        *prev_time = to_curr_time;
                    }
                }
            }
            if prev_time_changed {
                queue.push(prev_cops_repr);
            }
        }
    }

    manager.update("compute fun facts")?;
    let mut max_moves = 0;
    let mut cops_win = true;
    for vals in time_to_win.time.values() {
        for &val in vals {
            if val == INF_TIME {
                cops_win = false;
            } else if val > max_moves {
                max_moves = val;
            }
        }
    }

    let mut res = CopStrategy {
        symmetry: sym.into_enum().into(),
        time_to_win,
        cop_moves: cop_states,
        max_moves: max_moves as usize,
        extreme_positions: Vec::new(),
        cops_win,
    };
    res.compute_serde_skipped();

    debug_assert!(verify_continuity_cops(rules, &res, &edges, manager).is_ok());

    Ok(res)
}

/// similar to [`verify_continuity_robber`], but this continuity has (to my knowledge)
/// not as simple a name as "Lippschitz-continuous with respect to the Haussdorff norm".
///
/// Note: in [`verify_continuity_robber`], one has to check for every game state that is
/// a winning position for the robber, wether the robber can reach a new winning game state.
/// This is equivalent to _for each cop move, check if the robber can react_.
///
/// Here, the situation is slightly different. We don't want to keep the game running forever
/// (that is a robber win), thus we need to quantify what _winning_ actually means:
/// _for each robber move, there must be a cop move that decreases the number of rounds left_.
fn verify_continuity_cops(
    rules: impl CopRules,
    data: &CopStrategy,
    edges: &impl Graph,
    manager: &thread_manager::LocalManager,
) -> Result<(), String> {
    // logging things
    let nr_configs = data.cop_moves.nr_states();
    let mut i_config = 0;
    let mut time_until_log_refresh = 1;
    let log_refresh_interval = (nr_configs / 10_000).clamp(1000, 100_000);

    let nr_map_vertices = data.cop_moves.nr_map_vertices();
    let mut max_rounds_left_cops_to_neigh = vec![INF_TIME; nr_map_vertices];
    let mut found_move = vec![false; nr_map_vertices];
    for cops_index in data.cop_moves.all_positions() {
        let cops = data.cop_moves.eager_unpack(cops_index);
        // logging things
        time_until_log_refresh -= 1;
        i_config += 1;
        if time_until_log_refresh == 0 {
            let done_percent = (i_config as f64) / (nr_configs as f64) * 100.0;
            manager.update(format!("verify continuity: {done_percent:.2}%"))?;
            time_until_log_refresh = log_refresh_interval;
        }

        found_move.fill(false);
        for &c in cops.iter() {
            // if a cop has already caught the robber, we already won.
            found_move[c] = true;
        }
        for cops_neigh in rules.raw_cop_moves_from(edges, cops) {
            max_rounds_left_cops_to_neigh.fill(0);
            for (v, robber_neighs, cop_neigh_time) in
                izip!(0.., edges.neighbors(), data.times_for(cops_neigh))
            {
                let set_max_eq = |a: &mut UTime, b: UTime| *a = UTime::max(*a, b);
                set_max_eq(&mut max_rounds_left_cops_to_neigh[v], cop_neigh_time);
                for n in robber_neighs {
                    set_max_eq(&mut max_rounds_left_cops_to_neigh[n], cop_neigh_time);
                }
            }

            for (v, &robber_neigh_max, curr_rounds_left) in
                izip!(0.., &max_rounds_left_cops_to_neigh, data.times_for(cops))
            {
                // assuming police state `cops` occurs before police state `cops_neigh`,
                // the found number of moves left in the current position is not optimal.
                if curr_rounds_left.saturating_sub(1) > robber_neigh_max {
                    return Err(format!(
                        "cop strategy not optimal in vertex {v},\
                        when cops move from {cops_neigh:?} to {cops:?}."
                    ));
                }
                // assuming police state `cops` occurs before police state `cops_neigh`,
                // the moves to `cops_neigh` is actually optimal for the police.
                if curr_rounds_left.saturating_sub(1) == robber_neigh_max {
                    found_move[v] = true;
                }
            }
        }

        if data.cops_win
            && let Some(v) = found_move.iter().position(|&x| !x)
        {
            return Err(format!(
                "cop strategy has no move for robber at {v} and cops at {cops:?}."
            ));
        }
    }

    Ok(())
}

#[cfg(test)]
mod test {
    use super::*;
    use crate::graph::{Embedding3D, Resolution, Shape};

    /// produces same result as [`cop_number`], but uses [`compute_cop_strategy`]
    /// instead of [`compute_safe_robber_positions`] to get there.
    fn cop_number_cop_strat(rules: impl CopRules + Clone, g: &Embedding3D) -> Option<usize> {
        let mut nr = 1;
        let sym = g.sym_group().to_explicit();
        let (_, manager) = thread_manager::build_managers();
        loop {
            let rs = rules.clone();
            let es = g.edges().clone();
            let cop_strat = compute_cop_strategy(rs, nr, es, sym.clone(), &manager).ok()?;

            let rs = rules.clone();
            let es = g.edges().clone();
            let p = EnergyParams::STANDARD_GAME;
            let cop_energy_strat =
                compute_cop_energy_strat(rs, p, nr, es, sym.clone(), &manager).ok()?;
            assert!(cop_strat.time_to_win == cop_energy_strat.times_to_live[0]);

            if cop_strat.cops_win {
                return Some(nr);
            }
            nr += 1;
        }
    }

    fn cop_number(rules: impl CopRules + Clone, g: Embedding3D) -> Option<usize> {
        let mut nr = 1;
        let sym = g.sym_group().to_explicit();
        let (_, manager) = thread_manager::build_managers();
        loop {
            let robber_strat = compute_safe_robber_positions(
                rules.clone(),
                nr,
                g.edges().clone(),
                sym.clone(),
                &manager,
            )
            .ok()?;
            if let Outcome::CopsWin = robber_strat {
                let p = energy_bf::EnergyParams::STANDARD_GAME;
                assert_eq!(energy_bf::cop_number(rules.clone(), p, &g), Some(nr));
                assert_eq!(cop_number_cop_strat(rules.clone(), &g), Some(nr));
                return Some(nr);
            }
            nr += 1;
        }
    }

    #[test]
    fn test_cop_numbers() {
        let eager = GeneralEagerCops(MAX_COPS as u32);
        let c_e = |s| cop_number(eager, Embedding3D::new_map_from(s));
        let c_l = |s| cop_number(LazyCops, Embedding3D::new_map_from(s));

        assert_eq!(c_l(Shape::Cube(Resolution(0))), Some(2));
        assert_eq!(c_l(Shape::Dodecahedron(Resolution(0))), Some(3));
        assert_eq!(c_e(Shape::Dodecahedron(Resolution(0))), Some(3));
        assert_eq!(c_l(Shape::Icosahedron(Resolution(1))), Some(3));
        assert_eq!(c_e(Shape::Icosahedron(Resolution(1))), Some(2));
        assert_eq!(c_l(Shape::triang_torus(Resolution(3))), Some(2));
        assert_eq!(c_l(Shape::triang_torus(Resolution(4))), Some(3));
        assert_eq!(c_e(Shape::triang_torus(Resolution(4))), Some(2));
        assert_eq!(c_l(Shape::square_grid(Resolution(5))), Some(2));
    }
}
