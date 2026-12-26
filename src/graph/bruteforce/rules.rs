use crate::graph::Graph;

use super::*;

use serde::{Deserialize, Serialize};

/// specifies which positions the police can reach within a single turn.
/// (perhaps todo: also extend this to enable more flexible robber behavior)
/// (perhaps todo: also extend this to enable more flexible winning conditions)
///
/// note: the assumption is always to have the pieces placed on the graph vertices.
/// only how far a single piece can move / how many cop pieces can move in a single turn can change.
pub trait CopRules {
    /// for the current mutiset of police positions `cops`,
    /// enumerate every multiset of police positions, that can be reached by the police in a single round,
    /// except the do-nothing move.
    ///
    /// note: in general, [`RawCops`] most often represents a multiset, so ordering is often unimportant.
    /// it is however often convinient to remember which cop moves to which next position.
    /// each entry in a returned [`RawCops`] must therefore correspond to the entry at the same index in the input.
    /// note to note: even with a sorted input, the output can thus never be assumed to be sorted.
    fn raw_cop_moves_from<'a>(
        &'a self,
        edges: &'a impl Graph,
        cops: RawCops,
    ) -> impl Iterator<Item = RawCops> + 'a + Clone;

    /// for the current (equivalence class representative of a) mutiset of police positions `positions`,
    /// enumerate every (equivalence class representative of a) multiset of police positions,
    /// that can be reached by the police in a single round.
    ///
    /// The vertices are connected via `edges` and have automorphism group `sym`.
    /// because these positions stored in [`CopStates`] may be stored in a different rotation and / or flipped,
    /// that rotation + flip to get from the move as rotated in the input to the output
    /// is also returned (see [`CopStates::pack`]).
    fn cop_moves_from<'a, S: SymmetryGroup>(
        &'a self,
        cop_states: &'a CopStates,
        edges: &'a impl Graph,
        sym: &'a S,
        positions: CompactCopsIndex,
    ) -> impl Iterator<Item = (SmallVec<[&'a S::Auto; 4]>, CompactCopsIndex)> + 'a + Clone {
        self.raw_cop_moves_from(edges, cop_states.eager_unpack(positions))
            .map(|mut cops| cop_states.pack(sym, &mut cops))
    }

    /// for the current mutiset of police positions `cops`,
    /// enumerate all vertices that can be reached by a cop in a single round.
    /// note: (except for multiplicities), the same output should be produced by
    /// [Self::raw_cop_moves_from] combined with flat_map iterating over the vertices of each returned cop state.
    fn vertices_in_reach<'a>(
        &'a self,
        edges: &'a impl Graph,
        cops: impl Iterator<Item = usize> + 'a,
    ) -> impl Iterator<Item = usize> + 'a;

    /// as this was assumed for some time in the program,
    /// it is important to be able to test for this case.
    const IS_LAZY: bool = false;
}

/// at most one cop can move each round and with speed 1
#[derive(Debug, Clone, Copy)]
pub struct LazyCops;

impl CopRules for LazyCops {
    fn raw_cop_moves_from<'a>(
        &'a self,
        edges: &'a impl Graph,
        cops: RawCops,
    ) -> impl Iterator<Item = RawCops> + 'a + Clone {
        (0..cops.nr_cops).flat_map(move |i| {
            let cop_i_pos = cops[i];
            edges.neighbors_of(cop_i_pos).map(move |n| {
                let mut unpacked_neigh = cops;
                unpacked_neigh[i] = n;
                unpacked_neigh
            })
        })
    }

    fn vertices_in_reach<'a>(
        &'a self,
        edges: &'a impl Graph,
        cops: impl Iterator<Item = usize> + 'a,
    ) -> impl Iterator<Item = usize> + 'a {
        let with_neighs = |c| std::iter::once(c).chain(edges.neighbors_of(c));
        cops.flat_map(with_neighs)
    }

    const IS_LAZY: bool = true;
}

/// at most _argument_ many cops can move each round and with speed 1
#[derive(Debug, Clone, Copy)]
pub struct GeneralEagerCops(pub u32);

impl CopRules for GeneralEagerCops {
    fn raw_cop_moves_from<'a>(
        &'a self,
        edges: &'a impl Graph,
        cops: RawCops,
    ) -> impl Iterator<Item = RawCops> + 'a + Clone {
        let max_moving_cops = self.0;

        use arrayvec::ArrayVec;
        // start at 1 to bypass the do-nothing move
        let moving_cop_bits = 1..(1 << (cops.len()));
        let allowed_moving_combinations =
            moving_cop_bits.filter(move |&bits: &i32| bits.count_ones() <= max_moving_cops);

        allowed_moving_combinations.flat_map(move |select_moving| {
            let is_selected = |i| select_moving & (1 << i) != 0;

            let non_moving_cops = RawCops::from_iter(
                (0..cops.len()).map(|i| if is_selected(i) { usize::MAX } else { cops[i] }),
            );
            debug_assert_eq!(non_moving_cops.nr_cops, cops.nr_cops);

            // idea: curr_moving is kinda like a c++ iterator array,
            // as in we can take the current value of the iterator (slice index 0)
            // whilst also advancing the iterator (set slice to subslice of itself).
            // if the subslice is empty, all move options for this cop are exausted,
            // thus we advance the cop further down the list and reset ouselfs to the full list of options.
            // the moving_cops_neighs variable is read every time a part of curr_moving is reset.
            // because this process should stop after the options for the last cop are exausted (and not reset)
            // we set the "refreshing value" for the last cop to length 0.
            let mut moving_cops_neighs: ArrayVec<_, MAX_COPS> = (0..cops.len())
                .filter_map(|i| is_selected(i).then_some(edges.raw_neighbors_of(cops[i])))
                .collect();
            let mut curr_moving = moving_cops_neighs.clone();
            if let Some(l) = moving_cops_neighs.last_mut() {
                // set the "refreshing value" to be empty
                *l = &l[0..0];
            }

            let yield_next = move || -> Option<_> {
                let res = {
                    let mut res = non_moving_cops;
                    let mut next_unused_i = 0;
                    for step_options in &curr_moving {
                        // this can only be any other than the step_options of the last cop,
                        // if some cop stands on an isolated vertex.
                        if step_options.is_empty() {
                            return None;
                        }
                        while res.cops[next_unused_i] != usize::MAX {
                            next_unused_i += 1;
                        }
                        res.cops[next_unused_i] = step_options[0].into();
                    }
                    debug_assert!(res.iter().all(|&c| c != usize::MAX));
                    Some(res)
                };

                // advance to the next value (this is like a counter, except every digit potentially has a different base)
                for (all_steps, left_steps) in izip!(&moving_cops_neighs, &mut curr_moving) {
                    *left_steps = &left_steps[1..];
                    if left_steps.is_empty() {
                        *left_steps = all_steps;
                    } else {
                        break;
                    }
                }
                res
            };

            std::iter::from_fn(yield_next)
        })
    }

    fn vertices_in_reach<'a>(
        &'a self,
        edges: &'a impl Graph,
        cops: impl Iterator<Item = usize> + 'a,
    ) -> impl Iterator<Item = usize> + 'a {
        let with_neighs = |c| std::iter::once(c).chain(edges.neighbors_of(c));
        cops.flat_map(with_neighs)
    }
}

/// this is an enumeration of the types implementing [`CopRules`].
/// in principle, these types may carry more data than is stored in their counterpart here.
/// this additional data however should only be cashed information like distances between vertices.
/// Note: as of today (November 2025) no rules make use of this possibility.
#[derive(Default, Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Deserialize, Serialize)]
pub enum DynCopRules {
    #[default]
    Lazy,
    Eager,
    GeneralEagerCops(u32),
}

impl DynCopRules {
    pub fn raw_cop_moves_from<'a>(&'a self, edges: &'a impl Graph, cops: RawCops) -> Vec<RawCops> {
        match self {
            Self::Lazy => {
                let rs = LazyCops;
                rs.raw_cop_moves_from(edges, cops).collect_vec()
            },
            Self::Eager => {
                let rs = GeneralEagerCops(cops.len() as u32);
                rs.raw_cop_moves_from(edges, cops).collect_vec()
            },
            Self::GeneralEagerCops(n) => {
                let rs = GeneralEagerCops(*n);
                rs.raw_cop_moves_from(edges, cops).collect_vec()
            },
        }
    }

    pub fn compute_cop_strategy(
        self,
        nr_cops: usize,
        edges: impl Graph,
        sym: impl SymmetryGroup + Serialize,
        manager: &thread_manager::LocalManager,
    ) -> Result<CopStrategy, String> {
        match self {
            Self::Lazy => {
                let rs = LazyCops;
                compute_cop_strategy(rs, nr_cops, edges, sym, manager)
            },
            Self::Eager => {
                let rs = GeneralEagerCops(nr_cops as u32);
                compute_cop_strategy(rs, nr_cops, edges, sym, manager)
            },
            Self::GeneralEagerCops(n) => {
                let rs = GeneralEagerCops(n);
                compute_cop_strategy(rs, nr_cops, edges, sym, manager)
            },
        }
    }

    pub fn compute_safe_robber_positions(
        self,
        nr_cops: usize,
        edges: impl Graph,
        sym: impl SymmetryGroup + Serialize,
        manager: &thread_manager::LocalManager,
    ) -> Result<Outcome, String> {
        match self {
            Self::Lazy => {
                let rs = LazyCops;
                compute_safe_robber_positions(rs, nr_cops, edges, sym, manager)
            },
            Self::Eager => {
                let rs = GeneralEagerCops(nr_cops as u32);
                compute_safe_robber_positions(rs, nr_cops, edges, sym, manager)
            },
            Self::GeneralEagerCops(n) => {
                let rs = GeneralEagerCops(n);
                compute_safe_robber_positions(rs, nr_cops, edges, sym, manager)
            },
        }
    }

    pub fn compute_safe_robber_energy_positions(
        self,
        params: EnergyParams,
        nr_cops: usize,
        edges: impl Graph,
        sym: impl SymmetryGroup + Serialize,
        manager: &thread_manager::LocalManager,
    ) -> Result<EnergyRobberStrat, String> {
        match self {
            Self::Lazy => {
                let rs = LazyCops;
                compute_robber_energy_strat(rs, params, nr_cops, edges, sym, manager)
            },
            Self::Eager => {
                let rs = GeneralEagerCops(nr_cops as u32);
                compute_robber_energy_strat(rs, params, nr_cops, edges, sym, manager)
            },
            Self::GeneralEagerCops(n) => {
                let rs = GeneralEagerCops(n);
                compute_robber_energy_strat(rs, params, nr_cops, edges, sym, manager)
            },
        }
    }

    pub fn compute_cop_energy_strategy(
        self,
        params: EnergyParams,
        nr_cops: usize,
        edges: impl Graph,
        sym: impl SymmetryGroup + Serialize,
        manager: &thread_manager::LocalManager,
    ) -> Result<EnergyCopStrat, String> {
        match self {
            Self::Lazy => {
                let rs = LazyCops;
                compute_cop_energy_strat(rs, params, nr_cops, edges, sym, manager)
            },
            Self::Eager => {
                let rs = GeneralEagerCops(nr_cops as u32);
                compute_cop_energy_strat(rs, params, nr_cops, edges, sym, manager)
            },
            Self::GeneralEagerCops(n) => {
                let rs = GeneralEagerCops(n);
                compute_cop_energy_strat(rs, params, nr_cops, edges, sym, manager)
            },
        }
    }

    pub fn compute_fog_strategy(
        self,
        params: FogParams,
        nr_cleaners: usize,
        edges: impl Graph,
        manager: &thread_manager::LocalManager,
    ) -> Result<FogSolution, String> {
        match self {
            Self::Lazy => {
                let rs = LazyCops;
                compute_fog_strategy(rs, params, nr_cleaners, edges, manager)
            },
            Self::Eager => {
                let rs = GeneralEagerCops(nr_cleaners as u32);
                compute_fog_strategy(rs, params, nr_cleaners, edges, manager)
            },
            Self::GeneralEagerCops(n) => {
                let rs = GeneralEagerCops(n);
                compute_fog_strategy(rs, params, nr_cleaners, edges, manager)
            },
        }
    }

    pub fn verify_continuity(
        self,
        data: &RobberWinData,
        edges: &impl Graph,
        manager: &thread_manager::LocalManager,
    ) -> Result<(), String> {
        match self {
            Self::Lazy => {
                let rs = LazyCops;
                verify_continuity_robber(rs, data, edges, manager)
            },
            Self::Eager => {
                let rs = GeneralEagerCops(data.cop_moves.nr_cops as u32);
                verify_continuity_robber(rs, data, edges, manager)
            },
            Self::GeneralEagerCops(n) => {
                let rs = GeneralEagerCops(n);
                verify_continuity_robber(rs, data, edges, manager)
            },
        }
    }

    /// this is meant as an identifier for e.g. file names.
    pub fn id_string(self, nr_cops: usize) -> String {
        match self {
            // Lazy used to be the only avaliable ruleset.
            // file names without explicitly stated rules are thus meant as lazy cops.
            Self::Lazy => String::new(),
            Self::Eager => format!("-Eager_{nr_cops}"),
            Self::GeneralEagerCops(nr) => format!("-Eager_{nr}"),
        }
    }

    /// this is meant as an idenifier in the ui
    pub fn name(self) -> String {
        match self {
            Self::Lazy => "Lazy".into(),
            Self::Eager => "Eager".into(),
            Self::GeneralEagerCops(n) => format!("Mix({n})"),
        }
    }
}

#[derive(Default, Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Deserialize, Serialize)]
pub enum DynRobberRules {
    #[default]
    Normal,
    Fog(FogParams),
    Energy(EnergyParams),
}

impl DynRobberRules {
    /// this is meant as an idenifier in the ui
    pub fn name(self) -> String {
        match self {
            Self::Normal => "Normal".to_string(),
            Self::Fog(FogParams {
                visibility,
                fog_speed,
                best_solution,
            }) => {
                let best = if best_solution { ",best" } else { "" };
                format!("Fog(speed={fog_speed},vis={visibility}{best})",)
            },
            Self::Energy(ep) => format!("Energy({})", ep.print_compact()),
        }
    }
}
