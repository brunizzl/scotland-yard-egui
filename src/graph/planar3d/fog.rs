//! in this setting, cops and robber have the same roles, which is cleaning the fog.
//! they are not exactly equivalent though: the robber causes a cleaning + fog update when moved.

use itertools::izip;

use crate::{app::character, graph::GraphView};

pub struct GameSates {
    /// last entry is the present.
    history: Vec<Vec<bool>>,
    /// from how far can vertices be cleaned
    cleaning_range: isize,
    /// how far fog can move in a single step
    fog_speed: isize,
    /// if fog is only shown after some moves where made,
    /// we need to know how many moves happened beforehand.
    /// this variable stores the number of overall rounds (with and without fog)
    nr_rounds: usize,
}

/// returns for each vertex wether it currently lies outside the cleaners
/// visibility (further than `range` from the closest cleaner, aka _is in the dark_) or not.
fn dark_vertices<G: GraphView>(edges: &G, cleaners: &character::State, range: isize) -> Vec<bool> {
    let mut result = vec![true; edges.nr_vertices()];
    let mut visited = std::collections::HashSet::new();
    let mut queue = std::collections::VecDeque::new();
    for cleaner in cleaners.all() {
        if !cleaner.is_active() {
            continue;
        }
        debug_assert_eq!(cleaner.dists().len(), edges.nr_vertices());
        queue.push_back(cleaner.last_resting_vertex());
        visited.insert(cleaner.last_resting_vertex());
        while let Some(v) = queue.pop_front() {
            for n in edges.neighbors_of(v) {
                if cleaner.dists()[n] <= range && !visited.contains(&n) {
                    queue.push_back(n);
                    visited.insert(n);
                }
            }
        }
        for v in visited.drain() {
            result[v] = false;
        }
    }
    result
}

impl GameSates {
    pub fn new() -> Self {
        Self {
            history: Vec::new(),
            cleaning_range: 1,
            fog_speed: 1,
            nr_rounds: usize::MAX / 2,
        }
    }

    pub fn curr_fog(&self) -> Option<&[bool]> {
        self.history.last().map(|fog| &fog[..])
    }

    pub fn set_to(&mut self, new: impl Iterator<Item = bool>) {
        self.history.clear();
        self.history.push(Vec::from_iter(new));
    }

    pub fn reset(&mut self) {
        self.history.clear();
    }

    pub fn update<G: GraphView>(
        &mut self,
        edges: &G,
        cleaners: &character::State,
        cleaning_range: isize,
        fog_speed: isize,
    ) {
        if self.cleaning_range != cleaning_range {
            self.cleaning_range = cleaning_range;
            self.history.clear();
        }
        if self.fog_speed != fog_speed {
            self.fog_speed = fog_speed;
            self.history.clear();
        }
        if self
            .history
            .last()
            .is_some_and(|fog| fog.len() != edges.nr_vertices())
        {
            self.history.clear();
        }
        if self.history.is_empty() {
            self.history.push(dark_vertices(edges, cleaners, cleaning_range));
        }

        // for simplicity, moving the robber determines when a cleaning move is over.
        if let Some(robber) = cleaners.active_robber() {
            let new_nr_rounds = robber.past_vertices().len();
            if new_nr_rounds == 0 {
                return;
            }
            let rounds_diff = new_nr_rounds as isize - self.nr_rounds as isize;
            self.nr_rounds = new_nr_rounds;
            match rounds_diff {
                -1 => {
                    // last move was undone -> also undo here
                    self.history.pop();
                    return;
                },
                0 => return,               // no change -> nothing to do here
                1 => {},                   // new move is completed -> update below
                _ => self.history.clear(), // we don't know what happened -> start anew.
            }
        } else {
            return;
        }

        // determine what cleaners currently can't see
        let dark = dark_vertices(edges, cleaners, cleaning_range);

        // only keep fog if cleaners can't see it
        let mut reduced_fog = self.history.last().unwrap_or(&dark).clone();
        for (foggy, &is_dark) in izip!(&mut reduced_fog, &dark) {
            *foggy &= is_dark;
        }

        // spread fog where possible.
        {
            let mut new_fog = Vec::new();
            for _ in 0..fog_speed {
                new_fog.clear();
                new_fog.extend(izip!(0.., edges.neighbors()).map(|(v, ns)| {
                    dark[v] && std::iter::once(v).chain(ns).any(|n| reduced_fog[n])
                }));
                std::mem::swap(&mut reduced_fog, &mut new_fog);
            }
        }
        self.history.push(reduced_fog);
    }
}
