//! Searches for numbers that make a cost small, such as the reflexes of somebody who walks.
//!
//! 1. [`Search`] proposes tries around a middle, and learns from their costs where to look next, and how widely (CMA-ES).
//! 2. [`in_parallel`] works out the costs on all cores.
//! 3. [`towards`] goes from something that works to something harder in small steps, and searches again after each one.
//!
//! ```
//! use outrigger_sim::tune::{Search, in_parallel};
//!
//! let mut search = Search::new(&[1.0; 5], 0.3, 1);
//! for _ in 0..200 {
//!     let tries = search.ask();
//!     let costs = in_parallel(&tries, |numbers| numbers.iter().map(|number| number * number).sum());
//!     search.tell(&costs);
//! }
//! assert!(search.middle().iter().all(|number| number.abs() < 1e-6));
//! ```
//!
//! # What does not work
//!
//! - It finds a valley near the start, and not always the deepest one. Another seed may find another.
//! - Where all costs are the same, it learns nothing. So a walk that falls has to cost less the later it falls.
//! - All numbers should be of a similar size, because the search begins equally widely in each of them.

use std::{
    any::Any,
    num::NonZeroUsize,
    panic::{AssertUnwindSafe, catch_unwind},
    sync::atomic::{AtomicUsize, Ordering},
    thread,
};

/// Searches without knowing anything but the costs (CMA-ES).
///
/// Its tries are spread around a middle like a cloud. The cloud moves to where the costs are low, stretches along the ways that helped, and
/// shrinks across those that did not. This follows N. Hansen, *The CMA Evolution Strategy: A Tutorial*, arXiv 1604.00772, with weights below
/// 0 for bad tries (active CMA). The same seed and costs give the same search.
#[derive(Clone, Debug)]
pub struct Search {
    rules: Rules,
    random: Random,
    middle: Vec<f64>,
    /// How large steps are overall (step size, sigma).
    size: f64,
    /// The shape of the cloud (covariance matrix), row by row.
    shape: Vec<f64>,
    /// The axes of the cloud, one in each row (eigenvectors).
    axes: Vec<f64>,
    /// How long the cloud is along each axis (roots of the eigenvalues).
    lengths: Vec<f64>,
    /// The way that the middle went lately, as if the cloud were round.
    size_path: Vec<f64>,
    /// The way that the middle went lately.
    shape_path: Vec<f64>,
    tries: Vec<Try>,
    /// How often it has learned from costs.
    rounds: u32,
    /// How often it had learned when it last worked out the axes.
    axes_from: u32,
    best: Option<(Vec<f64>, f64)>,
}

#[derive(Clone, Debug)]
struct Try {
    /// Drawn from a round cloud.
    round: Vec<f64>,
    /// The same in the shape of the cloud.
    shaped: Vec<f64>,
    numbers: Vec<f64>,
}

/// What stays the same during a search. The names in parentheses are those of the tutorial.
#[derive(Clone, Debug)]
struct Rules {
    /// How much each try counts, the best one first (w). Below 0 for the worse half.
    weights: Vec<f64>,
    /// How many tries the middle is made of (mu).
    parents: usize,
    /// How many equal tries would average out as well (mu effective).
    worth: f64,
    /// How fast the path for the size forgets (c sigma).
    size_forgets: f64,
    /// How much the size resists changes (d sigma).
    damping: f64,
    /// How fast the path for the shape forgets (c c).
    shape_forgets: f64,
    /// How much the shape learns from its path (c 1).
    from_path: f64,
    /// How much the shape learns from the tries (c mu).
    from_tries: f64,
    /// How long a path of pure chance is on average.
    by_chance: f64,
    /// After so many rounds, the axes are worked out again.
    lazy: u32,
}

impl Rules {
    fn new(count: usize, tries: usize) -> Self {
        let n = count.max(1) as f64;
        let parents = tries / 2;
        let raw: Vec<f64> = (1..=tries)
            .map(|rank| f64::midpoint(tries as f64, 1.0).ln() - (rank as f64).ln())
            .collect();
        let sums = |weights: &[f64]| {
            let sum: f64 = weights.iter().sum();
            let squares: f64 = weights.iter().map(|weight| weight * weight).sum();
            (sum, sum * sum / squares)
        };
        let (good, worth) = sums(&raw[..parents]);
        let (_, bad_worth) = sums(&raw[parents..]);
        let bad: f64 = raw.iter().filter(|weight| **weight < 0.0).sum();

        let size_forgets = (worth + 2.0) / (n + worth + 5.0);
        let from_path = 2.0 / ((n + 1.3).powi(2) + worth);
        let from_tries = (2.0 * (0.25 + worth + 1.0 / worth - 2.0) / ((n + 2.0).powi(2) + worth))
            .min(1.0 - from_path);
        // The three limits of the tutorial. The last one keeps the shape from turning inside out.
        let most_bad = (1.0 + from_path / from_tries)
            .min(1.0 + 2.0 * bad_worth / (worth + 2.0))
            .min((1.0 - from_path - from_tries) / (n * from_tries));
        Self {
            weights: raw
                .iter()
                .map(|weight| {
                    if *weight >= 0.0 {
                        weight / good
                    } else {
                        weight / -bad * most_bad
                    }
                })
                .collect(),
            parents,
            worth,
            size_forgets,
            damping: 1.0 + 2.0 * (((worth - 1.0) / (n + 1.0)).sqrt() - 1.0).max(0.0) + size_forgets,
            shape_forgets: (4.0 + worth / n) / (n + 4.0 + 2.0 * worth / n),
            from_path,
            from_tries,
            by_chance: n.sqrt() * (1.0 - 1.0 / (4.0 * n) + 1.0 / (21.0 * n * n)),
            lazy: (1.0 / (10.0 * n * (from_path + from_tries))).max(1.0) as u32,
        }
    }
}

impl Search {
    /// Starts with a round cloud. `spread` is how far the tries are from `start` in each number, typically (standard deviation).
    ///
    /// The goal should be within a few times `spread`. A `spread` that is negative or not finite counts as 0, and then it only ever tries the
    /// start. If the start is not finite, neither are the tries.
    #[must_use]
    pub fn new(start: &[f64], spread: f64, seed: u64) -> Self {
        let n = start.len();
        let spread = if spread.is_finite() {
            spread.max(0.0)
        } else {
            0.0
        };
        Self {
            rules: Rules::new(n, 4 + (3.0 * (n.max(1) as f64).ln()) as usize),
            random: Random::new(seed),
            middle: start.to_vec(),
            size: spread,
            shape: unit(n),
            axes: unit(n),
            lengths: vec![1.0; n],
            size_path: vec![0.0; n],
            shape_path: vec![0.0; n],
            tries: Vec::new(),
            rounds: 0,
            axes_from: 0,
            best: None,
        }
    }

    /// Asks for `count` tries in each round, and at least 4. Without this, it is 4 + 3 ln(how many numbers there are).
    ///
    /// More tries take longer, but get past small dents and noise. Call it before the first round.
    #[must_use]
    pub fn with_tries(mut self, count: usize) -> Self {
        self.rules = Rules::new(self.middle.len(), count.max(4));
        self.tries.clear();
        self
    }

    /// What to try next. Give the costs to [`tell`](Self::tell), in the same order. Asking again without that gives other tries instead.
    pub fn ask(&mut self) -> Vec<Vec<f64>> {
        if self.rounds >= self.axes_from + self.rules.lazy {
            self.work_out_axes();
        }
        let n = self.middle.len();
        self.tries = (0..self.rules.weights.len())
            .map(|_| {
                let round: Vec<f64> = (0..n).map(|_| self.random.normal()).collect();
                let stretched = round
                    .iter()
                    .zip(&self.lengths)
                    .map(|(one, length)| one * length);
                let shaped = self.along_axes(stretched);
                let numbers = self
                    .middle
                    .iter()
                    .zip(&shaped)
                    .map(|(middle, step)| middle + self.size * step)
                    .collect();
                Try {
                    round,
                    shaped,
                    numbers,
                }
            })
            .collect();
        self.tries.iter().map(|one| one.numbers.clone()).collect()
    }

    /// Learns from the costs of the tries that [`ask`](Self::ask) gave last. Lower is better, and only the order counts.
    ///
    /// A cost that is NaN or infinite counts as the worst. It learns nothing and gives `false` if none is finite, if there are more or fewer
    /// costs than tries, or if it has not been asked since the last time.
    pub fn tell(&mut self, costs: &[f64]) -> bool {
        if costs.len() != self.tries.len() || !costs.iter().any(|cost| cost.is_finite()) {
            return false;
        }
        let worst_last = |cost: f64| {
            if cost.is_finite() {
                cost
            } else {
                f64::INFINITY
            }
        };
        let mut order: Vec<usize> = (0..costs.len()).collect();
        order.sort_by(|a, b| worst_last(costs[*a]).total_cmp(&worst_last(costs[*b])));
        let tries = std::mem::take(&mut self.tries);
        let ranked: Vec<&Try> = order.iter().map(|index| &tries[*index]).collect();
        let lowest = costs[order[0]];
        if self.best.as_ref().is_none_or(|(_, cost)| lowest < *cost) {
            self.best = Some((ranked[0].numbers.clone(), lowest));
        }
        self.rounds = self.rounds.saturating_add(1);

        let n = self.middle.len();
        let rules = &self.rules;
        let average = |of: fn(&Try) -> &[f64]| {
            let mut sum = vec![0.0; n];
            for (one, weight) in ranked.iter().zip(&rules.weights).take(rules.parents) {
                add(&mut sum, *weight, of(one));
            }
            sum
        };
        let step = average(|one| &one.shaped);
        let round_step = self.along_axes(average(|one| &one.round).into_iter());
        add(&mut self.middle, self.size, &step);

        // The size grows if steps go on in the same way, and shrinks if they go back and forth.
        let keep = 1.0 - rules.size_forgets;
        let gain = (rules.size_forgets * (2.0 - rules.size_forgets) * rules.worth).sqrt();
        for (path, step) in self.size_path.iter_mut().zip(&round_step) {
            *path = keep * *path + gain * step;
        }
        let length = square(&self.size_path).sqrt();
        let change = rules.size_forgets / rules.damping * (length / rules.by_chance - 1.0);

        // While the size grows fast, the path for the shape waits, or the shape would grow too.
        let settled = (1.0 - keep.powf(2.0 * f64::from(self.rounds))).sqrt();
        let calm = length / settled < (1.4 + 2.0 / (n as f64 + 1.0)) * rules.by_chance;
        let keep = 1.0 - rules.shape_forgets;
        let forgets = rules.shape_forgets * (2.0 - rules.shape_forgets);
        let gain = if calm {
            (forgets * rules.worth).sqrt()
        } else {
            0.0
        };
        for (path, step) in self.shape_path.iter_mut().zip(&step) {
            *path = keep * *path + gain * step;
        }

        let missed = if calm { 0.0 } else { rules.from_path * forgets };
        let sum: f64 = rules.weights.iter().sum();
        let keep = 1.0 + missed - rules.from_path - rules.from_tries * sum;
        self.shape.iter_mut().for_each(|one| *one *= keep);
        add_square(&mut self.shape, rules.from_path, &self.shape_path);
        for (one, weight) in ranked.iter().zip(&rules.weights) {
            // A bad try far out must not take away more than there is.
            let weight = if *weight >= 0.0 {
                *weight
            } else {
                weight * n as f64 / square(&one.round).max(f64::MIN_POSITIVE)
            };
            add_square(&mut self.shape, rules.from_tries * weight, &one.shaped);
        }
        self.size = (self.size * change.min(1.0).exp()).min(1e100);
        true
    }

    /// The middle of the cloud. It is a better answer than [`best`](Self::best) if the costs are noisy or the walk should also work in a
    /// slightly different way.
    #[must_use]
    pub fn middle(&self) -> &[f64] {
        &self.middle
    }

    /// The try with the lowest cost so far, and that cost.
    #[must_use]
    pub fn best(&self) -> Option<(&[f64], f64)> {
        self.best
            .as_ref()
            .map(|(numbers, cost)| (&numbers[..], *cost))
    }

    /// How far the tries are from the middle in each number, on average over the numbers (root mean square). At first, it is that of
    /// [`new`](Self::new).
    #[must_use]
    pub fn spread(&self) -> f64 {
        let n = self.middle.len();
        let sum: f64 = self.shape.iter().step_by(n + 1).sum();
        self.size * (sum / n.max(1) as f64).sqrt()
    }

    /// Goes so far along each of the axes.
    fn along_axes(&self, amounts: impl Iterator<Item = f64>) -> Vec<f64> {
        let n = self.middle.len();
        let mut sum = vec![0.0; n];
        for (amount, axis) in amounts.zip(self.axes.chunks_exact(n.max(1))) {
            add(&mut sum, amount, axis);
        }
        sum
    }

    fn work_out_axes(&mut self) {
        self.axes_from = self.rounds;
        let squares = turn_to_axes(&self.shape, &mut self.axes);
        let longest = squares.iter().copied().fold(0.0, f64::max);
        for (length, square) in self.lengths.iter_mut().zip(squares) {
            // Rounding can make the shortest ones negative.
            *length = square.max(1e-14 * longest).sqrt();
        }
    }
}

fn unit(n: usize) -> Vec<f64> {
    let mut matrix = vec![0.0; n * n];
    matrix.iter_mut().step_by(n + 1).for_each(|one| *one = 1.0);
    matrix
}

fn square(vector: &[f64]) -> f64 {
    vector.iter().map(|one| one * one).sum()
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

/// `to += factor * vector`
fn add(to: &mut [f64], factor: f64, vector: &[f64]) {
    for (to, one) in to.iter_mut().zip(vector) {
        *to += factor * one;
    }
}

/// `matrix += factor * vector * vectorᵀ`
fn add_square(matrix: &mut [f64], factor: f64, vector: &[f64]) {
    for (row, one) in matrix.chunks_exact_mut(vector.len().max(1)).zip(vector) {
        add(row, factor * one, vector);
    }
}

/// Two rows of a matrix with `n` columns, where `p < q`.
fn two_rows(matrix: &mut [f64], n: usize, p: usize, q: usize) -> (&mut [f64], &mut [f64]) {
    let (above, below) = matrix.split_at_mut(q * n);
    (&mut above[p * n..(p + 1) * n], &mut below[..n])
}

fn turn(a: &mut [f64], b: &mut [f64], cos: f64, sin: f64) {
    for (a, b) in a.iter_mut().zip(b) {
        (*a, *b) = (cos * *a - sin * *b, sin * *a + cos * *b);
    }
}

/// Finds the axes of a symmetric matrix, one in each row, and gives what it does along each (eigenvalues).
///
/// It turns two axes at a time until nothing is left between any two (Jacobi). It starts from the axes that were right before, which takes
/// a third of the time if little has changed.
fn turn_to_axes(matrix: &[f64], axes: &mut [f64]) -> Vec<f64> {
    /// So little is left between two axes, as a share of what is along them.
    const NOTHING: f64 = 1e-10;
    /// It takes 10 or fewer, unless something is not finite.
    const MOST_SWEEPS: usize = 30;

    let n = matrix.len().isqrt();
    let mut seen = vec![0.0; n * n];
    let mut row = vec![0.0; n];
    for i in 0..n {
        row.fill(0.0);
        for (amount, other) in axes[i * n..(i + 1) * n].iter().zip(matrix.chunks_exact(n)) {
            add(&mut row, *amount, other);
        }
        for j in i..n {
            let one = dot(&row, &axes[j * n..(j + 1) * n]);
            seen[i * n + j] = one;
            seen[j * n + i] = one;
        }
    }
    let (mut column_p, mut column_q) = (row.clone(), row);
    for _ in 0..MOST_SWEEPS {
        let mut turned = false;
        for p in 0..n {
            for q in p + 1..n {
                let between = seen[p * n + q];
                let (along_p, along_q) = (seen[p * n + p], seen[q * n + q]);
                if between.abs() <= NOTHING * (along_p * along_q).abs().sqrt() {
                    continue;
                }
                turned = true;
                let half = (along_q - along_p) / (2.0 * between);
                let tan = half.signum() / (half.abs() + half.hypot(1.0));
                let cos = 1.0 / tan.hypot(1.0);
                let sin = tan * cos;
                let (row_p, row_q) = two_rows(&mut seen, n, p, q);
                turn(row_p, row_q, cos, sin);
                // It stays symmetric, so the columns are the same as the rows.
                column_p.copy_from_slice(row_p);
                column_q.copy_from_slice(row_q);
                for ((row, p_now), q_now) in seen.chunks_exact_mut(n).zip(&column_p).zip(&column_q)
                {
                    row[p] = *p_now;
                    row[q] = *q_now;
                }
                seen[p * n + p] = along_p - tan * between;
                seen[q * n + q] = along_q + tan * between;
                seen[p * n + q] = 0.0;
                seen[q * n + p] = 0.0;
                let (axis_p, axis_q) = two_rows(axes, n, p, q);
                turn(axis_p, axis_q, cos, sin);
            }
        }
        if !turned {
            break;
        }
    }
    seen.into_iter().step_by(n + 1).collect()
}

/// Random numbers that are the same for the same seed (`SplitMix64`).
#[derive(Clone, Debug)]
struct Random {
    state: u64,
    /// They come in pairs.
    spare: Option<f64>,
}

impl Random {
    const fn new(seed: u64) -> Self {
        Self {
            state: seed,
            spare: None,
        }
    }

    /// From -1 to 1, all equally likely.
    fn even(&mut self) -> f64 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut bits = self.state;
        bits = (bits ^ (bits >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        bits = (bits ^ (bits >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        bits ^= bits >> 31;
        (bits >> 11) as f64 / (1_u64 << 52) as f64 - 1.0
    }

    /// From a bell curve around 0 with a standard deviation of 1 (Marsaglia's polar method).
    fn normal(&mut self) -> f64 {
        if let Some(spare) = self.spare.take() {
            return spare;
        }
        loop {
            let (a, b) = (self.even(), self.even());
            let square = a * a + b * b;
            if square > 0.0 && square < 1.0 {
                let factor = (-2.0 * square.ln() / square).sqrt();
                self.spare = Some(b * factor);
                return a * factor;
            }
        }
    }
}

/// Works out the cost of each try, on as many threads as there are cores. The costs are in the order of the tries.
///
/// A cost that panics is infinite, which [`Search`] takes for the worst. It says so on the error output, and the others go on.
pub fn in_parallel(tries: &[Vec<f64>], cost: impl Fn(&[f64]) -> f64 + Sync) -> Vec<f64> {
    let cores = thread::available_parallelism().map_or(1, NonZeroUsize::get);
    let next = AtomicUsize::new(0);
    let work = || {
        let mut done = Vec::new();
        loop {
            let index = next.fetch_add(1, Ordering::Relaxed);
            let Some(numbers) = tries.get(index) else {
                return done;
            };
            let found = catch_unwind(AssertUnwindSafe(|| cost(numbers))).unwrap_or_else(|panic| {
                eprintln!(
                    "try {index} panicked and counts as the worst: {}",
                    said(&*panic)
                );
                f64::INFINITY
            });
            done.push((index, found));
        }
    };
    let mut costs = vec![f64::INFINITY; tries.len()];
    thread::scope(|scope| {
        let threads: Vec<_> = (0..cores.min(tries.len()))
            .map(|_| scope.spawn(work))
            .collect();
        for (index, cost) in threads
            .into_iter()
            .filter_map(|thread| thread.join().ok())
            .flatten()
        {
            costs[index] = cost;
        }
    });
    costs
}

fn said(panic: &(dyn Any + Send)) -> &str {
    panic
        .downcast_ref::<&str>()
        .copied()
        .or_else(|| panic.downcast_ref::<String>().map(String::as_str))
        .unwrap_or("it did not say why")
}

/// How [`towards`] goes from something that works to something harder. The defaults are those of `python/bench/tune.py`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Way {
    /// How widely each search begins, see [`Search::new`]. 0.008 at first.
    pub spread: f64,
    /// Tries in each round. 16 at first.
    pub tries: usize,
    /// A step is done if the long walk of the middle costs less than this. 25 at first.
    pub enough: f64,
    /// The share of the way that it tries to go at once. 0.25 at first.
    pub step: f64,
    /// It gives up when it would have to take smaller steps than this. 0.05 at first, and at least 0.001.
    pub smallest: f64,
    /// So many rounds it searches at most after each step but the last. 25 at first.
    pub rounds: usize,
    /// So many rounds it searches at most at the end, and `used` more. 30 at first.
    pub last_rounds: usize,
    /// So many rounds it goes on searching at the end even if it is good enough, to get used to it. 10 at first.
    pub used: usize,
    /// Another one learns another way.
    pub seed: u64,
}

impl Default for Way {
    fn default() -> Self {
        Self {
            spread: 0.008,
            tries: 16,
            enough: 25.0,
            step: 0.25,
            smallest: 0.05,
            rounds: 25,
            last_rounds: 30,
            used: 10,
            seed: 1,
        }
    }
}

/// [`towards`] did not get to the end.
#[derive(Clone, Debug, PartialEq, thiserror::Error)]
#[error("it got {:.0} % of the way, and even small steps from there fail", share * 100.0)]
pub struct Stuck {
    /// How far it got, from 0 to 1.
    pub share: f64,
    /// The numbers that work there.
    pub numbers: Vec<f64>,
}

/// Goes from something that `start` can do to something harder, in steps, and searches again after each one. After a step that fails, it goes
/// back and tries half of it.
///
/// `cost(numbers, share, long)` is the cost at this `share` of the way, where 0 is what `start` can do and 1 is the goal. It is called from
/// several threads. If `long` is true, the walk should be longer than usual: that is how the middle of the search has to prove itself, because
/// a lucky try at the edge would not last. `say` gets a line of text after each step.
pub fn towards(
    start: &[f64],
    way: &Way,
    cost: impl Fn(&[f64], f64, bool) -> f64 + Sync,
    mut say: impl FnMut(&str),
) -> Result<Vec<f64>, Stuck> {
    let smallest = way.smallest.max(0.001);
    let mut step = way.step.max(smallest);
    let mut numbers = start.to_vec();
    let mut share = 0.0;
    while share < 1.0 {
        let to = f64::min(share + step, 1.0);
        let last = to >= 1.0;
        let (rounds, used) = if last {
            (way.last_rounds.saturating_add(way.used), way.used)
        } else {
            (way.rounds, 0)
        };
        let mut search = Search::new(&numbers, way.spread, way.seed).with_tries(way.tries);
        let mut found = None;
        let mut round = 0;
        while found.is_none() && round < rounds {
            let costs = in_parallel(&search.ask(), |numbers| cost(numbers, to, false));
            search.tell(&costs);
            if round >= used {
                let middle = [search.middle().to_vec()];
                let proof = in_parallel(&middle, |numbers| cost(numbers, to, true));
                found = (proof[0] < way.enough).then(|| search.middle().to_vec());
            }
            round += 1;
        }
        let word = if found.is_some() { "works" } else { "fails" };
        say(&format!("{to:.2} of the way: {round} rounds, {word}"));
        if let Some(found) = found {
            (numbers, share) = (found, to);
        } else {
            step /= 2.0;
            if step < smallest {
                return Err(Stuck { share, numbers });
            }
        }
    }
    Ok(numbers)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_axes_put_the_matrix_back_together() {
        let n = 30;
        let mut random = Random::new(3);
        let mut matrix = vec![0.0; n * n];
        for power in 0..40 {
            let vector: Vec<f64> = (0..n).map(|_| random.normal()).collect();
            add_square(&mut matrix, 10_f64.powi(power % 7 - 3), &vector);
        }
        let largest = matrix.iter().copied().fold(0.0, f64::max);
        let mut axes = unit(n);
        for _ in 0..2 {
            // The second time, it starts from axes that are right already.
            let along = turn_to_axes(&matrix, &mut axes);
            for i in 0..n {
                for j in 0..n {
                    let (a, b) = (&axes[i * n..][..n], &axes[j * n..][..n]);
                    let upright = f64::from(u8::from(i == j));
                    assert!((dot(a, b) - upright).abs() < 1e-12);
                    let back: f64 = (0..n)
                        .map(|k| along[k] * axes[k * n + i] * axes[k * n + j])
                        .sum();
                    assert!((back - matrix[i * n + j]).abs() < 1e-9 * largest);
                }
            }
        }
    }

    #[test]
    fn random_numbers_form_a_bell_curve() {
        let mut random = Random::new(7);
        let many: Vec<f64> = (0..200_000).map(|_| random.normal()).collect();
        let power = |power: i32| many.iter().map(|one| one.powi(power)).sum::<f64>() / 200_000.0;
        assert!(power(1).abs() < 0.01);
        assert!((power(2) - 1.0).abs() < 0.015);
        assert!(power(3).abs() < 0.04);
        assert!((power(4) - 3.0).abs() < 0.1);
        let within = many.iter().filter(|one| one.abs() < 1.0).count() as f64 / 200_000.0;
        assert!((within - 0.6827).abs() < 0.005);
    }
}
