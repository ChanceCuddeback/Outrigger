//! Lets simulated people get used to motors while they walk, and compares them with people who do not.
//!
//! `cargo run --release --bin adapt -- walkers/level.txt walkers/slow.txt --exo shaping:0.15 --after 20 --ramp 20 --learn 20 --seconds 120`

use std::num::NonZeroUsize;
use std::process::ExitCode;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::thread;

use outrigger_sim::Side;
use outrigger_sim::adapt::Rates;
use outrigger_sim::setup::{OPTIONS, Setup, yes};
use outrigger_sim::walker::{Numbers, Strode, Walk};
use outrigger_sim::world::Error;

const MINE: &str = "Only for adapt:
  --seeds N     how many walks each. The motors start 0.23 s later in each one. 5 at first
  --show yes    a line for each walk, too";
/// Strides count from here on, in s, because the first ones are not like the others.
const SETTLED: f64 = 8.0;
/// The end of the help is its last so many s.
const END: f64 = 30.0;

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!(
                "{error}\n\nUsage: adapt <numbers of a walker>... [options]\n{OPTIONS}\n{MINE}"
            );
            ExitCode::FAILURE
        }
    }
}

fn run() -> Result<(), Error> {
    let (mut seeds, mut show) = (5_u32, false);
    let mut setup = Setup::read(std::env::args().skip(1), |name, value| {
        match name {
            "seeds" => {
                seeds = value
                    .parse()
                    .map_err(|_| Error::Input(format!("--seeds cannot be {value:?}")))?;
            }
            "show" => show = yes(name, value)?,
            _ => return Ok(false),
        }
        Ok(true)
    })?;
    if setup.files.is_empty() {
        return Err(Error::Input("which walkers?".to_owned()));
    }
    let learns = setup.learn.take().unwrap_or(Rates::REFLEXES);
    let person = setup.person()?;
    let people = setup
        .files
        .iter()
        .map(|file| {
            let numbers = Numbers::read(file)?;
            let name = file.file_stem().unwrap_or_default().display().to_string();
            Ok((name, numbers, setup.fit(&numbers)?))
        })
        .collect::<Result<Vec<_>, Error>>()?;
    let mut tries = Vec::new();
    for person in &people {
        for learn in [None, Some(learns)] {
            for seed in 0..seeds {
                tries.push((person, learn, seed));
            }
        }
    }
    let found: Vec<Result<Outcome, Error>> = all(&tries, |((_, numbers, fit), learn, seed)| {
        let mut setup = setup.clone();
        setup.learn = *learn;
        setup.settings.seed += u64::from(*seed);
        setup.after += 0.23 * f64::from(*seed);
        let (walk, _) = setup.walk(&person, numbers, Some(fit))?;
        Ok(Outcome::of(&walk, &setup))
    });
    println!(
        "| Walker | Learns | Fell | Fell after | Calf | All muscles | Own | Total at first | Total | Longest stride | Factor | wobbles | Strides |"
    );
    println!("|{}", " --- |".repeat(13));
    let mut found = found.into_iter();
    for (name, ..) in &people {
        for learns in ["no", "yes"] {
            let outcomes = found
                .by_ref()
                .take(seeds as usize)
                .collect::<Result<Vec<_>, _>>()?;
            if show {
                for outcome in &outcomes {
                    line(name, learns, std::slice::from_ref(outcome));
                }
            }
            line(name, learns, &outcomes);
        }
    }
    Ok(())
}

fn line(name: &str, learns: &str, outcomes: &[Outcome]) {
    let fell: Vec<f64> = outcomes.iter().filter_map(|one| one.fell).collect();
    let after = if fell.is_empty() {
        String::new()
    } else {
        format!("{:.0} s", average(fell.iter().copied()))
    };
    // A dash if nobody got that far.
    let text = |value: f64, digits: usize| {
        if value.is_finite() {
            format!("{value:.digits$}")
        } else {
            "-".to_owned()
        }
    };
    let of = |what: fn(&End) -> f64, digits: usize| {
        let ends = outcomes.iter().filter_map(|one| one.end.as_ref());
        text(average(ends.map(what)), digits)
    };
    println!(
        "| {name} | {learns} | {} of {} | {after} | {} | {} | {} | {} | {} | {} | {} | {} | {} |",
        fell.len(),
        outcomes.len(),
        of(|end| end.calf, 2),
        of(|end| end.effort, 2),
        of(|end| end.own, 2),
        text(average(outcomes.iter().map(|one| one.at_first)), 2),
        of(|end| end.total, 2),
        of(|end| end.seconds, 2),
        of(|end| end.factor, 2),
        of(|end| end.wobbles, 3),
        of(|end| end.strides, 0),
    );
}

/// What came out of a walk. All but `fell`, the factors and `strides` are shares of what was there before the motors started.
struct Outcome {
    /// After how many s with motors.
    fell: Option<f64>,
    /// The total torque in the first five strides with the whole help.
    at_first: f64,
    /// The end of the help, if there was no fall before.
    end: Option<End>,
}

struct End {
    calf: f64,
    effort: f64,
    own: f64,
    total: f64,
    /// The longest stride.
    seconds: f64,
    /// The factor for the calf.
    factor: f64,
    /// The typical distance of that from its average.
    wobbles: f64,
    /// After so many strides of a leg, the total was within 5 % for the first time, on average over five strides.
    strides: f64,
}

impl Outcome {
    fn of(walk: &Walk, setup: &Setup) -> Self {
        let until = setup.until.min(setup.seconds);
        let of = |from: f64, to: f64| -> Vec<Strode> {
            Side::BOTH
                .iter()
                .flat_map(|side| &walk.strides[*side])
                .filter(|one| (from..to).contains(&one.time))
                .copied()
                .collect()
        };
        let mean = |strides: &[Strode], what: fn(&Strode) -> f64| average(strides.iter().map(what));
        let total = |one: &Strode| one.stride.own.ankle + one.stride.helped.ankle;
        let before = of(SETTLED, setup.after);
        let usual = mean(&before, total);
        let full = setup.after + setup.ramp;
        let last = of(until - END, until);
        let lasted = walk.fell.is_none_or(|time| time > until);
        let end = lasted.then(|| {
            let factor = mean(&last, |one| one.factors.calf);
            let back = Side::BOTH.map(|side| {
                let after: Vec<f64> = walk.strides[side]
                    .iter()
                    .filter(|one| one.time > full)
                    .map(total)
                    .collect();
                after
                    .windows(5)
                    .position(|five| (five.iter().sum::<f64>() / 5.0 / usual - 1.0).abs() < 0.05)
                    .map_or(f64::NAN, |at| at as f64)
            });
            End {
                calf: mean(&last, |one| one.calf) / mean(&before, |one| one.calf),
                effort: mean(&last, |one| one.stride.effort)
                    / mean(&before, |one| one.stride.effort),
                own: mean(&last, |one| one.stride.own.ankle) / usual,
                total: mean(&last, total) / usual,
                seconds: last
                    .iter()
                    .map(|one| one.stride.seconds)
                    .fold(0.0, f64::max)
                    / mean(&before, |one| one.stride.seconds),
                factor,
                wobbles: average(last.iter().map(|one| (one.factors.calf - factor).powi(2))).sqrt(),
                strides: average(back.into_iter()),
            }
        });
        Self {
            fell: walk.fell.map(|time| time - setup.after),
            at_first: mean(&of(full, full + 6.0), total) / usual,
            end,
        }
    }
}

/// The average of all that are numbers.
fn average(all: impl Iterator<Item = f64>) -> f64 {
    let (sum, count) = all
        .filter(|one| one.is_finite())
        .fold((0.0, 0), |(sum, count), one| (sum + one, count + 1));
    sum / f64::from(count)
}

/// Does the same with each one, on as many threads as there are cores, and keeps the order.
fn all<A: Sync, B: Send>(each: &[A], work: impl Fn(&A) -> B + Sync) -> Vec<B> {
    let next = AtomicUsize::new(0);
    let one = || {
        let mut done = Vec::new();
        while let Some(this) = {
            let at = next.fetch_add(1, Ordering::Relaxed);
            each.get(at).map(|this| (at, this))
        } {
            done.push((this.0, work(this.1)));
        }
        done
    };
    let mut done: Vec<(usize, B)> = thread::scope(|scope| {
        let threads: Vec<_> = (0..thread::available_parallelism().map_or(1, NonZeroUsize::get))
            .map(|_| scope.spawn(one))
            .collect();
        threads
            .into_iter()
            .flat_map(|thread| thread.join().expect("a walk panicked"))
            .collect()
    });
    done.sort_by_key(|(at, _)| *at);
    done.into_iter().map(|(_, found)| found).collect()
}
