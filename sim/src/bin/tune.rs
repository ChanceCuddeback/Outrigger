//! Lets a simulated person learn to walk somewhere else, with other tendons, with another device or with help.
//!
//! `cargo run --release --bin tune -- walkers/level.txt walkers/up.txt --ground uphill:2 --grow ground`
//!
//! To look where to step: `... tune -- walkers/looks.txt higher.txt --ground step:0.07 --look only --run-ups 5 --minutes 9 --spread 0.01`

use std::collections::HashMap;
use std::process::ExitCode;
use std::sync::{Arc, Mutex, PoisonError};
use std::time::Instant;

use outrigger_sim::Side;
use outrigger_sim::look::Look;
use outrigger_sim::setup::{Kind, OPTIONS, Setup};
use outrigger_sim::tune::{Way, towards};
use outrigger_sim::walker::{Device, Muscles, Numbers, Person, Walk, Walker};
use outrigger_sim::world::Error;

const MINE: &str = "Only for tune:
  --grow WHAT   what becomes harder step by step: ground, muscles, exo, device, balance, tilt or gait (from --from-speed and
                --from-pace to --speed and --pace). More than one with commas. The rest is there from
                the start
  --speed V     how fast the person should walk, in m/s. 1.25 at first
  --from-speed  how fast the start walks, if it is not the same
  --pace M      how long a step should be, in m. Without it, that does not matter
  --from-pace M how long the steps of the start are, if it is not the same
  --look HOW    whether it learns to look where to step: no, too (with the reflexes) or only (without them). no at first
  --run-ups N   each try walks N times, with other run-ups, and a proof 2 N times. Without it, there is one walk after 5 m
  --spread S    how widely the search begins. 0.008 at first
  --search N    so many rounds it searches at most for each step. 25 at first, and 40 for the last one
  --tries N     how many tries each round has. 16 at first
  --minutes M   after that, it stops. What came closest to the goal is in <file for the new ones>.closest.txt all the time
  --rounds N    how long it goes on at the end to get used to it. 10 at first
  --proof S     so many s the result has to walk without a fall. 30 at first. A try takes a third of it
  --enough C    a walk that costs less is good enough. 25 at first";

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!(
                "{error}\n\nUsage: tune <numbers to start with> <file for the new ones> [options]\n{OPTIONS}\n{MINE}"
            );
            ExitCode::FAILURE
        }
    }
}

/// What is to be learned.
struct Goal {
    setup: Setup,
    grow: Vec<String>,
    speed: f64,
    from_speed: f64,
    /// How long a step should be at the start and at the end, in m.
    pace: Option<(f64, f64)>,
    /// So many run-ups for each try. 0 is a single walk after the usual one.
    run_ups: usize,
    /// How long a walk has to be that proves something, in s.
    proof: f64,
}

/// How much of a number of [`Look`] one of the search is. Those are for the reflexes, and `Look` needs larger steps.
const LOOK: f64 = 7.5;

/// Which numbers are searched.
#[derive(Clone, Copy, PartialEq)]
enum Learns {
    Reflexes,
    Look,
    Both,
}

impl Learns {
    fn pick(self, numbers: &Numbers) -> Vec<f64> {
        // Those for the grade stay as they are.
        let look = numbers.1.numbers()[..Look::EDGES]
            .iter()
            .map(|number| number / LOOK)
            .collect::<Vec<_>>();
        match self {
            Self::Reflexes => numbers.0.to_vec(),
            Self::Look => look,
            Self::Both => [&numbers.0[..], &look].concat(),
        }
    }

    /// The other way round. What is not searched stays as in `start`.
    fn put(self, found: &[f64], start: &Numbers) -> Numbers {
        let mut numbers = *start;
        let look = match self {
            Self::Reflexes => {
                numbers.0.copy_from_slice(found);
                return numbers;
            }
            Self::Look => found,
            Self::Both => {
                let (reflexes, look) = found.split_at(numbers.0.len());
                numbers.0.copy_from_slice(reflexes);
                look
            }
        };
        let mut all = numbers.1.numbers();
        for (number, found) in all.iter_mut().zip(look) {
            *number = found * LOOK;
        }
        numbers.1 = Look::from_numbers(&all);
        numbers
    }
}

impl Goal {
    /// What it looks like at this share of the way.
    fn at(&self, share: f64) -> Setup {
        let mut setup = self.setup.clone();
        for what in &self.grow {
            match what.as_str() {
                "ground" => setup.place = setup.place.scaled(share),
                "muscles" => {
                    if let Muscles::Elastic { achilles, others } = &mut setup.muscles {
                        *achilles *= share.max(0.01);
                        *others *= share.max(0.01);
                    }
                }
                "exo" => setup.kind = setup.kind.scaled(share),
                // Only the cost knows it.
                "gait" => {}
                "balance" => setup.settings.balance *= share,
                "device" => {
                    setup.settings.device = Device::TUTORIAL.between(&setup.settings.device, share);
                }
                _ => setup.settings.slope *= share,
            }
        }
        setup
    }

    fn speed_at(&self, share: f64) -> f64 {
        self.from_speed + (self.speed - self.from_speed) * share
    }

    /// Each walk that a try has to do.
    fn walks(&self, share: f64, long: bool) -> Vec<Setup> {
        let mut setup = self.at(share);
        if self.run_ups == 0 {
            // Long walks have to prove that it was no luck.
            setup.seconds = if long { self.proof } else { self.proof / 3.0 };
            return vec![setup];
        }
        // Until 3 m behind the last edge, or 8 m for a proof.
        let more = if long { 8.0 } else { 3.0 };
        setup.seconds = (setup.last_edge() + more) / 1.1;
        setup.with_run_ups(if long { 2 * self.run_ups } else { self.run_ups })
    }

    /// The cost of a walk that has to get over something. The further a fall is behind the first edge, the less it costs.
    fn cost_over(&self, setup: &Setup, walk: &Walk, walker: &Walker, share: f64) -> f64 {
        if walk.fell.is_some() {
            let far = walker.senses().pelvis - setup.run_up;
            return 1000.0 - 50.0 * (far + 2.0).clamp(0.0, 14.0);
        }
        // People are slower on stairs, but nobody may just stand there.
        let slow = (self.speed_at(share) - 0.6 - walk.speed).max(0.0);
        100.0 * walk.effort / walk.speed.max(0.1) + 200.0 * slow
    }

    /// Low for a walk that does not fall, is as fast as it should be, and needs little effort. The same as in `python/bench/tune.py`.
    fn cost(&self, walk: &Walk, share: f64) -> f64 {
        if let Some(time) = walk.fell {
            // The 9 of 10 s that a try takes at first.
            return 1000.0 - 50.0 * (time * 30.0 / self.proof).min(9.0);
        }
        let level = self.setup.settings.slope == 0.0 && self.setup.place.is_level();
        // People choose another speed on a slope, too.
        let spare = if level { 0.05 } else { 0.25 };
        let off = ((walk.speed - self.speed_at(share)).abs() - spare).max(0.0);
        let far = self.pace.map_or(0.0, |(from, to)| {
            // Not from `footsteps`, because a heel that bounces counts twice there.
            let times: Vec<f64> = Side::BOTH
                .iter()
                .flat_map(|&side| &walk.strides[side])
                .map(|strode| strode.stride.seconds)
                .collect();
            // Somebody who shuffles has no strides, and that is no way to climb stairs.
            let pace = if times.is_empty() {
                0.0
            } else {
                walk.speed * times.iter().sum::<f64>() / times.len() as f64 / 2.0
            };
            ((pace - (from + (to - from) * share)).abs() - 0.03).max(0.0)
        });
        100.0 * walk.effort / walk.speed.max(0.1) + 200.0 * off + 400.0 * far
    }
}

fn number(name: &str, value: &str) -> Result<f64, Error> {
    value
        .parse()
        .map_err(|_| Error::Input(format!("--{name} {value:?} is not a number")))
}

fn run() -> Result<(), Error> {
    let (mut grow, mut speed, mut from_speed) = (Vec::new(), 1.25, None);
    let (mut pace, mut from_pace) = (None, None);
    let (mut learns, mut run_ups, mut minutes) = (Learns::Reflexes, 0, f64::INFINITY);
    let mut proof = 30.0;
    let mut way = Way {
        last_rounds: 40,
        ..Way::default()
    };
    let setup = Setup::read(std::env::args().skip(1), |name, value| {
        match name {
            "grow" => grow = value.split(',').map(str::to_owned).collect(),
            "speed" => speed = number(name, value)?,
            "from-speed" => from_speed = Some(number(name, value)?),
            "pace" => pace = Some(number(name, value)?),
            "from-pace" => from_pace = Some(number(name, value)?),
            "look" => {
                learns = match value {
                    "no" => Learns::Reflexes,
                    "too" => Learns::Both,
                    "only" => Learns::Look,
                    _ => return Err(Error::Input(format!("--look cannot be {value:?}"))),
                }
            }
            "tries" => way.tries = number(name, value)? as usize,
            "minutes" => minutes = number(name, value)?,
            "run-ups" => run_ups = number(name, value)? as usize,
            "spread" => way.spread = number(name, value)?,
            "search" => {
                way.rounds = number(name, value)? as usize;
                way.last_rounds = way.rounds;
            }
            "rounds" => way.used = number(name, value)? as usize,
            "proof" => proof = number(name, value)?.max(3.0),
            "enough" => way.enough = number(name, value)?,
            _ => return Ok(false),
        }
        Ok(true)
    })?;
    if let Some(odd) = grow.iter().find(|what| {
        ![
            "ground", "muscles", "exo", "device", "balance", "tilt", "gait",
        ]
        .contains(&what.as_str())
    }) {
        return Err(Error::Input(format!("--grow does not know {odd:?}")));
    }
    let [start, end] = &setup.files.clone()[..] else {
        return Err(Error::Input("it needs two files".to_owned()));
    };
    if grow.is_empty() {
        // There is only one step to take, and nothing to go back to.
        (way.step, way.smallest) = (1.0, 1.0);
    }
    way.seed = setup.settings.seed + 1;
    let start = Numbers::read(start)?;
    if end
        .parent()
        .is_some_and(|folder| !folder.as_os_str().is_empty() && !folder.is_dir())
    {
        return Err(Error::Input(format!(
            "there is no folder for {}",
            end.display()
        )));
    }
    let goal = Goal {
        from_speed: from_speed.unwrap_or(speed),
        speed,
        pace: pace.map(|to| (from_pace.unwrap_or(to), to)),
        grow,
        setup,
        run_ups,
        proof,
    };
    // What cannot be made should say so now, and not after a long search.
    Walker::new(&goal.setup.person()?, &start, &goal.setup.settings)?;
    // At first, everything is as the walker knows it.
    let fit = if goal.setup.kind == Kind::Off {
        None
    } else {
        Some(goal.at(0.0).fit(&start)?)
    };
    let people = People::default();
    let began = Instant::now();
    let late = || began.elapsed().as_secs_f64() > 60.0 * minutes;
    let closest = Mutex::new((0.0, f64::INFINITY));
    let file = end.with_extension("closest.txt");
    let cost = |numbers: &[f64], share: f64, long: bool| {
        if late() {
            return f64::INFINITY;
        }
        let numbers = learns.put(numbers, &start);
        let walks = people.at(&goal, share, long);
        let mut sum = 0.0;
        for (setup, person) in walks.iter() {
            let Ok((walk, walker)) = setup.walk(person, &numbers, fit.as_ref()) else {
                return f64::INFINITY;
            };
            sum += if goal.run_ups == 0 {
                goal.cost(&walk, share)
            } else {
                goal.cost_over(setup, &walk, &walker, share)
            };
        }
        let cost = sum / walks.len() as f64;
        if long && goal.run_ups > 0 {
            println!(
                "{:4.0} s, {share:.2} of the way, a proof costs {cost:.0}",
                began.elapsed().as_secs_f64()
            );
            let mut closest = closest.lock().unwrap_or_else(PoisonError::into_inner);
            let further = share > closest.0;
            if further || (share >= closest.0 && cost < closest.1) {
                *closest = (share, cost);
                if let Err(error) = numbers.write(&file) {
                    eprintln!("{}: {error}", file.display());
                }
            }
        }
        cost
    };
    let say = |text: &str| println!("{:4.0} s, {text}", began.elapsed().as_secs_f64());
    let (numbers, result) = match towards(&learns.pick(&start), &way, cost, say) {
        Ok(numbers) => (numbers, Ok(())),
        // What it learned until there is worth keeping, but under another name.
        Err(stuck) => (stuck.numbers.clone(), Err(Error::Input(stuck.to_string()))),
    };
    let numbers = learns.put(&numbers, &start);
    let file = if result.is_ok() {
        end.clone()
    } else {
        end.with_extension("stuck.txt")
    };
    numbers.write(&file)?;
    println!("wrote {}", file.display());
    if let Err(stuck) = result {
        eprintln!("{stuck}");
        std::process::exit(1);
    }
    Ok(())
}

type Walks = Arc<Vec<(Setup, Person)>>;

/// The bodies and grounds that were needed so far. Reading the model takes as long as walking for a second.
#[derive(Default)]
struct People(Mutex<HashMap<(u64, bool), Walks>>);

impl People {
    fn at(&self, goal: &Goal, share: f64, long: bool) -> Walks {
        let mut known = self.0.lock().unwrap_or_else(PoisonError::into_inner);
        known
            .entry((share.to_bits(), long))
            .or_insert_with(|| {
                let made = goal.walks(share, long).into_iter().map(|setup| {
                    let person = setup
                        .person()
                        .expect("a goal that was read is one that can be made");
                    (setup, person)
                });
                Arc::new(made.collect())
            })
            .clone()
    }
}
