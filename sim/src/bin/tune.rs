//! Lets a simulated person learn to walk somewhere else, with other tendons, with another device or with help.
//!
//! `cargo run --release --bin tune -- walkers/level.txt walkers/up.txt --ground uphill:2 --grow ground`

use std::collections::HashMap;
use std::process::ExitCode;
use std::sync::{Arc, Mutex, PoisonError};
use std::time::Instant;

use outrigger_sim::exo::Fit;
use outrigger_sim::setup::{Kind, OPTIONS, Setup};
use outrigger_sim::tune::{Way, towards};
use outrigger_sim::walker::{Device, Muscles, Numbers, Person, Walk};
use outrigger_sim::world::Error;

const MINE: &str = "\
  --grow WHAT   what becomes harder step by step: ground, muscles, exo, device or tilt. More than one with commas. The rest is there from
                the start
  --speed V     how fast the person should walk, in m/s. 1.25 at first
  --from-speed  how fast the start walks, if it is not the same
  --rounds N    how long it goes on at the end to get used to it. 10 at first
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
}

impl Goal {
    /// What it looks like at this share of the way.
    fn at(&self, share: f64) -> Setup {
        let mut setup = self.setup.clone();
        for what in &self.grow {
            match what.as_str() {
                "ground" => setup.place = setup.place.scaled(share),
                "muscles" => {
                    if let Muscles::Elastic { achilles } = &mut setup.muscles {
                        *achilles *= share.max(0.01);
                    }
                }
                "exo" => setup.kind = setup.kind.scaled(share),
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

    /// Low for a walk that does not fall, is as fast as it should be, and needs little effort. The same as in `python/bench/tune.py`.
    fn cost(&self, walk: &Walk, share: f64) -> f64 {
        if let Some(time) = walk.fell {
            return 1000.0 - 50.0 * time.min(9.0);
        }
        let level = self.setup.settings.slope == 0.0 && self.setup.place.is_level();
        // People choose another speed on a slope, too.
        let spare = if level { 0.05 } else { 0.25 };
        let off = ((walk.speed - self.speed_at(share)).abs() - spare).max(0.0);
        100.0 * walk.effort / walk.speed.max(0.1) + 200.0 * off
    }
}

fn number(name: &str, value: &str) -> Result<f64, Error> {
    value
        .parse()
        .map_err(|_| Error::Input(format!("--{name} {value:?} is not a number")))
}

fn run() -> Result<(), Error> {
    let (mut grow, mut speed, mut from_speed) = (Vec::new(), 1.25, None);
    let mut way = Way::default();
    let setup = Setup::read(std::env::args().skip(1), |name, value| {
        match name {
            "grow" => grow = value.split(',').map(str::to_owned).collect(),
            "speed" => speed = number(name, value)?,
            "from-speed" => from_speed = Some(number(name, value)?),
            "rounds" => way.used = number(name, value)? as usize,
            "enough" => way.enough = number(name, value)?,
            _ => return Ok(false),
        }
        Ok(true)
    })?;
    if let Some(odd) = grow
        .iter()
        .find(|what| !["ground", "muscles", "exo", "device", "tilt"].contains(&what.as_str()))
    {
        return Err(Error::Input(format!("--grow does not know {odd:?}")));
    }
    let [start, end] = &setup.files.clone()[..] else {
        return Err(Error::Input("it needs two files".to_owned()));
    };
    (way.seed, way.last_rounds) = (setup.settings.seed + 1, 40);
    let start = Numbers::read(start)?;
    let fit = if setup.kind == Kind::Off {
        None
    } else {
        Some(setup.fit(&start)?)
    };
    let goal = Goal {
        from_speed: from_speed.unwrap_or(speed),
        speed,
        grow,
        setup,
    };
    let people = People::default();
    let cost = |numbers: &[f64], share: f64, long: bool| {
        let Ok(numbers) = numbers.try_into().map(Numbers) else {
            return f64::INFINITY;
        };
        let (mut setup, person) = people.at(&goal, share);
        // Long walks have to prove that it was no luck.
        setup.seconds = if long { 30.0 } else { 10.0 };
        walk(&setup, &person, &numbers, fit.as_ref())
            .map_or(f64::INFINITY, |walk| goal.cost(&walk, share))
    };
    let began = Instant::now();
    let say = |text: &str| println!("{:4.0} s, {text}", began.elapsed().as_secs_f64());
    let (numbers, result) = match towards(&start.0, &way, cost, say) {
        Ok(numbers) => (numbers, Ok(())),
        // What it learned until there is worth keeping, but under another name.
        Err(stuck) => (stuck.numbers.clone(), Err(Error::Input(stuck.to_string()))),
    };
    let numbers = numbers
        .try_into()
        .map(Numbers)
        .map_err(|_| Error::Input("a number got lost".to_owned()))?;
    let file = if result.is_ok() {
        end.clone()
    } else {
        end.with_extension("stuck.txt")
    };
    numbers.write(&file)?;
    println!("wrote {}", file.display());
    result
}

fn walk(
    setup: &Setup,
    person: &Person,
    numbers: &Numbers,
    fit: Option<&Fit>,
) -> Result<Walk, Error> {
    Ok(setup.walk(person, numbers, fit)?.0)
}

/// The bodies and grounds that were needed so far. Reading the model takes as long as walking for a second.
#[derive(Default)]
struct People(Mutex<HashMap<u64, (Setup, Arc<Person>)>>);

impl People {
    fn at(&self, goal: &Goal, share: f64) -> (Setup, Arc<Person>) {
        let mut known = self.0.lock().unwrap_or_else(PoisonError::into_inner);
        known
            .entry(share.to_bits())
            .or_insert_with(|| {
                let setup = goal.at(share);
                let person = setup
                    .person()
                    .expect("a goal that was read is one that can be made");
                (setup, Arc::new(person))
            })
            .clone()
    }
}
