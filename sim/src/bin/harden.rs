//! Makes a walker sturdier: it searches with new trials in each round, which get harder as the walker gets better.
//!
//! `cargo run --release --bin harden -- walkers/level.txt sturdy.txt --minutes 10`
//!
//! `tune` always searches with the same walk, and finds numbers that are good at that one walk (overfitting). Here nobody sees the same trial twice
//! (domain randomization). Judge the result with `sturdy`, whose trials are never used here.

use std::process::ExitCode;
use std::time::Instant;

use outrigger_sim::setup::{OPTIONS, Setup};
use outrigger_sim::trial::{Kind, MODELS, Trial, exam_of, lesson, shaken};
use outrigger_sim::tune::{Search, in_parallel};
use outrigger_sim::walker::{Numbers, Person};
use outrigger_sim::world::Error;

const MINE: &str = "Only for harden:
  --minutes M   how long it searches. 10 at first. Where it is right now is in <file for the new ones>.last.txt
  --trials N    walks for each try. 8 at first
  --tries N     tries in each round. 16 at first
  --spread S    how widely it begins. 0.02 at first
  --wide W      numbers that may change more, counted from 1, such as 4,5:8 for eight times as much. More with ;
                82-100 are for edges, 101-151 for the grade uphill and 152-202 for downhill
  --on K        what the trials are: sturdy, ground, both, up or down, or some of push, slope, bumps, long,
                step-up, step-down, stairs-up, stairs-down, ramp-up and ramp-down with commas in between. sturdy at first
  --only W      searches only these numbers, counted from 1, with commas in between. The others stay
  --hard H      how hard the first trials are, from 0 to 1. 0.2 at first
  --speed V     how fast the person should walk, in m/s. 1.3 at first
  --shake S     changes all numbers by chance in each walk, by up to this share, so that the result does not depend on their last digits
  --models M    muscles in turn, such as stiff or 0.08,0.10,0.12. Without it, those of --muscles";

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!(
                "{error}\n\nUsage: harden <numbers to start with> <file for the new ones> [options]\n{OPTIONS}\n{MINE}"
            );
            ExitCode::FAILURE
        }
    }
}

/// From about 5 for a good walk to 100 for somebody who falls at once.
fn cost(
    trial: &Trial,
    setup: &Setup,
    numbers: &Numbers,
    person: &Person,
    speed: f64,
) -> (f64, bool) {
    let Ok(went) = trial.outcome(setup, numbers, person) else {
        return (100.0, false);
    };
    if !went.passed {
        return (100.0 - 60.0 * went.share, false);
    }
    // Another speed is fine on a slope or after a push, but nobody may just stand there. People are slower on stairs.
    let spare = if trial.kind.is_way() { 0.4 } else { 0.15 };
    let off = ((went.walk.speed - speed).abs() - spare).max(0.0);
    (
        100.0 * went.walk.effort / went.walk.speed.max(0.3) + 40.0 * off,
        true,
    )
}

/// `7` or `82-100`, counted from 1, as places from 0.
fn places(text: &str) -> Option<Vec<usize>> {
    let (from, to) = text.split_once('-').unwrap_or((text, text));
    let (from, to): (usize, usize) = (from.parse().ok()?, to.parse().ok()?);
    (1 <= from && from <= to && to <= Numbers::COUNT).then(|| (from - 1..to).collect())
}

fn run() -> Result<(), Error> {
    let (mut minutes, mut trials, mut tries, mut spread, mut hard, mut speed) =
        (10.0, 8, 16, 0.02, 0.2, 1.3);
    let mut shake = 0.0;
    let mut kinds = Kind::ALL.to_vec();
    let (mut wide, mut models, mut only) = (String::new(), String::new(), Vec::new());
    let setup = Setup::read(std::env::args().skip(1), |name, value| {
        let number = || match value.parse::<f64>() {
            Ok(number) if number.is_finite() && number > 0.0 => Ok(number),
            _ => Err(Error::Input(format!("--{name} cannot be {value:?}"))),
        };
        match name {
            "minutes" => minutes = number()?,
            "trials" => trials = number()? as usize,
            "tries" => tries = number()? as usize,
            "spread" => spread = number()?,
            "hard" => hard = number()?.min(1.0),
            "speed" => speed = number()?,
            "only" => {
                only = value
                    .split(',')
                    .map(places)
                    .collect::<Option<Vec<_>>>()
                    .ok_or_else(|| Error::Input(format!("--only does not know {value:?}")))?
                    .concat();
            }
            "on" => {
                kinds = match value {
                    "sturdy" => Kind::ALL.to_vec(),
                    "ground" => Kind::GROUND.to_vec(),
                    "up" => Kind::UP.to_vec(),
                    "down" => Kind::DOWN.to_vec(),
                    "both" => [&Kind::GROUND[..], &[Kind::Push, Kind::Slope, Kind::Long]].concat(),
                    names => names
                        .split(',')
                        .map(|name| {
                            let all = Kind::ALL.into_iter().chain(Kind::GROUND);
                            all.into_iter()
                                .find(|kind| kind.name().replace(' ', "-") == name)
                        })
                        .collect::<Option<_>>()
                        .ok_or_else(|| Error::Input(format!("--on does not know {value:?}")))?,
                }
            }
            "wide" => value.clone_into(&mut wide),
            "shake" => shake = number()?,
            "models" => value.clone_into(&mut models),
            _ => return Ok(false),
        }
        Ok(true)
    })?;
    let [start, end] = &setup.files[..] else {
        return Err(Error::Input("it needs two files".to_owned()));
    };
    let start = Numbers::read(start)?;
    let begin = start.all();
    let mut scale = [1.0; Numbers::COUNT];
    for part in wide.split(';').filter(|part| !part.is_empty()) {
        let wrong = || Error::Input(format!("--wide does not know {part:?}"));
        let (which, times) = part.split_once(':').ok_or_else(wrong)?;
        let times: f64 = times.parse().map_err(|_| wrong())?;
        for one in which.split(',') {
            for at in places(one).ok_or_else(wrong)? {
                scale[at] = times;
            }
        }
    }
    let bodies: Vec<(Setup, Person)> = if models.is_empty() {
        vec![(setup.clone(), setup.person()?)]
    } else {
        MODELS
            .iter()
            .filter(|(name, _)| models.split(',').any(|one| name.ends_with(one)))
            .map(|(_, muscles)| {
                let setup = Setup {
                    muscles: muscles.with(setup.traits),
                    ..setup.clone()
                };
                let person = setup.person()?;
                Ok((setup, person))
            })
            .collect::<Result<_, Error>>()?
    };
    if bodies.is_empty() {
        return Err(Error::Input(format!("--models does not know {models:?}")));
    }
    if only.is_empty() {
        // Those of the look only count for somebody who looks.
        only = (0..if start.1.is_blind() {
            81
        } else {
            Numbers::COUNT
        })
            .collect();
    }
    let make = |found: &[f64]| {
        let mut all = begin;
        for (&at, found) in only.iter().zip(found) {
            all[at] = found * scale[at];
        }
        Numbers::from_all(&all)
    };
    let first: Vec<f64> = only.iter().map(|&at| begin[at] / scale[at]).collect();
    // Bodies on the ground of each trial, one for each kind of muscles, or none for level ground.
    let on_ground = |trials: &[Trial]| -> Result<Vec<Vec<Option<Person>>>, Error> {
        trials
            .iter()
            .map(|trial| {
                bodies
                    .iter()
                    .map(|(setup, _)| trial.person(setup))
                    .collect()
            })
            .collect()
    };
    // Not those of `sturdy`. With fewer than 40, luck would choose.
    let check = exam_of(&kinds, 999, 8_usize.div_ceil(kinds.len()));
    let check_on = on_ground(&check)?;
    let judge = |found: &[f64]| {
        let which: Vec<Vec<f64>> = (0..check.len() * bodies.len())
            .map(|i| vec![i as f64])
            .collect();
        let numbers = make(found);
        let passed = in_parallel(&which, |i| {
            let (trial, body) = (i[0] as usize / bodies.len(), i[0] as usize % bodies.len());
            let (setup, level) = &bodies[body];
            let person = check_on[trial][body].as_ref().unwrap_or(level);
            let numbers = shaken(&numbers, shake, i[0] as u64 + 1);
            f64::from(u8::from(
                cost(&check[trial], setup, &numbers, person, speed).1,
            ))
        });
        passed.iter().sum::<f64>() / passed.len() as f64
    };
    let mut hard: Vec<(Kind, f64)> = kinds.iter().map(|&kind| (kind, hard)).collect();
    let began = Instant::now();
    let mut search = Search::new(&first, spread, setup.settings.seed + 1).with_tries(tries);
    let mut best = judge(&first);
    println!("   0 s, passes {:.0} % of the check", 100.0 * best);
    start.write(end)?;
    let mut round = 0;
    while began.elapsed().as_secs_f64() < 60.0 * minutes {
        let seed = setup.settings.seed * 1_000_000 + round;
        let lesson = lesson(&kinds, seed, trials, |kind| {
            hard.iter()
                .find(|(one, _)| *one == kind)
                .map_or(0.0, |(_, hard)| *hard)
        });
        let grounds = on_ground(&lesson)?;
        let asked = search.ask();
        // Each walk is a job of its own, so that no core waits for the last try.
        let jobs: Vec<Vec<f64>> = (0..asked.len() * trials).map(|i| vec![i as f64]).collect();
        let made: Vec<Numbers> = asked.iter().map(|found| make(found)).collect();
        let costs = in_parallel(&jobs, |i| {
            let (try_, which) = (i[0] as usize / trials, i[0] as usize % trials);
            // The muscles do not go in step with the kinds of trials.
            let body = (which + which / kinds.len() + round as usize) % bodies.len();
            let (setup, level) = &bodies[body];
            let (cost, passed) = cost(
                &lesson[which],
                setup,
                &shaken(&made[try_], shake, round * 1000 + which as u64 + 1),
                grounds[which][body].as_ref().unwrap_or(level),
                speed,
            );
            // Which one passed is hidden in the sign.
            if passed { -cost } else { cost }
        });
        let all: Vec<f64> = costs
            .chunks(trials)
            .map(|mine| mine.iter().map(|cost| cost.abs()).sum::<f64>() / trials as f64)
            .collect();
        search.tell(&all);
        let passed = costs.iter().filter(|cost| **cost < 0.0).count() as f64 / costs.len() as f64;
        // About half of them should pass: then a round says most.
        for (kind, hard) in &mut hard {
            let mine: Vec<bool> = (0..costs.len())
                .filter(|i| lesson[i % trials].kind == *kind)
                .map(|i| costs[i] < 0.0)
                .collect();
            if !mine.is_empty() {
                let passed =
                    mine.iter().filter(|passed| **passed).count() as f64 / mine.len() as f64;
                *hard = (*hard * f64::exp(0.2 * (passed - 0.5))).clamp(0.05, 1.0);
            }
        }
        round += 1;
        // On a busy computer, there may be less than 10 rounds.
        if round % 10 == 0 || began.elapsed().as_secs_f64() >= 60.0 * minutes {
            let now = judge(search.middle());
            println!(
                "{:4.0} s, round {round}: {:.0} % passed, as hard as {}, spread {:.4}, passes {:.0} % of the check",
                began.elapsed().as_secs_f64(),
                100.0 * passed,
                hard.iter()
                    .map(|(kind, hard)| format!("{} {hard:.2}", kind.name()))
                    .collect::<Vec<_>>()
                    .join(", "),
                search.spread(),
                100.0 * now
            );
            make(search.middle()).write(end.with_extension("last.txt"))?;
            if now >= best {
                best = now;
                make(search.middle()).write(end)?;
            }
        }
    }
    if !round.is_multiple_of(10) {
        // The rounds since the last check count as well.
        let now = judge(search.middle());
        println!("round {round}: passes {:.0} % of the check", 100.0 * now);
        if now >= best {
            best = now;
            make(search.middle()).write(end)?;
        }
    }
    println!(
        "wrote {}, which passes {:.0} % of the check",
        end.display(),
        100.0 * best
    );
    Ok(())
}
