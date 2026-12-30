//! Says how sturdy walkers are, with each kind of muscles. `cargo run --release --bin sturdy -- walkers/level.txt walkers/elastic.txt`
//!
//! A walker file is judged with all muscles. It was only tuned with one of them, so the others say how much it depends on them.

use std::process::ExitCode;

use outrigger_sim::setup::{OPTIONS, Setup};
use outrigger_sim::trial::{Kind, MODELS, exam_of, shaken};
use outrigger_sim::tune::in_parallel;
use outrigger_sim::walker::Numbers;
use outrigger_sim::world::Error;

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!(
                "{error}\n\nUsage: sturdy <numbers of a walker>... [options]\n{OPTIONS}\nOnly for sturdy:\n  --each N      so many trials for each kind and grade. 4 at first, which makes 80 trials\n  --models M    all, or those of tune with commas in between: stiff, 0.08, 0.10, 0.12. all at first\n  --on K        what the trials are: sturdy, or ground for steps, stairs, ramps and bumps. sturdy at first\n  --shake S     each trial gets another walker, whose numbers are all changed by chance, by up to this share, such as 0.01. 0 at first\n  --before M    so many m of level ground come before the ground of --on ground, to get used to a motor. 0 at first\n  --exam N      which trials. 1000 at first. Searches use those below 1000"
            );
            ExitCode::FAILURE
        }
    }
}

fn number_of(name: &str, value: &str) -> Result<f64, Error> {
    match value.parse::<f64>() {
        Ok(number) if (0.0..1.0).contains(&number) => Ok(number),
        _ => Err(Error::Input(format!("--{name} cannot be {value:?}"))),
    }
}

fn run() -> Result<(), Error> {
    let (mut each, mut which, mut seed) = (4, "all".to_owned(), 1000);
    let mut shake: f64 = 0.0;
    let mut before: f64 = 0.0;
    let mut kinds = Kind::ALL.to_vec();
    let setup = Setup::read(std::env::args().skip(1), |name, value| {
        let number = || {
            value
                .parse::<u64>()
                .map_err(|_| Error::Input(format!("--{name} {value:?} is not a number")))
        };
        match name {
            "each" => each = number()? as usize,
            "exam" => seed = number()?,
            "shake" => {
                shake = number_of(name, value)?;
            }
            "before" => {
                before = value
                    .parse()
                    .ok()
                    .filter(|m: &f64| (0.0..=1000.0).contains(m))
                    .ok_or_else(|| Error::Input(format!("--before cannot be {value:?}")))?;
            }
            "on" => {
                kinds = match value {
                    "sturdy" => Kind::ALL.to_vec(),
                    "ground" => Kind::GROUND.to_vec(),
                    _ => return Err(Error::Input(format!("--on does not know {value:?}"))),
                }
            }
            "models" => value.clone_into(&mut which),
            _ => return Ok(false),
        }
        Ok(true)
    })?;
    let mut trials = exam_of(&kinds, seed, each);
    for trial in &mut trials {
        if trial.kind.is_way() {
            trial.time += before;
        }
        // At a slow walk.
        trial.seconds += before / 1.1;
    }
    let names: Vec<_> = kinds.iter().map(|kind| kind.name()).collect();
    println!("| Walker | Muscles | Passed | {} |", names.join(" | "));
    println!("| --- | --- | --- |{}", " --- |".repeat(kinds.len()));
    for file in &setup.files {
        let numbers = Numbers::read(file)?;
        for (name, muscles) in MODELS {
            if which != "all" && !which.split(',').any(|one| name.ends_with(one)) {
                continue;
            }
            let setup = Setup {
                muscles: muscles.with(setup.traits),
                run_up: setup.run_up + before,
                ..setup.clone()
            };
            let level = setup.person()?;
            let tries: Vec<Vec<f64>> = (0..trials.len()).map(|i| vec![i as f64]).collect();
            let results = in_parallel(&tries, |i| {
                let (trial, numbers) = (
                    &trials[i[0] as usize],
                    shaken(&numbers, shake, i[0] as u64 + 1),
                );
                let went = trial.person(&setup).and_then(|person| {
                    trial.outcome(&setup, &numbers, person.as_ref().unwrap_or(&level))
                });
                f64::from(u8::from(went.is_ok_and(|went| went.passed)))
            });
            let of = |kind: Kind| {
                let mine: Vec<f64> = trials
                    .iter()
                    .zip(&results)
                    .filter(|(trial, _)| trial.kind == kind)
                    .map(|(_, passed)| *passed)
                    .collect();
                // Grade by grade, because the hardest ones are far harder than the easiest.
                let grades: Vec<_> = mine
                    .chunks(each.max(1))
                    .map(|grade| format!("{:.0}", grade.iter().sum::<f64>()))
                    .collect();
                format!(
                    "{:.0}/{} ({})",
                    mine.iter().sum::<f64>(),
                    mine.len(),
                    grades.join(" ")
                )
            };
            let columns: Vec<_> = kinds.iter().map(|kind| of(*kind)).collect();
            println!(
                "| {} | {name} | **{:.0} %** | {} |",
                file.file_stem().unwrap_or_default().display(),
                100.0 * results.iter().sum::<f64>() / trials.len().max(1) as f64,
                columns.join(" | "),
            );
        }
    }
    Ok(())
}
