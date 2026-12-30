//! Says how sturdy walkers are, with each kind of muscles. `cargo run --release --bin sturdy -- walkers/level.txt walkers/elastic.txt`
//!
//! A walker file is judged with all muscles. It was only tuned with one of them, so the others say how much it depends on them.

use std::process::ExitCode;

use outrigger_sim::setup::{OPTIONS, Setup};
use outrigger_sim::trial::{Kind, MODELS, exam, shaken};
use outrigger_sim::tune::in_parallel;
use outrigger_sim::walker::Numbers;
use outrigger_sim::world::Error;

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!(
                "{error}\n\nUsage: sturdy <numbers of a walker>... [options]\n{OPTIONS}\nOnly for sturdy:\n  --each N      so many trials for each kind and grade. 4 at first, which makes 80 trials\n  --models M    all, or those of tune with commas in between: stiff, 0.08, 0.10, 0.12. all at first\n  --shake S     each trial gets another walker, whose numbers are all changed by chance, by up to this share, such as 0.01. 0 at first\n  --exam N      which trials. 1000 at first. Searches use those below 1000"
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
            "models" => value.clone_into(&mut which),
            _ => return Ok(false),
        }
        Ok(true)
    })?;
    let trials = exam(seed, each);
    println!("| Walker | Muscles | Passed | Push | Slope | Bumps | Long |");
    println!("| --- | --- | --- | --- | --- | --- | --- |");
    for file in &setup.files {
        let numbers = Numbers::read(file)?;
        for (name, muscles) in MODELS {
            if which != "all" && !which.split(',').any(|one| name.ends_with(one)) {
                continue;
            }
            let setup = Setup {
                muscles: muscles.with(setup.traits),
                ..setup.clone()
            };
            let level = setup.person()?;
            let tries: Vec<Vec<f64>> = (0..trials.len()).map(|i| vec![i as f64]).collect();
            let fell = in_parallel(&tries, |i| {
                let walk = trials[i[0] as usize].walk(
                    &setup,
                    &shaken(&numbers, shake, i[0] as u64 + 1),
                    &level,
                );
                f64::from(u8::from(walk.map_or(true, |walk| walk.fell.is_some())))
            });
            let of = |kind: Kind| {
                let mine = trials
                    .iter()
                    .zip(&fell)
                    .filter(|(trial, _)| trial.kind == kind);
                format!(
                    "{}/{}",
                    mine.clone().filter(|(_, fell)| **fell == 0.0).count(),
                    mine.count()
                )
            };
            let passed = fell.iter().filter(|fell| **fell == 0.0).count();
            println!(
                "| {} | {name} | **{:.0} %** | {} | {} | {} | {} |",
                file.file_stem().unwrap_or_default().display(),
                100.0 * passed as f64 / trials.len().max(1) as f64,
                of(Kind::Push),
                of(Kind::Slope),
                of(Kind::Bumps),
                of(Kind::Long),
            );
        }
    }
    Ok(())
}
