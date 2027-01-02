//! Says for everything that a person does how well steps are found, and whether healthy people get a lift that they do not need.
//!
//! `cargo run --release --bin doing -- data/AB06`, with a person from the folder that `tools/prepare.py` made.

use std::{collections::BTreeMap, error::Error, path::Path};

use outrigger_ankle::NEED;
use recordings::{
    doing::{Outcome, by_doing},
    judge::learn,
    trial::Trial,
};

fn main() -> Result<(), Box<dyn Error>> {
    let person = std::env::args_os()
        .nth(1)
        .ok_or("usage: doing <folder of one person>")?;
    let mut trials = BTreeMap::new();
    for activity in Path::new(&person).read_dir()? {
        let activity = activity?;
        let mut files = activity
            .path()
            .read_dir()?
            .map(|file| file.map(|file| file.path()))
            .collect::<Result<Vec<_>, _>>()?;
        files.sort();
        let read: Result<Vec<_>, _> = files.iter().map(|file| Trial::read(file)).collect();
        trials.insert(activity.file_name().to_string_lossy().into_owned(), read?);
    }
    let treadmill = trials.get("treadmill").into_iter().flatten();
    let hinge = learn(treadmill.chain(trials.values().flatten())).ok_or("nobody walks here")?;

    println!(
        "| Activity | Doing | Time | Strikes | Found | Made up | Ankle in the swing | Largest lift |"
    );
    println!("| --- | --- | --- | --- | --- | --- | --- | --- |");
    for (activity, trials) in &trials {
        let mut all: BTreeMap<String, Outcome> = BTreeMap::new();
        for trial in trials {
            for (doing, outcome) in by_doing(trial, hinge, &NEED) {
                all.entry(doing).or_default().add(&outcome);
            }
        }
        for (doing, outcome) in &all {
            println!(
                "| {activity} | {doing} | {:.0} s | {} | {} | {} | {:.1}° | {:.0} % |",
                outcome.seconds,
                outcome.lab,
                outcome.found,
                outcome.made_up,
                outcome.swing_angle().to_degrees(),
                100.0 * outcome.lift,
            );
        }
    }
    Ok(())
}
