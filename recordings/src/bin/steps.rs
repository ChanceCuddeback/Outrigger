//! Says how well steps and the angle of the ankle are found, for every person in a folder.
//!
//! `cargo run --release --bin steps -- data`, with the folder that `tools/prepare.py` made.

use std::{
    collections::BTreeMap,
    error::Error,
    path::{Path, PathBuf},
    process::ExitCode,
};

use recordings::{
    judge::{Row, Speed, judge, learn},
    score::Timing,
    trial::Trial,
};

/// The settings were tuned on these people only, so the others show what they are worth.
const TUNED: std::ops::RangeInclusive<&str> = "AB06"..="AB15";

fn main() -> ExitCode {
    let Some(folder) = std::env::args_os().nth(1) else {
        eprintln!("Usage: steps <folder of tools/prepare.py>");
        return ExitCode::FAILURE;
    };
    match table(folder.as_ref()) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("{error}");
            ExitCode::FAILURE
        }
    }
}

fn table(folder: &Path) -> Result<(), Box<dyn Error>> {
    let (mut tuned, mut others, mut all) = (Row::default(), Row::default(), Row::default());
    println!(
        "| Person | Activity | Strikes | Found | Made up | Error | Bias | Noticed after | Ankle |"
    );
    println!("| --- | --- | --- | --- | --- | --- | --- | --- | --- |");
    for person in inside(folder)? {
        let name = file_name(&person);
        let mut trials = BTreeMap::new();
        for activity in inside(&person)? {
            let files = inside(&activity)?;
            let read: Result<Vec<_>, _> = files.iter().map(|file| Trial::read(file)).collect();
            trials.insert(file_name(&activity), read?);
        }
        // On the treadmill, somebody walks straight ahead for minutes.
        let treadmill = trials.get("treadmill").into_iter().flatten();
        let Some(hinge) = learn(treadmill.chain(trials.values().flatten())) else {
            println!("| {name} | nobody walks here | | | | | | | |");
            continue;
        };
        for (activity, trials) in &trials {
            let mut row = Row::default();
            for trial in trials {
                row.add(&judge(trial, hinge));
            }
            print(&name, activity, &row.strikes(None), row.ankle_error());
            // Ramps and stairs come later. The goals are for walking on a treadmill.
            if activity == "treadmill" {
                all.add(&row);
                if TUNED.contains(&name.as_str()) {
                    &mut tuned
                } else {
                    &mut others
                }
                .add(&row);
            }
        }
    }
    if all.strikes(None).lab == 0 {
        return Err(format!("{} has no steps on a treadmill", folder.display()).into());
    }
    for (name, row) in [
        ("AB06 to AB15", &tuned),
        ("The others", &others),
        ("All", &all),
    ] {
        print(name, "treadmill", &row.strikes(None), row.ankle_error());
    }
    for (speed, name) in
        Speed::ALL
            .into_iter()
            .zip(["below 0.8 m/s", "0.8 to 1.3 m/s", "above 1.3 m/s"])
    {
        print("All", name, &all.strikes(Some(speed)), f64::NAN);
    }
    Ok(())
}

fn print(person: &str, activity: &str, timing: &Timing, ankle: f64) {
    let ms = |seconds: f64| {
        if timing.found == 0 {
            "–".to_owned()
        } else {
            format!("{:.0} ms", seconds * 1e3)
        }
    };
    let found = match timing.lab {
        0 => "–".to_owned(),
        lab => format!("{:.1} %", 100.0 * timing.found as f64 / lab as f64),
    };
    let ankle = if ankle.is_finite() {
        format!("{:.1}°", ankle.to_degrees())
    } else {
        "–".to_owned()
    };
    println!(
        "| {person} | {activity} | {} | {found} | {} | {} | {} | {} | {ankle} |",
        timing.lab,
        timing.made_up,
        ms(timing.mean_error),
        ms(timing.bias),
        ms(timing.late),
    );
}

/// What is in a folder, in order. Without hidden files.
fn inside(folder: &Path) -> Result<Vec<PathBuf>, Box<dyn Error>> {
    let entries =
        std::fs::read_dir(folder).map_err(|error| format!("{}: {error}", folder.display()))?;
    let mut paths = entries
        .map(|entry| entry.map(|entry| entry.path()))
        .collect::<Result<Vec<_>, _>>()?;
    paths.retain(|path| !file_name(path).starts_with('.'));
    paths.sort();
    Ok(paths)
}

fn file_name(path: &Path) -> String {
    path.file_name()
        .unwrap_or_default()
        .to_string_lossy()
        .into_owned()
}
