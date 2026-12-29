//! Finds the numbers of the energy shaping, and says how well they fit.
//!
//! `cargo run --release --bin shape -- <folder> <file for the numbers> [price of leaks]`, with a folder as for `steps`.
//!
//! Each activity of the folder is a task, and `treadmill` is the one that shows how the IMUs sit.

use std::{
    collections::BTreeMap,
    error::Error,
    path::{Path, PathBuf},
    process::ExitCode,
};

use recordings::{
    judge::learn,
    shape::{Settings, Task, average, fit},
    trial::Trial,
};

fn main() -> ExitCode {
    let args: Vec<_> = std::env::args().collect();
    let (Some(folder), Some(file)) = (args.get(1), args.get(2)) else {
        eprintln!("Usage: shape <folder> <file for the numbers> [price of leaks]");
        return ExitCode::FAILURE;
    };
    match run(folder.as_ref(), file.as_ref(), args.get(3)) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("{error}");
            ExitCode::FAILURE
        }
    }
}

fn run(folder: &Path, file: &Path, leak: Option<&String>) -> Result<(), Box<dyn Error>> {
    let mut settings = Settings::default();
    if let Some(leak) = leak {
        settings.leak = leak.parse()?;
    }
    let tasks = tasks(folder)?;
    let found = fit(&tasks, &settings).ok_or("nothing to learn from")?;

    println!("| Task | Error | Fit (R²) | Error if it was left out | Fit (R²) | Leak |");
    println!("| --- | --- | --- | --- | --- | --- |");
    let mut kinds: BTreeMap<&str, Vec<&Task>> = BTreeMap::new();
    for task in &tasks {
        kinds.entry(&task.name).or_default().push(task);
    }
    for (name, of_kind) in &kinds {
        let rest: Vec<_> = tasks
            .iter()
            .filter(|task| task.name != *name)
            .cloned()
            .collect();
        let without = fit(&rest, &settings);
        let mean = |f: &dyn Fn(&Task) -> f64| {
            of_kind.iter().map(|task| f(task)).sum::<f64>() / of_kind.len() as f64
        };
        let (error, fits) = (
            mean(&|task| found.score(task).error),
            mean(&|task| found.score(task).r2),
        );
        let new = without.map_or_else(
            || "– | –".to_owned(),
            |without| {
                format!(
                    "{:.2} N·m/kg | {:.2}",
                    mean(&|t| without.score(t).error),
                    mean(&|t| without.score(t).r2)
                )
            },
        );
        println!(
            "| {name} | {error:.2} N·m/kg | {fits:.2} | {new} | {:.2} J/kg/rad |",
            mean(&|task| found.leak(task))
        );
    }
    let used = found
        .stance
        .iter()
        .chain(&found.swing)
        .filter(|number| number.abs() > 1e-3)
        .count();
    println!("\n{used} of 38 numbers are not 0.");

    let line = |numbers: &[f32]| {
        numbers
            .iter()
            .map(|number| format!("{number:.6}"))
            .collect::<Vec<_>>()
            .join(" ")
    };
    std::fs::write(
        file,
        format!("{}\n{}\n", line(&found.stance), line(&found.swing)),
    )?;
    Ok(())
}

/// The average step of each person in each activity.
fn tasks(folder: &Path) -> Result<Vec<Task>, Box<dyn Error>> {
    let mut tasks = Vec::new();
    for person in inside(folder)? {
        let mut trials = BTreeMap::new();
        for activity in inside(&person)? {
            let read: Result<Vec<_>, _> = inside(&activity)?
                .iter()
                .map(|file| Trial::read(file))
                .collect();
            trials.insert(file_name(&activity), read?);
        }
        let treadmill = trials.get("treadmill").into_iter().flatten();
        let hinge = learn(treadmill)
            .ok_or_else(|| format!("{} does not walk on a treadmill", person.display()))?;
        for (activity, trials) in &trials {
            tasks.extend(
                trials
                    .iter()
                    .filter_map(|trial| average(activity, trial, hinge)),
            );
        }
    }
    Ok(tasks)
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
