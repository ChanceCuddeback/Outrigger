//! Lets a simulated person walk, and says how it went. `cargo run --release --bin walk -- walkers/level.txt --ground uphill:3`

use std::process::ExitCode;

use outrigger_sim::setup::{OPTIONS, Setup};
use outrigger_sim::walker::{Numbers, Row, STEP, Strode};
use outrigger_sim::world::Error;
use outrigger_sim::{PerSide, Side};

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!(
                "{error}\n\nUsage: walk <numbers of a walker>... [options]\n{OPTIONS}\n  --rows FILE   writes each step of the physics\n  --strides F   writes each stride of each leg\n  --run-ups N   only says how many of N run-ups between 4.5 and 5.5 m it manages"
            );
            ExitCode::FAILURE
        }
    }
}

fn run() -> Result<(), Error> {
    let (mut rows, mut strides, mut run_ups) = (None, None, None);
    let setup = Setup::read(std::env::args().skip(1), |name, value| {
        match name {
            "rows" => rows = Some(value.to_owned()),
            "strides" => strides = Some(value.to_owned()),
            "run-ups" => {
                let count = value.parse::<usize>();
                run_ups =
                    Some(count.map_err(|_| Error::Input("--run-ups needs a number".to_owned()))?);
            }
            _ => return Ok(false),
        }
        Ok(true)
    })?;
    if setup.files.is_empty() {
        return Err(Error::Input("which walker?".to_owned()));
    }
    if setup.files.len() > 1 && (rows.is_some() || strides.is_some()) {
        return Err(Error::Input(
            "--rows and --strides are for one walker".to_owned(),
        ));
    }
    if let Some(count) = run_ups {
        return prove(&setup, count);
    }
    let person = setup.person()?;
    println!(
        "| Walker | Walked | Far | Speed | All muscles | Calf | Calf's peak | Motor (RMS) | Reflexes of the calf |"
    );
    println!("| --- | --- | --- | --- | --- | --- | --- | --- | --- |");
    for file in &setup.files {
        let (walk, walker) = setup.walk(&person, &Numbers::read(file)?, None)?;
        let factors = walker.learned();
        let far = walker.senses().pelvis;
        println!(
            "| {} | {} | {far:.1} m | {:.2} m/s | {:.4} | {:.4} | {:.2} N·m/kg | {:.1} N·m | {:.2}, {:.2} |",
            file.file_stem().unwrap_or_default().display(),
            walk.fell.map_or_else(
                || format!("{:.0} s", walk.rows.len() as f64 / 10.0 * STEP),
                |time| format!("fell after {time:.1} s")
            ),
            walk.speed,
            walk.effort,
            walk.calf,
            peak(&walk.rows) / walker.weight(),
            motor(&walk.rows, setup.after),
            factors.right.calf,
            factors.left.calf,
        );
        if let Some(path) = &rows {
            write(path, &walk.rows)?;
        }
        if let Some(path) = &strides {
            write_strides(path, &walk.strides)?;
        }
    }
    Ok(())
}

/// Says how many of these run-ups each walker manages, and how far behind the first edge it fell in the others.
fn prove(setup: &Setup, count: usize) -> Result<(), Error> {
    println!("| Walker | Manages | Falls after |\n| --- | --- | --- |");
    for file in &setup.files {
        let numbers = Numbers::read(file)?;
        let (mut managed, mut falls) = (0, Vec::new());
        for setup in setup.with_run_ups(count) {
            let (walk, walker) = setup.walk(&setup.person()?, &numbers, None)?;
            if setup.manages(&walk, &walker) {
                managed += 1;
            } else {
                falls.push(format!("{:.1}", walker.senses().pelvis - setup.run_up));
            }
        }
        let name = file.file_stem().unwrap_or_default().display();
        let falls = if falls.is_empty() {
            "-".to_owned()
        } else {
            falls.join(" ") + " m"
        };
        println!("| {name} | {managed} of {count} | {falls} |");
    }
    Ok(())
}

/// The highest torque of the calf in each 1.2 s, on average over both legs, in N·m.
fn peak(rows: &[Row]) -> f64 {
    let highest = |rows: &[Row]| {
        let of = |side: Side| {
            rows.iter()
                .map(|row| row.legs[side].own)
                .fold(0.0, f64::max)
        };
        f64::midpoint(of(Side::Right), of(Side::Left))
    };
    let parts: Vec<f64> = rows
        .as_chunks::<600>()
        .0
        .iter()
        .skip(2)
        .map(|rows| highest(rows))
        .collect();
    parts.iter().sum::<f64>() / parts.len().max(1) as f64
}

/// The root of the average of the squares of both motors' torque since they started, in N·m.
fn motor(rows: &[Row], after: f64) -> f64 {
    let squares: Vec<f64> = rows
        .iter()
        .filter(|row| row.time >= after)
        .map(|row| f64::midpoint(row.legs.right.torque.powi(2), row.legs.left.torque.powi(2)))
        .collect();
    (squares.iter().sum::<f64>() / squares.len().max(1) as f64).sqrt()
}

fn write(path: &str, rows: &[Row]) -> Result<(), Error> {
    use std::fmt::Write;
    let mut text = "time,speed".to_owned();
    for side in Side::BOTH {
        let side = side.letter();
        write!(
            text,
            ",{side}_ankle,{side}_ankle_rate,{side}_load,{side}_torque,{side}_helped,{side}_own"
        )
        .expect("a text takes everything");
    }
    for row in rows {
        write!(text, "\n{:.3},{:.4}", row.time, row.speed).expect("a text takes everything");
        let PerSide { right, left } = row.legs;
        for leg in [right, left] {
            write!(
                text,
                ",{:.4},{:.4},{:.1},{:.3},{:.3},{:.3}",
                leg.ankle, leg.ankle_rate, leg.load, leg.torque, leg.helped, leg.own
            )
            .expect("a text takes everything");
        }
    }
    text.push('\n');
    Ok(std::fs::write(path, text)?)
}

fn write_strides(path: &str, strides: &PerSide<Vec<Strode>>) -> Result<(), Error> {
    use std::fmt::Write;
    let mut text = "side,time,seconds,load,own,helped,effort,calf,factor\n".to_owned();
    for side in Side::BOTH {
        for one in &strides[side] {
            let stride = &one.stride;
            writeln!(
                text,
                "{},{:.2},{:.3},{:.4},{:.3},{:.3},{:.5},{:.5},{:.4}",
                side.letter(),
                one.time,
                stride.seconds,
                stride.load,
                stride.own.ankle,
                stride.helped.ankle,
                stride.effort,
                one.calf,
                one.factors.calf
            )
            .expect("a text takes everything");
        }
    }
    Ok(std::fs::write(path, text)?)
}
