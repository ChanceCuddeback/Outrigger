//! What the flesh under the cuff does to the help. `cargo run --release --bin flesh -- walkers/sturdy.txt --like sturdy --strap snug --exo pjmc:0.26`

use std::process::ExitCode;

use outrigger_sim::cuff::Strap;
use outrigger_sim::setup::{Kind, OPTIONS, Setup};
use outrigger_sim::trial::shaken;
use outrigger_sim::tune::in_parallel;
use outrigger_sim::walker::{Leg, Numbers, Row, TURN, Walker};
use outrigger_sim::world::Error;

const MINE: &str = "Only for flesh:
  --walks N     so many walks, each with a walker whose numbers are changed by up to 1 %. 6 at first
  --from S      it measures from so many s on. 30 at first";

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("{error}\n\nUsage: flesh <numbers of a walker> [options]\n{OPTIONS}\n{MINE}");
            ExitCode::FAILURE
        }
    }
}

/// What came out of one walk, of the right leg.
#[derive(Clone, Copy, Default)]
struct Found {
    /// The highest torque of the motor in each second, on average, and how much of it reached the ankle, in N·m.
    motor: f64,
    ankle: f64,
    /// How far the encoder was from the ankle at most, in each second, in °.
    off: f64,
    /// What went into the cuff while the torque of the motor grew, in J for each stride.
    absorbed: f64,
    /// What the motor gave while the toes went down, and how much of it reached the ankle, in J for each stride.
    gave: f64,
    arrived: f64,
    /// The highest pressure on shin and calf in each second, in mmHg.
    shin: f64,
    calf: f64,
    /// The effort of the calf, as in [`Strode::calf`](outrigger_sim::walker::Strode::calf).
    effort: f64,
}

impl Found {
    const COUNT: usize = 9;

    const fn all(&self) -> [f64; Self::COUNT] {
        [
            self.motor,
            self.ankle,
            self.off,
            self.absorbed,
            self.gave,
            self.arrived,
            self.shin,
            self.calf,
            self.effort,
        ]
    }
}

/// The highest value in each second, on average.
fn highest(rows: &[Row], of: impl Fn(&Leg) -> f64) -> f64 {
    let second = (1.0 / TURN).round() as usize;
    let parts = rows.chunks_exact(second);
    let count = parts.len().max(1) as f64;
    parts
        .map(|part| {
            part.iter()
                .map(|row| of(&row.legs.right))
                .fold(f64::NEG_INFINITY, f64::max)
        })
        .sum::<f64>()
        / count
}

fn measure(rows: &[Row], strides: f64, effort: f64) -> Found {
    let strap = Strap::default();
    let (mut absorbed, mut push) = (0.0, [0.0; 2]);
    for pair in rows.windows(2) {
        let (now, next) = (&pair[0].legs.right, &pair[1].legs.right);
        // Toes up is positive for angles, and toes down for torques.
        let motor = -now.torque * (next.encoder - now.encoder);
        let ankle = -now.helped * (next.ankle - now.ankle);
        if now.torque > 1.0 && next.ankle < now.ankle {
            push = [push[0] + motor, push[1] + ankle];
        }
        if next.torque > now.torque && now.torque > 1.0 {
            absorbed += motor - ankle;
        }
    }
    Found {
        motor: highest(rows, |leg| leg.torque),
        ankle: highest(rows, |leg| leg.helped),
        off: highest(rows, |leg| (leg.ankle - leg.encoder).abs()).to_degrees(),
        absorbed: absorbed / strides,
        gave: push[0] / strides,
        arrived: push[1] / strides,
        shin: strap.pressure_at(highest(rows, |leg| leg.presses[0])),
        calf: strap.pressure_at(highest(rows, |leg| leg.presses[1])),
        effort,
    }
}

fn run() -> Result<(), Error> {
    let (mut walks, mut from) = (6_u32, 30.0);
    let setup = Setup::read(std::env::args().skip(1), |name, value| {
        let number = || {
            value
                .parse::<f64>()
                .ok()
                .filter(|x| x.is_finite() && *x >= 0.0)
                .ok_or_else(|| Error::Input(format!("--{name} cannot be {value:?}")))
        };
        match name {
            "walks" => walks = number()? as u32,
            "from" => from = number()?,
            _ => return Ok(false),
        }
        Ok(true)
    })?;
    let [file] = &setup.files[..] else {
        return Err(Error::Input("it needs one walker".to_owned()));
    };
    let numbers = Numbers::read(file)?;
    let person = setup.person()?;
    // What cannot be made is an error, and not a fall.
    Walker::new(&person, &numbers, &setup.settings)?;
    if setup.kind != Kind::Off {
        setup.fit(&numbers)?;
    }
    let tries: Vec<Vec<f64>> = (0..walks).map(|i| vec![f64::from(i)]).collect();
    let found = std::sync::Mutex::new(Vec::new());
    let falls: f64 = in_parallel(&tries, |i| {
        let setup = Setup {
            settings: {
                let mut settings = setup.settings;
                settings.seed += i[0] as u64;
                settings
            },
            ..setup.clone()
        };
        let went = setup.walk(&person, &shaken(&numbers, 0.01, i[0] as u64 + 1), None);
        let Ok((walk, _)) = went else { return 1.0 };
        let rows: Vec<Row> = walk
            .rows
            .into_iter()
            .filter(|row| row.time >= from)
            .collect();
        if walk.fell.is_none() && rows.len() > 1000 {
            found
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner)
                .push({
                    let strides: Vec<f64> = walk
                        .strides
                        .right
                        .iter()
                        .filter(|one| one.time >= from)
                        .map(|one| one.calf)
                        .collect();
                    let count = strides.len().max(1) as f64;
                    measure(&rows, count, strides.iter().sum::<f64>() / count).all()
                });
        }
        f64::from(u8::from(walk.fell.is_some()))
    })
    .iter()
    .sum();
    let found = found
        .into_inner()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    if found.is_empty() {
        println!("nobody stayed up in {walks} walks");
        return Ok(());
    }
    let count = found.len() as f64;
    let mean: [f64; Found::COUNT] =
        std::array::from_fn(|i| found.iter().map(|one| one[i]).sum::<f64>() / count);
    let [
        motor,
        ankle,
        off,
        absorbed,
        gave,
        arrived,
        shin,
        calf,
        effort,
    ] = mean;
    println!(
        "| Fell | Motor's peak | At the ankle | Encoder off by | Shank moves in the cuff | Into the cuff while the motor pushes harder | Motor gives in push-off | Ankle gets | Shin | Calf | Effort of the calf |"
    );
    println!("|{}", " --- |".repeat(11));
    println!(
        "| {falls:.0} of {walks} | {motor:.1} N·m | {ankle:.1} N·m | {off:.1}° | {:.0} mm | {absorbed:.2} J | {gave:.2} J | {arrived:.2} J | {shin:.0} mmHg | {calf:.0} mmHg | {effort:.4} |",
        1000.0 * off.to_radians() * Strap::default().height,
    );
    Ok(())
}
