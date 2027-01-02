//! How well the current of the motor says what the device does to the leg. The device has no sensor that measures it.
//!
//! `cargo run --release --bin measure -- walkers/sturdy.txt --like sturdy --strap snug --exo lidar:0.26 --after 5 --ramp 5 --seconds 40`
//!
//! It takes the options of `walk`, and `--walks N` for how many walks, each with other errors of the sensors. The first 12 s are not graded.

use outrigger_ankle::MOTOR;
use outrigger_sim::{
    PerSide, Side,
    exo::{Exo, Readings, Seeing, Wearer},
    sensors::Lidar,
    setup::{Kind, OPTIONS, Setup},
    trial::shaken,
    walker::{Numbers, TURN, Walker},
    world::Error,
};

/// It begins to grade then, in s.
const KNOWS: f64 = 12.0;
/// The encoder shows how fast the motor turns within this time, in s.
const SLOW: f64 = 0.004;
/// Below this rate, in rad/s, friction only counts in part.
const STICKS: f64 = 0.05;
/// What is faster than this gets smoothed, in s, for the second number of each error.
const SMOOTH: f64 = 0.01;

/// What gets noted of the right leg in each step: the readings, and what the controller wanted to reach the leg, in N·m.
type Note = (Readings, f64);

/// The controller, whose motors start late.
struct Notes<'a> {
    device: &'a mut Option<Seeing>,
    share: f64,
    /// The friction that the motor makes up for, in N·m.
    friction: f64,
    rates: &'a mut PerSide<(Option<f64>, Slow)>,
    all: &'a mut Vec<Note>,
}

impl Exo for Notes<'_> {
    fn torque(&mut self, side: Side, readings: &Readings) -> f64 {
        let device = self.device.as_mut();
        let wanted = self.share * device.map_or(0.0, |device| device.torque(side, readings));
        if side == Side::Right {
            self.all.push((*readings, wanted));
        }
        // Toes that go up turn the motor against its friction, which then pushes them down on top of what it makes.
        let (last, rate) = &mut self.rates[side];
        let before = last.replace(readings.encoder).unwrap_or(readings.encoder);
        let rate = rate.step((readings.encoder - before) / TURN, SLOW);
        wanted - self.friction * (rate / STICKS).tanh()
    }

    fn see(&mut self, side: Side, points: &[[f32; 2]], old: usize) {
        if let Some(device) = self.device.as_mut() {
            device.see(side, points, old);
        }
    }

    fn warm(&mut self, side: Side, celsius: f64) {
        if let Some(device) = self.device.as_mut() {
            device.warm(side, celsius);
        }
    }
}

/// Follows a signal within some s.
#[derive(Clone, Copy, Default)]
struct Slow(f64);

impl Slow {
    fn step(&mut self, new: f64, seconds: f64) -> f64 {
        self.0 += (new - self.0) * TURN / (TURN + seconds);
        self.0
    }
}

/// Errors of one way to measure something: all of them, and the same with both sides smoothed.
#[derive(Clone, Default)]
struct Errors {
    all: Vec<f64>,
    smooth: Vec<f64>,
    slow: [Slow; 2],
}

impl Errors {
    fn add(&mut self, guess: f64, truth: f64, counts: bool) {
        let [one, other] = &mut self.slow;
        let smooth = one.step(guess, SMOOTH) - other.step(truth, SMOOTH);
        if counts {
            self.all.push((guess - truth).abs());
            self.smooth.push(smooth.abs());
        }
    }

    /// The middle one, and what 95 of 100 are below, of all and of the smoothed ones.
    fn show(&mut self) -> String {
        let mut parts = vec![];
        for errors in [&mut self.all, &mut self.smooth] {
            errors.sort_by(f64::total_cmp);
            let at = |share: f64| errors[(share * (errors.len() - 1) as f64) as usize];
            parts.push(format!("{:.2}, {:.2}", at(0.5), at(0.95)));
        }
        parts.join(" / ")
    }
}

#[derive(Default)]
struct Found {
    fell: usize,
    motor: Errors,
    model: Errors,
    /// The same, but it takes the friction for a third less than it is.
    worse: Errors,
    /// What the leg gets, compared with what the controller wanted.
    gets: Errors,
}

fn walk(setup: &Setup, numbers: &Numbers, friction: f64, found: &mut Found) -> Result<(), Error> {
    let person = setup.person()?;
    let mut walker = Walker::new(&person, numbers, &setup.settings)?;
    walker.sit_on_device(Lidar::default());
    let mut device = match setup.kind {
        Kind::Off => None,
        Kind::Lidar(share) => {
            let wearer = Wearer::new(&walker.world().blueprint(), walker.sensors())?;
            Some(Seeing::new(&wearer, share, PerSide::default())?)
        }
        _ => return Err(Error::Input("this needs --exo lidar:SHARE or off".into())),
    };
    let Some(cuff) = setup.settings.cuff else {
        return Err(Error::Input("this needs --strap".into()));
    };
    let mut rates = PerSide::default();
    let (mut notes, mut rows) = (vec![], vec![]);
    while walker.world().time() < setup.seconds {
        let share = ((walker.world().time() - setup.after) / setup.ramp.max(1e-9)).clamp(0.0, 1.0);
        let moment = walker.step(&mut Notes {
            device: &mut device,
            share,
            friction,
            rates: &mut rates,
            all: &mut notes,
        })?;
        if moment.fell {
            found.fell += 1;
            return Ok(());
        }
        rows.extend(moment.rows.iter().map(|row| row.legs.right));
    }

    let begins = (KNOWS / TURN) as usize;
    let (mut last, mut rate, mut faster) = (None, Slow::default(), Slow::default());
    for (i, (readings, _)) in notes.iter().enumerate().skip(1) {
        let (row, counts) = (&rows[i - 1], i > begins);
        let truth = row.helped;
        found.gets.add(truth, notes[i - 1].1, counts);
        found.motor.add(row.torque, truth, counts);
        // What the motor makes, with the friction and the inertia of the rotor from the encoder. It knows both exactly here.
        let before = last.replace(readings.encoder).unwrap_or(readings.encoder);
        let old = rate.0;
        let new = rate.step((readings.encoder - before) / TURN, 0.004);
        let quick = faster.step((new - old) / TURN, 0.004);
        let friction = (cuff.drag + MOTOR.rubs * row.torque.abs()) * (new / 0.05).tanh();
        let turns = row.torque + cuff.rotor * quick;
        found.model.add(turns + friction, truth, counts);
        found.worse.add(turns + friction / 1.5, truth, counts);
    }
    Ok(())
}

fn main() -> Result<(), Error> {
    let (mut walks, mut friction) = (6, 0.0);
    let setup = Setup::read(std::env::args().skip(1), |name, value| {
        let wrong = || Error::Input(format!("--{name} cannot be {value:?}"));
        match name {
            "walks" => walks = value.parse().map_err(|_| wrong())?,
            "friction" => friction = value.parse().map_err(|_| wrong())?,
            _ => return Ok(false),
        }
        Ok(true)
    })
    .inspect_err(|_| {
        eprintln!("{OPTIONS}\n  --walks N     so many walks, each with other errors. 6 at first\n  --friction F  the motor makes up for so many N·m of friction. 0 at first");
    })?;
    println!("All errors: the middle one, 95 of 100 below / the same after smoothing over 10 ms");
    println!(
        "| Walker | Fell | Torque by the motor's current, N·m | With friction and rotor | The same, friction a third too low | The leg gets what it should |"
    );
    println!("|{}", " --- |".repeat(6));
    for file in &setup.files {
        let (numbers, mut found) = (Numbers::read(file)?, Found::default());
        for seed in 0..walks {
            let mut setup = setup.clone();
            setup.settings.seed += seed;
            walk(
                &setup,
                &shaken(&numbers, 0.01, seed + 1),
                friction,
                &mut found,
            )?;
        }
        if found.motor.all.is_empty() {
            println!("nobody stayed up");
            continue;
        }
        println!(
            "| {} | {} of {walks} | {} | {} | {} | {} |",
            file.display(),
            found.fell,
            found.motor.show(),
            found.model.show(),
            found.worse.show(),
            found.gets.show(),
        );
    }
    Ok(())
}
