//! How well the sensor between actuator and bar and the IMU on the cuff measure what the device does to the leg.
//!
//! `cargo run --release --bin measure -- walkers/sturdy.txt --like sturdy --strap snug --exo lidar:0.26 --after 5 --ramp 5 --seconds 40`
//!
//! It takes the options of `walk`, and `--walks N` for how many walks with other errors. Height and friction are those of all walks together, where the errors
//! of the sensors cancel out. With `--walks 1`, they are those of one device. The first 12 s are not graded: that walk shows how the cuff sits.

use outrigger::{
    ankle::FindHinge,
    bar::{Bar, Give},
};
use outrigger_ankle::{CUFF, MOTOR, RANGES, Side as Leg, hinge, shown, upright};
use outrigger_sim::{
    PerSide, Side,
    exo::{Exo, Readings, Seeing, Wearer},
    sensors::{Lidar, OnBar, Strains},
    setup::{Kind, OPTIONS, Setup},
    trial::shaken,
    walker::{Numbers, TURN, Walker},
    world::Error,
};
use trimline::{
    imu::Imu,
    nalgebra::{Matrix3, Vector3},
};

/// It begins to grade then, in s.
const KNOWS: f64 = 12.0;
/// The missing torque gets smoothed over this time before the motor makes up for it, in s.
const QUICK: f64 = 0.005;
/// The encoder shows how fast the motor turns within this time, in s.
const SLOW: f64 = 0.004;
/// Below this rate, in rad/s, friction only counts in part.
const STICKS: f64 = 0.05;
/// Friction and rotor get worked out while the rate grows by less than this, in rad/s².
const CALM: f64 = 100.0;
/// What is faster than this gets smoothed, in s, for the second number of each error.
const SMOOTH: f64 = 0.01;

/// What gets noted of the right leg in each step: the readings, those on the bar, and what the controller wanted to reach the leg, in N·m.
type Note = (Readings, OnBar, f64);

/// The controller, whose motors start late. The sensor can correct what the motors do.
struct Notes<'a> {
    device: &'a mut Option<Seeing>,
    share: f64,
    /// By how many N·m the motor makes up for each N·m that is missing at the sensor.
    feeds: f64,
    /// The friction that the motor makes up for, in N·m.
    friction: f64,
    rates: &'a mut PerSide<(Option<f64>, Slow)>,
    bars: &'a mut PerSide<(Bar, Slow)>,
    now: PerSide<OnBar>,
    all: &'a mut Vec<Note>,
}

impl Exo for Notes<'_> {
    fn torque(&mut self, side: Side, readings: &Readings) -> f64 {
        let device = self.device.as_mut();
        let wanted = self.share * device.map_or(0.0, |device| device.torque(side, readings));
        if side == Side::Right {
            self.all.push((*readings, self.now[side], wanted));
        }
        // Toes that go up turn the motor against its friction, which then pushes them down on top of what it makes.
        let (last, rate) = &mut self.rates[side];
        let before = last.replace(readings.encoder).unwrap_or(readings.encoder);
        let rate = rate.step((readings.encoder - before) / TURN, SLOW);
        let wanted_now = wanted - self.friction * (rate / STICKS).tanh();
        let (bar, missing) = &mut self.bars[side];
        let Some(held) = feel(bar, readings, &self.now[side]) else {
            return wanted_now;
        };
        wanted_now + self.feeds * missing.step(wanted - held, QUICK)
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

    fn press(&mut self, side: Side, cells: &[f64; outrigger_ankle::CELLS]) {
        if let Some(device) = self.device.as_mut() {
            device.press(side, cells);
        }
    }

    fn touch(&mut self, side: Side, on_bar: &OnBar) {
        self.now[side] = *on_bar;
    }
}

/// The torque at the ankle, as the board works it out, in N·m.
fn feel(bar: &mut Bar, readings: &Readings, on_bar: &OnBar) -> Option<f64> {
    let [_, turns, _, push, ..] = readings.shank.map(|part| part as f32);
    let shown = shown(&on_bar.wrench.map(|part| part as f32));
    bar.step(shown, push, turns, TURN as f32)
        .map(|held| f64::from(held.torque))
}

fn imu(read: [f64; 6]) -> Imu<f32> {
    let [a, b, c, x, y, z] = read.map(|part| part as f32);
    Imu {
        gyro: Vector3::new(a, b, c),
        accel: Vector3::new(x, y, z),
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
    sensor: Errors,
    lean: Errors,
    /// What the leg gets, compared with what the controller wanted.
    gets: Errors,
    heights: Vec<f64>,
    /// Which share of its range each axis of the sensor uses.
    loads: [Vec<f64>; 6],
    /// Sums to find friction and rotor from the sensor by least squares: of which way it turns, that times the torque, and how fast the rate grows, with each other
    /// and with what the sensor shows on top of the motor.
    sums: (Matrix3<f64>, Vector3<f64>),
    /// How far the leg moves in the cuff in each second, in °: in truth, and by the IMUs.
    moves: Vec<[f64; 2]>,
}

fn walk(
    setup: &Setup,
    numbers: &Numbers,
    strains: Option<Strains>,
    [feeds, friction]: [f64; 2],
    found: &mut Found,
) -> Result<(), Error> {
    let person = setup.person()?;
    let mut walker = Walker::new(&person, numbers, &setup.settings)?;
    walker.sit_on_device(Lidar::default());
    if let Some(strains) = strains {
        walker.sensors_mut().strain(strains);
    }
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
    // It does not know where the cuff is.
    let bar = Bar::new(upright(CUFF));
    let mut rates = PerSide::default();
    let mut bars = PerSide::new(|_| (bar, Slow::default()));
    let (mut notes, mut rows) = (vec![], vec![]);
    while walker.world().time() < setup.seconds {
        let share = ((walker.world().time() - setup.after) / setup.ramp.max(1e-9)).clamp(0.0, 1.0);
        let moment = walker.step(&mut Notes {
            device: &mut device,
            share,
            feeds,
            friction,
            rates: &mut rates,
            bars: &mut bars,
            now: PerSide::default(),
            all: &mut notes,
        })?;
        if moment.fell {
            found.fell += 1;
            return Ok(());
        }
        rows.extend(moment.rows.iter().map(|row| row.legs.right));
    }

    // How the IMU sits on the fabric, from the first walk.
    let begins = (KNOWS / TURN) as usize;
    let mut find = FindHinge::new();
    for (readings, on_bar, _) in &notes[begins / 4..begins] {
        find.add(&[imu(readings.foot), imu(on_bar.shin)]);
    }
    let (Some(shin), drawn) = (find.hinge(), hinge(Leg::Right)) else {
        return Err(Error::Input(
            "the IMU on the cuff did not feel a walk".into(),
        ));
    };
    let (mut bar, mut give) = (bar, Give::default());
    let (mut last, mut rate, mut faster) = (None, Slow::default(), Slow::default());
    // The middle of the lean is not known, so the truth forgets its own as well.
    let (mut middle, mut calm) = (Slow::default(), Slow::default());
    let mut second = [f64::INFINITY, f64::NEG_INFINITY];
    for (i, (readings, on_bar, _)) in notes.iter().enumerate().skip(1) {
        let (row, counts) = (&rows[i - 1], i > begins);
        let truth = row.helped;
        let [_, turns, _, push, ..] = readings.shank.map(|part| part as f32);
        let shown = shown(&on_bar.wrench.map(|part| part as f32));
        let held = bar.step(shown, push, turns, TURN as f32);
        if let Some(held) = held {
            found.sensor.add(f64::from(held.torque), truth, counts);
            found
                .heights
                .extend(held.height().filter(|_| counts).map(f64::from));
        }
        let held = held.map(|held| f64::from(held.torque));
        // Not around a jolt, where the sensor are off.
        let quiet = counts && faster.0.abs() < CALM;
        if let Some(more) = held.filter(|_| quiet).map(|held| held - row.torque) {
            let way = (rate.0 / STICKS).tanh();
            let parts = Vector3::new(way, way * row.torque.abs(), faster.0);
            found.sums.0 += parts * parts.transpose();
            found.sums.1 += parts * more;
        }
        for (load, (part, range)) in found.loads.iter_mut().zip(on_bar.wrench.iter().zip(RANGES)) {
            load.push(part.abs() / f64::from(range));
        }
        found.gets.add(truth, notes[i - 1].2, counts);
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

        // Both axes point to where the toes go up, so these lean backward.
        let back = drawn.on_shank.dot(&imu(readings.shank).gyro);
        let shin = shin.on_shank.dot(&imu(on_bar.shin).gyro);
        let Some(seen) = give.step(-back, -shin, TURN as f32) else {
            continue;
        };
        let lean = (rows[i].ankle - rows[i].encoder).to_degrees();
        let truth = lean - middle.step(lean, 2.0);
        found.lean.add(f64::from(seen).to_degrees(), truth, counts);
        let calm = calm.step(lean, SMOOTH);
        second = [second[0].min(calm), second[1].max(calm)];
        if i % 500 == 0 {
            let [least, most] = std::mem::replace(&mut second, [f64::INFINITY, f64::NEG_INFINITY]);
            if i > begins + 500 {
                let seen = f64::from(give.moves()).to_degrees();
                found.moves.push([most - least, seen]);
            }
        }
    }
    Ok(())
}

fn main() -> Result<(), Error> {
    let (mut walks, mut perfect, mut raw, mut follows, mut feeds, mut friction) =
        (6, false, false, None, 0.0, 0.0);
    let setup = Setup::read(std::env::args().skip(1), |name, value| {
        let wrong = || Error::Input(format!("--{name} cannot be {value:?}"));
        match name {
            "walks" => walks = value.parse().map_err(|_| wrong())?,
            "friction" => friction = value.parse().map_err(|_| wrong())?,
            "feeds" => feeds = value.parse().map_err(|_| wrong())?,
            "perfect" => perfect = value == "yes",
            "raw" => raw = value == "yes",
            "follows" => follows = Some(value.parse().map_err(|_| wrong())?),
            _ => return Ok(false),
        }
        Ok(true)
    })
    .inspect_err(|_| {
        eprintln!("{OPTIONS}\n  --walks N     so many walks, each with other errors. 6 at first\n  --perfect yes sensor and an IMU on the cuff without errors\n  --raw yes     the sensor is not calibrated on the device\n  --follows S   the fabric turns with the bar by this share. 0.2 at first\n  --feeds K     the motor makes up for what is missing at the sensor, K times. 0 at first\n  --friction F  the motor makes up for so many N·m of friction. 0 at first");
    })?;
    println!("All errors: the middle one, 95 of 100 below / the same after smoothing over 10 ms");
    println!(
        "| Walker | Fell | Torque by the motor's current, N·m | With friction and rotor | The same, friction a third too low | By the sensor | Height of the cuff, cm | Lean in the cuff, ° | Moves each second, °: truth, seen | The leg gets what it should | Friction and rotor by the sensor |"
    );
    println!("|{}", " --- |".repeat(11));
    let strains = match (perfect, follows) {
        (true, _) => Some(Strains::PERFECT),
        (false, None) if raw => Some(Strains::RAW),
        (false, Some(follows)) => Some(Strains {
            follows,
            ..Strains::default()
        }),
        _ => None,
    };
    for file in &setup.files {
        let (numbers, mut found) = (Numbers::read(file)?, Found::default());
        for seed in 0..walks {
            let mut setup = setup.clone();
            setup.settings.seed += seed;
            walk(
                &setup,
                &shaken(&numbers, 0.01, seed + 1),
                strains,
                [feeds, friction],
                &mut found,
            )?;
        }
        if found.sensor.all.is_empty() {
            println!("nobody stayed up");
            continue;
        }
        found.heights.sort_by(f64::total_cmp);
        let height = found.heights.get(found.heights.len() / 2);
        let count = found.moves.len() as f64;
        let [truth, seen] =
            [0, 1].map(|k| found.moves.iter().map(|one| one[k]).sum::<f64>() / count);
        let parts = found.sums.0.try_inverse().unwrap_or_default() * found.sums.1;
        let [drag, rubs, rotor] = [parts.x, 100.0 * parts.y, parts.z];
        let [often, seldom] = [0.99, 0.999].map(|share| {
            found.loads.each_mut().map(|load| {
                load.sort_by(f64::total_cmp);
                load[(share * (load.len() - 1) as f64) as usize]
            })
        });
        println!(
            "Forces and torques along and around x, y and z, as a share of the range of the sensor. 99 % of the time below {often:.2?}, and 99.9 % below {seldom:.2?}"
        );
        println!(
            "| {} | {} of {walks} | {} | {} | {} | {} | {:.1} | {} | {truth:.1}, {seen:.1} | {} | {drag:.2} N·m + {rubs:.1} %, {rotor:.4} kg·m² |",
            file.display(),
            found.fell,
            found.motor.show(),
            found.model.show(),
            found.worse.show(),
            found.sensor.show(),
            height.map_or(f64::NAN, |height| 100.0 * height),
            found.lean.show(),
            found.gets.show(),
        );
    }
    Ok(())
}
