//! The sensor between actuator and bar and the IMU on the fabric of the cuff, against what the simulation knows.

use outrigger::{
    ankle::FindHinge,
    bar::{Bar, Give},
};
use outrigger_ankle::{Side as Leg, hinge, shown, upright};
use outrigger_sim::{
    PerSide, Side,
    cuff::{Cuff, Strap},
    exo::{Exo, Readings},
    ground::Ground,
    nerves::Nerves,
    sensors::{Lidar, OnBar, Strains},
    walker::{Muscles, Numbers, Person, Settings, Walker},
};
use trimline::{imu::Imu, nalgebra::Vector3};

fn walker(strap: Strap, strains: Strains) -> Walker {
    let settings = Settings {
        nerves: Nerves::STURDY,
        plumb: true,
        cuff: Some(Cuff::strapped(strap)),
        ..Settings::default()
    };
    let person = Person::new(Ground::level(), Muscles::ELASTIC).unwrap();
    let numbers = Numbers::read("walkers/sturdy.txt").unwrap();
    let mut walker = Walker::new(&person, &numbers, &settings).unwrap();
    walker.sit_on_device(Lidar::default());
    walker.sensors_mut().strain(strains);
    walker
}

/// A motor that swells from 0 to 12 N·m and back twice a second, whatever the leg does, and notes what the right leg reads.
#[derive(Default)]
struct Swells(Vec<(Readings, OnBar)>, Option<OnBar>, f64);

impl Exo for Swells {
    fn torque(&mut self, side: Side, readings: &Readings) -> f64 {
        if side == Side::Right {
            self.2 += readings.seconds;
            self.0.push((*readings, self.1.unwrap()));
        }
        6.0 - 6.0 * (4.0 * std::f64::consts::PI * self.2).cos()
    }

    fn touch(&mut self, side: Side, on_bar: &OnBar) {
        if side == Side::Right {
            self.1 = Some(*on_bar);
        }
    }
}

fn imu(read: [f64; 6]) -> Imu<f32> {
    let [a, b, c, x, y, z] = read.map(|part| part as f32);
    Imu {
        gyro: Vector3::new(a, b, c),
        accel: Vector3::new(x, y, z),
    }
}

fn walk(strap: Strap, strains: Strains, seconds: f64) -> (Swells, Vec<outrigger_sim::walker::Leg>) {
    let (mut exo, mut rows) = (Swells::default(), vec![]);
    let mut walker = walker(strap, strains);
    while walker.world().time() < seconds {
        let moment = walker.step(&mut exo).unwrap();
        rows.extend(moment.rows.iter().map(|row| row.legs.right));
    }
    (exo, rows)
}

/// What so many of 100 are below.
fn at(mut errors: Vec<f64>, share: usize) -> f64 {
    errors.sort_by(f64::total_cmp);
    errors[share * errors.len() / 100]
}

/// How far off the board is from what reached the ankle, in N·m: the middle error, and what 80 of 100 are below. The rest is around jolts. Then the same if the
/// board takes the current of the motor for it.
fn torque_errors(strap: Strap, strains: Strains) -> [f64; 4] {
    let (exo, rows) = walk(strap, strains, 8.0);
    let mut bar = Bar::new(upright(strap.height as f32));
    let (mut sensor, mut motor, mut heights) = (vec![], vec![], vec![]);
    for (i, (readings, on_bar)) in exo.0.iter().enumerate().skip(1) {
        // The sensor shows the last step.
        let row = &rows[i - 1];
        let [_, turns, _, push, ..] = readings.shank;
        let shown = shown(&on_bar.wrench.map(|part| part as f32));
        let held = bar.step(shown, push as f32, turns as f32, 0.002).unwrap();
        if i > 1000 {
            heights.extend(held.height().map(f64::from));
            sensor.push((f64::from(held.torque) - row.helped).abs());
            motor.push((row.torque - row.helped).abs());
        }
    }
    // It also knows where the cuff is, to 2 cm.
    let height = at(heights, 50);
    assert!((height - strap.height).abs() < 0.02, "{height}");
    [
        at(sensor.clone(), 50),
        at(sensor, 80),
        at(motor.clone(), 50),
        at(motor, 80),
    ]
}

#[test]
fn the_sensor_knows_what_reached_the_ankle_wherever_the_cuff_is() {
    for height in [0.27, 0.36] {
        let strap = Strap {
            height,
            ..Strap::default()
        };
        let [middle, most, ..] = torque_errors(strap, Strains::PERFECT);
        assert!(middle < 0.1 && most < 0.5, "{middle} {most}");
        let [middle, most, motor, motor_most] = torque_errors(strap, Strains::default());
        assert!(middle < 0.35 && most < 0.8, "{middle} {most}");
        assert!(
            middle < 0.6 * motor && most < motor_most,
            "{motor} {motor_most}"
        );
    }
}

#[test]
fn the_imu_on_the_fabric_knows_how_far_the_leg_moves_in_the_cuff() {
    let (exo, rows) = walk(Strap::default(), Strains::PERFECT, 20.0);
    // How the IMU sits on the fabric, from a walk of 10 s. The one on the plate is known from the drawing.
    let mut find = FindHinge::new();
    for (readings, on_bar) in &exo.0[1000..6000] {
        find.add(&[imu(readings.foot), imu(on_bar.shin)]);
    }
    let shin = find.hinge().unwrap().on_shank;
    let bar = hinge(Leg::Right).on_shank;
    let mut give = Give::default();
    let mut pairs = vec![];
    for ((readings, on_bar), row) in exo.0.iter().zip(&rows) {
        let bar = -bar.dot(&imu(readings.shank).gyro);
        let shin = -shin.dot(&imu(on_bar.shin).gyro);
        let seen = give.step(bar, shin, 0.002).unwrap();
        pairs.push([f64::from(seen), row.ankle - row.encoder]);
    }
    // Second by second, because it does not know what stays the same.
    let (mut off, mut all) = (vec![], vec![]);
    for second in pairs[6000..].as_chunks::<500>().0 {
        let mean = |k: usize| second.iter().map(|pair| pair[k]).sum::<f64>() / 500.0;
        let (seen, truth) = (mean(0), mean(1));
        for pair in second {
            off.push((pair[0] - seen - pair[1] + truth).abs().to_degrees());
            all.push((pair[1] - truth).abs().to_degrees());
        }
    }
    let (off, all) = (at(off, 80), at(all, 80));
    assert!(all > 0.4 && off < 0.35 * all, "{off}° of {all}°");
}

#[test]
fn a_loose_cuff_moves_more() {
    let moves = |pressure| {
        let strap = Strap {
            pressure,
            ..Strap::default()
        };
        let (exo, _) = walk(strap, Strains::default(), 10.0);
        let mut find = FindHinge::new();
        for (readings, on_bar) in &exo.0[1000..] {
            find.add(&[imu(readings.foot), imu(on_bar.shin)]);
        }
        let (shin, bar) = (find.hinge().unwrap().on_shank, hinge(Leg::Right).on_shank);
        let mut give = Give::default();
        for (readings, on_bar) in &exo.0 {
            let [bar, shin] = [(bar, readings.shank), (shin, on_bar.shin)]
                .map(|(axis, read)| -axis.dot(&imu(read).gyro));
            give.step(bar, shin, 0.002);
        }
        give.moves()
    };
    let (loose, snug) = (moves(0.0), moves(30.0));
    assert!(loose > 1.5 * snug, "{loose} {snug}");
}

#[test]
fn without_a_device_there_is_nothing_on_the_bar() {
    let settings = Settings::default();
    let person = Person::new(Ground::level(), Muscles::MuJoCo).unwrap();
    let numbers = Numbers::read("walkers/level.txt").unwrap();
    let mut walker = Walker::new(&person, &numbers, &settings).unwrap();
    let mut exo = Swells(vec![], Some(OnBar::default()), 0.0);
    walker.step(&mut exo).unwrap();
    assert!(walker.sensors().on_bar(Side::Right).is_none());
    assert_eq!(
        PerSide::new(|side| walker.sensors().on_bar(side).copied()),
        PerSide::default()
    );
}
