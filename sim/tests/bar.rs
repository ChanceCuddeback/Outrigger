//! The sensor between actuator and bar, against what the simulation knows.

use outrigger::bar::Bar;
use outrigger_ankle::{shown, upright};
use outrigger_sim::{
    PerSide, Side,
    cuff::{Cuff, Strap},
    exo::{Exo, Readings},
    ground::Ground,
    nerves::Nerves,
    sensors::{Lidar, OnBar, Strains},
    walker::{Muscles, Numbers, Person, Settings, Walker},
};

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
