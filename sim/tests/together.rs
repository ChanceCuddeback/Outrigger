//! Everything on one person: tendons that stretch, a cuff, and motors.

use std::path::Path;

use outrigger_sim::cuff::Cuff;
use outrigger_sim::exo::{Exo, Off, Readings};
use outrigger_sim::ground::Ground;
use outrigger_sim::nerves::Nerves;
use outrigger_sim::reflex::Muscle;
use outrigger_sim::walker::{Muscles, Numbers, Person, STEP, Settings, Walker};
use outrigger_sim::{PerSide, Side};

const ELASTIC: Muscles = Muscles::ELASTIC;

fn numbers(name: &str) -> Numbers {
    Numbers::read(
        Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("walkers")
            .join(name),
    )
    .unwrap()
}

/// The Achilles tendon takes up energy while the body rolls over the foot, and gives nearly all of it back when the toes push off.
#[test]
fn an_achilles_tendon_stores_energy_in_each_step() {
    let person = Person::new(Ground::level(), ELASTIC).unwrap();
    let settings = Settings {
        nerves: Nerves::STURDY,
        plumb: true,
        ..Settings::default()
    };
    let mut walker = Walker::new(&person, &numbers("sturdy.txt"), &settings).unwrap();
    // The highest energy of each leg in each 1.2 s, which is longer than a stride. The first ones do not count.
    let mut highest = Vec::new();
    for _ in 0..15 {
        let mut most = PerSide::<f64>::default();
        for _ in 0..(1.2 / STEP) as usize {
            let moment = walker.step(&mut Off).unwrap();
            assert!(!moment.fell, "fell after {} s", moment.time);
            for side in Side::BOTH {
                let stored: f64 = [Muscle::Sol, Muscle::Gas]
                    .map(|muscle| walker.fiber(side, muscle).unwrap().tendon_energy())
                    .iter()
                    .sum();
                most[side] = most[side].max(stored);
            }
        }
        highest.extend([most.right, most.left]);
    }
    let least = highest[6..].iter().copied().fold(f64::INFINITY, f64::min);
    println!("{highest:?}");
    // The calf pulls with about 2500 N at most, and its tendon of about 0.2 m gives by about 1 cm then.
    assert!(
        least > 5.0 && highest.iter().all(|&most| most < 60.0),
        "{highest:?}"
    );
}

/// 10 N·m for 0.3 s, every 1.1 s, in N·m.
#[derive(Default)]
struct Bumps(f64);

impl Exo for Bumps {
    fn torque(&mut self, side: Side, readings: &Readings) -> f64 {
        if side == Side::Right {
            self.0 += readings.seconds;
        }
        let part = self.0 % 1.1;
        if part < 0.3 {
            10.0 * (part / 0.3 * std::f64::consts::PI).sin()
        } else {
            0.0
        }
    }

    fn feels(&self) -> bool {
        false
    }
}

/// With a cuff that hardly gives, the encoder of the motor reads the angle of the ankle. With slack and flesh, it does not.
#[test]
fn the_softer_the_cuff_the_less_the_motor_knows_about_the_ankle() {
    let blueprint =
        outrigger_sim::world::Blueprint::from_file(outrigger_sim::walker::model()).unwrap();
    let person = Person::from(blueprint);
    let run = |cuff| {
        let settings = Settings {
            cuff,
            ..Settings::default()
        };
        let mut walker = Walker::new(&person, &numbers("level.txt"), &settings).unwrap();
        let rows = walker.walk(&mut Bumps::default(), 0.24).unwrap().rows;
        let off = walker.cuff(Side::Right).map_or(0.0, |cuff| {
            cuff.angle() - rows[rows.len() - 1].legs.right.ankle
        });
        (rows, off.abs())
    };
    let (direct, _) = run(None);
    assert!(
        direct
            .iter()
            .all(|row| (row.legs.right.helped - row.legs.right.torque).abs() < 1e-12)
    );
    let hard = Cuff {
        slack: 0.0,
        stiffness: 1000.0,
        stiffening: 0.0,
        creep: 0.0,
        ..Cuff::default()
    };
    let ((_, hard), (_, soft)) = (run(Some(hard)), run(Some(Cuff::default())));
    println!("the encoder is off by {hard} rad with a hard cuff, and by {soft} with a soft one");
    assert!(hard < 0.01 && soft > 0.02);
    let mut settings = Settings {
        cuff: Some(Cuff {
            stiffness: 1500.0,
            ..Cuff::default()
        }),
        ..Settings::default()
    };
    assert!(Walker::new(&person, &numbers("level.txt"), &settings).is_err());
    settings.cuff = Some(Cuff {
        stiffness: f64::NAN,
        ..Cuff::default()
    });
    assert!(Walker::new(&person, &numbers("level.txt"), &settings).is_err());
}

/// With 15 % of what the ankle holds, `smooth` was off by 2.4 of 9.1 N·m, and gave 81 % of what it should on average.
#[test]
fn the_controller_with_a_distance_sensor_works_through_flesh() {
    use outrigger_sim::exo::{Smooth, Wearer};
    use outrigger_sim::setup::Setup;
    let line = "--like sturdy --strap snug --seconds 12";
    let setup = Setup::read(line.split(' ').map(String::from), |_, _| Ok(false)).unwrap();
    let (person, numbers) = (setup.person().unwrap(), numbers("sturdy.txt"));
    let fit = setup.fit(&numbers).unwrap();
    let mut walker = Walker::new(&person, &numbers, &setup.settings).unwrap();
    let wearer = Wearer::new(&walker.world().blueprint(), walker.sensors()).unwrap();
    let mut exo = Smooth::new(&fit, &wearer, 0.15);
    let (mut gives, mut should, mut air) = (0.0, 0.0, 0.0_f64);
    for _ in 0..600 {
        let moment = walker.step(&mut exo).unwrap();
        assert!(!moment.fell, "fell after {} s", moment.time);
        for row in moment.rows.iter().filter(|row| row.time > 4.0) {
            let leg = row.legs.right;
            if leg.load > 150.0 {
                gives += leg.torque;
                should += 0.15 * (leg.own + leg.helped);
            }
        }
        if moment.rows.iter().all(|row| row.legs.right.load < 1.0) && moment.time > 4.0 {
            air = air.max(moment.rows[9].legs.right.torque.abs());
        }
    }
    println!(
        "gives {:.2} of what it should, and up to {air:.1} N·m in the air",
        gives / should
    );
    assert!(
        (0.65..1.05).contains(&(gives / should)),
        "{}",
        gives / should
    );
}
