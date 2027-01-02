//! Tests the controller of the ankle device on the simulated person: does its lidar know where the foot is, and does the motor do its share?
//!
//! `cargo run --release --bin ankle -- walkers/sturdy.txt --like sturdy --strap snug --after 20 --ramp 10 --seconds 60`
//!
//! It takes the options of `walk`, and `--walks N` for how many walks with other noise. `--exo smooth:0.15` is the same controller with a distance sensor.

use outrigger_sim::{
    PerSide, Side,
    exo::{Exo, Seeing, Smooth, Wearer},
    sensors::{Lidar, SOLE},
    setup::{Kind, OPTIONS, Setup},
    trial::shaken,
    walker::{Numbers, Walker},
    world::Error,
};

/// What came out of some walks.
#[derive(Default)]
struct Found {
    /// When somebody fell, in s.
    fell: Vec<f64>,
    gaps: Vec<f64>,
    agree: [f64; 2],
    trust: [f64; 2],
    /// Sums of motor², motor · share and share², while the foot is on the floor.
    push: [f64; 3],
    most: [f64; 2],
    /// Whether to print how it goes every 5 s.
    tells: bool,
}

enum Device {
    Lidar(Box<Seeing>),
    Distance(Box<Smooth>),
}

/// The motors start late and get stronger, as `walk` does it.
struct Later<'a> {
    device: &'a mut Device,
    share: f64,
}

impl Exo for Later<'_> {
    fn torque(&mut self, side: Side, readings: &outrigger_sim::exo::Readings) -> f64 {
        self.share
            * match self.device {
                Device::Lidar(device) => device.torque(side, readings),
                Device::Distance(device) => device.torque(side, readings),
            }
    }

    fn see(&mut self, side: Side, points: &[[f32; 2]], old: usize) {
        if let Device::Lidar(device) = self.device {
            device.see(side, points, old);
        }
    }

    fn warm(&mut self, side: Side, celsius: f64) {
        if let Device::Lidar(device) = self.device {
            device.warm(side, celsius);
        }
    }

    fn press(&mut self, side: Side, cells: &[f64; outrigger_ankle::CELLS]) {
        if let Device::Lidar(device) = self.device {
            device.press(side, cells);
        }
    }
}

fn walk(setup: &Setup, numbers: &Numbers, found: &mut Found) -> Result<(), Error> {
    let person = setup.person()?;
    let mut walker = Walker::new(&person, numbers, &setup.settings)?;
    if let Some(rates) = setup.learn {
        walker.learn_at(rates);
    }
    let mut device = match setup.kind {
        Kind::Smooth(share) => {
            let fit = setup.fit(numbers)?;
            let wearer = Wearer::new(&walker.world().blueprint(), walker.sensors())?;
            Device::Distance(Box::new(Smooth::new(&fit, &wearer, share)))
        }
        Kind::Lidar(share) => {
            walker.sit_on_device(Lidar::default());
            if let Some(rows) = setup.insole {
                walker.lie_on_plate(setup.settings.seed, rows);
            }
            let wearer = Wearer::new(&walker.world().blueprint(), walker.sensors())?;
            let known = PerSide {
                right: setup.known,
                left: false,
            };
            let seeing = Seeing::new(&wearer, share, known)?;
            Device::Lidar(Box::new(match setup.insole {
                Some(rows) => seeing.on_rows(rows, wearer.kg),
                None => seeing,
            }))
        }
        _ => {
            return Err(Error::Input(
                "this needs --exo lidar:SHARE or smooth:SHARE".into(),
            ));
        }
    };
    let (part, all) = match setup.kind {
        Kind::Smooth(share) | Kind::Lidar(share) => (share, setup.after + setup.ramp + 5.0),
        _ => (0.0, 0.0),
    };
    let mut told = 0.0;
    while walker.world().time() < setup.seconds {
        if found.tells && walker.world().time() >= told {
            told += 5.0;
            if let Device::Lidar(device) = &device {
                let right = device.device(Side::Right);
                let [motor, both, should] = std::mem::take(&mut found.push);
                println!(
                    "{:5.1} s: trust {:.2}, need {:.2}, ground {:5.1}°, step ahead {:3.0} mm, shift {:4.1} mm, size {:.2}, shape {:.2}, lift {:.1} N·m",
                    walker.world().time(),
                    device.last(Side::Right).map_or(0.0, |answer| answer.trust),
                    right.smooth().needed(),
                    right.smooth().ground().to_degrees(),
                    1e3 * right.smooth().rise(),
                    1e3 * right.smooth().shift(),
                    both / should,
                    both / (motor * should).sqrt(),
                    std::mem::take(&mut found.most[1]),
                );
            }
        }
        let share = if walker.world().time() < setup.after {
            0.0
        } else {
            ((walker.world().time() - setup.after) / setup.ramp.max(1e-9)).min(1.0)
        };
        let moment = match walker.step(&mut Later {
            device: &mut device,
            share,
        }) {
            Ok(moment) => moment,
            Err(Error::BrokeDown { .. }) => {
                found.fell.push(walker.world().time());
                break;
            }
            Err(other) => return Err(other),
        };
        if moment.fell {
            found.fell.push(walker.world().time());
            break;
        }
        if !found.tells && walker.world().time() < all.min(setup.seconds - 10.0) {
            continue;
        }
        for row in &moment.rows {
            for side in Side::BOTH {
                let leg = &row.legs[side];
                found.most[0] = found.most[0].max(leg.torque);
                found.most[1] = found.most[1].max(-leg.torque);
                if leg.load > 100.0 {
                    let (motor, should) =
                        (leg.torque.max(0.0), part * (leg.own + leg.helped).max(0.0));
                    found.push[0] += motor * motor;
                    found.push[1] += motor * should;
                    found.push[2] += should * should;
                }
            }
        }
        for side in Side::BOTH {
            let answer = match &device {
                Device::Lidar(device) => device.last(side),
                Device::Distance(device) => device.last(side),
            };
            found.trust[0] += answer.map_or(0.0, |answer| f64::from(answer.trust));
            found.trust[1] += 1.0;
            let Device::Lidar(device) = &device else {
                continue;
            };
            let world = walker.world();
            let letter = side.letter();
            let (ankle, axes) = (
                world.anchor(world.joint(&format!("ankle_angle_{letter}"))?),
                world.axes(world.body(&format!("calcn_{letter}"))?),
            );
            let [_, ball, _, height] = SOLE;
            let place = |i: usize| ankle[i] + axes[3 * i] * ball - axes[3 * i + 1] * height;
            let truth = place(2) - walker.ground().height(place(0));
            let gap = device.device(side).floor().gap().map_or(1.0, f64::from);
            // Where an edge is near, a hair forward or back makes a step.
            if truth < 0.2 {
                found.gaps.push(1e3 * (gap - truth).abs());
            }
            found.agree[0] += f64::from((gap < 0.012) == (truth < 0.012));
            found.agree[1] += 1.0;
        }
    }
    Ok(())
}

fn main() -> Result<(), Error> {
    let (mut walks, mut tells) = (6, false);
    let mut words = std::env::args().skip(1).peekable();
    let setup = Setup::read(&mut words, |name, value| {
        if name == "tells" {
            tells = value == "yes";
            return Ok(true);
        }
        if name != "walks" {
            return Ok(false);
        }
        walks = value
            .parse()
            .map_err(|_| Error::Input(format!("--walks {value} is no number")))?;
        Ok(true)
    });
    let setup = setup.inspect_err(|_| {
        eprintln!("{OPTIONS}\n  --walks N     so many walks, each with other noise. 6 at first\n  --tells yes   prints how it goes every 5 s");
    })?;
    println!(
        "| Walker | Fell | Gap is off by, middle and 9 of 10 | Contact is right | Trust | Shape, size of the push | Most push, lift | Fell after, in s |"
    );
    println!("| --- | --- | --- | --- | --- | --- | --- | --- |");
    for file in &setup.files {
        let (numbers, mut found) = (
            Numbers::read(file)?,
            Found {
                tells,
                ..Found::default()
            },
        );
        for seed in 0..walks {
            let mut setup = setup.clone();
            setup.settings.seed += seed;
            // Another person each time: the reflexes are changed by up to 1 %.
            walk(&setup, &shaken(&numbers, 0.01, seed + 1), &mut found)?;
        }
        found.gaps.sort_by(f64::total_cmp);
        let at = |share: f64| {
            let last = found.gaps.len().saturating_sub(1);
            found
                .gaps
                .get((share * last as f64) as usize)
                .copied()
                .unwrap_or(f64::NAN)
        };
        let [motor, both, should] = found.push;
        println!(
            "| {} | {} of {walks} | {:.0}, {:.0} mm | {:.3} | {:.2} | {:.2}, {:.2} | {:.1}, {:.1} N·m | {} |",
            file.display(),
            found.fell.len(),
            at(0.5),
            at(0.9),
            found.agree[0] / found.agree[1],
            found.trust[0] / found.trust[1],
            both / (motor * should).sqrt(),
            both / should,
            found.most[0],
            found.most[1],
            found
                .fell
                .iter()
                .map(|time| format!("{time:.0}"))
                .collect::<Vec<_>>()
                .join(", "),
        );
    }
    Ok(())
}
