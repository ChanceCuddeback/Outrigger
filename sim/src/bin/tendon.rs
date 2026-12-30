//! Finds out what tendons that stretch do to a walker.
//!
//! - `tendon senses walkers/level.txt`: how late the force of each muscle comes, and what that does to the reflexes that answer to it.
//! - `tendon torque walkers/level.txt`: how much the torques of the joints change if the tendons stretch, in the same walk with the same nerves.
//! - `tendon gains walkers/level.txt`: how much stronger a muscle has to answer to its own force so that an elastic one pulls like the stiff one.
//! - `tendon rule walkers/level.txt new.txt`: writes numbers to start a search with, for a walker with such tendons.
//! - `tendon study walkers/elastic.txt`: how many trials it passes with one thing changed at a time.

use std::f64::consts::TAU;
use std::process::ExitCode;

use outrigger_sim::Side;
use outrigger_sim::exo::Off;
use outrigger_sim::muscle::{Fiber, Reach, Shape, Speeds, Tendon, Traits, reach};
use outrigger_sim::reflex::{Gains, Muscle};
use outrigger_sim::setup::{OPTIONS, Setup};
use outrigger_sim::trial::{Trial, exam};
use outrigger_sim::tune::in_parallel;
use outrigger_sim::walker::{Made, Muscles, Numbers, Person, Settings, Walker, model};
use outrigger_sim::world::{Blueprint, Error, World};

const MINE: &str = "Only for tendon:
  --strain S    how much the Achilles tendon stretches in what gets compared. 0.10 at first
  --only W      only the changes whose names have this in them, with commas in between
  --exam N      which trials for study. 900 at first
  --shake S     study gives each trial another walker, whose numbers are all changed by chance, by up to this share. 0 at first
  --each N      so many for each kind and grade. 2 at first";

/// How long a step of the physics is, and how many of them the nerves wait.
const TURN: f64 = 0.002;
const TURNS: usize = 10;

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!(
                "{error}\n\nUsage: tendon <senses, torque, gains or study> <numbers of a walker> [options]\n       tendon rule <numbers of a stiff walker> <file for the new ones> [options]\n{OPTIONS}\n{MINE}"
            );
            ExitCode::FAILURE
        }
    }
}

fn run() -> Result<(), Error> {
    let (mut strain, mut only, mut seed, mut each, mut shake) = (0.10, String::new(), 900, 2, 0.0);
    let setup = Setup::read(std::env::args().skip(1), |name, value| {
        let wrong = || Error::Input(format!("--{name} cannot be {value:?}"));
        match name {
            "strain" => strain = value.parse().map_err(|_| wrong())?,
            "only" => value.clone_into(&mut only),
            "exam" => seed = value.parse().map_err(|_| wrong())?,
            "shake" => shake = value.parse().map_err(|_| wrong())?,
            "each" => each = value.parse().map_err(|_| wrong())?,
            _ => return Ok(false),
        }
        Ok(true)
    })?;
    if let [what, old, new] = &setup.files[..]
        && what.as_os_str() == "rule"
    {
        return Numbers::read(old)?.for_tendons(strain, 0.049)?.write(new);
    }
    let [what, file] = &setup.files[..] else {
        return Err(Error::Input("it needs a word and a file".to_owned()));
    };
    let numbers = Numbers::read(file)?;
    match what.to_str() {
        Some("senses") => senses(&numbers, strain),
        Some("torque") => torque(&numbers, strain),
        Some("gains") => gains(&numbers, setup.traits),
        Some("study") => {
            // One walker says little, because the next one, whose numbers are a thousandth away, may fall at once. Many say more.
            let trials: Vec<_> = exam(seed, each)
                .into_iter()
                .enumerate()
                .map(|(i, trial)| (trial, shaken(&numbers, shake, i as u64 + 1)))
                .collect();
            study(&setup, &trials, strain, &only)
        }
        _ => Err(Error::Input(format!("it cannot do {}", what.display()))),
    }
}

/// Our own muscles, with tendons that stretch by this much in some of them.
fn made(strain: impl Fn(Muscle) -> f64, traits: Traits) -> Made {
    let strain = Muscle::ALL.map(strain);
    Made {
        strain,
        felt: strain,
        traits,
    }
}

fn usual(muscle: Muscle, achilles: f64) -> f64 {
    match muscle {
        Muscle::Sol | Muscle::Gas => achilles,
        _ => 0.049,
    }
}

/// Size and phase in degrees of what comes out of a muscle at a frequency. `swing` gets the phase of the input, moves the muscle by one
/// step of the physics, and gives its force.
fn answer(frequency: f64, mut swing: impl FnMut(f64, usize) -> f64, every: usize) -> (f64, f64) {
    let steps = |seconds: f64| (seconds / TURN).round() as usize;
    let begin = steps(2.0);
    let whole = steps((4.0 * frequency).ceil() / frequency);
    let (mut sin, mut cos, mut count) = (0.0, 0.0, 0.0);
    for i in 0..begin + whole {
        let force = swing(frequency, i);
        if i >= begin && i % every == 0 {
            let at = TAU * frequency * (i as f64) * TURN;
            sin += force * at.sin();
            cos += force * at.cos();
            count += 1.0;
        }
    }
    let (sin, cos) = (2.0 * sin / count, 2.0 * cos / count);
    (sin.hypot(cos), cos.atan2(sin).to_degrees())
}

/// Around which activation and length of the fibers the muscles get tried.
const ACTIVE: f64 = 0.3;
const LONG: f64 = 0.95;

fn senses(numbers: &Numbers, strain: f64) -> Result<(), Error> {
    let world = World::new(&Blueprint::from_file(model())?);
    let gains = Gains::from_numbers(&numbers.reflexes());
    let own = |muscle| match muscle {
        Muscle::Glu => gains.glu_force,
        Muscle::Vas => gains.vas_force,
        Muscle::Sol => gains.sol_force,
        Muscle::Gas => gains.gas_force,
        Muscle::Ham => gains.ham_force,
        Muscle::Fdl => gains.fdl_force,
        _ => 0.0,
    };
    let curves = [Speeds::MuJoCo, Speeds::Hill];
    println!("Force after a small step of the excitation from {ACTIVE}, at a constant length:\n");
    println!(
        "| Muscle | Tendon / fibers | Curve | Mean delay stiff, ms | Elastic, ms | Force per excitation stiff | Elastic |"
    );
    println!("| --- | --- | --- | --- | --- | --- | --- |");
    let shape = |muscle: Muscle, speeds| {
        let place = world.actuator(&format!("{}_r", muscle.name()))?;
        Shape::of(&world, place)?.with(Traits {
            speeds,
            ..Traits::default()
        })
    };
    for muscle in Muscle::ALL {
        for speeds in curves {
            let shape = shape(muscle, speeds)?;
            let length = shape.tendon_length() + LONG * shape.usual_length();
            let step = |tendon| {
                let mut fiber = Fiber::new(shape, tendon, length, ACTIVE);
                let first = fiber.force();
                let forces: Vec<f64> = (0..1000)
                    .map(|_| fiber.step(ACTIVE + 0.02, length, 0.0, TURN) - first)
                    .collect();
                let last = forces[999];
                let late: f64 = forces.iter().map(|force| 1.0 - force / last).sum();
                (1000.0 * TURN * late, last / 0.02 / shape.strongest())
            };
            let (stiff, elastic) = (
                step(Tendon::Stiff),
                step(Tendon::Elastic {
                    strain: usual(muscle, strain),
                }),
            );
            println!(
                "| {muscle:?} | {:.1} | {speeds:?} | {:.0} | {:.0} | {:.2} | {:.2} |",
                shape.tendon_length() / shape.usual_length(),
                stiff.0,
                elastic.0,
                stiff.1,
                elastic.1
            );
        }
    }
    let frequencies = [1.0, 2.0, 3.0, 5.0, 7.0, 10.0];
    let head = || {
        print!("| Muscle | Tendon | Curve |");
        for f in frequencies {
            print!(" {f} Hz |");
        }
        println!("\n| --- | --- | --- | --- | --- | --- | --- | --- | --- |");
    };
    println!(
        "\nOnce around the loop from force to excitation to force (size, degrees), at a constant length, felt every 20 ms:\n"
    );
    head();
    for muscle in [Muscle::Sol, Muscle::Gas, Muscle::Vas, Muscle::Glu] {
        each_kind(&curves, muscle, strain, |name, speeds, tendon| {
            let shape = shape(muscle, speeds)?;
            let length = shape.tendon_length() + LONG * shape.usual_length();
            print!("| {muscle:?} | {name} | {speeds:?} |");
            for f in frequencies {
                let mut fiber = Fiber::new(shape, tendon, length, ACTIVE);
                let mut excitation = ACTIVE;
                let swing = |f: f64, i: usize| {
                    let felt = fiber.force() / shape.strongest();
                    if i.is_multiple_of(TURNS) {
                        excitation = ACTIVE + 0.02 * (TAU * f * i as f64 * TURN).sin();
                    }
                    fiber.step(excitation, length, 0.0, TURN);
                    felt
                };
                let (size, phase) = answer(f, swing, TURNS);
                print!(" {:.2}, {phase:.0}° |", own(muscle) * size / 0.02);
            }
            println!();
            Ok(())
        })?;
    }
    println!(
        "\nHow a muscle with an activation of {ACTIVE} answers when it gets stretched (N/mm, degrees; 90° is a damper, 0° a spring):\n"
    );
    head();
    for muscle in [Muscle::Sol, Muscle::Gas, Muscle::Vas, Muscle::Glu] {
        each_kind(&curves, muscle, strain, |name, speeds, tendon| {
            let shape = shape(muscle, speeds)?;
            let middle = shape.tendon_length() + LONG * shape.usual_length();
            print!("| {muscle:?} | {name} | {speeds:?} |");
            for f in frequencies {
                let mut fiber = Fiber::new(shape, tendon, middle, ACTIVE);
                let swing = |f: f64, i: usize| {
                    let (sin, cos) = (TAU * f * i as f64 * TURN).sin_cos();
                    let speed = 0.001 * TAU * f * cos;
                    fiber.step(ACTIVE, middle + 0.001 * sin, speed, TURN)
                };
                let (size, phase) = answer(f, swing, 1);
                print!(" {size:.0}, {phase:.0}° |");
            }
            println!();
            Ok(())
        })?;
    }
    Ok(())
}

fn each_kind(
    curves: &[Speeds],
    muscle: Muscle,
    strain: f64,
    mut row: impl FnMut(&str, Speeds, Tendon) -> Result<(), Error>,
) -> Result<(), Error> {
    let strain = usual(muscle, strain);
    for &speeds in curves {
        row("stiff", speeds, Tendon::Stiff)?;
        row("elastic", speeds, Tendon::Elastic { strain })?;
    }
    Ok(())
}

const JOINTS: [&str; 3] = ["hip_flexion_r", "knee_angle_r", "ankle_angle_r"];
/// Torques of the joints with stiff and with elastic tendons, and the forces of each muscle with both.
type Pulls = ([f64; 3], [f64; 3], [[f64; 2]; 11]);
/// Parts of a stride from one landing of the heel to the next.
const PARTS: usize = 10;

fn torque(numbers: &Numbers, achilles: f64) -> Result<(), Error> {
    let stiff = Muscles::Made(Made {
        felt: Muscle::ALL.map(|muscle| usual(muscle, achilles)),
        ..made(|_| 0.0, Traits::default())
    });
    // The nerves have to feel the stiff ones, so the walk goes with those of MuJoCo, and the others only listen.
    let walks = Person::new(outrigger_sim::ground::Ground::level(), Muscles::MuJoCo)?;
    let settings = Settings::default();
    let mut walker = Walker::new(&walks, numbers, &settings)?;
    let original = World::new(&Blueprint::from_file(model())?);
    let Some(made) = stiff.made() else {
        return Ok(());
    };
    let mut pairs = Vec::new();
    for (muscle, strain) in Muscle::ALL.into_iter().zip(made.felt) {
        let place = original.actuator(&format!("{}_r", muscle.name()))?;
        let shape = Shape::of(&original, place)?;
        let length = reach(walker.world(), place).length;
        pairs.push((
            place,
            Fiber::new(shape, Tendon::Stiff, length, 0.01),
            Fiber::new(shape, Tendon::Elastic { strain }, length, 0.01),
        ));
    }
    let mut arms = World::new(&Blueprint::from_file(model())?);
    let mut strides: Vec<Vec<Pulls>> = Vec::new();
    for _ in 0..500 {
        let before: Vec<f64> = pairs
            .iter()
            .map(|(place, ..)| reach(walker.world(), *place).length)
            .collect();
        let moment = walker.step(&mut Off)?;
        let world = walker.world();
        for (i, (place, stiff, elastic)) in pairs.iter_mut().enumerate() {
            let now = reach(world, *place);
            // MuJoCo still has the excitation of the last 20 ms.
            let excitation = world.commanded(*place);
            for turn in 1..=TURNS {
                let share = turn as f64 / TURNS as f64;
                let length = before[i] + share * (now.length - before[i]);
                let speed = (now.length - before[i]) / (TURNS as f64 * TURN);
                stiff.step(excitation, length, speed, TURN);
                elastic.step(excitation, length, speed, TURN);
            }
        }
        if moment.heels.right {
            strides.push(Vec::new());
        }
        if let Some(stride) = strides.last_mut() {
            arms.mujoco_mut()
                .qpos_mut()
                .copy_from_slice(world.mujoco().qpos());
            let mut torques = [[0.0; 3]; 2];
            for (j, name) in JOINTS.into_iter().enumerate() {
                let joint = arms.joint(name)?;
                let angle = arms.position(joint);
                let mut lengths = [[0.0; 11]; 2];
                for (side, lengths) in lengths.iter_mut().enumerate() {
                    arms.set_position(joint, angle + 1e-4 * (2.0 * side as f64 - 1.0));
                    arms.refresh();
                    for ((place, ..), length) in pairs.iter().zip(lengths) {
                        *length = reach(&arms, *place).length;
                    }
                }
                arms.set_position(joint, angle);
                for (i, (_, stiff, elastic)) in pairs.iter().enumerate() {
                    let arm = (lengths[1][i] - lengths[0][i]) / 2e-4;
                    torques[0][j] -= arm * stiff.force();
                    torques[1][j] -= arm * elastic.force();
                }
            }
            let forces = std::array::from_fn(|i| [pairs[i].1.force(), pairs[i].2.force()]);
            stride.push((torques[0], torques[1], forces));
        }
        if moment.fell {
            break;
        }
    }
    // Without the first two and the last one, which is not over.
    let whole = strides.len().saturating_sub(1).max(2);
    let strides = &strides[2..whole];
    let mean = |part: usize, of: &dyn Fn(&Pulls) -> f64| {
        let (mut sum, mut count) = (0.0, 0.0_f64);
        for stride in strides {
            for (i, row) in stride.iter().enumerate() {
                if i * PARTS / stride.len() == part {
                    sum += of(row);
                    count += 1.0;
                }
            }
        }
        sum / count.max(1.0)
    };
    println!(
        "{} strides. Torque in N·m of the right leg with stiff tendons, and how much more with elastic ones ({achilles}):\n",
        strides.len()
    );
    println!("| Joint | 0 % | 10 | 20 | 30 | 40 | 50 | 60 | 70 | 80 | 90 |");
    println!("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |");
    for (j, name) in JOINTS.iter().enumerate() {
        print!("| {name} |");
        for part in 0..PARTS {
            let stiff = mean(part, &|row| row.0[j]);
            print!(" {stiff:.0} {:+.0} |", mean(part, &|row| row.1[j]) - stiff);
        }
        println!();
    }
    println!();
    for (i, muscle) in Muscle::ALL.iter().enumerate() {
        print!("| {muscle:?}, N |");
        for part in 0..PARTS {
            let stiff = mean(part, &|row| row.2[i][0]);
            print!(
                " {stiff:.0} {:+.0} |",
                mean(part, &|row| row.2[i][1]) - stiff
            );
        }
        println!();
    }
    Ok(())
}

/// What a muscle went through in 20 ms.
struct Past {
    /// Length at the end in m, and speed in m/s.
    now: Reach,
    excitation: f64,
    /// Whether the leg stood, so that the muscle answered to its own force.
    stands: f64,
}

/// For each muscle that answers to its own force: takes the lengths of a walk with stiff tendons and all that the nerves said for other reasons,
/// closes the loop with an elastic muscle, and looks for the gain with which its force is most like that of the stiff one.
fn gains(numbers: &Numbers, traits: Traits) -> Result<(), Error> {
    let person = Person::new(outrigger_sim::ground::Ground::level(), Muscles::MuJoCo)?;
    let mut walker = Walker::new(&person, numbers, &Settings::default())?;
    let original = World::new(&Blueprint::from_file(model())?);
    let gains = Gains::from_numbers(&numbers.reflexes());
    let list = [
        (Muscle::Sol, gains.sol_force),
        (Muscle::Gas, gains.gas_force),
        (Muscle::Fdl, gains.fdl_force),
        (Muscle::Vas, gains.vas_force),
        (Muscle::Ham, gains.ham_force),
        (Muscle::Glu, gains.glu_force),
    ];
    let mut walked: Vec<Vec<Past>> = list.iter().map(|_| Vec::new()).collect();
    for _ in 0..500 {
        let stands = f64::from(u8::from(walker.senses().legs[Side::Right].load > 0.1));
        let moment = walker.step(&mut Off)?;
        for ((muscle, _), past) in list.iter().zip(&mut walked) {
            let place = original.actuator(&format!("{}_r", muscle.name()))?;
            past.push(Past {
                now: reach(walker.world(), place),
                excitation: walker.world().commanded(place),
                stands,
            });
        }
        if moment.fell {
            break;
        }
    }
    println!(
        "| Muscle | Tendon stretches by | Error with the same gain, % of the strongest pull | Best gain, times the old one | Error with it | Stance, stiff: pull at a length of the fibers | Elastic, same gain | Once around the loop, stiff | Elastic |"
    );
    println!("| --- | --- | --- | --- | --- | --- | --- | --- | --- |");
    for ((muscle, gain), past) in list.iter().zip(&walked) {
        let place = original.actuator(&format!("{}_r", muscle.name()))?;
        let shape = Shape::of(&original, place)?;
        let changed = shape.with(traits)?;
        // The loop at a constant length: the middle one in stance, with an activation like that of a calf that stands.
        let (long, count) = past
            .iter()
            .filter(|now| now.stands > 0.0)
            .fold((0.0, 0.0), |(long, count), now| {
                (long + now.now.length, count + 1.0)
            });
        let strongest = shape.strongest();
        let around = |shape, tendon| {
            let force = |active| Fiber::new(shape, tendon, long / count, active).force();
            gain * (force(0.21) - force(0.19)) / 0.02 / strongest
        };
        let pulls = |tendon, times: f64| {
            let mut stiff = Fiber::new(shape, Tendon::Stiff, past[0].now.length, 0.01);
            let mut other = Fiber::new(changed, tendon, past[0].now.length, 0.01);
            let (mut squares, mut sums, mut count) = (0.0, [0.0; 4], 0.0_f64);
            for pair in past.windows(2) {
                let [before, now] = pair else { continue };
                let answers = |force: f64| now.stands * gain * force / shape.strongest();
                // An excitation that is at its limit could be more. Then, all that is known is the answer to the force.
                let told = if now.excitation >= 1.0 {
                    (0.01 + answers(stiff.force())).max(1.0)
                } else {
                    now.excitation
                };
                let more = times * answers(other.force()) - answers(stiff.force());
                let excitation = (told + more).clamp(0.01, 1.0);
                for turn in 1..=TURNS {
                    let left = (TURNS - turn) as f64 / TURNS as f64;
                    let length = now.now.length + left * (before.now.length - now.now.length);
                    let speed = (now.now.length - before.now.length) / (TURNS as f64 * TURN);
                    stiff.step(now.excitation, length, speed, TURN);
                    other.step(excitation, length, speed, TURN);
                }
                squares += ((other.force() - stiff.force()) / shape.strongest()).powi(2);
                if now.stands > 0.0 {
                    count += 1.0;
                    for (sum, new) in sums.iter_mut().zip([
                        stiff.force() / shape.strongest(),
                        other.force() / shape.strongest(),
                        stiff.fiber_length() / shape.usual_length(),
                        other.fiber_length() / shape.usual_length(),
                    ]) {
                        *sum += new;
                    }
                }
            }
            let off = 100.0 * (squares / past.len() as f64).sqrt();
            (off, sums.map(|sum| sum / count.max(1.0)))
        };
        let strains: &[f64] = match muscle {
            Muscle::Sol | Muscle::Gas => &[0.01, 0.03, 0.06, 0.08, 0.10, 0.12],
            _ => &[0.01, 0.02, 0.033, 0.049, 0.07],
        };
        for &strain in strains {
            let tendon = Tendon::Elastic { strain };
            let (mut best, mut least) = (1.0, f64::INFINITY);
            for i in 0..=100 {
                let times = 0.5 + 0.01 * f64::from(i);
                let off = pulls(tendon, times).0;
                if off < least {
                    (best, least) = (times, off);
                }
            }
            let same = pulls(tendon, 1.0);
            println!(
                "| {muscle:?} | {strain} | {:.1} | {best:.2} | {least:.1} | {:.0} % at {:.2} | {:.0} % at {:.2} | {:.2} | {:.2} |",
                same.0,
                100.0 * same.1[0],
                same.1[2],
                100.0 * same.1[1],
                same.1[3],
                around(shape, Tendon::Stiff),
                around(changed, tendon)
            );
        }
    }
    Ok(())
}

/// What gets changed, one thing at a time.
fn changes(achilles: f64) -> Vec<(String, Muscles)> {
    let first = Traits::default();
    let all = |muscle| usual(muscle, achilles);
    let elastic = made(all, first);
    let only = |which: &'static [Muscle]| {
        made(
            move |muscle| {
                if which.contains(&muscle) {
                    usual(muscle, achilles)
                } else {
                    0.0
                }
            },
            first,
        )
    };
    let stiff = made(|_| 0.0, first);
    let mut list = vec![
        ("as it is".to_owned(), elastic),
        ("our own stiff muscles".to_owned(), stiff),
    ];
    let mut add = |name: &str, made| list.push((name.to_owned(), made));
    let groups: [(&str, &'static [Muscle]); 5] = [
        ("Achilles", &[Muscle::Sol, Muscle::Gas]),
        ("knee", &[Muscle::Vas, Muscle::Bfsh]),
        ("hip", &[Muscle::Glu, Muscle::Ham, Muscle::Hfl, Muscle::Rf]),
        ("shin", &[Muscle::Ta]),
        ("toes", &[Muscle::Fdl, Muscle::Edl]),
    ];
    for (name, which) in groups {
        add(&format!("only {name} elastic"), only(which));
        let mut without = elastic;
        for (i, muscle) in Muscle::ALL.iter().enumerate() {
            if which.contains(muscle) {
                without.strain[i] = 0.0;
                without.felt[i] = 0.0;
            }
        }
        add(&format!("only {name} stiff"), without);
    }
    for strain in [0.01, 0.02, 0.033, 0.05, 0.07] {
        add(
            &format!("Achilles alone {strain}"),
            made(
                |muscle| match muscle {
                    Muscle::Sol | Muscle::Gas => strain,
                    _ => 0.0,
                },
                first,
            ),
        );
    }
    let feels = |body: Made, nerves: Made| Made {
        felt: nerves.strain,
        ..body
    };
    add("elastic but feels stiff", feels(elastic, stiff));
    add("stiff but feels elastic", feels(stiff, elastic));
    let calf = only(&[Muscle::Sol, Muscle::Gas]);
    add("elastic Achilles but feels stiff", feels(calf, stiff));
    add("stiff but feels elastic Achilles", feels(stiff, calf));
    for (name, traits) in [
        (
            "damping 0.1",
            Traits {
                damping: 0.1,
                ..first
            },
        ),
        (
            "damping 0.016",
            Traits {
                damping: 0.016,
                ..first
            },
        ),
        (
            "Hill's curve",
            Traits {
                speeds: Speeds::Hill,
                ..first
            },
        ),
        (
            "Hill's curve and damping 0.1",
            Traits {
                speeds: Speeds::Hill,
                damping: 0.1,
                ..first
            },
        ),
        (
            "activation twice as fast",
            Traits {
                slower: 0.5,
                ..first
            },
        ),
        (
            "activation 1.5 times as slow",
            Traits {
                slower: 1.5,
                ..first
            },
        ),
        (
            "same length at 10 %",
            Traits {
                same_at: 0.1,
                ..first
            },
        ),
        (
            "same length at 20 %",
            Traits {
                same_at: 0.2,
                ..first
            },
        ),
        (
            "same length at 40 %",
            Traits {
                same_at: 0.4,
                ..first
            },
        ),
        (
            "same length at 50 %",
            Traits {
                same_at: 0.5,
                ..first
            },
        ),
        (
            "no passive pull",
            Traits {
                passive: 0.0,
                ..first
            },
        ),
        (
            "half the passive pull",
            Traits {
                passive: 0.5,
                ..first
            },
        ),
    ] {
        add(name, Made { traits, ..elastic });
        add(&format!("stiff with {name}"), Made { traits, ..stiff });
    }
    let mut list: Vec<_> = list
        .into_iter()
        .map(|(name, made)| (name, Muscles::Made(made)))
        .collect();
    list.insert(0, ("MuJoCo's muscles".to_owned(), Muscles::MuJoCo));
    list
}

/// The same numbers, each one changed by chance by up to this share. The same `seed` gives the same ones.
fn shaken(numbers: &Numbers, share: f64, seed: u64) -> Numbers {
    let mut numbers = *numbers;
    let mut dice = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15);
    for number in &mut numbers.0 {
        // xorshift
        dice ^= dice << 13;
        dice ^= dice >> 7;
        dice ^= dice << 17;
        let chance = (dice >> 11) as f64 / (1_u64 << 53) as f64;
        *number *= 1.0 + share * (2.0 * chance - 1.0);
    }
    numbers
}

fn study(
    setup: &Setup,
    trials: &[(Trial, Numbers)],
    achilles: f64,
    only: &str,
) -> Result<(), Error> {
    println!("| Change | Passed | Part of the time on the feet |\n| --- | --- | --- |");
    for (name, muscles) in changes(achilles) {
        if !only.split(',').any(|one| name.contains(one)) {
            continue;
        }
        let setup = Setup {
            muscles,
            ..setup.clone()
        };
        let level = setup.person()?;
        let jobs: Vec<Vec<f64>> = (0..trials.len()).map(|i| vec![i as f64]).collect();
        let shares = in_parallel(&jobs, |i| {
            let (trial, numbers) = &trials[i[0] as usize];
            trial.walk(&setup, numbers, &level).map_or(0.0, |walk| {
                walk.fell
                    .map_or(1.0, |time| time.min(trial.seconds - 0.01) / trial.seconds)
            })
        });
        let count = shares.len().max(1) as f64;
        let passed = shares.iter().filter(|share| **share >= 1.0).count() as f64;
        println!(
            "| {name} | {:.0} % | {:.2} |",
            100.0 * passed / count,
            shares.iter().sum::<f64>() / count
        );
    }
    Ok(())
}
