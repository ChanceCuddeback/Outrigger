//! Muscles and tendons, compared with MuJoCo and with what a spring and an energy have to do.

use mujoco_rs::{
    prelude::MjtObjBase,
    wrappers::fun::utility::{mju_muscle_bias, mju_muscle_dynamics, mju_muscle_gain},
};
use outrigger_sim::{
    muscle::{Fiber, Reach, Shape, Speeds, Tendon, Traits, USUAL_PULL, pullers, reach},
    reflex::Muscle,
    world::{Actuator, Blueprint, Error, World},
};

const WALKER: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/models/walker/walker.xml");
const STATES: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/reference/states_level.csv");
/// How long a step of the walker is, in s.
const STEP: f64 = 0.002;

/// Random numbers that are the same each time (xorshift).
struct Dice(u64);

impl Dice {
    fn between(&mut self, low: f64, high: f64) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        low + (high - low) * (self.0 >> 11) as f64 / (1_u64 << 53) as f64
    }
}

fn walker() -> World {
    World::new(&Blueprint::from_file(WALKER).unwrap())
}

/// A muscle of a model.
struct Known {
    muscle: Muscle,
    name: String,
    shape: Shape,
}

/// All 22 muscles of the walker.
fn muscles(world: &World) -> Vec<Known> {
    ["r", "l"]
        .iter()
        .flat_map(|side| Muscle::ALL.map(|muscle| (muscle, format!("{}_{side}", muscle.name()))))
        .map(|(muscle, name)| Known {
            shape: Shape::of(world, world.actuator(&name).unwrap()).unwrap(),
            muscle,
            name,
        })
        .collect()
}

fn index(world: &World, name: &str) -> usize {
    let model = world.mujoco().model();
    model.name_to_id(MjtObjBase::mjOBJ_ACTUATOR, name).unwrap()
}

/// The columns of the recorded walk whose names start like this, row by row.
fn recorded(column: &str) -> Vec<Vec<f64>> {
    let text = std::fs::read_to_string(STATES).unwrap();
    let mut lines = text.lines();
    let wanted: Vec<_> = lines
        .next()
        .unwrap()
        .split(',')
        .map(|name| name.trim_end_matches(|c: char| c.is_ascii_digit()) == column)
        .collect();
    lines
        .map(|line| {
            let row = line.split(',').zip(&wanted);
            row.filter(|(_, wanted)| **wanted)
                .map(|(number, _)| number.parse().unwrap())
                .collect()
        })
        .collect()
}

/// Every length and speed that a muscle had while the person walked.
fn walked(world: &mut World, name: &str) -> Vec<Reach> {
    let actuator = world.actuator(name).unwrap();
    recorded("q")
        .iter()
        .zip(recorded("v"))
        .map(|(q, v)| {
            world.mujoco_mut().qpos_mut().copy_from_slice(q);
            world.mujoco_mut().qvel_mut().copy_from_slice(&v);
            world.refresh();
            reach(world, actuator)
        })
        .collect()
}

fn soleus() -> Shape {
    let world = walker();
    Shape::of(&world, world.actuator("soleus_r").unwrap()).unwrap()
}

/// Length of the whole muscle when a stiff tendon leaves its fibers at this many usual lengths.
fn at(shape: &Shape, fibers: f64) -> f64 {
    shape.tendon_length() + fibers * shape.usual_length()
}

/// A model with one muscle.
fn single(attributes: &str) -> World {
    let xml = format!(
        r#"<mujoco><worldbody><body><joint name="j" type="slide" axis="1 0 0"/><geom size="0.1" mass="3"/></body></worldbody>
        <actuator><motor name="motor" joint="j"/><muscle name="m" joint="j" {attributes}/></actuator></mujoco>"#
    );
    World::new(&Blueprint::from_xml(&xml).unwrap())
}

const ODD: &str = r#"lengthrange="0.2 0.7" range="0.6 1.3" force="-1" scale="321" lmin="0.4" lmax="1.7" vmax="2" fpmax="1.2" fvmax="1.3" timeconst="0.02 0.05" tausmooth="0.3""#;

#[test]
fn with_a_stiff_tendon_it_is_the_muscle_of_mujoco() {
    let walker = walker();
    let odd = single(ODD);
    let mut cases: Vec<_> = muscles(&walker)
        .into_iter()
        .map(|known| (&walker, index(&walker, &known.name), known.shape))
        .collect();
    let muscle = Shape::of(&odd, odd.actuator("m").unwrap()).unwrap();
    cases.push((&odd, index(&odd, "m"), muscle));

    let mut dice = Dice(1);
    let mut worst: f64 = 0.0;
    for (world, i, shape) in cases {
        let model = world.mujoco().model();
        let numbers: [f64; 9] = model.actuator_gainprm()[i][..9].try_into().unwrap();
        let waking: [f64; 3] = model.actuator_dynprm()[i][..3].try_into().unwrap();
        let range = model.actuator_lengthrange()[i];
        let acc0 = model.actuator_acc0()[i];
        for _ in 0..5000 {
            let activation = dice.between(0.0, 1.0);
            let length = at(&shape, dice.between(-0.3, 3.5));
            let speed = dice.between(-15.0, 15.0) * shape.usual_length();
            let excitation = dice.between(-0.2, 1.2);
            let mut fiber = Fiber::new(shape, Tendon::Stiff, length, activation);
            let force = fiber.step(excitation, length, speed, STEP);
            let truth = -activation * mju_muscle_gain(length, speed, &range, acc0, &numbers)
                - mju_muscle_bias(length, &range, acc0, &numbers);
            // Next to 0, a rounded length makes a big share of a tiny force.
            let off = (force - truth).abs() / truth.abs().max(1e-6 * shape.strongest());
            worst = worst.max(off);
            assert!(off < 1e-9, "{force} N instead of {truth} N");
            let truth = activation + STEP * mju_muscle_dynamics(excitation, activation, &waking);
            assert!((fiber.activation() - truth).abs() < 1e-14);
        }
    }
    println!("off by {worst:.1e} at most");
}

/// What fibers do that resist movement a little, see `DAMPING` in the source: 1 % of the strongest pull at the fastest speed.
fn resistance(shape: &Shape, speed: f64) -> f64 {
    0.01 * shape.strongest() * speed / (10.0 * shape.usual_length())
}

/// How hard fibers of this length pull, according to the muscle of MuJoCo.
fn pull(shape: &Shape, fiber: &Fiber, activation: f64) -> f64 {
    let length = shape.tendon_length() + fiber.fiber_length();
    let mut alone = Fiber::new(*shape, Tendon::Stiff, length, activation);
    alone.step(0.0, length, fiber.fiber_speed(), STEP) + resistance(shape, fiber.fiber_speed())
}

#[test]
fn whatever_happens_the_fibers_pull_as_hard_as_the_tendon() {
    let mut dice = Dice(2);
    let mut worst: f64 = 0.0;
    for Known { shape, .. } in muscles(&walker()) {
        for strain in [1e-6, 0.001, 0.033, 0.1, 1.0] {
            let tendon = Tendon::Elastic { strain };
            for _ in 0..100 {
                let mut length = at(&shape, dice.between(0.0, 2.0));
                let activation = dice.between(0.0, 1.0);
                let mut fiber = Fiber::new(shape, tendon, length, activation);
                let off = (fiber.force() - pull(&shape, &fiber, activation)).abs();
                worst = worst.max(off / shape.strongest());
                for _ in 0..20 {
                    // Mostly fast, and now and then somewhere else at once, also where the tendon hangs loose.
                    length = if dice.between(0.0, 1.0) < 0.1 {
                        at(&shape, dice.between(-0.5, 2.5))
                    } else {
                        length + dice.between(-1.0, 1.0) * STEP
                    };
                    let activation = fiber.activation();
                    let force = fiber.step(dice.between(0.0, 1.0), length, 0.0, STEP);
                    assert!(force >= 0.0 && fiber.fiber_length() >= 0.0);
                    let off = (force - pull(&shape, &fiber, activation)).abs();
                    worst = worst.max(off / shape.strongest());
                }
            }
        }
    }
    println!("off by {worst:.1e} of the strongest pull at most");
    assert!(worst < 1e-6, "{worst}");
}

#[test]
fn a_new_muscle_holds_still_and_a_pulled_one_comes_to_rest_at_the_same_force() {
    for Known { shape, muscle, .. } in muscles(&walker()) {
        for fibers in [0.6, 0.8, 1.0, 1.2] {
            let length = at(&shape, fibers);
            let mut still = Fiber::new(shape, Tendon::of(muscle), length, 0.3);
            let force = still.force();
            let mut pulled = Fiber::new(shape, Tendon::of(muscle), at(&shape, 1.3), 0.3);
            for _ in 0..1000 {
                let now = still.step(0.3, length, 0.0, STEP);
                assert!((now - force).abs() < 1e-9 * shape.strongest());
                pulled.step(0.3, length, 0.0, STEP);
            }
            assert!((pulled.force() - force).abs() < 1e-6 * shape.strongest());
        }
    }
}

#[test]
fn at_the_usual_pull_both_tendons_are_equally_long() {
    let mut world = walker();
    let activations = recorded("act");
    let mut worst: f64 = 0.0;
    for Known {
        shape,
        muscle,
        name,
    } in muscles(&world)
    {
        // Exactly at that pull ...
        let usual = Fiber::new(shape, Tendon::of(muscle), at(&shape, 1.0), USUAL_PULL);
        assert!((usual.force() - USUAL_PULL * shape.strongest()).abs() < 1e-9 * shape.strongest());
        assert!((usual.fiber_length() - shape.usual_length()).abs() < 1e-12);
        // ... and about that at every length and activation of a walk, if the muscle holds still there.
        let i = index(&world, &name);
        let reaches = walked(&mut world, &name);
        let squares = reaches.iter().zip(&activations).map(|(reach, row)| {
            let force = |tendon| Fiber::new(shape, tendon, reach.length, row[i]).force();
            ((force(Tendon::of(muscle)) - force(Tendon::Stiff)) / shape.strongest()).powi(2)
        });
        let off = (squares.sum::<f64>() / reaches.len() as f64).sqrt();
        println!("{name}: {:.1} % of the strongest pull", 100.0 * off);
        worst = worst.max(off);
    }
    assert!(worst < 0.05, "{worst}");
}

#[test]
fn the_tendon_stretches_as_much_as_it_was_told_to() {
    let shape = soleus();
    for strain in [0.033, 0.1] {
        let tendon = Tendon::Elastic { strain };
        let long = |fiber: &Fiber, length: f64| length - fiber.fiber_length();
        // Relaxed fibers that are not stretched leave the tendon taut, but do not pull.
        let length = at(&shape, 0.8);
        let relaxed = Fiber::new(shape, tendon, length, 0.0);
        assert!(relaxed.force().abs() < 1e-9);
        let slack = long(&relaxed, length);
        // Stretched, they pull as hard as they ever can without a nerve.
        let (mut low, mut high) = (at(&shape, 1.0), at(&shape, 4.0));
        for _ in 0..60 {
            let length = f64::midpoint(low, high);
            if Fiber::new(shape, tendon, length, 0.0).force() < shape.strongest() {
                low = length;
            } else {
                high = length;
            }
        }
        let strong = long(&Fiber::new(shape, tendon, low, 0.0), low);
        assert!((strong / slack - 1.0 - strain).abs() < 1e-9);
    }
}

#[test]
fn the_smaller_the_stretch_the_more_it_is_the_muscle_of_mujoco() {
    let shape = soleus();
    let off = |tendon| {
        let length = |t: f64| at(&shape, 0.9 + 0.2 * (6.0 * t).sin());
        let start = length(-STEP);
        let mut elastic = Fiber::new(shape, tendon, start, 0.3);
        let mut stiff = Fiber::new(shape, Tendon::Stiff, start, 0.3);
        let mut worst: f64 = 0.0;
        for step in 0..1000 {
            let time = f64::from(step) * STEP;
            let excitation = 0.4 + 0.3 * (9.0 * time).sin();
            // As in MuJoCo, where the new places come from the new speeds.
            let speed = (length(time) - length(time - STEP)) / STEP;
            let truth =
                stiff.step(excitation, length(time), speed, STEP) + resistance(&shape, speed);
            let force = elastic.step(excitation, length(time), speed, STEP);
            if step > 100 {
                worst = worst.max((force - truth).abs() / shape.strongest());
            }
        }
        worst
    };
    let errors = [1e-2, 1e-3, 1e-4, 1e-5].map(|strain| off(Tendon::Elastic { strain }));
    println!("{errors:?}");
    for pair in errors.windows(2) {
        assert!((8.0..12.0).contains(&(pair[0] / pair[1])), "{errors:?}");
    }
    assert!(errors[3] < 1e-4);
    assert!(off(Tendon::Stiff) < 0.01);
}

/// Work and energy in J of a calf that gets moved and excited for a second.
struct Balance {
    /// What pulled at the muscle did.
    done: f64,
    /// What the fibers took up.
    fibers: f64,
    /// What the tendon took up, from its force and its length.
    tendon: f64,
    /// What the tendon says that it has more than at the start.
    stored: f64,
    /// The most that it ever had.
    most: f64,
}

fn balance(steps: u32, excitation: impl Fn(f64) -> f64, fibers: impl Fn(f64) -> f64) -> Balance {
    let shape = soleus();
    let seconds = 1.0 / f64::from(steps);
    let start = at(&shape, fibers(0.0));
    let mut fiber = Fiber::new(shape, Tendon::of(Muscle::Sol), start, excitation(0.0));
    let first = fiber;
    let mut all = Balance {
        done: 0.0,
        fibers: 0.0,
        tendon: 0.0,
        stored: 0.0,
        most: 0.0,
    };
    let mut length = start;
    for step in 0..steps {
        let time = f64::from(step) * seconds;
        let next = at(&shape, fibers(time + seconds));
        let before = fiber;
        fiber.step(excitation(time), next, 0.0, seconds);
        let force = f64::midpoint(before.force(), fiber.force());
        let longer = fiber.fiber_length() - before.fiber_length();
        all.done += force * (next - length);
        all.fibers += force * longer;
        all.tendon += force * (next - length - longer);
        all.most = all.most.max(fiber.tendon_energy());
        // Power is what happens in a step.
        let given = (fiber.fiber_power() + fiber.tendon_power()) * seconds;
        assert!((given + fiber.force() * (next - length)).abs() < 1e-9);
        assert!((fiber.fiber_power() * seconds + fiber.force() * longer).abs() < 1e-9);
        length = next;
    }
    all.stored = fiber.tendon_energy() - first.tendon_energy();
    all
}

#[test]
fn no_energy_appears_or_gets_lost() {
    let run = |steps| {
        let all = balance(
            steps,
            |t| 0.4 + 0.35 * (9.0 * t).sin(),
            |t| 0.8 + 0.2 * (7.0 * t).sin(),
        );
        println!(
            "{steps} steps: {:.3} J done, {:.3} J to the fibers, {:.3} J stored, {:.1} J at most",
            all.done, all.fibers, all.stored, all.most
        );
        assert!(all.most > 5.0);
        assert!(all.stored.abs() > 1.0);
        (all.done - all.fibers - all.stored).abs()
    };
    let (coarse, fine) = (run(500), run(1000));
    println!("off by {coarse:.1e} J with 2 ms and {fine:.1e} J with 1 ms");
    assert!(coarse < 0.01);
    assert!(fine < 0.35 * coarse);
}

#[test]
fn a_stretched_tendon_gives_everything_back() {
    let there = |t: f64| 1.0 + 0.8 * (std::f64::consts::PI * t).sin().powi(2);
    let all = balance(5000, |_| 0.0, there);
    println!(
        "{:.2} J stored at most, {:.1e} J left, {:.2} J lost in the fibers",
        all.most, all.stored, all.fibers
    );
    assert!(all.most > 5.0);
    assert!(all.stored.abs() < 1e-3 * all.most && all.tendon.abs() < 1e-3 * all.most);
    // Fibers are springs too if they are relaxed, except that they resist a little. They never give more than they got.
    assert!(all.done > 0.0 && all.done < 0.1 * all.most);
}

/// The force of a calf at the end of a busy half second, with steps of this many s.
fn busy(shape: Shape, tendon: Tendon, seconds: f64) -> f64 {
    let length = |t: f64| at(&shape, 0.8 + 0.2 * (8.0 * t).sin());
    let mut fiber = Fiber::new(shape, tendon, length(0.0), 0.1);
    let steps = (0.5 / seconds).round() as u32;
    for step in 1..=steps {
        let time = f64::from(step) * seconds;
        fiber.step(0.5 + 0.4 * (10.0 * time).sin(), length(time), 0.0, seconds);
    }
    fiber.force()
}

#[test]
fn half_the_step_makes_half_the_error() {
    let shape = soleus();
    let tendon = Tendon::of(Muscle::Sol);
    let truth = busy(shape, tendon, STEP / 1024.0);
    let errors = [1.0, 2.0, 4.0, 8.0].map(|n| (busy(shape, tendon, STEP / n) - truth).abs());
    println!("{errors:.2?} N of {truth:.0} N");
    for pair in errors.windows(2) {
        assert!((1.7..2.3).contains(&(pair[0] / pair[1])), "{errors:?}");
    }
    assert!(errors[0] < 0.02 * truth);
}

#[test]
fn all_muscles_stay_calm_at_one_meter_per_second() {
    // Back and forth over 6 cm, 1 m/s all the time.
    let place = |time: f64| (time.rem_euclid(0.12) - 0.06).abs();
    let mut worst: f64 = 0.0;
    for Known {
        shape,
        muscle,
        name,
    } in muscles(&walker())
    {
        for excitation in [0.01, 0.3, 1.0] {
            // From where the stiff tendon would hang loose to stretched fibers.
            let run = |finer: u32| {
                let seconds = STEP / f64::from(finer);
                let length = |time| at(&shape, 1.1) - place(time);
                let mut fiber = Fiber::new(shape, Tendon::of(muscle), length(0.0), excitation);
                let mut forces = Vec::new();
                for step in 1..=250 * finer {
                    let time = f64::from(step) * seconds;
                    let force = fiber.step(excitation, length(time), 0.0, seconds);
                    if step % finer == 0 {
                        forces.push(force / shape.strongest());
                    }
                }
                // And then it stops.
                for _ in 0..1000 * finer {
                    fiber.step(excitation, length(0.0), 0.0, seconds);
                }
                let still = Fiber::new(shape, Tendon::of(muscle), length(0.0), excitation);
                assert!((fiber.force() - still.force()).abs() < 1e-3 * shape.strongest());
                forces
            };
            let (coarse, fine) = (run(1), run(50));
            let mut most: f64 = 0.0;
            for (i, (a, b)) in coarse.iter().zip(&fine).enumerate() {
                // Right after it turns around, the force jumps, and nothing can be exact.
                let since = (i + 1) % 30;
                if since > 5 {
                    most = most.max((a - b).abs());
                }
                assert!((0.0..2.5).contains(a));
            }
            println!("{name} at {excitation}: {:.1} %", 100.0 * most);
            worst = worst.max(most);
        }
    }
    println!("{:.1} % of the strongest pull at most", 100.0 * worst);
    assert!(worst < 0.08);
}

#[test]
fn nonsense_changes_nothing() {
    let shape = soleus();
    let length = at(&shape, 0.9);
    for tendon in [Tendon::Stiff, Tendon::of(Muscle::Sol)] {
        let mut fiber = Fiber::new(shape, tendon, length, 0.5);
        fiber.step(0.7, length, 0.1, STEP);
        let before = fiber;
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 1e300, -1e300] {
            assert_eq!(fiber.step(0.5, bad, 0.0, STEP), before.force());
            assert_eq!(fiber.step(0.5, length, bad, STEP), before.force());
            assert_eq!(fiber.step(0.5, length, 0.0, bad), before.force());
            if !bad.is_finite() {
                assert_eq!(fiber.step(bad, length, 0.0, STEP), before.force());
            }
        }
        for bad in [0.0, -STEP, 1e-300] {
            assert_eq!(fiber.step(0.5, length, 0.0, bad), before.force());
        }
        assert_eq!(fiber, before);
    }
    let all = [
        f64::NAN,
        f64::INFINITY,
        -1e300,
        -1e3,
        -1.0,
        0.0,
        1e-300,
        0.3,
        1.0,
        1e3,
        1e300,
    ];
    for a in all {
        for b in all {
            for strain in all {
                let mut fiber = Fiber::new(shape, Tendon::Elastic { strain }, a, b);
                for c in all {
                    for d in [1e-9, STEP, 1.0] {
                        let force = fiber.step(c, b, a, d);
                        assert!(force.is_finite() && force >= 0.0);
                        assert!((0.0..=1.0).contains(&fiber.activation()));
                        assert!(
                            fiber.fiber_length().is_finite() && fiber.fiber_speed().is_finite()
                        );
                        assert!(fiber.tendon_energy() >= 0.0 && fiber.tendon_energy().is_finite());
                        assert!(
                            fiber.fiber_power().is_finite() && fiber.tendon_power().is_finite()
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn only_muscles_have_the_shape_of_a_muscle() {
    let shape = |attributes: &str, name: &str| {
        let world = single(attributes);
        let actuator = world.actuator(name).unwrap();
        Shape::of(&world, actuator)
    };
    let good = r#"lengthrange="0.2 0.7""#;
    assert!(shape(good, "m").is_ok());
    for (attributes, name) in [
        (good, "motor"),
        (r#"lengthrange="0.2 0.7" fvmax="0.5""#, "m"),
        (r#"lengthrange="0.2 0.7" forcerange="-10 0""#, "m"),
    ] {
        let answer = shape(attributes, name);
        assert!(matches!(answer, Err(Error::Input(_))), "{attributes}");
    }
}

#[test]
fn pullers_change_the_muscles_and_nothing_else() {
    let before = Blueprint::from_file(WALKER).unwrap();
    let after = Blueprint::from_file_with(WALKER, |xml| pullers(&xml)).unwrap();
    let (before, after) = (before.model(), after.model());
    assert_eq!((before.ffi().na, after.ffi().na), (22, 0));
    assert_eq!(before.actuator_trnid(), after.actuator_trnid());
    assert_eq!(before.actuator_gear(), after.actuator_gear());
    assert_eq!(before.tendon_lengthspring(), after.tendon_lengthspring());
    assert_eq!(before.body_mass(), after.body_mass());
    assert_eq!(before.key_qpos(), after.key_qpos());
    assert_eq!(after.ffi().nkey, 5);
    for i in 0..before.ffi().nactuator as usize {
        let name = before.id_to_name(MjtObjBase::mjOBJ_ACTUATOR, i);
        assert_eq!(name, after.id_to_name(MjtObjBase::mjOBJ_ACTUATOR, i));
        assert_eq!(
            after.actuator_ctrllimited()[i],
            name.unwrap().starts_with("Exo")
        );
    }
}

#[test]
fn pullers_find_muscles_however_they_are_written() {
    let xml = r#"<?xml version="1.0"?><!-- <actuator><muscle name="not me"/> --><mujoco>
      <default><default class="m"><default class="inner"><general gear="2"/></default><general dyntype="muscle" gaintype="muscle" biastype="muscle"/></default></default>
      <worldbody><body><joint name="j" type="slide"/><geom name="a > b" size="1"/></body></worldbody>
      <actuator>
        <muscle name='a "quoted" one' joint="j" lengthrange="0 1" force="5"></muscle>
        <general name="class" class="inner" joint="j" lengthrange="0 1"/><!-- <muscle/> -->
        <general name="own" dyntype = "muscle" gaintype="muscle" biastype="muscle" joint="j" lengthrange="0 1"/>
        <general name="filter" class="m" dyntype="filter" gaintype="fixed" biastype="none" joint="j"/>
        <motor name="motor" joint="j" ctrlrange="-3 3"/>
      </actuator>
      <keyframe><key name="k" qpos="0.5"/></keyframe></mujoco>"#;
    let text = pullers(xml).unwrap();
    let mut world = World::new(&Blueprint::from_xml(&text).unwrap());
    assert_eq!(world.mujoco().model().ffi().na, 1);
    for (name, gear) in [(r#"a "quoted" one"#, 1.0), ("class", 2.0), ("own", 1.0)] {
        let actuator = world.actuator(name).unwrap();
        world.command(actuator, -1234.5);
        world.refresh();
        assert_eq!(world.force(actuator), -1234.5);
        let joint = world.joint("j").unwrap();
        assert_eq!(world.actuated(joint), -1234.5 * gear);
        world.command(actuator, 0.0);
    }
    assert_eq!(world.mujoco().model().key_qpos(), [0.5]);

    // Activations of keyframes have nowhere to go.
    let one = r#"<mujoco><worldbody><body><joint name="j" type="slide"/><geom size="1"/></body></worldbody>
      <actuator><muscle joint="j" lengthrange="0 1"/></actuator><keyframe><key qpos="1" act="0.5"/></keyframe></mujoco>"#;
    Blueprint::from_xml(one).unwrap();
    Blueprint::from_xml(&pullers(one).unwrap()).unwrap();

    for bad in [
        "",
        "<mujoco/>",
        "<actuator><muscle name=\"a/></actuator>",
        "<",
        "<!-- ",
        "<muscle a>",
        "<a b=c>",
        "<ä ü='",
        "</",
    ] {
        assert!(matches!(pullers(bad), Err(Error::Input(_))), "{bad}");
    }
}

#[test]
#[ignore = "takes the time, and only means something with --release"]
fn how_long_a_step_takes() {
    let known = muscles(&walker());
    for elastic in [false, true] {
        let mut fibers: Vec<_> = known
            .iter()
            .map(|Known { shape, muscle, .. }| {
                let tendon = if elastic {
                    Tendon::of(*muscle)
                } else {
                    Tendon::Stiff
                };
                (*shape, Fiber::new(*shape, tendon, at(shape, 0.9), 0.3))
            })
            .collect();
        let start = std::time::Instant::now();
        let mut sum = 0.0;
        for step in 0..20_000 {
            let time = f64::from(step) * STEP;
            let (sine, cosine) = (7.0 * time).sin_cos();
            for (shape, fiber) in &mut fibers {
                let length = at(shape, 0.9 + 0.2 * sine);
                let speed = 1.4 * cosine * shape.usual_length();
                sum += fiber.step(0.4 + 0.3 * cosine, length, speed, STEP);
            }
        }
        let each = start.elapsed().as_nanos() as f64 / (20_000.0 * 22.0);
        println!("elastic: {elastic}, {each:.0} ns per step of a fiber ({sum:.0})");
    }
}

/// The walker without muscles of its own, and one of ours for each.
struct Person {
    world: World,
    /// In the order of [`muscles`].
    fibers: Vec<(Actuator, Fiber)>,
}

impl Person {
    /// `tendon` says what each muscle gets, `keyframe` is where they start, and `seconds` is how long a step takes.
    fn new(tendon: impl Fn(Muscle) -> Tendon, keyframe: &str, seconds: f64) -> Self {
        let mut blueprint = Blueprint::from_file_with(WALKER, |xml| pullers(&xml)).unwrap();
        blueprint.model_mut().opt_mut().timestep = seconds;
        let mut world = World::new(&blueprint);
        let model = world.mujoco().model();
        let start = model.name_to_id(MjtObjBase::mjOBJ_KEY, keyframe).unwrap();
        world.mujoco_mut().reset_keyframe(start).unwrap();
        world.refresh();
        let known = muscles(&walker()).into_iter();
        let fibers = known
            .map(|known| {
                let actuator = world.actuator(&known.name).unwrap();
                let length = reach(&world, actuator).length;
                let fiber = Fiber::new(known.shape, tendon(known.muscle), length, 0.0);
                (actuator, fiber)
            })
            .collect();
        Self { world, fibers }
    }

    fn step(&mut self, excitation: impl Fn(usize) -> f64) {
        self.world.mujoco_mut().step1();
        let seconds = self.world.time_step();
        for (i, (actuator, fiber)) in self.fibers.iter_mut().enumerate() {
            let now = reach(&self.world, *actuator);
            let force = fiber.step(excitation(i), now.length, now.speed, seconds);
            self.world.command(*actuator, -force);
        }
        self.world.mujoco_mut().step2();
    }
}

/// Where a muscle of [`muscles`] is in the recorded `ctrl`.
fn columns() -> Vec<usize> {
    let world = walker();
    let known = muscles(&world);
    known
        .iter()
        .map(|known| index(&world, &known.name))
        .collect()
}

#[test]
fn the_walker_moves_the_same_with_our_muscles() {
    let mut theirs = walker();
    let model = theirs.mujoco().model();
    let start = model
        .name_to_id(MjtObjBase::mjOBJ_KEY, "walk_left")
        .unwrap();
    theirs.mujoco_mut().reset_keyframe(start).unwrap();
    let mut ours = Person::new(|_| Tendon::Stiff, "walk_left", STEP);
    assert_eq!(ours.world.mujoco().model().ffi().na, 0);
    let (excitations, columns) = (recorded("ctrl"), columns());
    let mut touched = 0;
    let mut worst: f64 = 0.0;
    for step in 0..250 {
        let excitation = |i: usize| excitations[step / 10][columns[i]];
        for (i, (actuator, _)) in ours.fibers.iter().enumerate() {
            theirs.command(*actuator, excitation(i));
        }
        ours.step(excitation);
        theirs.step().unwrap();
        touched += theirs.mujoco().contact().len();
        let places = theirs.mujoco().qpos().iter();
        for (truth, place) in places.zip(ours.world.mujoco().qpos()) {
            worst = worst.max((truth - place).abs());
        }
    }
    println!("off by {worst:.1e} m or rad after 0.5 s, {touched} contacts");
    assert!(touched > 100);
    assert!(worst < 1e-9, "{worst}");
}

/// The force of the left calf in N every 2 ms while the walker does 0.3 s, which is most of the time that this foot is on the ground.
fn left_calf(tendon: impl Fn(Muscle) -> Tendon, finer: usize) -> Vec<f64> {
    let mut person = Person::new(tendon, "walk_left", STEP / finer as f64);
    let (excitations, columns) = (recorded("ctrl"), columns());
    let known = muscles(&walker());
    let calf = known.iter().position(|known| known.name == "soleus_l");
    (0..150)
        .map(|step| {
            for _ in 0..finer {
                person.step(|i| excitations[step / 10][columns[i]]);
            }
            person.fibers[calf.unwrap()].1.force()
        })
        .collect()
}

#[test]
fn elastic_tendons_need_no_smaller_steps() {
    let off = |tendon: fn(Muscle) -> Tendon| {
        let (coarse, fine) = (left_calf(tendon, 1), left_calf(tendon, 8));
        let most = fine.iter().copied().fold(0.0, f64::max);
        let off = coarse.iter().zip(&fine).map(|(a, b)| (a - b).abs());
        let off = off.fold(0.0, f64::max);
        println!("off by {off:.0} N of {most:.0} N");
        off / most
    };
    let (stiff, elastic) = (off(|_| Tendon::Stiff), off(Tendon::of));
    assert!(elastic < 0.06 && elastic < stiff, "{elastic} {stiff}");
}

#[test]
fn a_person_who_tenses_everything_holds_still() {
    // Light feet on strong springs swing fast, and a step must not be too long for that. With stiff tendons, the toes tremble here, also in
    // MuJoCo itself.
    let tendons: [fn(Muscle) -> Tendon; 3] = [
        Tendon::of,
        |_| Tendon::Elastic { strain: 0.033 },
        |_| Tendon::Elastic { strain: 0.01 },
    ];
    for tendon in tendons {
        let mut person = Person::new(tendon, "stand", STEP);
        // High up, so that the floor does not help.
        person.world.mujoco_mut().qpos_mut()[1] += 10.0;
        for _ in 0..500 {
            person.step(|_| 1.0);
        }
        // Without how fast they fall.
        let speeds = person.world.mujoco().qvel()[2..].iter();
        let fastest = speeds.fold(0.0, |most: f64, speed| most.max(speed.abs()));
        println!("{fastest:.3} rad/s or m/s");
        assert!(fastest < 0.1);
    }
}

/// The force of active fibers alone at a speed in shares of the fastest, as a share of the strongest pull. At the usual length, nothing is passive.
fn at_speed(shape: Shape, speed: f64) -> f64 {
    let length = at(&shape, 1.0);
    let mut fiber = Fiber::new(shape, Tendon::Stiff, length, 1.0);
    // The walker's muscles shorten by at most 10 usual lengths per s.
    fiber.step(1.0, length, speed * 10.0 * shape.usual_length(), STEP) / shape.strongest()
}

#[test]
fn hills_curve_is_that_of_hill() {
    let hill = Traits {
        speeds: Speeds::Hill,
        ..Traits::default()
    };
    let shape = soleus().with(hill).unwrap();
    let pull = |speed| at_speed(shape, speed);
    assert!((pull(0.0) - 1.0).abs() < 1e-12);
    assert!(pull(-1.0).abs() < 1e-12 && pull(-2.0).abs() < 1e-12);
    // Hill: (F + a)(v + b) = (1 + a) b with a = b = 1/5, wherever fibers get shorter.
    for speed in [0.05, 0.2, 0.5, 0.9] {
        let hyperbola = (pull(-speed) + 0.2) * (speed + 0.2);
        assert!((hyperbola - 0.24).abs() < 1e-12, "{speed}");
    }
    // Half of the pull is left at a seventh of the fastest.
    assert!((pull(-1.0 / 7.0) - 0.5).abs() < 1e-12);
    // Close to standstill it is three times as steep as the one of MuJoCo.
    let slope = |shape| (1.0 - at_speed(shape, -1e-6)) / 1e-6;
    assert!((slope(shape) - 6.0).abs() < 1e-3 && (slope(soleus()) - 2.0).abs() < 1e-3);
    // Stretched fibers pull harder and harder, up to 1.4 times in this model.
    let braking: Vec<f64> = (0..20).map(|i| pull(f64::from(i) * 0.05)).collect();
    assert!(
        braking
            .windows(2)
            .all(|pair| pair[0] < pair[1] && pair[1] < 1.4)
    );
    assert!((pull(1.0) - 1.4).abs() < 1e-12 && (pull(5.0) - 1.4).abs() < 1e-12);
}

#[test]
fn with_other_traits_the_fibers_still_pull_as_hard_as_the_tendon() {
    let mut dice = Dice(5);
    for speeds in [Speeds::MuJoCo, Speeds::Hill] {
        for damping in [0.01, 0.1] {
            let traits = Traits {
                speeds,
                damping,
                slower: 1.5,
                passive: 0.5,
                same_at: 0.15,
            };
            for Known { shape, muscle, .. } in muscles(&walker()) {
                let shape = shape.with(traits).unwrap();
                let mut length = at(&shape, 0.9);
                let mut fiber = Fiber::new(shape, Tendon::of(muscle), length, 0.2);
                for _ in 0..200 {
                    length += dice.between(-1.0, 1.0) * STEP;
                    let activation = fiber.activation();
                    let force = fiber.step(dice.between(0.0, 1.0), length, 0.0, STEP);
                    let own = shape.tendon_length() + fiber.fiber_length();
                    let speed = fiber.fiber_speed();
                    let mut alone = Fiber::new(shape, Tendon::Stiff, own, activation);
                    let pull = alone.step(0.0, own, speed, STEP)
                        + damping * shape.strongest() * speed / (10.0 * shape.usual_length());
                    assert!(
                        (force - pull).abs() < 1e-6 * shape.strongest(),
                        "{muscle:?}"
                    );
                }
            }
        }
    }
}

#[test]
fn both_tendons_are_equally_long_where_the_traits_say_so() {
    for same_at in [0.1, 0.5] {
        let shape = soleus()
            .with(Traits {
                same_at,
                ..Traits::default()
            })
            .unwrap();
        let fiber = Fiber::new(shape, Tendon::of(Muscle::Sol), at(&shape, 1.0), same_at);
        assert!((fiber.force() - same_at * shape.strongest()).abs() < 1e-9 * shape.strongest());
        assert!((fiber.fiber_length() - shape.usual_length()).abs() < 1e-12);
    }
}

#[test]
fn slower_muscles_take_so_many_times_as_long() {
    let traits = Traits {
        slower: 2.0,
        ..Traits::default()
    };
    let (usual, slow) = (soleus(), soleus().with(traits).unwrap());
    let run = |shape: Shape, steps: usize, seconds: f64| {
        let length = at(&shape, 1.0);
        let mut fiber = Fiber::new(shape, Tendon::Stiff, length, 0.1);
        for _ in 0..steps {
            fiber.step(0.7, length, 0.0, seconds);
        }
        fiber.activation()
    };
    // The same in steps that are twice as long.
    assert!((run(usual, 10, 0.001) - run(slow, 10, 0.002)).abs() < 1e-12);
    assert!(run(slow, 10, 0.001) < run(usual, 10, 0.001) - 0.05);
}

#[test]
fn traits_that_make_no_sense_are_refused() {
    let first = Traits::MUJOCO;
    assert_eq!(soleus().with(first).unwrap(), soleus());
    for traits in [
        Traits {
            damping: 0.0,
            ..first
        },
        Traits {
            damping: f64::NAN,
            ..first
        },
        Traits {
            same_at: 0.0,
            ..first
        },
        Traits {
            same_at: 1.0,
            ..first
        },
        Traits {
            slower: 0.0,
            ..first
        },
        Traits {
            slower: f64::INFINITY,
            ..first
        },
        Traits {
            passive: -1.0,
            ..first
        },
        Traits {
            passive: f64::NAN,
            ..first
        },
    ] {
        assert!(soleus().with(traits).is_err(), "{traits:?}");
    }
}
