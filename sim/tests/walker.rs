//! The walker, compared with MyoAssist's in Python on the same version of MuJoCo. `tools/record.py` recorded what that one does.

use std::collections::HashMap;
use std::path::Path;

use mujoco_rs::prelude::MjtObjBase;
use outrigger_ankle::MOTOR;
use outrigger_sim::exo::{Exo, Off, Readings};
use outrigger_sim::reflex::{Drive, LegSenses, Muscle, Senses};
use outrigger_sim::sensors::Sensors;
use outrigger_sim::walker::{Device, Numbers, Person, Row, Settings, Walker, model};
use outrigger_sim::world::{Blueprint, Error};
use outrigger_sim::{PerSide, Side};

const NAMES: [&str; 4] = ["tutorial", "level", "slow", "up"];
/// The muscles of a leg in the order of the model.
const ORDER: [&str; 11] = [
    "hamstrings",
    "bifemsh",
    "edl",
    "fdl",
    "glutmax",
    "iliopsoas",
    "rectfem",
    "vasti",
    "gastroc",
    "soleus",
    "tibant",
];

fn home() -> &'static Path {
    Path::new(env!("CARGO_MANIFEST_DIR"))
}

fn walker(name: &str) -> Walker {
    let (file, settings) = match name {
        "tutorial" => (
            home().join("walkers/tutorial.txt"),
            Settings {
                device: Device::TUTORIAL,
                ..Settings::default()
            },
        ),
        name => (
            home().join(format!("../python/bench/walkers/{name}.txt")),
            Settings {
                slope: if name == "up" {
                    2_f64.to_radians()
                } else {
                    0.0
                },
                ..Settings::default()
            },
        ),
    };
    let person = Person::from(Blueprint::from_file(model()).unwrap());
    Walker::new(&person, &Numbers::read(file).unwrap(), &settings).unwrap()
}

/// A recording: the names of its columns, and its rows.
struct Table {
    columns: HashMap<String, usize>,
    rows: Vec<Vec<String>>,
}

impl Table {
    fn read(name: &str) -> Self {
        let text = std::fs::read_to_string(home().join("reference").join(name)).unwrap();
        let mut rows = text
            .lines()
            .map(|line| line.split(',').map(str::to_owned).collect::<Vec<_>>());
        let columns = rows.next().unwrap();
        Self {
            columns: columns.into_iter().zip(0..).collect(),
            rows: rows.collect(),
        }
    }

    fn get(&self, row: usize, column: &str) -> f64 {
        self.rows[row][self.columns[column]].parse().unwrap()
    }

    /// The columns `{prefix}0`, `{prefix}1` and so on.
    fn all(&self, row: usize, prefix: &str) -> Vec<f64> {
        (0..)
            .map_while(|i| self.columns.get(&format!("{prefix}{i}")))
            .map(|column| self.rows[row][*column].parse().unwrap())
            .collect()
    }
}

/// The largest difference between two lists, with nothing smaller than 1 counting as large.
fn apart(ours: &[f64], theirs: &[f64]) -> f64 {
    assert_eq!(ours.len(), theirs.len());
    ours.iter()
        .zip(theirs)
        .map(|(a, b)| (a - b).abs() / b.abs().max(1.0))
        .fold(0.0, worse)
}

/// The larger one. NaN is the worst.
fn worse(a: f64, b: f64) -> f64 {
    if a.is_nan() || a > b { a } else { b }
}

/// What the muscles got in the recording.
fn recorded_drive(states: &Table, row: usize) -> Drive {
    let excitations = states.all(row, "ctrl");
    PerSide::new(|side| {
        Muscle::ALL.map(|muscle| {
            let place = ORDER
                .iter()
                .position(|name| *name == muscle.name())
                .unwrap();
            excitations[place + if side == Side::Left { 11 } else { 0 }]
        })
    })
}

fn state_apart(walker: &Walker, states: &Table, row: usize) -> f64 {
    let data = walker.world().mujoco();
    [
        apart(&[data.time()], &[states.get(row, "time")]),
        apart(data.qpos(), &states.all(row, "q")),
        apart(data.qvel(), &states.all(row, "v")),
        apart(data.act(), &states.all(row, "act")),
        apart(data.actuator_force(), &states.all(row, "force")),
    ]
    .into_iter()
    .fold(0.0, worse)
}

#[test]
fn it_moves_like_the_one_in_python() {
    for name in NAMES {
        let states = Table::read(&format!("states_{name}.csv"));
        let mut walker = walker(name);
        let mut most = state_apart(&walker, &states, 0);
        println!("{name}: {most:e} at the start");
        for row in 1..states.rows.len() {
            walker
                .step_with(&recorded_drive(&states, row), &mut Off)
                .unwrap();
            most = worse(most, state_apart(&walker, &states, row));
        }
        println!("{name}: {most:e}");
        assert!(most < 1e-6, "{name}: {most:e}");
    }
}

/// What the reflexes got in the recording.
fn recorded_senses(table: &Table, row: usize) -> Senses {
    let get = |column: &str| table.get(row, column);
    Senses {
        lean: get("theta"),
        lean_rate: get("dtheta"),
        pelvis: get("pelvis_x"),
        pelvis_speed: get("pelvis_vx"),
        legs: PerSide::new(|side| {
            let get = |column: &str| table.get(row, &format!("{}_{column}", side.letter()));
            let mut force = [0.0; 11];
            for muscle in FELT {
                force[muscle as usize] = get(&format!("F_{}", short(muscle)));
            }
            LegSenses {
                other_ankle: get("talus_contra_x"),
                other_ankle_speed: get("talus_contra_vx"),
                load: get("load_ipsi"),
                other_load: get("load_contra"),
                hip: get("phi_hip"),
                knee: get("phi_knee"),
                ankle: get("phi_ankle"),
                toes: get("phi_mtp"),
                hip_rate: get("dphi_hip"),
                knee_rate: get("dphi_knee"),
                force,
            }
        }),
    }
}

/// The muscles whose force MyoAssist feels.
const FELT: [Muscle; 6] = [
    Muscle::Glu,
    Muscle::Vas,
    Muscle::Sol,
    Muscle::Gas,
    Muscle::Ham,
    Muscle::Fdl,
];

fn short(muscle: Muscle) -> String {
    format!("{muscle:?}").to_uppercase()
}

fn numbers(senses: &Senses) -> Vec<f64> {
    let mut all = vec![
        senses.lean,
        senses.lean_rate,
        senses.pelvis,
        senses.pelvis_speed,
    ];
    for side in Side::BOTH {
        let leg = &senses.legs[side];
        all.extend([
            leg.other_ankle,
            leg.other_ankle_speed,
            leg.load,
            leg.other_load,
            leg.hip,
            leg.knee,
            leg.ankle,
            leg.toes,
            leg.hip_rate,
            leg.knee_rate,
        ]);
        all.extend(FELT.map(|muscle| leg.force[muscle as usize]));
    }
    all
}

#[test]
fn the_nerves_feel_the_same_as_in_python() {
    for name in NAMES {
        let table = Table::read(&format!("reflexes_{name}.csv"));
        let mut walker = walker(name);
        let mut most = 0.0_f64;
        for row in 0..table.rows.len() {
            let off = apart(
                &numbers(&walker.senses()),
                &numbers(&recorded_senses(&table, row)),
            );
            most = most.max(off);
            assert!(off < 1e-9, "{name}: {off:e} in row {row}");
            let drive = PerSide::new(|side| {
                Muscle::ALL.map(|muscle| {
                    table.get(row, &format!("{}_stim_{}", side.letter(), short(muscle)))
                })
            });
            walker.step_with(&drive, &mut Off).unwrap();
        }
        println!("{name}: {most:e}, {} steps", table.rows.len());
    }
}

#[test]
fn whole_walks_are_like_those_in_python() {
    let text = std::fs::read_to_string(home().join("reference/walks.csv")).unwrap();
    for line in text.lines().skip(1) {
        let row: Vec<&str> = line.split(',').collect();
        let (name, fell, footsteps) = (row[0], row[1].parse::<f64>().ok(), row[4]);
        let number = |i: usize| row[i].parse::<f64>().unwrap();
        let mut one = walker(name);
        assert!((one.weight() - number(5)).abs() < 1e-9);
        if let Some(fell) = fell {
            // Python tells when the last step of the physics began, and this when it ended.
            let walk = one.walk(&mut Off, 20.0).unwrap();
            assert!((walk.fell.unwrap() - fell - 0.002).abs() < 1e-9);
            assert_eq!(walk.footsteps.to_string(), footsteps);
            // If it falls too early for averages of what comes after the first steps, they are those of all of it.
            let begins = if fell > 3.0 { 3.0 } else { 0.0 };
            assert!((walk.speed - speed(&walk.rows, begins)).abs() < 1e-9);
            assert!(walk.effort > 0.0 && walk.calf > 0.0);
            continue;
        }
        // Python leaves out the first 300 steps of the muscles when it averages the effort. Those are 6 s.
        let start = one.walk(&mut Off, 6.0).unwrap();
        let rest = one.walk(&mut Off, 14.0).unwrap();
        assert_eq!((start.fell, rest.fell), (None, None));
        assert_eq!((start.footsteps + rest.footsteps).to_string(), footsteps);
        // Uphill it walks on the edge, and there differences in the last digits grow within 20 s.
        let within = if name == "up" { 1e-2 } else { 1e-7 };
        assert!(
            (rest.effort - number(3)).abs() < within * number(3),
            "{name}"
        );
        assert!((start.speed - speed(&start.rows, 3.0)).abs() < 1e-9);
        let rows = [start.rows, rest.rows].concat();
        assert_eq!(rows.len(), 10_000);
        assert!((speed(&rows, 3.0) - number(2)).abs() < within, "{name}");
    }
}

#[test]
fn it_falls_when_the_one_in_python_falls() {
    // `python/bench` on MuJoCo 3.17 says 3.058 s, which is when the last step of the physics began. The pelvis is at 0.6448 m then.
    let walk = walker("fast").walk(&mut Off, 20.0).unwrap();
    assert!((walk.fell.unwrap() - 3.06).abs() < 1e-9);
    assert_eq!(walk.footsteps, 10);
}

/// The average speed after so many seconds.
fn speed(rows: &[Row], after: f64) -> f64 {
    let rows = rows.iter().filter(|row| row.time > after || after <= 0.0);
    let (sum, count) = rows.fold((0.0, 0), |(sum, count), row| (sum + row.speed, count + 1));
    sum / f64::from(count)
}

/// Pushes with 10 N·m times a sine, as in `tools/record.py`, and keeps what the sensors read.
#[derive(Default)]
struct Sine(PerSide<Vec<Readings>>);

impl Exo for Sine {
    fn torque(&mut self, side: Side, readings: &Readings) -> f64 {
        self.0[side].push(*readings);
        10.0 * (std::f64::consts::TAU * self.0[side].len() as f64 * readings.seconds).sin()
    }
}

#[test]
fn a_motor_pushes_and_sensors_read_like_in_python() {
    let table = Table::read("sensors_level.csv");
    let (mut one, mut exo) = (walker("level"), Sine::default());
    *one.sensors_mut() = Sensors::perfect(one.world()).unwrap();
    let walk = one.walk(&mut exo, 0.5).unwrap();
    assert_eq!(walk.rows.len(), table.rows.len());
    for (i, row) in walk.rows.iter().enumerate() {
        let mut ours = vec![row.time, row.speed];
        let mut theirs = vec![table.get(i, "time"), table.get(i, "speed")];
        for side in Side::BOTH {
            let leg = &row.legs[side];
            // In the recording, toes up is positive for the muscles, too.
            ours.extend([leg.ankle, leg.ankle_rate, leg.torque, -leg.own]);
            let get = |column: &str| table.get(i, &format!("{}_{column}", side.letter()));
            theirs.extend([get("ankle"), get("ankle_rate"), get("torque"), get("own")]);
            // At each first step of the muscles, Python's sensors read as if the motors were off, because it has just put a 0 there. The motors
            // do push then, and here the sensors feel it.
            if i % 10 == 0 {
                continue;
            }
            let readings = &exo.0[side][i];
            ours.push(leg.load);
            ours.extend(readings.foot.iter().chain(&readings.shank));
            ours.extend(readings.insole);
            theirs.push(get("load"));
            let first = table.columns[&format!("{}_foot_gyro_x", side.letter())];
            let sensors = &table.rows[i][first..first + 20];
            theirs.extend(sensors.iter().map(|cell| cell.parse::<f64>().unwrap()));
        }
        let off = apart(&ours, &theirs);
        assert!(off < 1e-9, "{off:e} in row {i}: {ours:?} {theirs:?}");
    }
}

/// Wants the same torque all the time, in N·m.
struct Always(f64);

impl Exo for Always {
    fn torque(&mut self, _: Side, _: &Readings) -> f64 {
        self.0
    }

    fn feels(&self) -> bool {
        false
    }
}

#[test]
fn a_motor_pushes_late_and_only_as_hard_as_it_can() {
    let mut perfect = walker("tutorial");
    let moment = perfect.step(&mut Always(100.0)).unwrap();
    for side in Side::BOTH {
        let torques = moment.rows.map(|row| row.legs[side].torque);
        // Two steps of the physics are 4 ms.
        assert_eq!(torques[..2], [0.0; 2]);
        assert_eq!(torques[2..], [25.0; 8]);
    }
    let mut pushed = walker("level");
    let moment = pushed.step(&mut Always(100.0)).unwrap();
    for side in Side::BOTH {
        let torques = moment.rows.map(|row| row.legs[side].torque);
        assert_eq!(torques[..2], [0.0; 2]);
        for (i, torque) in torques[2..].iter().enumerate() {
            // The current gets there like any first-order lag. The more of it there is, the less torque each A makes.
            let share = 1.0 - (-(i as f64 + 1.0) * 0.002 / MOTOR.follows).exp();
            let less = MOTOR.softens * MOTOR.current_for(25.0).unwrap();
            let wanted = 25.0 * share * (1.0 - less * share) / (1.0 - less);
            assert!((torque - wanted).abs() < 0.02, "{torque} {wanted}");
        }
    }
    // Positive pushes the toes down.
    let mut free = walker("level");
    let free = free.step(&mut Off).unwrap();
    for side in Side::BOTH {
        assert!(moment.rows[9].legs[side].ankle < free.rows[9].legs[side].ankle - 1e-3);
    }
}

#[test]
fn without_readings_it_moves_the_same() {
    struct Feeling(bool);
    impl Exo for Feeling {
        fn torque(&mut self, _: Side, readings: &Readings) -> f64 {
            assert!(readings.encoder.abs() > 0.0 && (readings.seconds - 0.002).abs() < 1e-12);
            5.0
        }

        fn feels(&self) -> bool {
            self.0
        }
    }
    let [with, without] = [true, false].map(|feels| {
        let mut one = walker("level");
        one.walk(&mut Feeling(feels), 1.0).unwrap();
        one
    });
    let (a, b) = (with.world().mujoco(), without.world().mujoco());
    assert!(apart(a.qpos(), b.qpos()) < 1e-9 && apart(a.qvel(), b.qvel()) < 1e-9);
}

#[test]
fn the_nerves_can_be_told_to_do_something_else() {
    // How far the right knee bends in the first swing. It is at π if it is straight.
    let knee = |change: fn(&mut Walker)| {
        let mut one = walker("level");
        change(&mut one);
        (0..20)
            .map(|_| {
                one.step(&mut Off).unwrap();
                one.senses().legs.right.knee
            })
            .fold(f64::INFINITY, f64::min)
    };
    let as_always = knee(|_| ());
    let bent = knee(|one| one.aim_mut().right.knee = -0.3);
    assert!(bent < as_always - 0.01, "{bent} {as_always}");
    let weaker = knee(|one| one.reflexes_mut().gains_mut().right.hfl_leg = 0.0);
    assert!((weaker - as_always).abs() > 0.01, "{weaker} {as_always}");
}

#[test]
fn a_device_weighs_what_it_should() {
    let person = Person::from(Blueprint::from_file(model()).unwrap());
    let numbers = Numbers::read(home().join("walkers/tutorial.txt")).unwrap();
    let weight = |device| {
        let settings = Settings {
            device,
            ..Settings::default()
        };
        Walker::new(&person, &numbers, &settings).unwrap().weight()
    };
    let (light, heavy) = (Device::TUTORIAL, Device::default());
    // 0.75 + 0.25 + 0.5 kg on each leg, instead of 0.325 + 0.09 + 0.75 kg.
    assert!((weight(heavy) - weight(light) - 2.0 * 0.335).abs() < 1e-9);
    let half = light.between(&heavy, 0.5);
    assert!((weight(half) - weight(light) - 0.335).abs() < 1e-9);
    // Only on the right leg. A gram stays for each part.
    let one_leg = Device { left: 0.0, ..heavy };
    assert!((weight(heavy) - weight(one_leg) - 1.5 + 0.003).abs() < 1e-9);
}

#[test]
fn the_ankle_has_the_rotor_and_the_friction_of_the_motor() {
    let of_ankle = |walker: &Walker, side: Side| {
        let model = walker.world().mujoco().model();
        let name = format!("ankle_angle_{}", side.letter());
        let joint = model.name_to_id(MjtObjBase::mjOBJ_JOINT, &name).unwrap();
        let at = model.jnt_dofadr()[joint] as usize;
        (model.dof_armature()[at], model.dof_frictionloss()[at])
    };
    let (bare, mut ours) = (walker("tutorial"), walker("level"));
    for side in Side::BOTH {
        let (without, with) = (of_ankle(&bare, side), of_ankle(&ours, side));
        // 1232.6 g·cm² behind gears of 8:1.
        assert!((with.0 - without.0 - 1232.6e-7 * 64.0).abs() < 1e-9);
        assert_eq!((without.1, with.1), (0.0, 0.75));
    }
    // With a load the gears hold harder: 8.8 % of what the motor makes.
    let moment = ours.step(&mut Always(20.0)).unwrap();
    for side in Side::BOTH {
        let torque = moment.rows[9].legs[side].torque;
        assert!(torque > 19.0);
        assert!((of_ankle(&ours, side).1 - 0.75 - 0.088 * torque).abs() < 1e-9);
    }
}

#[test]
fn a_seed_makes_a_walk_that_can_be_repeated() {
    let readings = |seed| {
        let person = Person::from(Blueprint::from_file(model()).unwrap());
        let numbers = Numbers::read(home().join("walkers/tutorial.txt")).unwrap();
        let settings = Settings {
            seed,
            ..Settings::default()
        };
        let mut exo = Sine::default();
        let mut one = Walker::new(&person, &numbers, &settings).unwrap();
        one.step(&mut exo).unwrap();
        exo.0
    };
    assert_eq!(readings(1), readings(1));
    assert_ne!(readings(1), readings(2));
}

#[test]
fn standing_still_it_feels_its_own_weight() {
    let mut one = walker("level");
    *one.sensors_mut() = Sensors::perfect(one.world()).unwrap();
    let standing = one.standing().unwrap();
    let feet: f64 = Side::BOTH
        .map(|side| standing[side].insole.iter().sum::<f64>())
        .iter()
        .sum();
    assert!((feet - one.weight() * 9.81).abs() < 1e-6);
}

#[test]
fn the_ankle_is_as_high_as_in_python() {
    let height = Table::read("standing_level.csv").get(0, "ankle_height");
    assert!((walker("level").ankle_height() - height).abs() < 1e-9);
}

#[test]
fn numbers_survive_a_file_and_bad_files_do_not() {
    let numbers = Numbers::read(home().join("walkers/tutorial.txt")).unwrap();
    assert_eq!(numbers.reflexes()[..], numbers.0[..51]);
    let path = std::env::temp_dir().join(format!("outrigger_numbers_{}.txt", std::process::id()));
    numbers.write(&path).unwrap();
    assert_eq!(Numbers::read(&path).unwrap(), numbers);
    let good = std::fs::read_to_string(&path).unwrap();
    for bad in [
        String::new(),
        format!("{good} 1.0"),
        good.replacen('.', "x", 1),
        good.replacen(good.lines().next().unwrap(), "NaN", 1),
    ] {
        std::fs::write(&path, bad).unwrap();
        assert!(matches!(Numbers::read(&path), Err(Error::Input(_))));
    }
    std::fs::remove_file(&path).unwrap();
    assert!(matches!(Numbers::read(&path), Err(Error::File(_))));
}

#[test]
fn nonsense_is_an_error() {
    let person = Person::from(Blueprint::from_file(model()).unwrap());
    let numbers = Numbers::read(home().join("walkers/tutorial.txt")).unwrap();
    let mut broken = numbers;
    broken.0[60] = f64::NAN;
    let with = |change: fn(&mut Settings)| {
        let mut settings = Settings::default();
        change(&mut settings);
        settings
    };
    for (numbers, settings) in [
        (&broken, Settings::default()),
        (&numbers, with(|s| s.slope = f64::NAN)),
        (&numbers, with(|s| s.slope = 2.0)),
        (&numbers, with(|s| s.device.motor = -1.0)),
        (&numbers, with(|s| s.device.delay = f64::INFINITY)),
    ] {
        let made = Walker::new(&person, numbers, &settings);
        assert!(matches!(made, Err(Error::Input(_))), "{settings:?}");
    }
    let mut one = walker("level");
    assert!(matches!(one.walk(&mut Off, f64::NAN), Err(Error::Input(_))));
    assert!(matches!(
        one.walk(&mut Always(f64::NAN), 1.0),
        Err(Error::Input(_))
    ));
}

#[test]
fn breaking_down_is_a_fall() {
    let mut blueprint = Blueprint::from_file(model()).unwrap();
    // Joints that push themselves on, faster and faster.
    blueprint.model_mut().dof_damping_mut().fill(-1e6);
    let person = Person::from(blueprint);
    let numbers = Numbers::read(home().join("walkers/tutorial.txt")).unwrap();
    let make = || Walker::new(&person, &numbers, &Settings::default()).unwrap();
    let walk = make().walk(&mut Off, 1.0).unwrap();
    assert!(walk.fell.is_some());
    assert!(walk.speed.is_finite() && walk.effort.is_finite() && walk.calf.is_finite());
    let mut one = make();
    let end = (0..50).find_map(|_| one.step(&mut Off).err());
    assert!(matches!(end, Some(Error::BrokeDown { .. })), "{end:?}");
}

/// The rate has to be the slope of the angle, which MyoAssist gets wrong.
#[test]
fn the_nerves_can_feel_how_fast_the_trunk_leans_over() {
    let person = Person::new(
        outrigger_sim::ground::Ground::level(),
        outrigger_sim::walker::Muscles::MuJoCo,
    )
    .unwrap();
    let numbers = Numbers::read(home().join("walkers/tutorial.txt")).unwrap();
    let settings = Settings {
        balance: 1.0,
        ..Settings::default()
    };
    let mut walker = Walker::new(&person, &numbers, &settings).unwrap();
    let still = walker
        .reflexes_mut()
        .step(&Senses::default(), &PerSide::default());
    let (mut before, mut most) = (walker.senses(), 0.0_f64);
    for _ in 0..40 {
        walker.step_with(&still, &mut Off).unwrap();
        let now = walker.senses();
        let slope = (now.lean - before.lean) / 0.02;
        assert!(
            (slope - f64::midpoint(now.lean_rate, before.lean_rate)).abs()
                < 0.1 + 0.2 * slope.abs(),
            "{slope}"
        );
        most = most.max(slope.abs());
        before = now;
    }
    assert!(most > 0.3, "it has to lean over for this to say anything");
}

/// The inner ear feels gravity. So the lean that is felt has to be the angle between the trunk and gravity, however the floor is.
#[test]
fn plumb_makes_the_lean_that_against_gravity() {
    let level = outrigger_sim::ground::Ground::level();
    let person = Person::new(level, outrigger_sim::walker::Muscles::MuJoCo).unwrap();
    let numbers = Numbers::read(home().join("walkers/tutorial.txt")).unwrap();
    for slope in [-0.2_f64, -0.03, 0.03, 0.2] {
        let settings = Settings {
            slope,
            plumb: true,
            ..Settings::default()
        };
        let mut plumb = Walker::new(&person, &numbers, &settings).unwrap();
        let mut floor = Walker::new(
            &person,
            &numbers,
            &Settings {
                plumb: false,
                ..settings
            },
        )
        .unwrap();
        let still = plumb
            .reflexes_mut()
            .step(&Senses::default(), &PerSide::default());
        for _ in 0..10 {
            let world = plumb.world();
            let axes = world.axes(world.body("pelvis").unwrap());
            // The second axis of the pelvis points to the head. Where that is, seen from the pelvis, and where gravity says that up is. Both in the plane of the walk.
            let head = [axes[1], axes[7]];
            let gravity = world.mujoco().model().opt().gravity;
            let up = [-gravity[0], -gravity[2]];
            let ahead = head[0] * up[1] - head[1] * up[0];
            let along = head[0] * up[0] + head[1] * up[1];
            let lean = plumb.senses().lean;
            assert!((lean - ahead.atan2(along)).abs() < 1e-9, "{slope}: {lean}");
            // Uphill, somebody upright seems to lean forward over the floor.
            assert!((floor.senses().lean - lean - slope).abs() < 1e-12);
            plumb.step_with(&still, &mut Off).unwrap();
            floor.step_with(&still, &mut Off).unwrap();
        }
    }
}

/// Where gravity is not tilted, both are the same to the last bit. With tilted gravity they are not, or the switch does nothing.
#[test]
fn plumb_only_matters_on_a_slope() {
    let level = outrigger_sim::ground::Ground::level();
    let person = Person::new(level, outrigger_sim::walker::Muscles::MuJoCo).unwrap();
    let numbers = Numbers::read(home().join("walkers/level.txt")).unwrap();
    let walk = |slope: f64, plumb: bool| {
        let settings = Settings {
            slope,
            plumb,
            ..Settings::default()
        };
        Walker::new(&person, &numbers, &settings)
            .unwrap()
            .walk(&mut Off, 4.0)
            .unwrap()
    };
    assert_eq!(walk(0.0, false), walk(0.0, true));
    assert_ne!(walk(0.01, false), walk(0.01, true));
}
