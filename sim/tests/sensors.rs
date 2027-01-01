//! The sensors, compared with those of `python/bench/walker.py`, which `tools/record.py` has recorded.

use mujoco_rs::prelude::MjtObjBase;
use outrigger_sim::{
    GRAVITY, PerSide, Side,
    exo::Readings,
    sensors::{Frame, PLACES, SOLE, Sensors, ankle_height},
    world::{Blueprint, Error, World},
};

/// A table with a name for each column.
struct Table {
    names: Vec<String>,
    rows: Vec<Vec<f64>>,
}

impl Table {
    fn read(name: &str) -> Self {
        let path = format!("{}/reference/{name}.csv", env!("CARGO_MANIFEST_DIR"));
        let text = std::fs::read_to_string(path).unwrap();
        let mut lines = text.lines();
        let names = lines.next().unwrap().split(',').map(Into::into).collect();
        let rows = lines
            .map(|line| line.split(',').map(|part| part.parse().unwrap()).collect())
            .collect();
        Self { names, rows }
    }

    /// So many numbers of a row, from this column on.
    fn from(&self, row: usize, name: &str, count: usize) -> &[f64] {
        let start = self.names.iter().position(|other| other == name).unwrap();
        &self.rows[row][start..start + count]
    }
}

/// The walker with the device of `python/bench/walker.py` on both legs, in kg and N·m for each leg.
fn walker() -> Blueprint {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/models/walker/walker.xml");
    let mut blueprint = Blueprint::from_file(path).unwrap();
    let model = blueprint.model_mut();
    for side in ["r", "l"] {
        for (part, kg) in [
            ("actuator", 0.75),
            ("shin_cuff", 0.25),
            ("foot_attachment", 0.5),
        ] {
            let name = format!("Tutorial_L1_{part}_{side}");
            let id = model.name_to_id(MjtObjBase::mjOBJ_BODY, &name).unwrap();
            let share = kg / model.body_mass()[id];
            model.body_mass_mut()[id] *= share;
            for part in &mut model.body_inertia_mut()[id] {
                *part *= share;
            }
        }
        let motor = model
            .name_to_id(
                MjtObjBase::mjOBJ_ACTUATOR,
                &format!("Exo_{}", side.to_uppercase()),
            )
            .unwrap();
        model.actuator_ctrlrange_mut()[motor] = [-1.0, 1.0];
        let ankle = model
            .name_to_id(MjtObjBase::mjOBJ_JOINT, &format!("ankle_angle_{side}"))
            .unwrap();
        let ankle = model.jnt_dofadr()[ankle] as usize;
        model.dof_frictionloss_mut()[ankle] += 0.75;
        // 1232.6 g·cm² behind gears of 8:1.
        model.dof_armature_mut()[ankle] += 1232.6e-7 * 64.0;
    }
    blueprint
}

/// Puts the walker into a recorded state.
fn put(world: &mut World, states: &Table, row: usize) {
    for (side, hold) in ["r", "l"].into_iter().zip(states.from(row, "hold0", 2)) {
        let ankle = world.joint(&format!("ankle_angle_{side}")).unwrap();
        world.hold(ankle, *hold);
    }
    let data = world.mujoco_mut();
    data.qpos_mut().copy_from_slice(states.from(row, "q0", 39));
    data.qvel_mut().copy_from_slice(states.from(row, "v0", 39));
    data.act_mut().copy_from_slice(states.from(row, "act0", 22));
    data.ctrl_mut()
        .copy_from_slice(states.from(row, "ctrl0", 24));
    data.qacc_warmstart_mut()
        .copy_from_slice(states.from(row, "warm0", 39));
    world.peek();
    // There was no step before this, so tell it how the speeds changed in the one of the recording.
    let data = world.mujoco_mut();
    data.qacc_mut()
        .copy_from_slice(states.from(row, "change0", 39));
    data.rne_post_constraint();
}

fn ankles(world: &World) -> PerSide<f64> {
    PerSide::new(|side| {
        world.position(
            world
                .joint(&format!("ankle_angle_{}", side.letter()))
                .unwrap(),
        )
    })
}

/// All numbers of an IMU, the insole and the encoder, in the order of the recording.
fn all(readings: &Readings) -> Vec<f64> {
    let mut all = [readings.foot, readings.shank].concat();
    all.extend(readings.insole);
    all.push(readings.encoder);
    all
}

fn close(ours: &[f64], theirs: &[f64], within: f64, what: &str) -> f64 {
    assert_eq!(ours.len(), theirs.len());
    let mut worst: f64 = 0.0;
    for (i, (a, b)) in ours.iter().zip(theirs).enumerate() {
        assert!((a - b).abs() < within, "{what}, number {i}: {a} and {b}");
        worst = worst.max((a - b).abs());
    }
    worst
}

#[test]
fn perfect_sensors_read_the_same_as_in_python() {
    let (states, sensors) = (
        Table::read("sensor_states_level"),
        Table::read("sensors_level"),
    );
    let mut world = World::new(&walker());
    let mut perfect = Sensors::perfect(&world).unwrap();
    let mut worst: f64 = 0.0;
    for i in 0..states.rows.len() {
        let row = states.rows[i][0] as usize;
        put(&mut world, &states, i);
        let readings = perfect.read(&world, ankles(&world), 0.002).unwrap();
        for side in Side::BOTH {
            let letter = side.letter();
            // Between the insole and the angle of the ankle is nothing.
            let theirs = sensors.from(row, &format!("{letter}_foot_gyro_x"), 21);
            let what = format!("row {row}, {letter}");
            worst = worst.max(close(&all(&readings[side]), theirs, 1e-6, &what));
        }
    }
    println!("{} rows, off by {worst} at most", states.rows.len());
    assert_eq!(states.rows.len(), 58);
}

#[test]
fn distances_are_the_same_and_come_late() {
    let (states, distances) = (
        Table::read("sensor_states_level"),
        Table::read("distances_level"),
    );
    let mut world = World::new(&walker());
    for i in 0..states.rows.len() {
        let row = states.rows[i][0] as usize;
        // The recording has every second reading.
        if !row.is_multiple_of(10) {
            continue;
        }
        put(&mut world, &states, i);
        let level = Sensors::perfect(&world).unwrap();
        let over = Sensors::perfect(&world).unwrap().over(|_| 0.0);
        for mut sensors in [level, over] {
            let first = sensors.read(&world, ankles(&world), 0.002).unwrap();
            assert_eq!(first.right.distance, None);
            for _ in 1..5 {
                let same = sensors.read(&world, ankles(&world), 0.002).unwrap();
                assert_eq!(same.right.distance, None);
            }
            let late = sensors.read(&world, ankles(&world), 0.002).unwrap();
            let ours = [late.right.distance.unwrap(), late.left.distance.unwrap()];
            close(
                &ours,
                &distances.rows[row / 10],
                1e-8,
                &format!("row {row}"),
            );
        }
    }
}

#[test]
fn it_sees_steps_of_the_ground() {
    let states = Table::read("sensor_states_level");
    let mut world = World::new(&walker());
    // The right foot swings, 25 cm above the floor.
    put(&mut world, &states, 0);
    let seen = |floor: fn(f64) -> f64| {
        let mut sensors = Sensors::perfect(&world).unwrap().over(floor);
        sensors.read(&world, ankles(&world), 0.01).unwrap();
        sensors
            .read(&world, ankles(&world), 0.01)
            .unwrap()
            .right
            .distance
    };
    let level = seen(|_| 0.0).unwrap();
    // It looks along the foot, which is tilted, so everything is further away.
    let axes = world.axes(world.body("calcn_r").unwrap());
    let up = axes[7];
    assert!(up < 0.99, "{up}");
    assert!((seen(|_| -0.15).unwrap() - level - 0.15 / up).abs() < 1e-6);
    assert_eq!(seen(|_| -2.0), None);
    // The ground reaches higher than the sensor.
    assert_eq!(seen(|_| 2.0), Some(0.001));
}

#[test]
fn a_person_who_stands_reads_the_same_as_in_python() {
    let table = Table::read("standing_level");
    let blueprint = walker();
    let sensors = Sensors::perfect(&World::new(&blueprint)).unwrap();
    let standing = sensors.standing(&blueprint).unwrap();
    close(&all(&standing.right), &table.rows[0][..21], 1e-9, "right");
    let height = ankle_height(&blueprint).unwrap();
    close(&[height], &table.rows[0][21..], 1e-9, "height");
    assert!((height - SOLE[3]).abs() < 1e-4);
    // Both feet carry the person, and both IMUs feel gravity, however they are mounted.
    let weight = World::new(&blueprint).mass() * GRAVITY;
    for side in Side::BOTH {
        let carried: f64 = standing[side].insole.iter().sum();
        assert!((carried - weight / 2.0).abs() < 1e-9);
        for imu in [standing[side].foot, standing[side].shank] {
            let felt = imu[3..].iter().map(|part| part * part).sum::<f64>().sqrt();
            assert!((felt - GRAVITY).abs() < 1e-9);
        }
    }
}

/// Average and standard deviation.
fn spread(values: &[f64]) -> (f64, f64) {
    let count = values.len() as f64;
    let average = values.iter().sum::<f64>() / count;
    let square = values.iter().map(|x| (x - average).powi(2)).sum::<f64>() / count;
    (average, square.sqrt())
}

#[test]
fn real_sensors_are_off_as_much_as_they_should_be() {
    let states = Table::read("sensor_states_level");
    let mut world = World::new(&walker());
    // Somewhere in the middle, with the left foot on the floor.
    put(&mut world, &states, 20);
    let truth = Sensors::perfect(&world)
        .unwrap()
        .read(&world, ankles(&world), 0.002)
        .unwrap()
        .left;
    let mut sensors = Sensors::new(&world, 3).unwrap();
    let seen: Vec<_> = (0..20_000)
        .map(|_| sensors.read(&world, ankles(&world), 0.002).unwrap().left)
        .collect();
    let off = |number: &dyn Fn(&Readings) -> f64| {
        let all: Vec<_> = seen
            .iter()
            .map(|now| number(now) - number(&truth))
            .collect();
        spread(&all)
    };
    let near = |(average, spread): (f64, f64), about: f64, wide: f64| {
        // The average of 20 000 is off by less than 1/140 of the spread, and here by up to five times that.
        assert!((average - about).abs() < 0.036 * wide, "{average}");
        assert!((spread / wide - 1.0).abs() < 0.03, "{spread}");
    };
    for i in 0..3 {
        near(off(&|now| now.foot[i]), 0.01, 0.001);
        near(off(&|now| now.shank[i]), 0.01, 0.001);
        near(off(&|now| now.foot[3 + i]), 0.0, 0.01);
        near(off(&|now| now.shank[3 + i]), 0.0, 0.01);
    }
    near(off(&|now| now.encoder), 0.0, 0.0005);
    // Each force sensor has its own scale, and noise of 3 N.
    let mut gains = Vec::new();
    for i in 0..PLACES.len() {
        if truth.insole[i] < 30.0 {
            continue;
        }
        let (average, wide) = off(&|now| now.insole[i]);
        assert!((wide / 3.0 - 1.0).abs() < 0.03, "{wide}");
        let gain = 1.0 + average / truth.insole[i];
        assert!((0.849..1.151).contains(&gain), "{gain}");
        gains.push(gain);
    }
    assert!(gains.len() >= 2 && spread(&gains).1 > 0.01, "{gains:?}");
    // 2 % of the distances are missing, and the others have a noise of 2 mm.
    let looks: Vec<_> = seen.iter().step_by(5).skip(1).collect();
    let found: Vec<_> = looks.iter().filter_map(|now| now.distance).collect();
    let missing = 1.0 - found.len() as f64 / looks.len() as f64;
    assert!((missing - 0.02).abs() < 0.01, "{missing}");
    let (_, wide) = spread(&found);
    assert!((wide / 0.002 - 1.0).abs() < 0.05, "{wide}");
}

#[test]
fn the_same_seed_gives_the_same_errors() {
    let mut world = World::new(&walker());
    world.peek();
    let read = |seed| {
        let mut sensors = Sensors::new(&world, seed).unwrap();
        sensors.read(&world, ankles(&world), 0.002).unwrap()
    };
    assert_eq!(read(7), read(7));
    assert_ne!(read(7), read(8));
}

#[test]
fn it_says_what_is_wrong_and_forgets_that() {
    let states = Table::read("sensor_states_level");
    let mut world = World::new(&walker());
    put(&mut world, &states, 20);
    let angles = ankles(&world);
    let [mut sensors, mut other] = [(); 2].map(|()| Sensors::new(&world, 1).unwrap());
    for seconds in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert!(matches!(
            sensors.read(&world, angles, seconds),
            Err(Error::Input(_))
        ));
    }
    let broken = PerSide {
        left: f64::NAN,
        ..angles
    };
    assert!(sensors.read(&world, broken, 0.002).is_err());
    assert_eq!(
        sensors.read(&world, angles, 0.002).unwrap(),
        other.read(&world, angles, 0.002).unwrap()
    );
    // Nobody walks into the floor with 1000 m/s, and no contact pushes back that hard.
    let down = world.joint("pelvis_ty").unwrap();
    world.set_speed(down, -1000.0);
    world.peek();
    assert!(matches!(
        sensors.read(&world, angles, 0.002),
        Err(Error::Input(_))
    ));
    // Another world has no legs.
    let empty = World::new(&Blueprint::from_xml("<mujoco/>").unwrap());
    assert!(matches!(
        Sensors::new(&empty, 0),
        Err(Error::Unknown { .. })
    ));
}

/// A frame that turns with the foot, with its IMU at the ankle, reads the same as one on the foot at the same place.
#[test]
fn an_imu_on_the_frame_turns_with_the_frame() {
    let mut world = World::new(&walker());
    let (ankle, heel, shank) = (
        world.joint("ankle_angle_r").unwrap(),
        world.body("calcn_r").unwrap(),
        world.body("tibia_r").unwrap(),
    );
    world.set_position(ankle, 0.2);
    world.set_speed(ankle, 1.5);
    world.set_speed(world.joint("pelvis_tilt").unwrap(), -0.7);
    world.look();
    world.peek();
    let mut sensors = Sensors::perfect(&world).unwrap();
    let [foot, frame] = &mut sensors.imus.right;
    for (imu, bone) in [(foot, heel), (frame, shank)] {
        let (axes, origin, there) = (world.axes(bone), world.place(bone), world.anchor(ankle));
        imu.turned = [0.0; 3];
        // This person falls hard, and a full accelerometer would hide what is wrong.
        imu.range = f64::INFINITY;
        imu.place = std::array::from_fn(|i| {
            (0..3)
                .map(|j| axes[3 * j + i] * (there[j] - origin[j]))
                .sum()
        });
    }
    let encoders = PerSide::new(|_| 0.0);
    let on_bone = sensors.read(&world, encoders, 0.002).unwrap().right;
    sensors.frames.right = Some(Frame {
        lean: 0.2,
        rate: 1.5,
        ..Frame::default()
    });
    let on_frame = sensors.read(&world, encoders, 0.002).unwrap().right;
    println!(
        "{:.3?}\n{:.3?}\n{:.3?}",
        on_bone.shank, on_frame.shank, on_frame.foot
    );
    let off = |a: [f64; 6], b: [f64; 6]| {
        a.iter()
            .zip(b)
            .map(|(a, b)| (a - b).abs())
            .fold(0.0, f64::max)
    };
    assert!(off(on_bone.shank, on_frame.foot) > 1.0);
    assert!(off(on_frame.shank, on_frame.foot) < 1e-6);
    // A frame that does not lean is the bone.
    sensors.frames.right = Some(Frame::default());
    let straight = sensors.read(&world, encoders, 0.002).unwrap().right;
    assert!(off(straight.shank, on_bone.shank) < 1e-12);
}

/// What an IMU feels, without gravity, has to add up to the speed of its place.
#[test]
fn an_imu_feels_how_the_speed_really_changes() {
    let mut world = World::new(&walker());
    let foot = world.body("calcn_r").unwrap();
    let id = world
        .mujoco()
        .model()
        .name_to_id(MjtObjBase::mjOBJ_BODY, "calcn_r")
        .unwrap();
    let motor = world.actuator("Exo_R").unwrap();
    let mut sensors = Sensors::perfect(&world).unwrap();
    let imu = &mut sensors.imus.right[0];
    imu.turned = [0.0; 3];
    imu.range = f64::INFINITY;
    let place = imu.place;
    let seconds = world.time_step();
    let across =
        |[a, b, c]: [f64; 3], [x, y, z]: [f64; 3]| [b * z - c * y, c * x - a * z, a * y - b * x];
    let mut felt = [0.0; 3];
    let (mut first, mut worst) = (None, 0.0_f64);
    for i in 0..200 {
        // The motor moves the light foot up and down with 5 N·m while the person falls.
        world.command(motor, if i / 20 % 2 == 0 { 0.05 } else { -0.05 });
        world.step().unwrap();
        world.peek();
        let axes = world.axes(foot);
        let room = |v: [f64; 3]| -> [f64; 3] {
            std::array::from_fn(|i| (0..3).map(|j| axes[3 * i + j] * v[j]).sum())
        };
        let read = sensors.read(&world, ankles(&world), seconds).unwrap();
        let [_, _, _, x, y, z] = read.right.foot;
        let push = room([x, y, z]);
        let data = world.mujoco();
        let [a, b, c, u, v, w] = data.object_velocity(MjtObjBase::mjOBJ_XBODY, id, true);
        let around = across([a, b, c], place);
        let speed = room([u + around[0], v + around[1], w + around[2]]);
        let Some(first) = first else {
            first = Some(speed);
            continue;
        };
        for k in 0..3 {
            felt[k] += (push[k] - if k == 2 { GRAVITY } else { 0.0 }) * seconds;
            let first: [f64; 3] = first;
            worst = worst.max((felt[k] - (speed[k] - first[k])).abs());
        }
    }
    println!("{worst} m/s");
    assert!(worst < 0.05, "{worst} m/s");
}
