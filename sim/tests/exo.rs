//! The controllers on a made-up walk, for which everything is known.

use outrigger_sim::{
    GRAVITY, PerSide, Side,
    exo::{Assisted, Exo, Fit, LIMITS, Off, Proportional, Reactive, Readings, Rolling, Wearer},
    sensors::{ANKLE, LIFT, PLACES, SOLE, Sensors},
    world::{Blueprint, Error, World},
};

/// How the IMUs on foot and shank are mounted: axis times angle in rad.
const TURNED: PerSide<[[f64; 3]; 2]> = PerSide {
    right: [[0.4, -1.1, 0.3], [-0.7, 2.0, 0.5]],
    left: [[-0.3, 0.8, 0.1], [0.2, -0.4, 2.9]],
};
/// Where they are, in m from the ankle: forward and up.
const FOOT_IMU: [f64; 2] = [0.12 - ANKLE, 0.05 - LIFT];
const SHANK_IMU: [f64; 2] = [0.04, 0.23];
/// Of the person, in kg.
const HEAVY: f64 = 80.0;
/// How long a stride is, in s and in m.
const STRIDE: (f64, f64) = (1.1, 1.3);
/// Between two readings, in s.
const STEP: f64 = 0.002;

/// Goes through these points of time and value, and is at rest in each of them.
fn through(points: &[(f64, f64)], at: f64) -> f64 {
    let after = points
        .iter()
        .position(|point| point.0 > at)
        .unwrap_or(points.len() - 1);
    let ((from, a), (to, b)) = (points[after - 1], points[after]);
    a + (b - a) * smooth((at - from) / (to - from))
}

fn smooth(way: f64) -> f64 {
    let way = way.clamp(0.0, 1.0);
    way.powi(3) * (10.0 - 15.0 * way + 6.0 * way * way)
}

/// Something that is seen from a bone, as the world sees it. The bone is tilted by so many rad, toes up.
fn turn([x, y]: [f64; 2], tilt: f64) -> [f64; 2] {
    let (sin, cos) = tilt.sin_cos();
    [x * cos - y * sin, x * sin + y * cos]
}

/// A leg that walks. `late` is a share of a stride.
struct Leg {
    late: f64,
}

impl Leg {
    /// How many strides were before this one, and which share of this one is over. It begins when the heel touches the floor.
    fn phase(&self, time: f64) -> (f64, f64) {
        let strides = time / STRIDE.0 + 10.0 - self.late;
        (strides.floor(), strides.fract())
    }

    /// How far the toes point up, in rad.
    fn foot(&self, time: f64) -> f64 {
        let points = [
            (0.0, 0.3),
            (0.10, 0.0),
            (0.36, 0.0),
            (0.62, -0.8),
            (0.90, 0.3),
            (1.0, 0.3),
        ];
        through(&points, self.phase(time).1)
    }

    /// How far the ankle is in front of the knee, in rad.
    fn shank(&self, time: f64) -> f64 {
        let points = [(0.0, 0.25), (0.62, -0.75), (0.92, 0.25), (1.0, 0.25)];
        through(&points, self.phase(time).1)
    }

    /// Where the ankle is, in m. The foot turns around the heel, then lies flat, then turns around the ball, and then flies.
    fn ankle(&self, time: f64) -> [f64; 2] {
        let [heel, ball, _, height] = SOLE;
        let (strides, phase) = self.phase(time);
        let start = (strides + self.late) * STRIDE.1;
        let around = |ahead: f64, tilt: f64| {
            let [x, y] = turn([ahead, -height], tilt);
            [start + ahead - x, -y]
        };
        if phase < 0.36 {
            return around(heel, self.foot(time));
        }
        if phase < 0.62 {
            return around(ball, self.foot(time));
        }
        let (from, to) = (around(ball, -0.8), around(heel, 0.3));
        let way = (phase - 0.62) / 0.38;
        let up = 0.05 * 64.0 * (way * (1.0 - way)).powi(3);
        [
            from[0] + (to[0] + STRIDE.1 - from[0]) * smooth(way),
            from[1] + (to[1] - from[1]) * smooth(way) + up,
        ]
    }

    /// How hard the floor pushes in N, and how far in front of the ankle, in m.
    fn floor(&self, time: f64) -> (f64, f64) {
        let phase = self.phase(time).1;
        let force = smooth(phase / 0.12) - smooth((phase - 0.5) / 0.12);
        let points = [
            (0.0, -0.04),
            (0.1, 0.0),
            (0.45, 0.12),
            (0.62, 0.16),
            (1.0, 0.16),
        ];
        (force * HEAVY * GRAVITY, through(&points, phase))
    }

    /// What an IMU reads that is tilted like this and sits at this place, in m from the ankle.
    fn imu(
        &self,
        time: f64,
        tilt: impl Fn(f64) -> f64,
        place: [f64; 2],
        turned: [f64; 3],
        jolt: f64,
    ) -> [f64; 6] {
        let h = 1e-4;
        let at = |time| {
            let ([x, y], [a, b]) = (self.ankle(time), turn(place, tilt(time)));
            [x + a, y + b]
        };
        let (before, now, after) = (at(time - h), at(time), at(time + h));
        let push: [f64; 2] =
            std::array::from_fn(|i| (before[i] - 2.0 * now[i] + after[i]) / (h * h));
        let [forward, up] = turn([push[0], push[1] + GRAVITY + jolt], -tilt(time));
        let rate = (tilt(time + h) - tilt(time - h)) / (2.0 * h);
        let [a, b, c] = mounted(turned, [0.0, 0.0, rate]);
        let [x, y, z] = mounted(turned, [forward, up, 0.0]);
        [a, b, c, x, y, z]
    }

    fn read(&self, time: f64, turned: [[f64; 3]; 2]) -> Readings {
        // The heel hits the floor, and that shakes the foot for some ms.
        let (_, phase) = self.phase(time);
        let since = (phase - phase.round()) * STRIDE.0 / 0.005;
        let jolt = 40.0 * since * (-since * since / 2.0).exp();
        let (force, center) = self.floor(time);
        let mut insole = [0.0; 8];
        let place = (center - PLACES[0]) / (PLACES[1] - PLACES[0]);
        let share = place.fract();
        insole[place as usize] = force * (1.0 - share);
        insole[place as usize + 1] = force * share;
        // The distance sensor is 5 cm above the ball, and looks along the foot.
        let up = turn([SOLE[1], 0.05 - SOLE[3]], self.foot(time))[1] + self.ankle(time)[1];
        Readings {
            foot: self.imu(time, |time| self.foot(time), FOOT_IMU, turned[0], jolt),
            shank: self.imu(time, |time| self.shank(time), SHANK_IMU, turned[1], 0.0),
            insole,
            encoder: self.foot(time) - self.shank(time),
            distance: Some(up / self.foot(time).cos()),
            seconds: STEP,
        }
    }
}

/// The same vector as a sensor sees it that is mounted like this.
fn mounted(turned: [f64; 3], vector: [f64; 3]) -> [f64; 3] {
    let imu = trimline::nalgebra::Rotation3::new(turned.into());
    (imu * trimline::nalgebra::Vector3::from(vector)).into()
}

const LEGS: PerSide<Leg> = PerSide {
    right: Leg { late: 0.0 },
    left: Leg { late: 0.5 },
};

fn walk(seconds: f64) -> Vec<PerSide<Readings>> {
    (0..(seconds / STEP) as usize)
        .map(|i| PerSide::new(|side| LEGS[side].read(i as f64 * STEP, TURNED[side])))
        .collect()
}

fn wearer() -> Wearer {
    let half = HEAVY * GRAVITY / 2.0;
    Wearer {
        kg: HEAVY,
        ankle: SOLE[3],
        leg: 0.9,
        imu: PerSide::new(|_| [0.12, 0.05, 0.0]),
        standing: PerSide::new(|side| {
            let still = |turned| {
                let [x, y, z] = mounted(turned, [0.0, GRAVITY, 0.0]);
                [0.0, 0.0, 0.0, x, y, z]
            };
            Readings {
                foot: still(TURNED[side][0]),
                shank: still(TURNED[side][1]),
                insole: [0.0, 0.25, 0.25, 0.25, 0.25, 0.0, 0.0, 0.0].map(|share| share * half),
                encoder: 0.0,
                distance: Some(0.05),
                seconds: STEP,
            }
        }),
        foot: [1.5, 0.05, -0.03, 0.01],
        view: Vec::new(),
    }
}

/// All controllers, with the names that they have in `python/bench/exos.py`.
fn all(fit: &Fit) -> [(&'static str, Box<dyn Exo>); 8] {
    let wearer = wearer();
    [
        ("reactive", Box::new(Reactive::new(fit, &wearer, 0.15))),
        ("physics", Box::new(Reactive::physics(fit, &wearer, 0.15))),
        ("rolling", Box::new(Rolling::new(fit, &wearer, 0.15))),
        ("seeing", Box::new(Rolling::seeing(fit, &wearer, 0.15))),
        ("pjmc", Box::new(Proportional::new(fit, 0.15))),
        ("timed", Box::new(Assisted::timed(fit, 15.0))),
        ("shaping", Box::new(Assisted::shaping(fit, 0.15))),
        ("insole", Box::new(Assisted::amplified(fit, 0.15))),
    ]
}

fn both(exo: &mut dyn Exo, readings: &PerSide<Readings>) -> PerSide<f64> {
    PerSide::new(|side| exo.torque(side, &readings[side]))
}

/// What the module of `python` gives for the same walk, the same person and the same order of calls, put on with `python/bench/exos.py`. In N·m
/// for the right and the left leg, for each name in [`all`], after so many readings and then each 55 readings.
const FROM_PYTHON: (usize, usize) = (5020, 55);
#[rustfmt::skip]
const PYTHON: [(&str, [(f64, f64); 8]); 8] = [
    ("reactive", [(1.50000, 0.00000), (2.37136, 0.00000), (10.17353, 0.00000), (14.14495, 0.00000), (12.59802, 1.50000), (0.00000, 1.50000), (0.00000, 2.44726), (0.00000, 10.27922)]),
    ("physics", [(1.50000, 0.00000), (3.12278, 0.00000), (10.28012, 0.00000), (13.25550, 0.00000), (10.67097, 1.50000), (0.00000, 1.50000), (0.00000, 3.26664), (0.00000, 10.45966)]),
    ("rolling", [(1.32876, 1.67997), (5.83931, 0.00000), (12.77977, 0.00000), (18.55303, 0.00000), (12.75787, 0.43452), (1.20878, 1.35370), (0.00000, 5.45428), (0.00000, 12.48376)]),
    ("seeing", [(0.78531, 9.18279), (5.83931, 0.00000), (12.77977, 0.00000), (18.55303, 0.00000), (17.81633, 0.00000), (6.64386, 0.50551), (0.00000, 5.45428), (0.00000, 12.48376)]),
    ("pjmc", [(0.00000, 0.00000), (0.00000, 0.00000), (0.00000, 0.00000), (9.69832, 0.00000), (10.88157, 0.00000), (0.00000, 0.00000), (0.00000, 0.00000), (0.00000, 0.00000)]),
    ("timed", [(0.00000, 0.00000), (14.87801, 0.00000), (0.00000, 0.00000), (0.00000, 0.00000), (0.00000, 0.00000), (0.00000, 0.00000), (0.00000, 14.86536), (0.00000, 0.00000)]),
    ("shaping", [(-0.38256, -0.48623), (2.48070, -0.34757), (14.84287, -0.51980), (25.00000, -0.51681), (5.17085, -1.28099), (-0.51986, -0.38951), (-0.38416, 0.92173), (-0.47550, 9.80162)]),
    ("insole", [(-0.88923, -0.50400), (2.02864, -0.42188), (10.38225, -0.44310), (12.35855, -0.26801), (4.03107, -0.84616), (-0.51148, -1.41776), (-0.41600, 1.22078), (-0.46919, 9.92934)]),
];

#[test]
fn they_push_like_in_python() {
    let walk = walk(11.0);
    // The fit from 20 s, as there. The walk is always the same.
    let fit = fit();
    for ((name, mut exo), (same, theirs)) in all(&fit).into_iter().zip(PYTHON) {
        assert_eq!(name, same);
        let ours: Vec<_> = walk.iter().map(|now| both(&mut *exo, now)).collect();
        for (i, (right, left)) in theirs.into_iter().enumerate() {
            let ours = ours[FROM_PYTHON.0 + i * FROM_PYTHON.1];
            assert!(
                (ours.right - right).abs() < 1e-3 && (ours.left - left).abs() < 1e-3,
                "{name}, {i}: {ours:?} and {right}, {left}"
            );
        }
    }
}

fn fit() -> Fit {
    Fit::from_readings(walk(20.0)).unwrap()
}

#[test]
fn a_walk_shows_how_the_sensors_sit() {
    let fit = fit();
    for side in Side::BOTH {
        let hinge = fit.hinge[side];
        for (found, turned) in [hinge.on_foot, hinge.on_shank]
            .into_iter()
            .zip(TURNED[side])
        {
            let true_axis = mounted(turned, [0.0, 0.0, 1.0]);
            for i in 0..3 {
                assert!((f64::from(found[i]) - true_axis[i]).abs() < 1e-3);
            }
        }
        // The insole is perfect, and the feet carry 80 kg.
        assert!((f64::from(fit.scale[side]) * HEAVY - 1.0).abs() < 0.01);
        // While the other foot is in the air, all of the weight goes to the toes.
        assert!((fit.toes[side] / (HEAVY * GRAVITY) - 1.0).abs() < 1e-3);
    }
}

#[test]
fn readings_without_sense_do_not_spoil_the_fit() {
    let mut walk = walk(20.0);
    let clean = Fit::from_readings(&walk).unwrap();
    for i in (0..walk.len()).step_by(100) {
        walk[i] = broken(&walk[i], f64::NAN);
    }
    let fit = Fit::from_readings(&walk).unwrap();
    for side in Side::BOTH {
        assert!((fit.hinge[side].on_foot - clean.hinge[side].on_foot).norm() < 1e-3);
        assert!((fit.scale[side] / clean.scale[side] - 1.0).abs() < 1e-3);
        assert!((fit.toes[side] / clean.toes[side] - 1.0).abs() < 1e-3);
    }
}

#[test]
fn who_does_not_walk_gives_no_fit() {
    assert!(Fit::from_readings([] as [PerSide<Readings>; 0]).is_err());
    assert!(Fit::from_readings(walk(3.0)).is_err());
    let still = vec![wearer().standing; 10_000];
    assert!(matches!(Fit::from_readings(still), Err(Error::Input(_))));
}

/// The same with this number in all sensors.
fn broken(readings: &PerSide<Readings>, by: f64) -> PerSide<Readings> {
    PerSide::new(|side| Readings {
        foot: [by; 6],
        shank: [by; 6],
        insole: [by; 8],
        encoder: by,
        distance: Some(by),
        ..readings[side]
    })
}

#[test]
fn physics_takes_a_share_of_what_the_floor_does() {
    let fit = fit();
    let mut exo = Reactive::physics(&fit, &wearer(), 0.15);
    let mut worst: f64 = 0.0;
    for (i, now) in walk(10.0).iter().enumerate() {
        let time = i as f64 * STEP;
        let pushes = both(&mut exo, now);
        // After the jump from standing to walking, it waits until it is sure.
        if time < 2.5 {
            continue;
        }
        for side in Side::BOTH {
            // The filter of the insole is about 4 ms late.
            let (force, center) = LEGS[side].floor(time - 0.004);
            let needs = force * (center + SOLE[3] * LEGS[side].foot(time).tan());
            let least = if force > 0.05 * HEAVY * GRAVITY {
                1.5
            } else {
                0.0
            };
            worst = worst.max((pushes[side] - (0.15 * needs).max(least)).abs());
        }
    }
    println!("off by {worst:.2} N·m at most");
    assert!(worst < 2.0, "{worst}");
}

#[test]
fn pjmc_follows_the_toes() {
    let fit = fit();
    let mut exo = Proportional::new(&fit, 0.15);
    let mut push = |share: f64| {
        let toes = share * fit.toes.right / 3.0;
        let mut now = wearer().standing.right;
        now.insole = [500.0, 0.0, 0.0, 0.0, 0.0, toes, toes, toes];
        (0..100)
            .map(|_| exo.torque(Side::Right, &now))
            .last()
            .unwrap()
    };
    // Nothing up to 15 % of a usual push, then in proportion, and 1.2 times as much at most.
    assert!(push(0.1).abs() < 1e-9);
    assert!((push(1.0) - 0.15 * 78.0).abs() < 1e-6);
    assert!((push(0.575) - 0.5 * 0.15 * 78.0).abs() < 1e-6);
    assert!((push(5.0) - 1.2 * 0.15 * 78.0).abs() < 1e-6);
}

#[test]
fn no_motor_does_more_than_it_can() {
    let (fit, wearer) = (fit(), wearer());
    let greedy: [(&str, Box<dyn Exo>); 7] = [
        ("reactive", Box::new(Reactive::new(&fit, &wearer, 5.0))),
        ("rolling", Box::new(Rolling::seeing(&fit, &wearer, 5.0))),
        ("timed", Box::new(Assisted::timed(&fit, 500.0))),
        ("down", Box::new(Assisted::timed(&fit, -500.0))),
        ("shaping", Box::new(Assisted::shaping(&fit, 5.0))),
        ("insole", Box::new(Assisted::amplified(&fit, 5.0))),
        ("pjmc", Box::new(Proportional::new(&fit, 5.0))),
    ];
    let walk = walk(60.0);
    for (name, mut exo) in greedy {
        let (mut last, mut heat) = (PerSide::<f64>::default(), 0.0);
        let mut most: f64 = 0.0;
        for now in &walk {
            let pushes = both(&mut *exo, now);
            for side in Side::BOTH {
                most = most.max(pushes[side].abs());
                let change = (pushes[side] - last[side]).abs();
                assert!(change <= f64::from(LIMITS.rate) * STEP + 1e-4, "{name}");
            }
            heat += pushes.right.powi(2) / walk.len() as f64;
            last = pushes;
        }
        assert!(most > 20.0 && most <= 25.0, "{name}: {most}");
        println!("{name}: {:.1} N·m on average", heat.sqrt());
        // It may be hotter at first, while it warms up.
        assert!(
            name == "pjmc" || heat.sqrt() < 13.0,
            "{name}: {}",
            heat.sqrt()
        );
    }
}

#[test]
fn without_sense_there_is_no_torque() {
    let fit = fit();
    let walk = walk(20.0);
    for by in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for (name, mut exo) in all(&fit) {
            for now in &walk[..500] {
                let pushes = both(&mut *exo, &broken(now, by));
                assert_eq!((pushes.right, pushes.left), (0.0, 0.0), "{name}");
            }
        }
        for (name, mut exo) in all(&fit) {
            let most = |exo: &mut dyn Exo, part: &[PerSide<Readings>]| {
                part.iter()
                    .map(|now| both(exo, now))
                    .fold(0.0_f64, |most, now| {
                        most.max(now.right.abs()).max(now.left.abs())
                    })
            };
            assert!(most(&mut *exo, &walk[..5000]) > 5.0, "{name}");
            // It lets go within 50 ms, and stays so.
            for (i, now) in walk[5000..5500].iter().enumerate() {
                let pushes = both(&mut *exo, &broken(now, by));
                let calm = pushes.right == 0.0 && pushes.left == 0.0;
                assert!(calm || i < 25, "{name}, {i}: {pushes:?}");
            }
            // And then it goes on.
            assert!(most(&mut *exo, &walk[5500..]) > 5.0, "{name}");
        }
    }
}

#[test]
fn a_time_without_sense_gives_no_torque_and_is_forgotten() {
    let fit = fit();
    let walk = walk(10.0);
    for ((name, mut exo), (_, mut other)) in all(&fit).into_iter().zip(all(&fit)) {
        // It is not exactly the same afterwards, because the device on the other leg hears nothing for a moment, and then waits for a second.
        for (i, now) in walk.iter().enumerate() {
            if i == 0 || i == 4000 {
                for seconds in [f64::NAN, -1.0, f64::INFINITY] {
                    let bad = PerSide::new(|side| Readings {
                        seconds,
                        ..now[side]
                    });
                    let pushes = both(&mut *exo, &bad);
                    assert_eq!((pushes.right, pushes.left), (0.0, 0.0), "{name}");
                }
            }
            let (one, two) = (both(&mut *exo, now), both(&mut *other, now));
            if !(4000..5000).contains(&i) {
                assert!((one.right - two.right).abs() < 0.5, "{name}, {i}");
            }
        }
    }
}

#[test]
fn settings_without_sense_never_push() {
    let (fit, wearer) = (fit(), wearer());
    let bad = Wearer {
        kg: f64::NAN,
        ..wearer.clone()
    };
    let odd: [Box<dyn Exo>; 9] = [
        Box::new(Off),
        Box::new(Reactive::new(&fit, &wearer, f64::NAN)),
        Box::new(Reactive::new(&fit, &bad, 0.15)),
        Box::new(Rolling::new(&fit, &wearer, f64::NAN)),
        Box::new(Rolling::new(&fit, &bad, 0.15)),
        Box::new(Proportional::new(&fit, f64::NAN)),
        Box::new(Assisted::timed(&fit, f64::NAN)),
        Box::new(Assisted::shaping(&fit, f64::NAN)),
        Box::new(Assisted::amplified(&fit, f64::NAN)),
    ];
    let walk = walk(8.0);
    for mut exo in odd {
        for now in &walk {
            let pushes = both(&mut *exo, now);
            assert_eq!((pushes.right, pushes.left), (0.0, 0.0));
        }
    }
}

#[test]
fn the_simulated_person_can_wear_them() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/models/walker/walker.xml");
    let blueprint = Blueprint::from_file(path).unwrap();
    let sensors = Sensors::perfect(&World::new(&blueprint)).unwrap();
    let person = Wearer::new(&blueprint, &sensors).unwrap();
    // The tutorial's person, see `reference/walks.csv`, and the height of the ankle in `reference/standing_level.csv`.
    assert!((person.kg - 80.420_468).abs() < 1e-5);
    assert!((person.ankle - 0.051_789).abs() < 1e-6);
    assert_eq!(person.standing, sensors.standing(&blueprint).unwrap());
    let exo = Reactive::new(&fit(), &person, 0.15);
    for side in Side::BOTH {
        // After standing for 2 s, half of the weight is on each foot, if the insole has the right scale.
        let load = exo.last(side).unwrap().load.unwrap();
        assert!((f64::from(load.force) * 80.0 / (80.42 * GRAVITY / 2.0) - 1.0).abs() < 0.01);
    }
}
