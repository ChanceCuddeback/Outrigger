//! The angle of a hinge from what both sides of it feel, against a made-up leg whose angle is known exactly.

use outrigger::{
    ankle::{Hinge, JointAngle},
    joint::{Places, SharedJoint},
};
use trimline::{
    imu::Imu,
    nalgebra::{UnitQuaternion, Vector3},
    skeg::{Controller, Elapsed},
};

const GRAVITY: f64 = 9.80665;
/// From the axis to the IMUs, along the axes of foot and shank, in m.
const PLACES: [[f64; 3]; 2] = [[0.06, 0.06, -0.06], [0.0, 0.05, 0.19]];

/// How a value goes over time: it, how fast it changes, and how fast that does.
type Path = [f64; 3];

fn wave(time: f64, size: f64, turns: f64, shift: f64) -> Path {
    let (sin, cos) = (turns * time + shift).sin_cos();
    [size * sin, size * turns * cos, -size * turns * turns * sin]
}

fn sum(parts: &[Path]) -> Path {
    [0, 1, 2].map(|i| parts.iter().map(|part| part[i]).sum())
}

/// Two IMUs beside a joint that gets thrown around by up to about 2 g.
#[derive(Clone, Copy)]
struct Leg {
    /// How each IMU is turned on its part.
    crooked: [Vector3<f64>; 2],
    /// What the gyroscopes read too much, in rad/s.
    offsets: [f64; 2],
    noise: f64,
    /// How much the joint gets pushed, as a share of the usual.
    shaken: f64,
}

const LEG: Leg = Leg {
    crooked: [Vector3::new(0.0, 0.0, 0.0), Vector3::new(0.0, 0.0, 0.0)],
    offsets: [0.0; 2],
    noise: 0.0,
    shaken: 1.0,
};

/// Noise that is the same each time.
struct Dice(u64);

impl Dice {
    fn noise(&mut self) -> f64 {
        (0..12)
            .map(|_| {
                self.0 = self
                    .0
                    .wrapping_mul(6_364_136_223_846_793_005)
                    .wrapping_add(1_442_695_040_888_963_407);
                (self.0 >> 32) as f64 / f64::from(u32::MAX)
            })
            .sum::<f64>()
            - 6.0
    }
}

impl Leg {
    /// How far foot and shank are tilted, toes up, in rad.
    fn tilts(time: f64) -> [Path; 2] {
        let step = std::f64::consts::TAU * 0.9;
        [
            sum(&[
                wave(time, 0.35, step, 0.4),
                wave(time, 0.12, 2.0 * step, 1.0),
            ]),
            sum(&[
                wave(time, 0.4, step, 2.0),
                wave(time, 0.08, 2.0 * step, 0.3),
            ]),
        ]
    }

    /// The angle between them.
    fn angle(time: f64) -> f64 {
        let [foot, shank] = Self::tilts(time);
        foot[0] - shank[0]
    }

    fn feels(&self, time: f64, dice: &mut Dice) -> [Imu<f32>; 2] {
        let step = std::f64::consts::TAU * 0.9;
        // The joint speeds up and slows down forward, and goes up and down.
        let push = Vector3::new(
            wave(time, 0.3 * self.shaken, step, 0.0)[2]
                + wave(time, 0.04 * self.shaken, 3.0 * step, 1.0)[2],
            0.0,
            GRAVITY + wave(time, 0.05 * self.shaken, 2.0 * step, 0.5)[2],
        );
        let tilts = Self::tilts(time);
        [0, 1].map(|i| {
            let [tilt, rate, faster] = tilts[i];
            // Toes up is a turn around the axis that points to the right.
            let axis = -Vector3::y();
            let part = UnitQuaternion::new(axis * tilt);
            let arm = part * Vector3::from(PLACES[i]);
            let accel = push
                + (axis * faster).cross(&arm)
                + (axis * rate).cross(&(axis * rate).cross(&arm));
            let sees = (part * UnitQuaternion::new(self.crooked[i])).inverse();
            let mut noisy = |v: Vector3<f64>, size: f64| {
                v.map(|x| (x + size * self.noise * dice.noise()) as f32)
            };
            Imu {
                gyro: noisy(sees * (axis * (rate + self.offsets[i])), 0.002),
                accel: noisy(sees * accel, 0.03),
            }
        })
    }

    fn hinge(&self) -> Hinge {
        let sees = |i: usize, v: Vector3<f64>| {
            (UnitQuaternion::new(self.crooked[i]).inverse() * v).cast::<f32>()
        };
        Hinge {
            on_foot: sees(0, -Vector3::y()),
            on_shank: sees(1, -Vector3::y()),
            foot_up: sees(0, Vector3::z()),
            shank_up: sees(1, Vector3::z()),
        }
    }

    fn places(&self) -> Places {
        let sees = |i: usize| {
            (UnitQuaternion::new(self.crooked[i]).inverse() * Vector3::from(PLACES[i]))
                .cast::<f32>()
        };
        Places {
            foot: sees(0),
            shank: sees(1),
        }
    }

    fn joint(&self) -> SharedJoint {
        SharedJoint::new(self.hinge(), self.places())
    }

    /// The largest error in rad from the first to the second time, in s, with so many readings per second.
    fn worst(&self, from: f64, to: f64, rate: f64) -> f64 {
        let (mut joint, mut dice) = (self.joint(), Dice(3));
        let mut worst = 0.0_f64;
        for i in 0..(to * rate) as usize {
            let time = i as f64 / rate;
            let angle = joint
                .step(
                    &self.feels(time, &mut dice),
                    Elapsed::seconds(1.0 / rate as f32),
                )
                .unwrap();
            if time >= from {
                worst = worst.max((f64::from(angle) - Self::angle(time)).abs());
            }
        }
        worst
    }
}

#[test]
fn knows_the_angle_although_the_leg_is_never_calm() {
    let worst = LEG.worst(1.0, 20.0, 500.0).to_degrees();
    assert!(worst < 0.4, "{worst}°");
    // Each IMU on its own takes the push for gravity.
    let (mut alone, mut dice, mut off) = (JointAngle::new(LEG.hinge()), Dice(3), 0.0_f64);
    for i in 0..10_000 {
        let time = f64::from(i) / 500.0;
        let ankle = alone
            .step(&LEG.feels(time, &mut dice), Elapsed::seconds(0.002))
            .unwrap();
        if i > 5000 {
            off = off.max(
                (f64::from(ankle.angle) - Leg::angle(time))
                    .abs()
                    .to_degrees(),
            );
        }
    }
    assert!(off > 3.0 * worst.max(0.4), "{off}°");
}

#[test]
fn does_not_mind_how_the_imus_sit_or_how_often_they_read() {
    let crooked = Leg {
        crooked: [Vector3::new(0.4, -1.1, 0.3), Vector3::new(-0.7, 2.0, 0.5)],
        ..LEG
    };
    for (leg, rate) in [(crooked, 500.0), (LEG, 250.0), (LEG, 1000.0)] {
        let worst = leg.worst(1.0, 10.0, rate).to_degrees();
        assert!(worst < 0.8, "{worst}° at {rate} Hz");
    }
}

#[test]
fn makes_up_for_gyroscopes_that_are_off() {
    let off = Leg {
        offsets: [0.02, -0.015],
        noise: 1.0,
        ..LEG
    };
    // 2° for each second, if nothing holds them. The pushes do that at once, and the offset is known after some minutes.
    let (early, late) = (off.worst(5.0, 20.0, 500.0), off.worst(240.0, 255.0, 500.0));
    let (early, late) = (early.to_degrees(), late.to_degrees());
    assert!(early < 1.6, "{early}°");
    assert!(late < 0.7, "{late}°");
}

#[test]
fn a_jolt_hardly_moves_it() {
    let (mut joint, mut dice) = (LEG.joint(), Dice(3));
    let mut worst = 0.0_f64;
    for i in 0..5000 {
        let time = f64::from(i) / 500.0;
        let mut imus = LEG.feels(time, &mut dice);
        // A heel that lands: one side feels 20 g for 4 ms, the other one a moment later and less.
        match i % 550 {
            0 | 1 => imus[0].accel += Vector3::new(60.0, 0.0, 196.0),
            2 | 3 => imus[1].accel += Vector3::new(-80.0, 0.0, 40.0),
            _ => {}
        }
        let angle = joint.step(&imus, Elapsed::seconds(0.002)).unwrap();
        if i > 1000 {
            worst = worst.max((f64::from(angle) - Leg::angle(time)).abs().to_degrees());
        }
    }
    assert!(worst < 1.0, "{worst}°");
}

#[test]
fn bad_readings_give_nothing_and_change_nothing() {
    let (mut joint, mut dice) = (LEG.joint(), Dice(3));
    let tick = Elapsed::seconds(0.002);
    for i in 0..500 {
        joint.step(&LEG.feels(f64::from(i) / 500.0, &mut dice), tick);
    }
    let (good, before) = (LEG.feels(1.0, &mut dice), joint);
    for bad in [f32::NAN, f32::INFINITY] {
        for part in 0..4 {
            let mut imus = good;
            match part {
                0 | 1 => imus[part].gyro.x = bad,
                _ => imus[part - 2].accel.z = bad,
            }
            assert_eq!(joint.step(&imus, tick), None);
            assert_eq!(joint, before);
        }
        assert_eq!(joint.step(&good, Elapsed::seconds(bad)), None);
        assert_eq!(joint, before);
    }
    assert!(joint.step(&good, tick).is_some());
}

#[test]
fn falling_freely_it_goes_by_the_gyroscopes() {
    // Without any push, there is no direction to compare.
    let (mut joint, tick) = (LEG.joint(), Elapsed::seconds(0.002));
    let still = LEG.hinge();
    let up = |v: Vector3<f32>| Imu {
        gyro: Vector3::zeros(),
        accel: v * GRAVITY as f32,
    };
    for _ in 0..500 {
        joint
            .step(&[up(still.foot_up), up(still.shank_up)], tick)
            .unwrap();
    }
    let falls = |rate: f32| Imu {
        gyro: still.on_foot * rate,
        // What turns pushes itself outward, even in free fall.
        accel: -Vector3::from(PLACES[0])
            .cast::<f32>()
            .component_mul(&Vector3::new(1.0, 0.0, 1.0))
            * rate
            * rate,
    };
    let mut angle = 0.0_f32;
    for _ in 0..500 {
        let shank = Imu {
            gyro: Vector3::zeros(),
            accel: Vector3::zeros(),
        };
        angle = joint.step(&[falls(0.1), shank], tick).unwrap();
    }
    assert!((angle - 0.1).abs() < 0.01, "{angle}");
}

#[test]
fn standing_says_where_it_is_and_a_gap_starts_it_anew() {
    let (mut joint, mut dice, tick) = (LEG.joint(), Dice(3), Elapsed::seconds(0.002));
    assert!(!joint.stand(0.1), "it has seen nothing yet");
    for i in 0..1000 {
        joint.step(&LEG.feels(f64::from(i) / 500.0, &mut dice), tick);
    }
    assert!(!joint.stand(f32::NAN));
    assert!(joint.stand(0.1));
    let next = joint.step(&LEG.feels(2.0, &mut dice), tick).unwrap();
    assert!((next - 0.1).abs() < 0.02, "{next}");
    // The zero stays after a gap, and the angle is that of the new moment.
    let moved = Leg::angle(5.3) - Leg::angle(1.998) + 0.1;
    let after = joint
        .step(&LEG.feels(5.3, &mut dice), Elapsed::seconds(3.302))
        .unwrap();
    assert!(
        (f64::from(after) - moved).abs() < 0.35,
        "{after} and not {moved}"
    );
    let mut last = after;
    for i in 1..500 {
        last = joint
            .step(&LEG.feels(5.3 + f64::from(i) / 500.0, &mut dice), tick)
            .unwrap();
    }
    let moved = Leg::angle(5.3 + 499.0 / 500.0) - Leg::angle(1.998) + 0.1;
    assert!(
        (f64::from(last) - moved).abs() < 0.03,
        "{last} and not {moved}"
    );
}

#[test]
fn a_strong_push_counts_less_than_gravity() {
    // While the leg is pushed hard, straps and frames give, so both sides see it 5° apart. Once with 1 g, and once with 2.5 g.
    let moves = |strong: f32| {
        let (mut joint, tick) = (LEG.joint(), Elapsed::seconds(0.002));
        let hinge = LEG.hinge();
        let feels = |angle: f32, size: f32| Imu {
            gyro: Vector3::zeros(),
            accel: Vector3::new(angle.sin(), 0.0, angle.cos()) * size * GRAVITY as f32,
        };
        assert!((hinge.foot_up - Vector3::z()).norm() < 1e-6);
        for _ in 0..2000 {
            joint.step(&[feels(0.0, 1.0); 2], tick).unwrap();
        }
        let mut angle = 0.0;
        for _ in 0..100 {
            let pushed = [feels(5_f32.to_radians(), strong), feels(0.0, strong)];
            angle = joint.step(&pushed, tick).unwrap();
        }
        angle.abs().to_degrees()
    };
    assert!(moves(1.0) > 1.0, "{}°", moves(1.0));
    assert!(moves(2.5) < 0.4, "{}°", moves(2.5));
}
