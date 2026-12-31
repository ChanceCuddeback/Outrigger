//! Holding up the toes, on a foot that hangs from a still shank. Its movement follows from Newton's law alone.

use outrigger::swing::Lift;

/// A foot of 1.6 kg with its shoe and a part of the device.
const LIFT: Lift = Lift {
    share: 1.0,
    kg: 1.6,
    middle: [0.05, -0.04],
    turns: 0.02,
    neutral: 0.0,
    returns: 0.15,
    most: 12.0,
};

/// The ankle does not move.
const REST: [f32; 2] = [0.0; 2];

/// What gravity does to the foot, in N·m. Positive pulls the toes down.
fn gravity(tilt: f64) -> f64 {
    1.6 * 9.81 * (0.05 * tilt.cos() + 0.04 * tilt.sin())
}

/// Lets the foot go at `from`, in rad, and gives its angle after each ms. The shank is upright.
fn hangs(lift: Lift, from: f64, seconds: f64) -> Vec<f64> {
    let (mut angle, mut rate) = (from, 0.0);
    (0..(seconds * 1000.0) as usize)
        .map(|_| {
            for _ in 0..10 {
                let torque = f64::from(lift.torque(angle as f32, angle as f32, rate as f32, REST));
                rate += (torque - gravity(angle)) / 0.02 * 1e-4;
                angle += rate * 1e-4;
            }
            angle
        })
        .collect()
}

#[test]
fn a_foot_that_hangs_comes_back_in_time_and_stays() {
    // 20° toes down, as after the push-off.
    let angles = hangs(LIFT, -0.35, 2.0);
    // Without help, it falls. With its middle at 3 cm in front of the ankle, gravity gives it 25 rad/s², so 0.125 rad in 0.1 s.
    let falls = hangs(Lift { share: 0.0, ..LIFT }, -0.35, 0.1)[99];
    assert!((falls + 0.475).abs() < 0.01, "{falls}");
    // 90 % of the way after the time that was asked for, and less than half of it at a third of the time.
    assert!(angles[150] > -0.05, "{}", angles[150]);
    assert!(angles[50] < -0.1, "{}", angles[50]);
    // It never goes far above neutral, and stays within 2° of it.
    assert!(angles.iter().all(|angle| *angle < 0.04));
    assert!(angles[1000..].iter().all(|angle| angle.abs() < 0.035));
}

#[test]
fn carries_a_part_of_the_foot_if_asked_to() {
    // With the toes far down, a share of the torque is just that share.
    for share in [0.25, 0.5] {
        let part = Lift { share, ..LIFT }.torque(-0.2, -0.2, 0.0, REST);
        assert!((part - share * LIFT.torque(-0.2, -0.2, 0.0, REST)).abs() < 1e-5);
    }
}

#[test]
fn leaves_a_foot_alone_whose_toes_are_up() {
    // 15° above neutral, somebody with a healthy shin lifts the toes without any help.
    assert!(LIFT.torque(0.26, 0.26, 0.0, REST) < 0.05);
    // And it never pushes the toes down, even if they come up fast.
    for angle in [-0.4, -0.1, 0.0, 0.2] {
        for rate in [-10.0, 0.0, 3.0, 10.0] {
            assert!(LIFT.torque(angle, angle, rate, REST) >= 0.0);
        }
    }
}

#[test]
fn slows_the_foot_down_after_the_heel_has_landed() {
    // Toes that fall faster get more torque.
    assert!(LIFT.torque(0.1, -0.05, -3.0, REST) > LIFT.torque(0.1, -0.05, -1.0, REST) + 1.0);
}

#[test]
fn never_gives_more_than_it_may_and_never_jumps() {
    let mut last = LIFT.torque(-1.5, -1.5, -20.0, REST);
    for i in -1500..1500 {
        let angle = i as f32 * 0.001;
        let torque = LIFT.torque(angle, angle, -20.0 * -angle.min(0.0), REST);
        assert!((0.0..=LIFT.most).contains(&torque));
        assert!((torque - last).abs() < 0.2 || i == -1500);
        last = torque;
    }
}

#[test]
fn makes_no_sense_of_nonsense() {
    for bad in [f32::NAN, f32::INFINITY, -1.0] {
        for lift in [
            Lift { share: bad, ..LIFT },
            Lift { kg: bad, ..LIFT },
            Lift { turns: bad, ..LIFT },
            Lift {
                returns: bad,
                ..LIFT
            },
            Lift { most: bad, ..LIFT },
        ] {
            assert_eq!(lift.torque(-0.3, -0.3, 0.0, REST), 0.0, "{lift:?}");
        }
    }
    let odd = Lift {
        neutral: f32::NAN,
        ..LIFT
    };
    assert_eq!(odd.torque(-0.3, -0.3, 0.0, REST), 0.0);
    assert_eq!(LIFT.torque(f32::NAN, -0.3, 0.0, REST), 0.0);
    assert_eq!(
        Lift {
            returns: 0.0,
            ..LIFT
        }
        .torque(-0.3, -0.3, 0.0, REST),
        0.0
    );
}

#[test]
fn carries_the_foot_along_with_an_ankle_that_speeds_up() {
    // An ankle that goes up with 1 g makes the foot twice as heavy. One that falls freely makes it weigh nothing.
    let holds = |push: [f32; 2]| LIFT.torque(0.2, -0.2, 0.0, push);
    let spring = holds([0.0, -9.81]);
    let weight = holds(REST) - spring;
    assert!((weight - gravity(0.2) as f32).abs() < 0.3, "{weight}");
    let twice = holds([0.0, 9.81]) - spring;
    assert!((twice / weight - 2.0).abs() < 0.15, "{twice}");
    // The middle of the foot is below the ankle. If the ankle goes forward, it stays behind, so the toes go down, and need more.
    let level = Lift {
        middle: [0.0, -0.04],
        ..LIFT
    };
    let more = level.torque(0.0, -0.2, 0.0, [10.0, 0.0]) - level.torque(0.0, -0.2, 0.0, REST);
    // Newton: 1.6 kg × 10 m/s² × 0.04 m.
    assert!((more - 0.64).abs() < 0.1, "{more}");
}

#[test]
fn a_foot_that_points_down_weighs_less_on_the_ankle() {
    // With the toes 51° down, the middle of the foot is right below the ankle, so gravity does not turn it.
    let holds = |tilt: f32, push: [f32; 2]| LIFT.torque(tilt, -0.2, 0.0, push);
    let weighs = |tilt: f32| holds(tilt, REST) - holds(tilt, [0.0, -9.81]);
    assert!(weighs(0.0) > 0.6, "{}", weighs(0.0));
    assert!(weighs(-0.896).abs() < 0.02, "{}", weighs(-0.896));
}
