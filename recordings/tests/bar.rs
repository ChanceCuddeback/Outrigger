//! The sensor between actuator and bar, against statics and dynamics on paper.

use outrigger::bar::{Bar, Give, Held, Load, Upright};

const G: f32 = 9.81;
const BARE: Upright = Upright {
    imu: 0.19,
    load: Load {
        kg: 0.0,
        middle: 0.0,
        turns: 0.0,
    },
};
/// 0.5 kg with their middle 0.24 m up, and hard to turn.
const HEAVY: Upright = Upright {
    load: Load {
        kg: 0.5,
        middle: 0.24,
        turns: 0.006,
    },
    ..BARE
};
const NOTHING: Held = Held {
    torque: 0.0,
    force: 0.0,
};
const DT: f32 = 0.002;

fn close(held: Held, torque: f32, force: f32) {
    assert!((held.torque - torque).abs() < 2e-4, "{held:?}");
    assert!((held.force - force).abs() < 2e-3, "{held:?}");
}

#[test]
fn torque_and_force_show_how_high_the_cuff_is() {
    for height in [0.25, 0.30, 0.38] {
        for force in [60.0, -20.0] {
            let shown = Held {
                torque: force * height,
                force,
            };
            let held = Bar::new(BARE).step(shown, 0.0, 0.0, DT).unwrap();
            close(held, force * height, force);
            assert!((held.height().unwrap() - height).abs() < 1e-4);
        }
    }
    let weak = Held {
        torque: 0.9,
        force: 3.0,
    };
    let held = Bar::new(BARE).step(weak, 0.0, 0.0, DT).unwrap();
    assert_eq!(held.height(), None);
}

#[test]
fn it_does_not_take_the_weight_of_the_cuff_for_a_push() {
    // The bar leans forward by 30° and is still, and nobody touches it. It would fall forward, so the actuator pushes it backward.
    let lean = 30_f32.to_radians();
    let force = 0.5 * G * lean.sin();
    let shown = Held {
        torque: force * 0.24,
        force,
    };
    // What holds the IMU up pushes against gravity, and so partly backward along the bar.
    let push = -G * lean.sin();
    close(
        Bar::new(HEAVY).step(shown, push, 0.0, DT).unwrap(),
        0.0,
        0.0,
    );
}

#[test]
fn it_does_not_take_a_swing_for_a_push() {
    // Around the axis, faster and faster forward: 80 rad/s². The bar is upright just now, and the actuator makes all of that.
    let faster = 80.0;
    let shown = Held {
        torque: -faster * (0.5 * 0.24 * 0.24 + 0.006),
        force: -faster * 0.5 * 0.24,
    };
    let mut bar = Bar::new(HEAVY);
    let mut held = NOTHING;
    for i in 0..50 {
        let rate = faster * DT * i as f32;
        held = bar.step(shown, faster * 0.19, rate, DT).unwrap();
    }
    assert!(
        held.torque.abs() < 0.01 && held.force.abs() < 0.05,
        "{held:?}"
    );
}

#[test]
fn it_learns_the_zero_of_the_sensor_while_nobody_wears_it() {
    // Leaning back a bit on a stand, with a sensor that is off.
    let lean = -0.2_f32;
    let (off, force) = ([0.8, -5.0], 0.5 * G * lean.sin());
    let mut bar = Bar::new(HEAVY);
    assert!(!bar.zero());
    for i in 0..500 {
        let shakes = if i % 2 == 0 { 0.05 } else { -0.05 };
        let shown = Held {
            torque: off[0] + force * 0.24 + shakes,
            force: off[1] + force - shakes,
        };
        bar.step(shown, -G * lean.sin(), 0.0, DT);
    }
    assert!(bar.zero());
    // Worn and upright.
    let shown = Held {
        torque: 15.0 + off[0],
        force: 50.0 + off[1],
    };
    let held = bar.step(shown, 0.0, 0.0, DT).unwrap();
    assert!((held.torque - 15.0).abs() < 0.02, "{held:?}");
    assert!((held.force - 50.0).abs() < 0.02, "{held:?}");
}

#[test]
fn nonsense_gives_nothing_and_leaves_no_trace() {
    let good = Held {
        torque: 15.0,
        force: 50.0,
    };
    let (mut bar, mut other) = (Bar::new(HEAVY), Bar::new(HEAVY));
    for _ in 0..10 {
        bar.step(good, 1.0, 0.5, DT);
        other.step(good, 1.0, 0.5, DT);
    }
    let odd = Held {
        torque: f32::NAN,
        ..good
    };
    for (shown, push, rate, seconds) in [
        (odd, 0.0, 0.0, DT),
        (good, f32::INFINITY, 0.0, DT),
        (good, 0.0, f32::NAN, DT),
        (good, 0.0, 0.0, 0.0),
        (good, 0.0, 0.0, f32::NAN),
    ] {
        assert_eq!(bar.step(shown, push, rate, seconds), None);
    }
    assert_eq!(bar.step(good, 1.0, 0.6, DT), other.step(good, 1.0, 0.6, DT));
}

/// A leg that rocks in its cuff by some rad to each side, once a second, while both swing by much more. Gyroscopes that are off.
fn rocks(give: &mut Give, by: f32, seconds: f32) -> Vec<[f32; 2]> {
    let turn = core::f32::consts::TAU;
    (0..(seconds / DT) as usize)
        .map(|i| {
            let phase = turn * (i as f32 + 0.5) * DT;
            let swing = 3.0 * phase.cos();
            let lean = give
                .step(swing + 0.01, swing + by * turn * phase.cos() - 0.01, DT)
                .unwrap();
            [lean, by * (turn * (i + 1) as f32 * DT).sin()]
        })
        .collect()
}

#[test]
fn two_gyroscopes_show_how_far_the_leg_moves_in_the_cuff() {
    let mut give = Give::default();
    let leans = rocks(&mut give, 0.03, 20.0);
    // What comes back each second is there. What stays the same, such as from the offsets, is not known.
    let last = &leans[leans.len() - 500..];
    let mean = |k: usize| last.iter().map(|pair| pair[k]).sum::<f32>() / 500.0;
    let (middle, truth) = (mean(0), mean(1));
    for [lean, right] in last {
        assert!(
            (lean - middle - right + truth).abs() < 0.004,
            "{lean} {right}"
        );
    }
    assert!((give.moves() - 0.06).abs() < 0.008, "{}", give.moves());
}

#[test]
fn it_forgets_how_loose_the_cuff_was_before_somebody_tightened_it() {
    let mut give = Give::default();
    rocks(&mut give, 0.06, 10.0);
    let loose = give.moves();
    rocks(&mut give, 0.02, 20.0);
    assert!(
        loose > 0.1 && give.moves() < 0.05,
        "{loose} {}",
        give.moves()
    );
}

#[test]
fn a_gyroscope_that_makes_no_sense_changes_nothing() {
    let mut give = Give::default();
    rocks(&mut give, 0.03, 5.0);
    let before = give;
    for (bar, shin, seconds) in [(f32::NAN, 0.0, DT), (0.0, f32::NAN, DT), (0.0, 0.0, -DT)] {
        assert_eq!(give.step(bar, shin, seconds), None);
        assert_eq!(give, before);
    }
}
