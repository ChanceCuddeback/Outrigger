//! The model of the motor against what physics and its datasheet say.

use outrigger::{
    limits::Guard,
    motor::{Build, Heat, Motor},
    warmth::Warmth,
};
use outrigger_ankle::{COOLING, LIMITS, MOTOR};
use trimline::skeg::{Controller, Elapsed};

const DT: f64 = 0.002;

fn tick() -> Elapsed<f64> {
    Elapsed::seconds(DT)
}

/// Holds this current for so many s, with a joint that turns at `rate`.
fn held(mut motor: Motor, current: f64, rate: f64, seconds: f64) -> Motor {
    for _ in 0..(seconds / DT) as usize {
        motor.step(current, rate, tick()).unwrap();
    }
    motor
}

#[test]
fn it_is_the_motor_of_the_datasheet() {
    // 10 N·m at 6.9 A, and 25 N·m at 21 A. The gears take their part of it.
    for (current, torque) in [(6.9, 10.0), (21.0, 25.0)] {
        let ours = MOTOR.torque_of(current) * (1.0 - MOTOR.rubs);
        assert!(
            (ours / torque - 1.0).abs() < 0.07,
            "{ours} and {torque} N·m"
        );
    }
    // 1232.6 g·cm² behind gears of 8:1.
    assert!((MOTOR.inertia() - 0.00789).abs() < 1e-4);
    // Without a load, it stops to speed up between the rated 243 and the 360 rpm of the datasheet.
    let fastest = MOTOR.volts / (MOTOR.gear * MOTOR.constant) * 60.0 / std::f64::consts::TAU;
    assert!((243.0..360.0).contains(&fastest), "{fastest} rpm");
}

#[test]
fn a_held_torque_ends_at_the_temperature_that_ohm_says() {
    let current = 6.9;
    let warm = held(Motor::new(MOTOR, 25.0), current, 0.0, 7200.0);
    let Build {
        resistance,
        heat: Heat {
            inside, outside, ..
        },
        ..
    } = MOTOR;
    // The winding gets current² · resistance, and copper resists 0.39 % more for each K.
    let gain = current * current * resistance * (inside + outside);
    let rise = gain / (1.0 - 0.00393 * gain);
    let found = warm.winding() - 25.0;
    assert!((found / rise - 1.0).abs() < 0.01, "{found} and {rise} K");
    let share = (warm.housing() - 25.0) / found;
    assert!((share - outside / (inside + outside)).abs() < 0.01);
    // That is what the rating means: hot, and not too hot for a winding.
    assert!(
        (80.0..115.0).contains(&warm.winding()),
        "{}",
        warm.winding()
    );
}

#[test]
fn no_heat_gets_lost() {
    let mut motor = Motor::new(MOTOR, 20.0);
    let (mut made, mut left) = (0.0, 0.0);
    for i in 0..300_000 {
        let time = f64::from(i) * DT;
        left += (motor.housing() - 20.0) / MOTOR.heat.outside * DT;
        let now = motor.step(12.0 * time.sin(), 0.0, tick()).unwrap();
        made += now.loss * DT;
    }
    let kept = (motor.winding() - 20.0) * MOTOR.heat.winding
        + (motor.housing() - 20.0) * MOTOR.heat.housing;
    assert!(left > 0.1 * made);
    assert!(
        ((kept + left) / made - 1.0).abs() < 1e-3,
        "{kept} + {left} of {made} J"
    );
}

#[test]
fn it_cools_down_to_the_air() {
    let hot = held(Motor::new(MOTOR, 30.0), 10.0, 0.0, 600.0);
    assert!(hot.winding() > 80.0);
    let cold = held(hot, 0.0, 0.0, 20_000.0);
    assert!((cold.winding() - 30.0).abs() < 0.1 && (cold.housing() - 30.0).abs() < 0.1);
}

#[test]
fn a_hot_motor_is_weaker_and_makes_more_heat() {
    let mut cold = Motor::new(MOTOR, 25.0);
    let mut hot = held(Motor::new(MOTOR, 25.0), 6.9, 0.0, 7200.0);
    let [cold, hot] = [&mut cold, &mut hot].map(|motor| {
        let mut now = None;
        for _ in 0..100 {
            now = motor.step(5.0, 0.0, tick());
        }
        now.unwrap()
    });
    // Magnets lose 0.11 % for each K. The housing is about 45 K warmer.
    let weaker = 1.0 - hot.torque / cold.torque;
    assert!((0.03..0.08).contains(&weaker), "{weaker}");
    assert!(
        (1.2..1.4).contains(&(hot.loss / cold.loss)),
        "{}",
        hot.loss / cold.loss
    );
}

#[test]
fn the_torque_follows_the_current_and_that_takes_time() {
    let mut motor = Motor::new(MOTOR, 25.0);
    let goal = MOTOR.torque_of(8.0);
    let fine = Elapsed::seconds(MOTOR.follows / 50.0);
    let mut now = 0.0;
    for _ in 0..50 {
        now = motor.step(8.0, 0.0, fine).unwrap().current;
    }
    assert!((now / 8.0 - 0.632).abs() < 0.01, "{now}");
    for _ in 0..500 {
        now = motor.step(8.0, 0.0, fine).unwrap().torque;
    }
    assert!((now / goal - 1.0).abs() < 0.01);
}

#[test]
fn it_asks_for_the_current_that_gives_the_torque() {
    for torque in [-20.0, -3.0, 0.0, 0.5, 9.0, 25.0] {
        let current = MOTOR.current_for(torque).unwrap();
        assert!((MOTOR.torque_of(current) - torque).abs() < 1e-9);
    }
    // More than it can do gives all that it can do.
    for torque in [1e3, -1e3] {
        assert!((MOTOR.current_for(torque).unwrap() - MOTOR.most.copysign(torque)).abs() < 1e-9);
    }
    // More than it can: its largest current, in the right direction.
    for nonsense in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(MOTOR.current_for(nonsense), None);
    }
    assert_eq!(MOTOR.current_for(1000.0).unwrap(), MOTOR.most);
    assert_eq!(MOTOR.current_for(-28.0).unwrap(), -MOTOR.most);
}

#[test]
fn friction_grows_with_the_load() {
    let drag = |torque| {
        let current = MOTOR.current_for(torque).unwrap();
        held(Motor::new(MOTOR, 25.0), current, 0.0, 0.2)
            .step(current, 0.0, tick())
            .unwrap()
            .drag
    };
    assert!((drag(0.0) - MOTOR.sticks).abs() < 1e-9);
    for torque in [14.0, -14.0] {
        let more = (drag(torque) - MOTOR.sticks) / 14.0;
        assert!((more - MOTOR.rubs).abs() < 0.001, "{more}");
    }
}

#[test]
fn the_battery_limits_how_fast_it_can_push() {
    let fastest = MOTOR.volts / (MOTOR.gear * MOTOR.constant);
    let push = |rate| {
        held(Motor::new(MOTOR, 25.0), 10.0, rate, 0.1)
            .step(10.0, rate, tick())
            .unwrap()
            .current
    };
    // An ankle never turns faster than about 10 rad/s, and there it does not matter.
    assert!((push(10.0) - 10.0).abs() < 1e-6);
    // It cannot push beyond that speed, but it can brake.
    assert!(push(1.05 * fastest) < 0.0);
    assert!((push(-1.05 * fastest) - 10.0).abs() < 1e-6);
    // The other way round, it is the same.
    let pull = held(Motor::new(MOTOR, 25.0), -10.0, -1.05 * fastest, 0.1)
        .step(-10.0, -1.05 * fastest, tick())
        .unwrap();
    assert!((pull.current + push(1.05 * fastest)).abs() < 1e-9);
}

#[test]
fn makes_no_sense_of_numbers_that_are_none() {
    let mut motor = held(Motor::new(MOTOR, 25.0), 5.0, 1.0, 1.0);
    let before = motor;
    for (current, rate, seconds) in [
        (f64::NAN, 0.0, DT),
        (1.0, f64::INFINITY, DT),
        (1.0, 0.0, f64::NAN),
        (1.0, 0.0, -DT),
        (1.0, 0.0, 1.5),
    ] {
        assert!(
            motor
                .step(current, rate, Elapsed::seconds(seconds))
                .is_none()
        );
        assert_eq!(motor, before);
    }
    // And a motor of such numbers does nothing.
    let broken = Build {
        resistance: f64::NAN,
        ..MOTOR
    };
    assert!(Motor::new(broken, 25.0).step(1.0, 0.0, tick()).is_none());
}

#[test]
fn the_winding_does_not_burn_even_if_a_controller_wants_everything() {
    // All that the motor has, all the time. 2 hours are enough to get as warm as it can.
    let (mut guard, mut motor) = (Guard::new(LIMITS), Motor::new(MOTOR, 25.0));
    let mut board = Warmth::new(COOLING);
    let (mut hottest, step) = (0.0_f64, DT as f32);
    for i in 0..(7200.0 / DT) as usize {
        if i % 500 == 0 {
            board.feel(motor.winding() as f32);
        }
        let [push, _] = board.shares([25.0, 0.0], 0.0, step);
        let wanted = Some(25.0 * push);
        let torque = guard.step(&wanted, Elapsed::seconds(step)).unwrap();
        board.spend(torque, step);
        let current = MOTOR.current_for(f64::from(torque)).unwrap();
        hottest = hottest.max(motor.step(current, 0.0, tick()).unwrap().winding);
    }
    println!(
        "{hottest} °C in the winding, {} °C outside",
        motor.housing()
    );
    // The housing is what holds it back here. Without the estimate, the guard alone would let it burn.
    assert!(hottest < 110.0 && motor.housing() < 80.0, "{hottest} °C");
}
