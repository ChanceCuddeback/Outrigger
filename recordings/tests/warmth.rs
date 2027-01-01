//! The estimate of how warm the motor is, and what is left for the push, against the model of the motor itself.

use outrigger::{
    motor::{Build, Heat, Motor},
    warmth::{Cooling, Warmth},
};
use outrigger_ankle::{COOLING, MOTOR};
use trimline::skeg::Elapsed;

const DT: f32 = 0.004;

/// Numbers from 0 to 1 that look like chance, but are always the same.
struct Chance(u64);

impl Chance {
    fn next(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1);
        (self.0 >> 33) as f64 / (1_u64 << 31) as f64
    }
}

/// What the thermistor is like.
#[derive(Clone, Copy)]
enum Sensor {
    /// Off by this much at random, in K, once per second.
    Noisy(f64),
    /// It has come off, and reads the air.
    Loose,
    /// Between winding and housing: 1 is at the winding.
    Between(f64),
    None,
}

/// Somebody who walks: what the controller wants for push and lift in N·m, at a moment of the stride.
fn walks(time: f32, push: f32, lift: f32) -> [f32; 2] {
    let stride = (time / 1.1).fract();
    let bump = |from: f32, to: f32| {
        let share = (stride - from) / (to - from);
        if (0.0..1.0).contains(&share) {
            (std::f32::consts::PI * share).sin()
        } else {
            0.0
        }
    };
    [push * bump(0.1, 0.6), lift * bump(0.62, 0.95)]
}

struct Day {
    real: Motor,
    board: Warmth,
    /// The hottest winding and housing, in °C.
    hottest: [f64; 2],
    /// The smallest shares of push and lift.
    least: [f32; 2],
    /// The largest change of the share of the push within a step.
    jump: f32,
    share: [f32; 2],
    /// The smallest and the largest share of the push in the last third of the day.
    late: [f32; 2],
}

/// Walks for so many s with a real motor that is not quite what the board thinks.
fn day(
    real: Build,
    cooling: Cooling,
    (air, hot): (f64, Option<[f64; 2]>),
    wants: [f32; 2],
    sensor: Sensor,
    seconds: f32,
) -> Day {
    depending(0.0, real, cooling, (air, hot), wants, sensor, seconds)
}

/// The same for somebody who depends on the device so much, from 0 to 1.
fn depending(
    depends: f32,
    real: Build,
    cooling: Cooling,
    (air, hot): (f64, Option<[f64; 2]>),
    wants: [f32; 2],
    sensor: Sensor,
    seconds: f32,
) -> Day {
    let mut random = Chance(7);
    let mut real = Motor::new(real, air);
    if let Some([winding, housing]) = hot {
        real = real.warmed(winding, housing);
    }
    let mut out = Day {
        real,
        board: Warmth::new(cooling),
        hottest: [f64::MIN; 2],
        least: [1.0; 2],
        jump: 0.0,
        share: [1.0; 2],
        late: [1.0, 0.0],
    };
    let mut before = None;
    for i in 0..(seconds / DT) as usize {
        if i % 250 == 0 {
            let [winding, housing] = [out.real.winding(), out.real.housing()];
            let reads = match sensor {
                Sensor::Noisy(off) => Some(winding + off * (random.next() * 2.0 - 1.0)),
                Sensor::Loose => Some(air),
                Sensor::Between(share) => Some(housing + share * (winding - housing)),
                Sensor::None => None,
            };
            if let Some(reads) = reads {
                out.board.feel(reads as f32);
            }
        }
        let [push, lift] = walks((i as f32 * DT) % 1100.0, wants[0], wants[1]);
        let [pushes, lifts] = out.board.shares([push, lift], depends, DT);
        let torque = pushes * push - lifts * lift;
        out.board.spend(torque, DT);
        let current = MOTOR.current_for(f64::from(torque)).unwrap();
        let pushed = out
            .real
            .step(current, 0.0, Elapsed::seconds(f64::from(DT)))
            .unwrap();
        out.hottest = [
            out.hottest[0].max(pushed.winding),
            out.hottest[1].max(pushed.housing),
        ];
        out.least = [out.least[0].min(pushes), out.least[1].min(lifts)];
        if let Some(before) = before.replace(pushes) {
            out.jump = out.jump.max((pushes - before).abs());
        }
        out.share = [pushes, lifts];
        if i as f32 * DT > seconds * 2.0 / 3.0 {
            out.late = [out.late[0].min(pushes), out.late[1].max(pushes)];
        }
    }
    out
}

#[test]
fn it_knows_how_warm_the_motor_is() {
    // Somebody switched the board off and on again, and the motor was still hot.
    let day = day(
        MOTOR,
        COOLING,
        (35.0, Some([75.0, 62.0])),
        [12.0, 4.0],
        Sensor::Noisy(3.0),
        3600.0,
    );
    let knows = day.board.knows();
    assert!(
        (f64::from(knows.winding) - day.real.winding()).abs() < 2.0,
        "{knows:?}"
    );
    assert!(
        (f64::from(knows.housing) - day.real.housing()).abs() < 3.0,
        "{knows:?}"
    );
    assert!((knows.air - 35.0).abs() < 6.0, "{knows:?}");
    // And it says how sure it is.
    let errors = [
        f64::from(knows.winding) - day.real.winding(),
        f64::from(knows.housing) - day.real.housing(),
        f64::from(knows.air) - 35.0,
    ];
    for (error, unsure) in errors.iter().zip(knows.unsure) {
        assert!(error.abs() < 2.5 * f64::from(unsure), "{knows:?}");
    }
}

#[test]
fn on_a_normal_day_nobody_notices_it() {
    // That is 7.8 N·m (root mean square), as 62 kg need on level ground for 0.3 N·m per kg.
    let wants = [15.0, 5.0];
    let day = day(
        MOTOR,
        COOLING,
        (25.0, None),
        wants,
        Sensor::Noisy(3.0),
        7200.0,
    );
    assert_eq!(day.least, [1.0; 2], "{:?}", day.hottest);
}

#[test]
fn on_a_hot_day_it_pushes_less_and_stays_below_the_limits() {
    let day = day(
        MOTOR,
        COOLING,
        (45.0, None),
        [25.0, 7.0],
        Sensor::Noisy(3.0),
        3.0 * 3600.0,
    );
    let [winding, housing] = day.hottest;
    assert!(winding < 110.0 && housing < 80.0, "{:?}", day.hottest);
    // But it does not waste much of what it may.
    assert!(housing > 72.0, "{housing}");
    assert!(day.share[0] > 0.4, "{}", day.share[0]);
    assert!(day.late[1] - day.late[0] < 0.1, "{:?}", day.late);
    // The toes stay up, whatever happens to the push.
    assert_eq!(day.least[1], 1.0);
    // Without all this, it would have burned.
    let free = held(25.0, 7.0, 45.0);
    assert!(free[0] > 130.0, "{free:?}");
}

/// The hottest winding and housing if nobody cares.
fn held(push: f32, lift: f32, air: f64) -> [f64; 2] {
    let mut motor = Motor::new(MOTOR, air);
    let mut hottest = [0.0_f64; 2];
    for i in 0..(7200.0 / DT) as usize {
        let [push, lift] = walks((i as f32 * DT) % 1100.0, push, lift);
        let current = MOTOR.current_for(f64::from(push - lift)).unwrap();
        let now = motor.step(current, 0.0, Elapsed::seconds(f64::from(DT)));
        let now = now.unwrap();
        hottest = [hottest[0].max(now.winding), hottest[1].max(now.housing)];
    }
    hottest
}

#[test]
fn the_push_fades_and_never_jumps() {
    let day = day(
        MOTOR,
        COOLING,
        (45.0, None),
        [25.0, 7.0],
        Sensor::Noisy(3.0),
        5400.0,
    );
    assert!(day.least[0] < 0.9);
    // Less than 1 % within a tenth of a second.
    assert!(day.jump < 0.01 * DT / 0.1 * 10.0, "{}", day.jump);
}

#[test]
fn a_motor_that_is_not_what_it_should_be_stays_cool_enough() {
    let mut random = Chance(3);
    let mut worst = [0.0_f64; 2];
    let mut unsteady = 0.0_f32;
    for _ in 0..40 {
        let mut off = |by: f64| 1.0 + by * (2.0 * random.next() - 1.0);
        let real = Build {
            resistance: MOTOR.resistance * off(0.15),
            heat: Heat {
                winding: MOTOR.heat.winding * off(0.3),
                housing: MOTOR.heat.housing * off(0.3),
                inside: MOTOR.heat.inside * off(0.3),
                outside: MOTOR.heat.outside * off(0.3),
            },
            ..MOTOR
        };
        let air = 30.0 + 15.0 * off(1.0) / 2.0;
        let hot = Some([air + 20.0 * off(1.0), air + 10.0 * off(1.0)]);
        let day = day(
            real,
            COOLING,
            (air, hot),
            [25.0, 7.0],
            Sensor::Noisy(3.0),
            5400.0,
        );
        unsteady = unsteady.max(day.late[1] - day.late[0]);
        worst = [worst[0].max(day.hottest[0]), worst[1].max(day.hottest[1])];
        assert_eq!(day.least[1], 1.0);
    }
    println!("{worst:?} {unsteady}");
    // It does not swing up and down.
    assert!(unsteady < 0.25, "{unsteady}");
    // 110 and 80 °C are what it aims at. Nobody measures the housing.
    assert!(worst[0] < 115.0 && worst[1] < 90.0, "{worst:?}");
}

#[test]
fn a_bad_sensor_is_not_a_disaster() {
    for (sensor, winding, housing) in [
        // 170 and 123 °C without the second estimate. The wire of this motor is made for 180 °C and more (class C).
        (Sensor::Loose, 130.0, 90.0),
        (Sensor::None, 110.0, 80.0),
        (Sensor::Between(0.5), 120.0, 88.0),
    ] {
        let day = day(
            MOTOR,
            COOLING,
            (40.0, None),
            [25.0, 7.0],
            sensor,
            3.0 * 3600.0,
        );
        println!("{:?} {:?} {:?}", day.hottest, day.share, day.late);
        assert!(day.late[1] - day.late[0] < 0.2, "{:?}", day.late);
        assert!(
            day.hottest[0] < winding && day.hottest[1] < housing,
            "{:?}",
            day.hottest
        );
        assert!(day.share[0] > 0.3, "{:?}", day.share);
    }
}

#[test]
fn if_it_is_far_too_hot_the_push_goes_first_and_then_the_lift() {
    let hot = |winding: f32| {
        let mut board = Warmth::new(COOLING);
        for _ in 0..600 {
            board.feel(winding);
            board.spend(0.0, 1.0);
        }
        let mut shares = [1.0; 2];
        for i in 0..(60.0 / DT) as usize {
            let [push, lift] = walks(i as f32 * DT, 20.0, 5.0);
            shares = board.shares([push, lift], 0.0, DT);
        }
        shares
    };
    // For ten minutes without any current, so the housing is as warm.
    let [push, lift] = hot(79.0);
    assert!(push < 0.8 && lift >= 1.0, "{push} {lift}");
    // The housing is too warm now, but the winding could still bear it.
    let [push, lift] = hot(95.0);
    assert!(push <= 0.0 && lift >= 1.0, "{push} {lift}");
    let [push, lift] = hot(112.0);
    assert!(push <= 0.0 && lift < 0.5, "{push} {lift}");
}

#[test]
fn nonsense_changes_nothing() {
    let mut board = Warmth::new(COOLING);
    board.feel(40.0);
    board.shares([10.0, 0.0], 0.0, DT);
    board.spend(10.0, DT);
    let before = board;
    for reading in [f32::NAN, f32::INFINITY, -60.0, 400.0] {
        board.feel(reading);
    }
    board.spend(f32::NAN, DT);
    board.spend(1.0, f32::NAN);
    board.spend(1.0, -1.0);
    assert_eq!(board.shares([f32::NAN, 1.0], 0.0, DT), [0.0; 2]);
    assert_eq!(board.shares([1.0, 1.0], 0.0, f32::NAN), [0.0; 2]);
    assert_eq!(board.shares([1.0, 1.0], f32::NAN, DT), [0.0; 2]);
    assert_eq!(board, before);
    // A motor that makes no sense gets nothing.
    let broken = Cooling {
        build: Build {
            resistance: f64::NAN,
            ..MOTOR
        },
        ..COOLING
    };
    let mut board = Warmth::new(broken);
    assert_eq!(board.shares([5.0, 5.0], 1.0, DT), [0.0; 2]);
}

#[test]
fn right_after_it_was_switched_on_it_does_not_take_more_than_it_has_to() {
    // The motor ran until a moment ago. Both together could make 16 W here, and 30 W would be fine.
    let hot = Some([95.0, 70.0]);
    let day = day(
        MOTOR,
        COOLING,
        (40.0, hot),
        [14.0, 6.0],
        Sensor::Noisy(3.0),
        120.0,
    );
    println!(
        "restart {:?} {:?} {:?}",
        day.least,
        day.share,
        day.board.knows()
    );
    assert!(day.least[0] > 0.9, "{:?}", day.least);
}

#[test]
fn who_depends_on_it_keeps_the_push_for_as_long_as_the_winding_can_bear_it() {
    let hot = (45.0, Some([100.0, 80.0]));
    let walk = |depends| {
        let wants = [19.0, 7.0];
        depending(
            depends,
            MOTOR,
            COOLING,
            hot,
            wants,
            Sensor::Noisy(3.0),
            3600.0,
        )
    };
    let (can, half, needs) = (walk(0.0), walk(0.5), walk(1.0));
    println!(
        "depends {:?} {:?} | {:?} {:?} | {:?} {:?}",
        can.late, can.hottest, half.late, half.hottest, needs.late, needs.hottest
    );
    assert!(
        needs.late[0] > can.late[0] + 0.05,
        "{:?} {:?}",
        needs.late,
        can.late
    );
    assert!(can.late[0] < half.late[0] && half.late[0] < needs.late[0]);
    // The winding is still safe.
    assert!(needs.hottest[0] < 110.0, "{:?}", needs.hottest);
}

#[test]
fn what_is_left_of_the_push_makes_just_the_heat_that_may_come() {
    let mut board = Warmth::new(COOLING);
    board.feel(85.0);
    for _ in 0..1200 {
        // It gets cooler without a torque, and the thermistor says so.
        board.spend(0.0, 0.5);
        board.feel(70.0);
    }
    let mut share = 1.0;
    for _ in 0..(200.0 / DT) as usize {
        [share, _] = board.shares([22.0, 0.0], 0.0, DT);
    }
    let knows = board.knows();
    let Heat {
        housing, outside, ..
    } = MOTOR.heat;
    let [_, unsure, air] = knows.unsure.map(f64::from);
    let may = (80.0 - f64::from(knows.housing) - unsure) * housing / 300.0
        + (f64::from(knows.housing - knows.air) - air) / outside;
    let current = MOTOR.current_for(f64::from(22.0 * share)).unwrap();
    let makes =
        current.powi(2) * MOTOR.resistance * (1.0 + 0.00393 * (f64::from(knows.winding) - 25.0));
    assert!(share < 0.9);
    // Never more, and not much less: the iron makes a small torque a bit cheaper than the square says.
    assert!(
        (0.8..1.01).contains(&(makes / may)),
        "{makes} W of {may} W, {share}"
    );
}

#[test]
fn a_winding_that_gets_rid_of_its_heat_badly_stays_cool_because_the_thermistor_sees_it() {
    let real = Build {
        heat: Heat {
            inside: 1.8 * MOTOR.heat.inside,
            ..MOTOR.heat
        },
        ..MOTOR
    };
    let wants = [25.0, 7.0];
    let day = depending(
        1.0,
        real,
        COOLING,
        (40.0, None),
        wants,
        Sensor::Noisy(3.0),
        5400.0,
    );
    println!("bad {:?} {:?}", day.hottest, day.share);
    assert!(day.hottest[0] < 112.0, "{:?}", day.hottest);
}
