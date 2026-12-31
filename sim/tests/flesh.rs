//! Flesh that gets firmer and thicker when the muscles under the cuff work.

use outrigger_sim::cuff::{Cuff, Flank, Strap, Worn};

const STEP: f64 = 0.002;

fn strapped(pressure: f64) -> Cuff {
    Cuff::strapped(Strap {
        pressure,
        ..Strap::default()
    })
}

/// How stiff it is for a slow push, in N/m at the cuff: the ankle leans 0.2° to each side of a frame that somebody holds.
fn stiffness(cuff: Cuff, active: [f64; 2]) -> f64 {
    let lean = 0.2_f64.to_radians();
    let held = Cuff { drag: 1e6, ..cuff };
    let [up, down] = [lean, -lean].map(|ankle| {
        let mut worn = Worn::new(held, 0.0);
        worn.tense(active[0], active[1]);
        // Slowly there, and then until it does not creep any more.
        for i in 0..5000 {
            worn.step(0.0, ankle * f64::from(i) / 5000.0, ankle / 10.0, STEP);
        }
        (0..5000)
            .map(|_| worn.step(0.0, ankle, 0.0, STEP))
            .last()
            .unwrap()
    });
    (up - down) / (2.0 * lean) / (0.3 * 0.3)
}

#[test]
fn a_tighter_strap_is_stiffer_as_measured_on_arms() {
    // Langlois and others (2020): linear in the pressure, and 1.96 times as stiff at 100 mmHg.
    let [none, half, full] =
        [0.01, 50.0, 100.0].map(|pressure| stiffness(strapped(pressure), [0.0; 2]));
    // If the strap hardly presses, a small push lifts one side off. Then the other one is alone.
    println!("{none:.0}, {half:.0}, {full:.0} N/m");
    let both = 2.0 * 1600.0;
    assert!((full / both - 1.96).abs() < 0.05, "{}", full / both);
    assert!((half / both - 1.48).abs() < 0.05, "{}", half / both);
}

#[test]
fn an_active_muscle_makes_its_side_about_twice_as_stiff() {
    // As measured on the shank with a stamp, relaxed and contracted. A frame that somebody presses on one side only.
    let side = |active: f64| {
        let cuff = Cuff {
            slack: 0.0,
            stiffening: 0.0,
            ..strapped(0.0)
        };
        let mut worn = Worn::new(Cuff { drag: 1e6, ..cuff }, 0.0);
        worn.tense(active, 0.0);
        (0..5000)
            .map(|_| worn.step(0.0, 0.03, 0.0, STEP))
            .last()
            .unwrap()
    };
    let (rest, half, full) = (side(0.0), side(0.5), side(1.0));
    // The swelling adds a bit.
    assert!((1.4..1.7).contains(&(half / rest)), "{}", half / rest);
    assert!((1.9..2.3).contains(&(full / rest)), "{}", full / rest);
}

#[test]
fn a_leg_at_rest_feels_the_strap_and_no_torque() {
    let strap = Strap {
        pressure: 30.0,
        ..Strap::default()
    };
    let mut worn = Worn::new(Cuff::strapped(strap), 0.1);
    for _ in 0..500 {
        assert!(worn.step(0.0, 0.1, 0.0, STEP).abs() < 1e-9);
    }
    assert!((worn.angle() - 0.1).abs() < 1e-9);
    for side in worn.holds() {
        assert!((strap.pressure_at(side) - 30.0).abs() < 1e-6);
    }
}

#[test]
fn a_muscle_that_works_presses_against_the_strap() {
    let strap = Strap::default();
    let mut worn = Worn::new(Cuff::strapped(strap), 0.0);
    let pressure = |worn: &Worn| worn.holds().map(|side| strap.pressure_at(side));
    worn.step(0.0, 0.0, 0.0, STEP);
    let rest = pressure(&worn);
    worn.tense(0.0, 0.8);
    for _ in 0..500 {
        worn.step(0.0, 0.0, 0.0, STEP);
    }
    let tense = pressure(&worn);
    println!("{rest:.1?} and {tense:.1?} mmHg");
    assert!(tense[1] > rest[1] + 5.0);
    // And relaxed again, it goes back.
    worn.tense(0.0, 0.0);
    for _ in 0..3000 {
        worn.step(0.0, 0.0, 0.0, STEP);
    }
    assert!((pressure(&worn)[1] - rest[1]).abs() < 3.0);
}

/// Motor, ankle and muscles all move. What they put in is in the flesh, in the rotor, or lost.
#[test]
fn no_energy_appears_when_flesh_gets_firmer() {
    for pressure in [0.0, 5.0, 30.0, 80.0] {
        let cuff = strapped(pressure);
        // Finer steps come closer to the truth.
        let off = [1.0, 4.0].map(|finer| {
            let step = STEP / finer;
            let mut worn = Worn::new(cuff, 0.0);
            let before = worn.stored();
            let (mut work, mut most, mut lost) = (0.0, 0.0_f64, 0.0);
            for i in 0..(4.0 / step) as u32 {
                let time = f64::from(i) * step;
                let ankle = |time: f64| 0.15 * (5.0 * time).sin();
                let rate = 0.75 * (5.0 * time).cos();
                let motor = 12.0 * (1.0 - (7.0 * time).cos());
                worn.tense(
                    (0.5 - 0.5 * (11.0 * time).cos()).powi(2),
                    0.5 - 0.5 * (9.0 * time).cos(),
                );
                let angle = worn.angle();
                let torque = worn.step(motor, ankle(time), rate, step);
                // The motor turns the frame, and the shank gets pushed. Both work against the toes-up direction.
                let into = -motor * (worn.angle() - angle) + torque * (ankle(time + step) - ankle(time));
                work += into;
                most = most.max(work.abs());
                assert!(worn.lost() >= lost - 1e-6, "heat cannot become work again");
                lost = worn.lost();
            }
            let moves = cuff.rotor * worn.rate().powi(2) / 2.0;
            let there = worn.stored() - before + worn.lost() + moves;
            println!("{pressure} mmHg: {work:.3} J and {:.3} J from muscles went in, {there:.3} J are there", worn.worked());
            (work + worn.worked() - there).abs()
        });
        assert!(off[0] < 0.05 && off[1] < 0.02, "{off:?} J");
    }
}

/// Yandell and others (2017): with 42 N·m, a soft exosuit put about 3.9 J into its interface at the shank. A stiff frame should take less, but
/// not by far.
#[test]
fn it_takes_about_as_much_energy_as_an_exosuit() {
    let held = Cuff {
        rotor: 1e-3,
        drag: 0.0,
        ..strapped(30.0)
    };
    let mut worn = Worn::new(held, 0.0);
    let before = worn.stored();
    let mut into = 0.0;
    for i in 0..150 {
        let time = f64::from(i) * STEP;
        worn.tense(0.0, time / 0.3 * 0.6);
        let (motor, angle) = (42.0 * time / 0.3, worn.angle());
        worn.step(motor, 0.0, 0.0, STEP);
        into -= motor * (worn.angle() - angle);
    }
    println!(
        "{into:.2} J, of which {:.2} are still there",
        worn.stored() - before
    );
    assert!((1.0..3.9).contains(&into), "{into} J");
}

#[test]
fn it_calms_down_after_the_muscles_went_wild() {
    for pressure in [5.0, 30.0, 80.0] {
        let mut worn = Worn::new(strapped(pressure), 0.0);
        for i in 0..5000 {
            // They switch on and off at once, which no real one does.
            let on = f64::from(u8::from(i % 100 < 50));
            worn.tense(on, 1.0 - on);
            worn.step(25.0 * (0.01 * f64::from(i)).sin(), 0.0, 0.0, STEP);
            assert!(worn.holds().iter().all(|side| *side >= 0.0));
        }
        worn.tense(0.3, 0.6);
        let after: Vec<f64> = (0..3000).map(|_| worn.step(20.0, 0.0, 0.0, STEP)).collect();
        let last = &after[2500..];
        let (low, high) = last.iter().fold((f64::MAX, f64::MIN), |(low, high), x| {
            (low.min(*x), high.max(*x))
        });
        assert!(
            high - low < 0.01,
            "{pressure} mmHg: from {low} to {high} N·m"
        );
        assert!((high - 20.0).abs() <= 0.76, "{pressure} mmHg: {high} N·m");
    }
}

#[test]
fn a_leg_that_does_not_know_muscles_is_as_before() {
    let same = |cuff: Cuff| {
        let (mut plain, mut tensed) = (Worn::new(cuff, 0.0), Worn::new(cuff, 0.0));
        (0..2000).all(|i| {
            let time = f64::from(i) * STEP;
            tensed.tense(time.sin().abs(), time.cos().abs());
            let ankle = 0.1 * (6.0 * time).sin();
            plain.step(9.0, ankle, 0.0, STEP).to_bits()
                == tensed.step(9.0, ankle, 0.0, STEP).to_bits()
        })
    };
    assert!(same(Cuff::default()));
    assert!(!same(strapped(30.0)));
}

#[test]
fn nonsense_does_nothing() {
    let mut worn = Worn::new(strapped(30.0), 0.0);
    worn.tense(f64::NAN, f64::INFINITY);
    assert!(worn.step(0.0, 0.0, 0.0, STEP).abs() < 1e-9);
    let odd = Cuff {
        back: Flank {
            share: -1.0,
            ..Flank::default()
        },
        ..strapped(30.0)
    };
    assert!(Worn::new(odd, 0.0).step(9.0, 0.0, 0.0, STEP).abs() < 1e-12);
}
