//! The whole way: from the readings of a trial to how good it is.

use recordings::{
    judge::{Row, Speed, judge, learn},
    made_up::{Dice, TOE_OFF, Walker, mounted},
    trial::{Moment, Trial},
};
use trimline::{Rotation, imu::Imu, nalgebra::Vector3};

/// Stands for 2 s, and then walks.
fn trial(walker: Walker, seconds: f64, speed: f32) -> Trial {
    let mut dice = Dice(11);
    let how = [Vector3::new(0.3, -2.0, 1.0), Vector3::new(2.5, 0.4, -0.9)]
        .map(|turn| Rotation::exp(&turn));
    let mut trial = Trial {
        name: String::new(),
        moments: vec![],
        heel_strikes: vec![],
        toe_offs: vec![],
        contacts: vec![],
        doing: vec![],
        insole_places: None,
    };
    for i in 0..(seconds * 200.0) as u32 {
        let time = f64::from(i) / 200.0;
        let walked = (time - 2.0).max(0.0) + 0.2 * walker.stride;
        let mut imus = walker.imus(walked);
        if time < 2.0 {
            imus = imus.map(|imu| Imu {
                gyro: Vector3::zeros(),
                ..imu
            });
        }
        for (imu, how) in imus.iter_mut().zip(&how) {
            *imu = mounted(imu, how);
            imu.gyro += Vector3::from_fn(|_, _| 0.02 * dice.noise());
            imu.accel += Vector3::from_fn(|_, _| 0.1 * dice.noise());
        }
        let [foot, shank] = imus.map(|imu| Imu {
            gyro: imu.gyro.cast(),
            accel: imu.accel.cast(),
        });
        let leg = walker.leg(walked);
        trial.moments.push(Moment {
            time,
            foot,
            shank,
            ankle: (leg.foot - leg.shank) as f32 + 0.3,
            ankle_torque: f32::NAN,
            stride: if time < 2.0 {
                f32::NAN
            } else {
                (walked / walker.stride).fract() as f32
            },
            insole: None,
            speed: if time < 2.0 { 0.0 } else { speed },
        });
    }
    let strikes = |share: f64| {
        let first = 2.0 + (share - 0.2) * walker.stride;
        let count = ((seconds - first) / walker.stride).ceil() as u32;
        (0..count)
            .map(|i| first + f64::from(i) * walker.stride)
            .collect::<Vec<_>>()
    };
    (trial.heel_strikes, trial.toe_offs) = (strikes(1.0), strikes(TOE_OFF));
    trial
}

const BRISK: Walker = Walker {
    stride: 1.1,
    size: 1.0,
};
const SLOW: Walker = Walker {
    stride: 1.9,
    size: 0.5,
};

#[test]
fn a_made_up_person_is_judged_well() {
    let trial = trial(BRISK, 60.0, 1.2);
    let hinge = learn([&trial]).unwrap();
    let row = judge(&trial, hinge);
    let all = row.strikes(None);
    assert_eq!(
        (all.lab, all.found, all.made_up),
        (trial.heel_strikes.len(), trial.heel_strikes.len(), 0)
    );
    assert!(all.mean_error < 0.03 && all.late < 0.05, "{all:?}");
    assert!(
        row.ankle_error() < 2.0_f64.to_radians(),
        "{}",
        row.ankle_error().to_degrees()
    );
}

#[test]
fn strikes_are_sorted_by_speed() {
    let (brisk, slow) = (trial(BRISK, 40.0, 1.2), trial(SLOW, 40.0, 0.5));
    let hinge = learn([&brisk]).unwrap();
    let mut row = judge(&brisk, hinge);
    row.add(&judge(&slow, hinge));
    assert_eq!(
        row.strikes(Some(Speed::Medium)).lab,
        brisk.heel_strikes.len()
    );
    assert_eq!(row.strikes(Some(Speed::Slow)).lab, slow.heel_strikes.len());
    assert_eq!(row.strikes(Some(Speed::Fast)).lab, 0);
    assert_eq!(
        row.strikes(None).lab,
        brisk.heel_strikes.len() + slow.heel_strikes.len()
    );
}

#[test]
fn what_the_lab_did_not_watch_is_not_made_up() {
    let mut trial = trial(BRISK, 40.0, 1.2);
    let hinge = learn([&trial]).unwrap();
    for moment in &mut trial.moments {
        if moment.time > 15.0 && moment.time < 25.0 {
            moment.stride = f32::NAN;
        }
    }
    trial.heel_strikes.retain(|at| *at <= 15.0 || *at >= 25.0);
    let all = judge(&trial, hinge).strikes(None);
    assert_eq!((all.found, all.made_up), (trial.heel_strikes.len(), 0));
}

#[test]
fn a_trial_without_steps_does_not_count_against_it() {
    let still = trial(
        Walker {
            stride: 1.0,
            size: 0.0,
        },
        10.0,
        0.0,
    );
    assert!(learn([&still]).is_none());
    let hinge = learn([&trial(BRISK, 20.0, 1.2)]).unwrap();
    let mut quiet = still;
    quiet.heel_strikes.clear();
    let mut row = Row::default();
    row.add(&judge(&quiet, hinge));
    assert_eq!((row.strikes(None).lab, row.strikes(None).made_up), (0, 0));
}
