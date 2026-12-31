//! The map of the floor from a lidar on the shank, against a foot whose way is known.

use outrigger::floor::{Floor, Foot};

const DT: f64 = 0.002;
const FOOT: Foot = Foot {
    imu: [0.09, -0.03],
    ball: [0.135, -0.08],
    from: 0.12,
};
/// Where the lidar sits on the shank, forward and up from the ankle, in m.
const EYE: [f64; 2] = [0.07, 0.38];
/// A picture comes every 15 moments, and is 17 moments late.
const EVERY: usize = 15;
const LATE: usize = 17;

/// What the lidar sees from an ankle at this place, with an upright shank: 24 rows from 17° to 70° down.
fn picture(ankle: [f64; 2], floor: impl Fn(f64) -> f64) -> Vec<[f32; 2]> {
    (0..24)
        .filter_map(|row| {
            let (sin, cos) = (0.3 + 0.04 * f64::from(row)).sin_cos();
            (0..1500)
                .map(|k| 0.05 + 0.001 * f64::from(k))
                .find_map(|far| {
                    let point = [EYE[0] + far * cos, EYE[1] - far * sin];
                    (ankle[1] + point[1] <= floor(ankle[0] + point[0]))
                        .then_some(point.map(|x| x as f32))
                })
        })
        .collect()
}

/// 0 before, 1 after, and smooth in between, also in its speed and in how that changes.
fn ease(x: f64) -> f64 {
    let x = x.clamp(0.0, 1.0);
    x * x * x * (10.0 - 15.0 * x + 6.0 * x * x)
}

/// A foot that stands for 0.4 s, and then goes 70 cm forward in half a second, onto a floor that is higher by `rise` from 45 cm on. The ankle, in m.
fn way(time: f64, rise: f64) -> [f64; 2] {
    let s = (time - 0.4) / 0.5;
    let over = 0.12 * ease(2.0 * s) * (1.0 - ease(2.0 * s - 1.0));
    [
        0.6 * ease(1.4 * s - 0.4),
        0.08 + rise * ease(1.6 * s) + over,
    ]
}

/// Goes that way. Gives the time, the gap by the map, and the true one, both in m.
fn goes(rise: f64, sees: bool, wrong: f64) -> Vec<(f64, f64, f64)> {
    let floor = |x: f64| if x > 0.45 { rise } else { 0.0 };
    let mut map = Floor::new(FOOT);
    map.stand();
    (0..600)
        .map(|i| {
            let time = i as f64 * DT;
            let ankle = way(time, rise);
            let push = [0, 1].map(|k| {
                let [before, now, after] = [-DT, 0.0, DT].map(|dt| way(time + dt, rise)[k]);
                ((before + after - 2.0 * now) / (DT * DT) + wrong) as f32
            });
            let rests = if (0.4..0.9).contains(&time) { 0.0 } else { 1.0 };
            map.step(push, [0.0; 2], 0.0, [rests, rests, 0.0], DT as f32);
            if sees && i >= LATE && i % EVERY == 0 {
                let then = way(time - LATE as f64 * DT, rise);
                map.see(&picture(then, floor), LATE, 0.0);
            }
            let truth = ankle[1] - 0.08 - floor(ankle[0] + 0.135);
            (time, f64::from(map.gap().unwrap()), truth)
        })
        .collect()
}

#[test]
fn knows_the_gap_over_a_floor_that_it_saw_before() {
    // The accelerometer is off by 0.1 m/s².
    for rise in [0.0, 0.1, 0.15] {
        for (time, gap, truth) in goes(rise, true, 0.1) {
            assert!(
                (gap - truth).abs() < 0.015 || (0.55..0.78).contains(&time),
                "{gap} instead of {truth} at {time}, with a step of {rise}"
            );
        }
    }
}

#[test]
fn a_step_is_unknown_without_pictures() {
    // Just before it lands. This shows that the test above is about the lidar.
    let (_, gap, truth) = goes(0.15, false, 0.0)[445];
    assert!(truth < 0.01 && gap > 0.1, "{gap} {truth}");
}

#[test]
fn a_foot_does_not_go_through_the_floor() {
    let mut map = Floor::new(FOOT);
    map.stand();
    // It speeds up downward with 5 m/s² for 0.4 s. In the air, that would be 40 cm.
    for _ in 0..200 {
        map.step([0.0, -5.0], [0.0; 2], 0.0, [0.0; 3], DT as f32);
        assert!(map.gap().unwrap() > -0.01);
    }
}

#[test]
fn finds_a_foot_that_was_lost() {
    let mut map = Floor::new(FOOT);
    map.stand();
    // The accelerometer reads nonsense for a while. The foot really hangs still, 10 cm above the floor.
    for _ in 0..100 {
        map.step([0.0, 40.0], [0.0; 2], 0.0, [0.0; 3], DT as f32);
    }
    assert!(map.gap().unwrap() > 0.5);
    for i in 0..400 {
        map.step([0.0; 2], [0.0; 2], 0.0, [0.0; 3], DT as f32);
        if i % EVERY == 0 {
            map.see(&picture([0.0, 0.18], |_| 0.0), LATE, 0.0);
        }
    }
    let gap = map.gap().unwrap();
    assert!((gap - 0.1).abs() < 0.015, "{gap}");
}

#[test]
fn knows_nothing_before_the_first_picture_and_after_a_gap_in_time() {
    let mut map = Floor::new(FOOT);
    let rest = |map: &mut Floor, seconds: f32| map.step([0.0; 2], [0.0; 2], 0.0, [0.0; 3], seconds);
    let looks = |map: &mut Floor| {
        for _ in 0..=LATE {
            rest(map, DT as f32);
        }
        map.see(&picture([0.0, 0.13], |_| 0.0), LATE, 0.0);
        rest(map, DT as f32);
    };
    rest(&mut map, DT as f32);
    assert_eq!(map.gap(), None);
    looks(&mut map);
    let gap = map.gap().unwrap();
    assert!((gap - 0.05).abs() < 0.01, "{gap}");
    rest(&mut map, 0.2);
    assert_eq!(map.gap(), None);
    // A picture from before the gap says nothing about now.
    map.see(&picture([0.0, 0.13], |_| 0.0), LATE, 0.0);
    rest(&mut map, DT as f32);
    assert_eq!(map.gap(), None);
    looks(&mut map);
    let gap = map.gap().unwrap();
    assert!((gap - 0.05).abs() < 0.01, "{gap}");
}

#[test]
fn bad_numbers_change_nothing() {
    let mut map = Floor::new(FOOT);
    map.stand();
    map.step([0.0; 2], [0.0; 2], 0.0, [0.0; 3], DT as f32);
    let (gap, ankle) = (map.gap(), map.ankle());
    map.step([f32::NAN, 0.0], [0.0; 2], 0.0, [0.0; 3], DT as f32);
    map.step([0.0; 2], [0.0, f32::INFINITY], 0.0, [0.0; 3], DT as f32);
    map.step([0.0; 2], [0.0; 2], f32::NAN, [0.0; 3], DT as f32);
    map.step([0.0; 2], [0.0; 2], 0.0, [0.0; 3], f32::NAN);
    map.see(&[[f32::NAN, 0.0]; 50], 0, 0.0);
    map.see(&[[f32::INFINITY, 0.0]; 50], 0, 0.0);
    map.see(&[[0.3, f32::NEG_INFINITY]; 50], 0, 0.0);
    assert_eq!((map.gap(), map.ankle()), (gap, ankle));
}

/// Steps the map so many times with the same readings: what pushes the foot in m/s², and how calm it is.
fn holds(map: &mut Floor, times: usize, push: [f32; 2], calm: [f32; 3]) {
    for _ in 0..times {
        map.step(push, [0.0; 2], 0.0, calm, DT as f32);
    }
}

#[test]
fn a_push_that_is_always_wrong_does_not_carry_the_foot_away() {
    let mut map = Floor::new(FOOT);
    map.stand();
    // The foot hangs 10 cm above the floor for 4 s, and the accelerometer is off by 0.3 m/s². Alone, that would be 2.4 m.
    for i in 0..2000 {
        holds(&mut map, 1, [0.0, 0.3], [0.0; 3]);
        if i % EVERY == 0 {
            map.see(&picture([0.0, 0.18], |_| 0.0), LATE, 0.0);
        }
    }
    let gap = map.gap().unwrap();
    assert!((gap - 0.1).abs() < 0.012, "{gap}");
}

#[test]
fn a_foot_that_lies_still_stays_where_it_is() {
    let mut map = Floor::new(FOOT);
    map.stand();
    holds(&mut map, 2500, [0.1, 0.1], [1.0, 1.0, 0.0]);
    let [ahead, up] = map.ankle();
    assert!(
        ahead.abs() < 0.008 && (up - 0.08 + 0.08).abs() < 0.008,
        "{ahead} {up}"
    );
}

#[test]
fn a_heel_that_comes_up_turns_the_foot_around_its_ball() {
    // In 0.6 s, the foot tips forward by 0.6 rad. The accelerometer is off by 0.3 m/s² forward, which alone would be 5 cm.
    let tilt = |time: f64| -0.6 * ease(time / 0.6);
    let around = |[x, z]: [f64; 2], tilt: f64| {
        let (sin, cos) = tilt.sin_cos();
        let (x, z) = (x - 0.135, z + 0.08);
        [0.135 + x * cos - z * sin, x * sin + z * cos]
    };
    let mut map = Floor::new(FOOT);
    map.stand();
    let start = map.ankle();
    for i in 0..300 {
        let time = f64::from(i) * DT;
        let [before, now, after] = [-DT, 0.0, DT].map(|dt| around([0.09, -0.03], tilt(time + dt)));
        let push = [0, 1].map(|k| ((before[k] + after[k] - 2.0 * now[k]) / (DT * DT)) as f32);
        let rate = (tilt(time + DT) - tilt(time - DT)) / (2.0 * DT);
        map.step(
            [push[0] + 0.3, push[1]],
            [tilt(time) as f32, 0.0],
            rate as f32,
            [0.0, 1.0, 0.0],
            DT as f32,
        );
    }
    let ([ahead, up], truth) = (map.ankle(), around([0.0, 0.0], tilt(0.6)));
    let (ahead, up) = (
        f64::from(ahead - start[0]) - truth[0],
        f64::from(up - start[1]) - (truth[1] - 0.08),
    );
    assert!(ahead.abs() < 0.022 && up.abs() < 0.01, "{ahead} {up}");
    assert!(map.gap().unwrap() < 0.007);
}

#[test]
fn a_wrong_picture_does_not_move_a_foot_that_stands() {
    let mut map = Floor::new(FOOT);
    map.stand();
    let before = map.ankle()[1];
    // The shank leans on the cuff, so the floor seems 3 cm lower than it is.
    for i in 0..500 {
        holds(&mut map, 1, [0.0; 2], [1.0, 1.0, 0.0]);
        if i % EVERY == 0 {
            map.see(&picture([0.0, 0.11], |_| 0.0), LATE, 0.0);
        }
    }
    assert!((map.ankle()[1] - before).abs() < 0.003);
    assert!(map.gap().unwrap().abs() < 0.003);
}

/// A foot that went up by so many m, and then lies still for 0.3 s. Gives the gap.
fn rests_at(height: f32) -> f32 {
    let mut map = Floor::new(FOOT);
    map.stand();
    let push = height / (0.1 * 0.1);
    holds(&mut map, 50, [0.0, push], [0.0; 3]);
    holds(&mut map, 50, [0.0, -push], [0.0; 3]);
    holds(&mut map, 150, [0.0; 2], [1.0, 1.0, 0.0]);
    map.gap().unwrap()
}

#[test]
fn a_foot_that_lies_still_close_to_the_floor_is_on_it() {
    assert!(rests_at(0.025) < 0.002, "{}", rests_at(0.025));
    // But not one that somebody holds in the air.
    assert!((rests_at(0.12) - 0.12).abs() < 0.02, "{}", rests_at(0.12));
}

#[test]
fn a_foot_that_stops_to_turn_in_the_air_does_not_stop_to_move() {
    let mut map = Floor::new(FOOT);
    map.stand();
    // Up by 12 cm, and forward with 1 m/s. For 40 ms, it looks as if it lay still.
    holds(&mut map, 50, [10.0, 12.0], [0.0; 3]);
    holds(&mut map, 50, [0.0, -12.0], [0.0; 3]);
    let before = map.ankle()[0];
    holds(&mut map, 20, [0.0; 2], [1.0, 1.0, 0.0]);
    holds(&mut map, 80, [0.0; 2], [0.0; 3]);
    let far = map.ankle()[0] - before;
    assert!((far - 0.2).abs() < 0.01, "{far}");
}
