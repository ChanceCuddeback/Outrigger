//! The frame of the ankle device, and where its sensors sit.

use outrigger::ankle::FindHinge;
use outrigger_ankle::{
    BAR_IMU, BAR_LOAD, CUFF_IMU, CUFF_KG, HEIGHT, LIDAR, Mount, OUTSIDE, PLATE_IMU, Part, RANGES,
    SENSOR, Side, VIEW, Wearer, conducts, controller, hinge, places, point, reach, row_sums, rows,
    shown, upright,
};
use recordings::made_up::Roller;
use trimline::{imu::Imu, nalgebra::Vector3, skeg::Elapsed};

const BOTH: [Side; 2] = [Side::Right, Side::Left];

#[test]
fn both_devices_are_built_alike_and_their_frames_are_right_handed() {
    for mount in [PLATE_IMU, BAR_IMU, LIDAR] {
        let [right, left] = BOTH.map(|side| mount.place(side));
        assert_eq!((right.x, right.z), (left.x, left.z));
        // The right device has everything that is outside on its right, and y points to the left.
        assert_eq!(right.y, -left.y);
        assert!(left.y + OUTSIDE > 0.0);
        for side in BOTH {
            let axes = mount.turned(side).to_rotation_matrix();
            assert!((axes.matrix().determinant() - 1.0).abs() < 1e-5);
        }
    }
    // Something that looks outward does so on both legs.
    let tilted = Mount {
        part: Part::Bar,
        place: [0.0; 3],
        turn: [0.0, 0.0, -0.5],
    };
    let [right, left] = BOTH.map(|side| tilted.turned(side) * Vector3::x());
    assert!(right.y < -0.4 && left.y > 0.4 && (right.x - left.x).abs() < 1e-6);
}

#[test]
fn a_walk_finds_the_same_hinge_as_the_drawing() {
    // A made-up walk, seen by IMUs with the axes of the device. `FindHinge` only has their readings.
    let leg = Roller {
        heel: -0.06,
        ball: 0.135,
        height: f64::from(HEIGHT),
        imu: [f64::from(PLATE_IMU.place[0]), f64::from(PLATE_IMU.place[2])],
        slope: 0.0,
        length: 1.2,
    };
    for side in BOTH {
        let mut find = FindHinge::new();
        for i in 0..10_000 {
            find.add(&leg.imus(f64::from(i) * 0.002).map(|imu| Imu {
                gyro: imu.gyro.map(|x| x as f32),
                accel: imu.accel.map(|x| x as f32),
            }));
        }
        let (found, drawn) = (find.hinge().unwrap(), hinge(side));
        for (found, drawn) in [
            (found.on_foot, drawn.on_foot),
            (found.on_shank, drawn.on_shank),
        ] {
            assert!((found - drawn).norm() < 0.02, "{found} {drawn}");
        }
        assert_eq!(
            (drawn.foot_up, drawn.shank_up),
            (Vector3::z(), Vector3::z())
        );
    }
}

#[test]
fn the_middle_of_the_lidar_hits_the_floor_where_a_drawing_says() {
    // On paper: 22 cm above the axis and 8 cm more above the floor, 44° down.
    let (height, down) = (0.22 + 0.08_f32, 44_f32.to_radians());
    let [forward, up] = point(0.0, 0.0, height / down.sin()).unwrap();
    assert!((forward - height / down.tan()).abs() < 0.003, "{forward}");
    assert!((up + 0.08).abs() < 0.003, "{up}");
    // Up along the way of walking is further away.
    let [further, _] = point(0.4, 0.0, height / (down - 0.4).sin()).unwrap();
    assert!(
        (further - height / (down - 0.4).tan()).abs() < 0.005,
        "{further}"
    );
}

#[test]
fn zones_that_may_see_the_device_do_not_count() {
    let edge = VIEW[1] / 2.0;
    assert_eq!(point(0.0, -edge, 0.3), None);
    assert!(point(0.0, 0.99 * edge, 0.3).is_some());
    assert_eq!(point(0.0, 0.0, f32::NAN), None);
    assert_eq!(point(0.0, f32::NAN, 0.3), None);
    assert_eq!(point(0.0, 0.0, 0.0), None);
}

/// The highest step that a home may have in the US (IRC R311.7.5.1), in m.
const HIGHEST: f32 = 0.196;

/// Whether a lidar at this height, in m, that looks down by so many degrees does its job for somebody of this height, in m.
fn does_its_job(height: f32, down: f32, person: f32) -> bool {
    // Shares of the height of a person after Winter, and 15 mm of shoe.
    let (ankle, toes, ball) = (0.039 * person + 0.015, 0.118 * person, 0.077 * person);
    let mount = |slips: f32| Mount {
        place: [0.0, 0.06, height],
        turn: [0.0, (down + slips).to_radians(), 0.0],
        ..LIDAR
    };
    let sees = |lean: f32| reach(&mount(2.0), HIGHEST - ankle, lean.to_radians());
    // The toes touch the first step, and it needs 3 cm of what is on top of it. On the stairs, the next step only has to come into view.
    let first = sees(7.0) >= toes + 0.03;
    let next = sees(34.0) >= 0.16;
    // The lower edge of the view meets the floor before the ball of the foot.
    let below = (height + ankle) / (down.to_radians() - 0.035 + VIEW[0] / 2.0).tan() <= ball;
    first && next && below
}

#[test]
fn the_lidar_sees_the_highest_step_for_small_and_tall_people_and_sits_as_low_as_it_can() {
    let everybody =
        |height, down| (0..10).all(|i| does_its_job(height, down, 1.5 + 0.05 * i as f32));
    let (height, down) = (LIDAR.place[2], LIDAR.turn[1].to_degrees());
    assert!(everybody(height, down));
    // 1 cm lower, there is no angle that does it. The cuff needs the room above.
    assert!((60..150).all(|down| !everybody(height - 0.01, down as f32 / 2.0)));
}

#[test]
fn the_reach_over_a_step_is_that_of_a_drawing() {
    let half = VIEW[0] / 2.0;
    let mount = |up, down| Mount {
        place: [0.0, 0.06, up],
        turn: [0.0, down + half, 0.0],
        ..LIDAR
    };
    // The upper edge of the view looks 45° down, from 30 cm above the axis. It meets something 10 cm above the axis after 20 cm.
    let down = 45_f32.to_radians();
    assert!((reach(&mount(0.3, down), 0.1, 0.0) - 0.2).abs() < 1e-5);
    // If the leg leans forward by 30°, the lidar is 15 cm ahead and 26 cm up, and looks 75° down.
    let lean = 30_f32.to_radians();
    let on_paper = 0.15 + (0.3 * lean.cos() - 0.1) / 75_f32.to_radians().tan();
    assert!((reach(&mount(0.3, down), 0.1, lean) - on_paper).abs() < 1e-5);
    // Nothing is seen on top of what is higher than the lidar, and a view above the horizon has no end.
    assert_eq!(reach(&mount(0.3, down), 0.31, 0.0), 0.0);
    assert_eq!(reach(&mount(0.3, -0.1), 0.1, 0.0), f32::INFINITY);
}

#[test]
fn the_sensor_carries_the_bar_and_the_cuff_wherever_that_is() {
    for cuff in [0.25, 0.30, 0.36] {
        let load = upright(cuff).load;
        // Both parts on their own, turned around the axis of the actuator.
        let alone = BAR_LOAD.turns
            + BAR_LOAD.kg * BAR_LOAD.middle.powi(2)
            + CUFF_KG * (0.1_f32.powi(2) / 12.0 + cuff * cuff);
        let together = load.turns + load.kg * load.middle.powi(2);
        assert!((load.kg - BAR_LOAD.kg - CUFF_KG).abs() < 1e-6);
        assert!((together - alone).abs() < 1e-6, "{together} {alone}");
    }
}

#[test]
fn the_sensor_can_take_the_strongest_motor() {
    // On paper: 25 N·m, a cuff as low as it goes, and the leg inside of the sensor.
    let (torque, cuff) = (25.0, 0.27);
    let (force, inside) = (torque / cuff, OUTSIDE + SENSOR.place[1]);
    assert!(inside > 0.05 && inside < 0.06, "{inside}");
    let wrench = [-force, 0.0, 0.0, 0.0, -torque, force * inside];
    for (part, range) in wrench.iter().zip(RANGES) {
        assert!(part.abs() < 0.9 * range, "{part} of {range}");
    }
    // Toes down is positive for the controller, and backward for the cuff.
    let shown = shown(&wrench);
    assert!((shown.torque - torque).abs() < 1e-5 && (shown.force - force).abs() < 1e-5);
    assert!((shown.height().unwrap() - cuff).abs() < 1e-5);
}

#[test]
fn everything_on_the_bar_has_its_place() {
    // The IMU sits above the actuator with its radius of 5 cm, and the lidar above that.
    let (imu, lidar) = (BAR_IMU.place[2], LIDAR.place[2]);
    assert!(imu > 0.06 && lidar - imu >= 0.02);
    // The lidar looks past the actuator, whose half is 22 mm thick, to the floor beside it.
    let [_, outward, _] = LIDAR.place;
    assert!(outward > 0.022, "{outward}");
    // The IMU on the cuff moves with the leg, and not with the bar.
    assert_eq!(CUFF_IMU.part, Part::Cuff);
    assert_eq!(upright(0.3).imu, imu);
}

#[test]
fn both_imus_know_where_the_same_axis_is() {
    for side in BOTH {
        let places = places(side);
        // Both sit alike, so the way from one to the other is that of the drawing.
        let apart = BAR_IMU.place(side) - PLATE_IMU.place(side);
        assert!((places.shank - places.foot - apart).norm() < 1e-6);
        assert!((places.foot - Vector3::new(0.06, places.foot.y, -0.06)).norm() < 1e-6);
    }
}

#[test]
fn the_device_checks_its_encoder() {
    let wearer = Wearer {
        kg: 80.0,
        leg: 0.9,
        sole: [-0.06, 0.13, 0.08],
        foot: 1.8,
        middle: [0.05, -0.04],
        turns: 0.02,
        drop_foot: false,
    };
    for side in BOTH {
        let mut device = controller(side, &wearer, 0.15);
        let hinge = hinge(side);
        // Both stand still, with the shank 10° forward.
        let feels = |up: Vector3<f32>| Imu {
            gyro: Vector3::zeros(),
            accel: up * 9.81,
        };
        let (sin, cos) = 10_f32.to_radians().sin_cos();
        let shank = hinge.shank_up * cos - Vector3::x() * sin;
        for _ in 0..500 {
            let imus = [feels(hinge.foot_up), feels(shank)];
            device.step(&imus, 0.0, Some(1.0), Elapsed::seconds(0.002));
        }
        let angle = device.smooth().checked().unwrap().to_degrees();
        assert!((angle - 10.0).abs() < 0.1, "{angle}°");
    }
}

#[test]
fn the_rows_of_the_insole_lie_between_heel_and_toes() {
    // The heel and the ball of somebody of 1.63 m, in m in front of the ankle, as in `python/course`.
    let (heel, ball) = (-0.055, 0.126);
    let places = rows(heel);
    assert!(places.windows(2).all(|pair| pair[1] - pair[0] > 0.05));
    assert!(places[0] > heel && places[0] < 0.0);
    // One row near the ball, where the calf pushes, and one in front of it, below the toes.
    assert!((places[2] - ball).abs() < 0.05 && places[3] > ball);
    // A cell counts for its own row.
    let mut cells = [0.0; 12];
    cells[7] = 5.0;
    assert_eq!(row_sums(&cells), [0.0, 0.0, 5.0, 0.0]);
}

#[test]
fn a_cell_conducts_as_ohm_says() {
    // 3.3 V over 10 kΩ and then 10 kΩ: half of it is left, and 10 kΩ conduct 100 µS.
    assert!((conducts(1.65, 3.3, 1e4).unwrap() - 100.0).abs() < 0.01);
    for ohm in [500.0_f32, 2e3, 3e4, 2e6] {
        let volts = 3.3 * 1e4 / (1e4 + ohm);
        let found = conducts(volts, 3.3, 1e4).unwrap();
        assert!((found / (1e6 / ohm) - 1.0).abs() < 0.01, "{ohm}");
    }
    assert_eq!(conducts(0.0, 3.3, 1e4), Some(0.0));
    for (volts, supply, resistor) in [
        (3.3, 3.3, 1e4),
        (-0.1, 3.3, 1e4),
        (f32::NAN, 3.3, 1e4),
        (1.0, f32::NAN, 1e4),
        (1.0, 3.3, 0.0),
        (1.0, 3.3, f32::NAN),
    ] {
        assert_eq!(conducts(volts, supply, resistor), None);
    }
}
