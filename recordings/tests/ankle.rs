//! The frame of the ankle device, and where its sensors sit.

use outrigger::ankle::FindHinge;
use outrigger_ankle::{BAR_IMU, HEIGHT, LIDAR, Mount, PLATE_IMU, Part, Side, VIEW, hinge, point};
use recordings::made_up::Roller;
use trimline::nalgebra::Vector3;

const BOTH: [Side; 2] = [Side::Right, Side::Left];

#[test]
fn both_devices_are_built_alike_and_their_frames_are_right_handed() {
    for mount in [PLATE_IMU, BAR_IMU, LIDAR] {
        let [right, left] = BOTH.map(|side| mount.place(side));
        assert_eq!((right.x, right.z), (left.x, left.z));
        // The right device has everything that is outside on its right, and y points to the left.
        assert_eq!(right.y, -left.y);
        assert!(left.y >= 0.0);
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
            find.add(
                &leg.imus(f64::from(i) * 0.002)
                    .map(|imu| trimline::imu::Imu {
                        gyro: imu.gyro.map(|x| x as f32),
                        accel: imu.accel.map(|x| x as f32),
                    }),
            );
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
    // On paper: 28 cm above the axis and 8 cm more above the floor, 55° down.
    let (height, down) = (0.28 + 0.08_f32, 55_f32.to_radians());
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
