//! The ankle device on the simulated person: its IMUs and its lidar sit where `outrigger-ankle` says, and its controller knows where the foot is.

use std::sync::LazyLock;

use outrigger_ankle::hinge;
use outrigger_sim::{
    PerSide, Side,
    cuff::{Cuff, Strap},
    exo::{Exo, Fit, Off, Readings, Seeing, Wearer},
    ground::Ground,
    nerves::Nerves,
    sensors::{Frame, Lidar, SOLE, Sensors},
    walker::{DROPS, Muscles, Numbers, Person, Settings, Walker},
    world::World,
};

const PERFECT: Lidar = Lidar {
    every: 0.03,
    late: 0.0,
    noise: 0.0,
    scale: 0.0,
    missing: 0.0,
    farthest: 2.0,
};

static PERSON: LazyLock<Person> =
    LazyLock::new(|| Person::new(Ground::level(), Muscles::ELASTIC).unwrap());

fn settings() -> Settings {
    Settings {
        nerves: Nerves::STURDY,
        plumb: true,
        cuff: Some(Cuff::strapped(Strap::default())),
        ..Settings::default()
    }
}

fn walker(settings: &Settings) -> Walker {
    let mut walker = Walker::new(
        &PERSON,
        &Numbers::read("walkers/sturdy.txt").unwrap(),
        settings,
    )
    .unwrap();
    walker.sit_on_device(Lidar::default());
    walker
}

fn device(walker: &Walker, share: f64) -> Seeing {
    let wearer = Wearer::new(&walker.world().blueprint(), walker.sensors()).unwrap();
    Seeing::new(&wearer, share, PerSide::default()).unwrap()
}

/// Notes what the sensors read, and does nothing.
#[derive(Default)]
struct Notes(PerSide<Option<Readings>>, Vec<PerSide<Readings>>);

impl Exo for Notes {
    fn torque(&mut self, side: Side, readings: &Readings) -> f64 {
        self.0[side] = Some(*readings);
        if let (Side::Left, Some(right), Some(left)) = (side, self.0.right, self.0.left) {
            self.1.push(PerSide { right, left });
        }
        0.0
    }
}

#[test]
fn a_walk_finds_the_hinges_that_the_drawing_has() {
    let mut notes = Notes::default();
    // On the bare leg, so that the bar is as stiff as the shank.
    let stiff = Settings {
        cuff: None,
        ..settings()
    };
    walker(&stiff).walk(&mut notes, 20.0).unwrap();
    let fit = Fit::from_readings(&notes.1).unwrap();
    for (side, drawn) in [
        (Side::Right, hinge(outrigger_ankle::Side::Right)),
        (Side::Left, hinge(outrigger_ankle::Side::Left)),
    ] {
        let found = fit.hinge[side];
        assert!((found.on_foot - drawn.on_foot).norm() < 0.03, "{found:?}");
        assert!((found.on_shank - drawn.on_shank).norm() < 0.03, "{found:?}");
    }
}

#[test]
fn both_imus_read_the_same_while_the_person_stands() {
    let walker = walker(&settings());
    let standing = walker.standing().unwrap();
    for side in Side::BOTH {
        for (foot, shank) in standing[side].foot.iter().zip(standing[side].shank) {
            assert!((foot - shank).abs() < 0.05, "{foot} {shank}");
        }
        // Up is their third axis.
        assert!((standing[side].foot[5] - 9.81).abs() < 0.05);
    }
}

#[test]
fn the_lidar_sees_the_floor_at_the_sole_and_the_edge_of_a_step_where_it_is() {
    let blueprint = walker(&settings()).world().blueprint();
    let see = |floor: fn(f64) -> f64, lean: f64| {
        let mut world = World::new(&blueprint);
        // The model has the hips on the floor at first.
        world.refresh();
        let (up, ankle) = (
            world.joint("pelvis_ty").unwrap(),
            world.joint("ankle_angle_r").unwrap(),
        );
        let height = world.position(up) + SOLE[3] - world.anchor(ankle)[2];
        world.set_position(up, height);
        world.refresh();
        world.peek();
        let mut sensors = Sensors::perfect(&world).unwrap().over(floor);
        sensors.sit_on_device(&world, PERFECT);
        sensors.frames.right = Some(Frame {
            lean,
            ..Frame::default()
        });
        let ankle = world.anchor(world.joint("ankle_angle_r").unwrap());
        for _ in 0..40 {
            sensors.read(&world, PerSide::default(), 0.002).unwrap();
            if let Some(picture) = sensors.picture(Side::Right) {
                return (picture.points.clone(), ankle);
            }
        }
        panic!("no picture");
    };
    let (points, ankle) = see(|_| 0.0, 0.0);
    assert!(points.len() > 200, "{}", points.len());
    for [ahead, up] in &points {
        // One share of up to 1 % is always off.
        assert!((f64::from(*up) + ankle[2]).abs() < 0.008, "{up}");
        assert!((-0.1..1.0).contains(ahead), "{ahead}");
    }
    // The bar leans back by 0.1 rad. So the floor seems to rise by that, as the bar sees it.
    let (points, _) = see(|_| 0.0, 0.1);
    for [ahead, up] in points.iter().map(|point| point.map(f64::from)) {
        // What is in front of a bar that leans back has to come up by this to be where it is in the room.
        let height = ahead * 0.1_f64.sin() + up * 0.1_f64.cos();
        assert!((height + ankle[2]).abs() < 0.01, "{height}");
    }
    let (points, ankle) = see(|x| if x > 0.4 { 0.15 } else { 0.0 }, 0.0);
    for [ahead, up] in points.iter().map(|point| point.map(f64::from)) {
        let (x, z) = (ahead + ankle[0], up + ankle[2]);
        let on_floor = if x > 0.41 {
            (z - 0.15).abs() < 0.01
        } else if x < 0.39 {
            z.abs() < 0.01
        } else {
            (-0.01..0.16).contains(&z)
        };
        assert!(on_floor, "{x} {z}");
    }
}

#[test]
fn the_controller_needs_the_lidar() {
    let bare = Walker::new(
        &PERSON,
        &Numbers::read("walkers/sturdy.txt").unwrap(),
        &settings(),
    )
    .unwrap();
    let wearer = Wearer::new(&bare.world().blueprint(), bare.sensors()).unwrap();
    assert!(Seeing::new(&wearer, 0.15, PerSide::default()).is_err());
}

#[test]
fn it_knows_where_the_foot_is_with_flesh_under_the_cuff() {
    let mut walker = walker(&settings());
    // It feels and thinks, and the motors do nothing.
    let mut device = device(&walker, 0.0);
    let (mut gaps, mut right, mut all) = (vec![], 0.0, 0.0);
    while walker.world().time() < 20.0 {
        assert!(!walker.step(&mut device).unwrap().fell);
        if walker.world().time() < 5.0 {
            continue;
        }
        let world = walker.world();
        let ankle = world.anchor(world.joint("ankle_angle_r").unwrap());
        let axes = world.axes(world.body("calcn_r").unwrap());
        let truth = ankle[2] + axes[6] * SOLE[1] - axes[7] * SOLE[3];
        let gap = f64::from(device.device(Side::Right).floor().gap().unwrap());
        gaps.push((gap - truth).abs());
        all += 1.0;
        right += f64::from((gap < 0.012) == (truth < 0.012));
    }
    gaps.sort_by(f64::total_cmp);
    assert!(gaps[gaps.len() / 2] < 0.01, "{}", gaps[gaps.len() / 2]);
    assert!(right / all > 0.9, "{}", right / all);
}

#[test]
fn drop_foot_weakens_one_shin_and_nothing_else() {
    let seen = |drop_foot| {
        let mut walker = walker(&Settings {
            drop_foot,
            ..settings()
        });
        let mut most = PerSide::<f64>::default();
        while walker.world().time() < DROPS + 1.2 {
            walker.step(&mut Off).unwrap();
            if walker.world().time() > DROPS + 0.2 {
                for (side, name) in [(Side::Right, "tibant_r"), (Side::Left, "tibant_l")] {
                    let shin = walker.excitement(side, outrigger_sim::reflex::Muscle::Ta);
                    assert!(shin.is_finite(), "{name}");
                    most[side] = most[side].max(shin);
                }
            }
        }
        most
    };
    let (healthy, weak) = (seen(None), seen(Some(0.1)));
    assert!(weak.right < 0.2 * healthy.right, "{weak:?} {healthy:?}");
    assert!(weak.left > 0.5 * healthy.left, "{weak:?} {healthy:?}");
}

#[test]
fn it_begins_with_the_right_angle_that_the_encoder_has() {
    let walker = walker(&settings());
    let device = device(&walker, f64::from(outrigger_ankle::SHARE));
    let standing = walker.standing().unwrap();
    for side in Side::BOTH {
        let [foot, shank] = device.device(side).smooth().tilts().unwrap();
        // The foot is flat on the floor, and the shank upright.
        assert!(foot.abs() < 0.01 && shank.abs() < 0.01, "{foot} {shank}");
        assert!(standing[side].encoder.abs() < 1e-6);
    }
}

#[test]
fn each_leg_hears_of_the_step_that_the_other_one_sees() {
    let walker = walker(&settings());
    let mut device = device(&walker, f64::from(outrigger_ankle::SHARE));
    let standing = walker.standing().unwrap();
    // Only the lidar on the left sees a step of 15 cm, 50 cm ahead.
    let picture: Vec<[f32; 2]> = (0..40)
        .map(|k| 0.02 * k as f32)
        .map(|ahead| {
            let sole = -SOLE[3] as f32;
            [ahead, if ahead > 0.5 { sole + 0.15 } else { sole }]
        })
        .collect();
    let lifts = |device: &mut Seeing, sees: bool| {
        for i in 0..200 {
            for side in Side::BOTH {
                device.torque(side, &standing[side]);
                if sees && i % 15 == 0 && side == Side::Left {
                    device.see(side, &picture, 0);
                }
            }
        }
        device.device(Side::Right).smooth().raise()
    };
    assert_eq!(lifts(&mut device, false), 0.0);
    assert!(lifts(&mut device, true) > 0.5);
}

/// Walks with motors that are this warm, and gives the smallest share of the push and of the lift that they could afford, and the largest torque.
fn warm(warm: Option<[f64; 3]>) -> ([f32; 2], f64) {
    let mut walker = walker(&Settings { warm, ..settings() });
    let mut device = device(&walker, f64::from(outrigger_ankle::SHARE));
    let (mut least, mut most) = ([1.0_f32; 2], 0.0_f64);
    for step in 0..1500 {
        let moment = walker.step(&mut device).unwrap();
        assert!(!moment.fell);
        for side in Side::BOTH {
            let shares = device.device(side).smooth().shares();
            least = std::array::from_fn(|i| least[i].min(shares[i]));
            // At first it does not know yet.
            if step > 1250 {
                most = moment
                    .rows
                    .iter()
                    .fold(most, |most, row| most.max(row.legs[side].torque));
            }
        }
    }
    (least, most)
}

#[test]
fn a_hot_motor_pushes_less_and_still_lifts() {
    let (cool, usual) = warm(None);
    assert!(
        cool.iter().all(|share| (share - 1.0).abs() < 1e-6),
        "{cool:?}"
    );
    assert!(usual > 10.0, "{usual}");
    // The housing is far too warm, and this person is healthy and can do without.
    let (hot, weaker) = warm(Some([40.0, 105.0, 95.0]));
    assert!(hot[0] < 0.3, "{hot:?}");
    assert!((hot[1] - 1.0).abs() < 1e-6, "{hot:?}");
    assert!(weaker < 0.7 * usual, "{weaker} {usual}");
}
