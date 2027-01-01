//! The wrapper around MuJoCo.

use outrigger_sim::world::{Blueprint, Error, World};

const BALL: &str = r#"<mujoco><option timestep="0.001"/><worldbody><geom name="floor" type="plane" size="1 1 1"/>
<body name="ball" pos="0 0 1"><joint name="up" type="slide" axis="0 0 1"/><geom type="sphere" size="0.1" mass="2"/></body></worldbody>
<actuator><motor name="lift" joint="up"/></actuator></mujoco>"#;

#[test]
fn a_ball_falls_like_a_stone_and_then_the_floor_carries_it() {
    let mut world = World::new(&Blueprint::from_xml(BALL).unwrap());
    let up = world.joint("up").unwrap();
    for _ in 0..200 {
        world.step().unwrap();
    }
    assert!((world.speed(up) + 9.81 * 0.2).abs() < 1e-9);
    for _ in 0..5000 {
        world.step().unwrap();
    }
    world.peek();
    let floor: f64 = world.contacts().map(|contact| contact.force).sum();
    assert!((floor - 2.0 * 9.81).abs() < 0.01, "{floor}");
}

#[test]
fn heavier_bodies_are_heavier() {
    let mut blueprint = Blueprint::from_xml(BALL).unwrap();
    blueprint.model_mut().body_mass_mut()[1] = 4.0;
    let mut world = World::new(&blueprint);
    let lift = world.actuator("lift").unwrap();
    world.command(lift, 4.0 * 9.81);
    for _ in 0..100 {
        world.step().unwrap();
    }
    assert!(world.speed(world.joint("up").unwrap()).abs() < 1e-9);
}

#[test]
fn it_says_what_is_missing_and_when_it_breaks_down() {
    let mut world = World::new(&Blueprint::from_xml(BALL).unwrap());
    assert!(matches!(world.joint("knee"), Err(Error::Unknown { .. })));
    let lift = world.actuator("lift").unwrap();
    world.command(lift, f64::NAN);
    assert!(matches!(world.step(), Err(Error::BrokeDown { .. })));
}

#[test]
fn the_walker_loads() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/models/walker/walker.xml");
    let world = World::new(&Blueprint::from_file(path).unwrap());
    // The tutorial's person with the tutorial's exoskeleton, see reference/walks.csv.
    assert!((world.mass() - 80.420_468_479).abs() < 1e-9);
}

#[test]
fn a_joint_holds_as_hard_as_it_was_told() {
    let xml = r#"<mujoco><option timestep="0.002" integrator="implicitfast"/><worldbody><body name="box"><joint name="along" type="slide" axis="1 0 0"
        frictionloss="1"/><geom type="sphere" size="0.1" mass="2" contype="0" conaffinity="0"/></body></worldbody></mujoco>"#;
    // How fast 2 kg are after 0.2 s of 10 N, and whether somebody looks between the steps must not matter.
    let pushed = |friction: f64, looks: bool| {
        let mut world = World::new(&Blueprint::from_xml(xml).unwrap());
        let along = world.joint("along").unwrap();
        for _ in 0..100 {
            world.push(along, 10.0);
            if looks {
                world.peek();
            }
            world.hold(along, friction);
            world.step().unwrap();
        }
        world.speed(along)
    };
    for friction in [1.0, 4.0, 9.0] {
        for looks in [false, true] {
            let speed = pushed(friction, looks);
            assert!(
                (speed - (10.0 - friction) / 2.0 * 0.2).abs() < 1e-3,
                "{friction} {looks} {speed}"
            );
        }
    }
    // More than the push: it hardly moves. Nonsense leaves the 1 N from the start.
    assert!(pushed(15.0, true).abs() < 0.01);
    assert!((pushed(f64::NAN, true) - 0.9).abs() < 1e-3);
    assert!((pushed(-5.0, false) - 0.9).abs() < 1e-3);
}
