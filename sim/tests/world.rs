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
    assert!((world.mass() - 80.42046847904193).abs() < 1e-9);
}
