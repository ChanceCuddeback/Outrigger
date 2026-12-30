//! What the ground says about itself, compared with what MuJoCo makes of it, and a person who stands on it.

use std::time::Instant;

use outrigger_sim::{
    GRAVITY,
    ground::{Ground, Patch},
    world::{Blueprint, Error, World},
};

const WALKER: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/models/walker/walker.xml");
const EMPTY: &str = r#"<mujoco><worldbody>
<geom name="terrain" size="0 0 0.05" type="plane" contype="1" conaffinity="1"/></worldbody></mujoco>"#;

fn all() -> Vec<Ground> {
    let stairs = |up| Ground::stairs(up, Ground::RISE, Ground::TREAD, 8).unwrap();
    vec![
        Ground::level(),
        Ground::slope(6_f64.to_radians()).unwrap(),
        Ground::slope(-6_f64.to_radians()).unwrap(),
        Ground::slope_of(0.5, 3.0).unwrap(),
        stairs(true),
        stairs(false),
        Ground::single_step(0.15).unwrap(),
        Ground::single_step(-0.15).unwrap(),
        Ground::logs(1),
        Ground::logs(2),
        Ground::uneven(1, 0.03).unwrap(),
        stairs(true).with_run_up(2.0).unwrap(),
        Ground::logs(3).with_run_up(7.5).unwrap(),
    ]
}

fn build(ground: &Ground) -> World {
    World::new(&Blueprint::from_xml(&ground.put_into(EMPTY).unwrap()).unwrap())
}

/// How high the first thing is that a ray from above meets, and which way it faces.
fn look_down(world: &mut World, x: f64, y: f64) -> (f64, [f64; 3]) {
    let mut faces = [0.0; 3];
    let (hit, distance) = world.mujoco_mut().ray(
        &[x, y, 20.0],
        &[0.0, 0.0, -1.0],
        None,
        true,
        None,
        Some(&mut faces),
    );
    assert!(hit.is_some(), "nothing at {x}, {y}");
    (20.0 - distance, faces)
}

#[test]
fn rays_find_the_ground_where_it_says_it_is() {
    for ground in all() {
        let mut world = build(&ground);
        world.refresh();
        let ends: Vec<f64> = ground.patches().flat_map(|p| [p.from(), p.to()]).collect();
        let on_log = |x: f64| {
            ground
                .patches()
                .any(|p| matches!(p, Patch::Log { .. }) && x > p.from() && x < p.to())
        };
        let mut seen = 0;
        for i in 0..13_000 {
            // Both a grid over everything, and what is just beside each end.
            let x = if i < 12_000 {
                -9.9 + 0.00997 * f64::from(i)
            } else {
                let k = i as usize - 12_000;
                match ends.get(k / 2) {
                    Some(end) => end + if k.is_multiple_of(2) { 1e-7 } else { -1e-7 },
                    None => break,
                }
            };
            if !(-9.99..120.0).contains(&x) || ends.iter().any(|end| (x - end).abs() < 1e-8) {
                continue;
            }
            for y in [-0.3, 0.1] {
                let (z, faces) = look_down(&mut world, x, y);
                let said = ground.height(x);
                assert!(
                    (z - said).abs() < 1e-6,
                    "{} at {x}: {z} and not {said}",
                    ground.name()
                );
                if !on_log(x) {
                    let steep = (-faces[0]).atan2(faces[2]);
                    assert!(
                        (steep - ground.angle(x)).abs() < 1e-6,
                        "{} at {x}: {steep}",
                        ground.name()
                    );
                }
            }
            seen += 1;
        }
        assert!(seen > 11_000);
    }
}

#[test]
fn a_ball_comes_to_rest_on_top_of_each_step() {
    let ground = Ground::stairs(false, 0.15, 0.3, 3).unwrap();
    for x in [2.0, 5.15, 5.45, 5.75, 20.0] {
        let ball = format!(
            r#"<body pos="{x} 0 1"><joint name="up" type="slide" axis="0 0 1"/><geom size="0.02" mass="1"/></body></worldbody>"#
        );
        let xml = ground
            .put_into(EMPTY)
            .unwrap()
            .replace("</worldbody>", &ball);
        let mut world = World::new(&Blueprint::from_xml(&xml).unwrap());
        for _ in 0..2000 {
            world.step().unwrap();
        }
        let z = 1.0 + world.position(world.joint("up").unwrap()) - 0.02;
        assert!((z - ground.height(x)).abs() < 1e-3, "{z} at {x}");
    }
}

#[test]
fn a_person_sees_what_comes() {
    let stairs = Ground::stairs(true, 0.15, 0.3, 8).unwrap();
    let (mut x, mut z, mut count) = (0.0, 0.0, 0);
    while let Some(edge) = stairs.next_edge(x) {
        assert!((edge.x - (5.0 + 0.3 * f64::from(count))).abs() < 1e-9);
        assert!((edge.lift - 0.15).abs() < 1e-9 && (edge.change - 0.15).abs() < 1e-9);
        x = edge.far;
        z += edge.change;
        count += 1;
        assert!((stairs.height(x) - z).abs() < 1e-9);
    }
    assert_eq!(count, 8);
    assert!((stairs.height(100.0) - 1.2).abs() < 1e-9);

    let down = Ground::single_step(-0.1).unwrap().next_edge(1.0).unwrap();
    assert_eq!(
        (down.x, down.lift, down.far, down.change),
        (5.0, 0.0, 5.0, -0.1)
    );

    let logs = Ground::logs(4);
    let mut x = 0.0;
    for log in logs.patches().filter(|p| matches!(p, Patch::Log { .. })) {
        let edge = logs.next_edge(x).unwrap();
        assert!((0.10..=0.20).contains(&edge.lift));
        // A log is as high as it is thick, and nothing is left of it behind it.
        assert!((edge.far - edge.x - edge.lift).abs() < 1e-9);
        assert!((edge.x - log.from()).abs() < 1e-9 && edge.change == 0.0);
        let highest = (0..=100).map(|i| logs.height(edge.x + edge.lift * f64::from(i) / 100.0));
        assert!((highest.fold(0.0, f64::max) - edge.lift).abs() < 1e-9);
        assert_eq!(logs.height(edge.far + 1e-9), 0.0);
        // Halfway over it, it is still there.
        assert_eq!(logs.next_edge(edge.x + 0.01), Some(edge));
        x = edge.far;
    }
    assert!(x > 0.0 && logs.next_edge(x).is_none());

    let slope = Ground::slope(0.1).unwrap();
    assert!(slope.next_edge(0.0).is_none() && Ground::level().next_edge(0.0).is_none());
    assert!(
        (slope.angle(10.0) - 0.1).abs() < 1e-12
            && slope.angle(4.9) == 0.0
            && slope.angle(15.1) == 0.0
    );
    assert!((slope.height(15.1) - 10.0 * 0.1_f64.tan()).abs() < 1e-9);
}

#[test]
fn uneven_ground_stays_as_low_as_asked() {
    for seed in 0..50 {
        let ground = Ground::uneven(seed, 0.02).unwrap();
        let (mut x, mut count) = (0.0, 0);
        while let Some(edge) = ground.next_edge(x) {
            assert!(edge.change.abs() <= 0.02 && (0.0..=0.02).contains(&ground.height(edge.x)));
            x = edge.x;
            count += 1;
        }
        assert!(count >= 20);
    }
    assert_eq!(
        Ground::uneven(7, 0.02).unwrap(),
        Ground::uneven(7, 0.02).unwrap()
    );
    assert_ne!(
        Ground::uneven(7, 0.02).unwrap(),
        Ground::uneven(8, 0.02).unwrap()
    );
    assert_ne!(Ground::logs(7), Ground::logs(8));
}

#[test]
fn there_is_room_to_start_and_for_a_minute_of_walking() {
    for ground in all() {
        let first = ground.next_edge(-5.0).map_or(5.0, |edge| edge.x);
        assert!(first >= 2.0);
        assert!((-100..=10).all(|i| ground.height(f64::from(i) * 0.1) == 0.0));
        let last = ground
            .patches()
            .filter(|p| matches!(p, Patch::Flat { .. }))
            .last()
            .unwrap();
        assert!(last.to() - last.from() >= 100.0);
    }
    let moved = Ground::logs(1)
        .with_run_up(8.0)
        .unwrap()
        .next_edge(0.0)
        .unwrap();
    assert!((moved.x - 8.0).abs() < 1e-9);
}

#[test]
fn nonsense_is_refused() {
    for bad in [f64::NAN, f64::INFINITY, -f64::INFINITY, 2.0] {
        assert!(matches!(Ground::slope(bad), Err(Error::Input(_))));
        assert!(Ground::stairs(true, bad, 0.3, 8).is_err());
        assert!(Ground::single_step(bad).is_err() && Ground::uneven(1, bad).is_err());
    }
    assert!(Ground::stairs(true, 0.15, f64::NAN, 8).is_err());
    assert!(Ground::stairs(true, 0.15, 0.3, 0).is_err());
    assert!(Ground::single_step(0.0).is_err());
    assert!(Ground::level().with_run_up(f64::NAN).is_err());
    for ground in all() {
        assert!(ground.next_edge(f64::NAN).is_none());
        assert!(ground.height(f64::NAN) == 0.0 && ground.angle(f64::NAN) == 0.0);
        assert!(ground.height(f64::INFINITY).is_finite() && ground.height(-f64::INFINITY) == 0.0);
    }
    assert_eq!(Ground::slope(0.0).unwrap(), Ground::level());
}

#[test]
fn only_the_plane_gets_replaced() {
    let stairs = Ground::stairs(true, 0.15, 0.3, 2).unwrap();
    assert_eq!(Ground::level().put_into(EMPTY).unwrap(), EMPTY);
    let odd = "<!-- <geom name='terrain'/> --><geom name='a>b' />\n<geom type = 'plane' name='terrain' friction='0.5 0 0' rgba=\"1 0 0 1\"/>end";
    let new = stairs.put_into(odd).unwrap();
    assert!(new.starts_with(
        "<!-- <geom name='terrain'/> --><geom name='a>b' />\n<geom name=\"terrain0\""
    ));
    assert!(new.ends_with("/>end"));
    assert_eq!(
        new.matches(r#"friction="0.5 0 0" rgba="1 0 0 1""#).count(),
        3
    );

    let pair = r#"<contact><pair geom1="terrain" geom2="foot"/></contact>"#;
    for (bad, ground) in [
        ("", &stairs),
        ("", &Ground::level()),
        ("<geom", &stairs),
        ("<geom name=\"terrain", &stairs),
        ("<geom name=\"terrain\" type=\"box\"/>", &stairs),
        (
            "<geom name=\"terrain\" type=\"plane\" pos=\"0 0 1\"/>",
            &stairs,
        ),
        (&format!("{EMPTY}{pair}"), &stairs),
    ] {
        assert!(ground.put_into(bad).is_err(), "{bad}");
    }
}

/// The walker on a ground, on its feet at x, with muscles that do nothing.
fn stand(ground: &Ground, x: f64) -> World {
    let blueprint = Blueprint::from_file_with(WALKER, |xml| ground.put_into(&xml)).unwrap();
    let mut world = World::new(&blueprint);
    world.mujoco_mut().reset_keyframe(0).unwrap();
    let (forward, up) = (
        world.joint("pelvis_tx").unwrap(),
        world.joint("pelvis_ty").unwrap(),
    );
    world.set_position(forward, x);
    // Down until something touches with half a millimeter.
    let mut height = world.position(up) + ground.height(x) + 0.3;
    loop {
        world.set_position(up, height);
        world.refresh();
        let deepest = world
            .mujoco()
            .contact()
            .iter()
            .map(|c| c.dist)
            .fold(0.0, f64::min);
        if deepest < -0.0005 {
            return world;
        }
        height -= 0.0005;
        assert!(height > -3.0);
    }
}

/// What the floor carries, in N. Bodies of the person can also touch each other.
fn carried(world: &mut World) -> f64 {
    world.peek();
    let forces = world.contacts().filter(|c| c.bodies.contains(&0));
    forces.map(|contact| contact.force).sum()
}

#[test]
fn a_person_can_stand_on_each_ground() {
    let level = World::new(&Blueprint::from_file(WALKER).unwrap());
    let weight = level.mass() * GRAVITY;
    for ground in all() {
        // Before the challenge, on it, and behind it. The feet are flat only on level ground.
        for x in [0.0, 5.12, 60.0] {
            let mut world = stand(&ground, x);
            assert!((world.mass() - level.mass()).abs() < 1e-9);
            assert_eq!(world.mujoco().model().nv(), level.mujoco().model().nv());
            let mut carries = Vec::new();
            for i in 0..(0.2 / world.time_step()) as usize {
                world.step().unwrap();
                if i % 2 == 0 {
                    carries.push(carried(&mut world) / weight);
                }
            }
            // Without muscles, the person sinks down slowly, and lands on what is not under both feet yet.
            let mean = carries.iter().sum::<f64>() / carries.len() as f64;
            let place = format!("{} at {x}: {mean} of the weight", ground.name());
            assert!((0.75..1.5).contains(&mean), "{place}");
            assert!(
                carries.iter().any(|share| (share - 1.0).abs() < 0.1),
                "{place}"
            );
        }
    }
}

#[test]
fn everything_that_touched_the_plane_touches_the_boxes() {
    let touches = |world: &World| {
        let model = world.mujoco().model();
        let (kinds, others) = (model.geom_contype(), model.geom_conaffinity());
        let floors: Vec<usize> = (0..kinds.len())
            .filter(|&g| {
                model
                    .id_to_name(mujoco_rs::prelude::MjtObjBase::mjOBJ_GEOM, g)
                    .is_some_and(|name| name.starts_with("terrain"))
            })
            .collect();
        floors
            .iter()
            .map(|&floor| {
                (0..kinds.len())
                    .filter(|g| !floors.contains(g))
                    .map(|g| (kinds[g] & others[floor]) | (kinds[floor] & others[g]) != 0)
                    .collect::<Vec<_>>()
            })
            .collect::<Vec<_>>()
    };
    let plane = touches(&World::new(&Blueprint::from_file(WALKER).unwrap()));
    assert_eq!(plane.len(), 1);
    assert!(plane[0].iter().filter(|&&t| t).count() > 20);
    let ground = Ground::stairs(false, 0.15, 0.3, 8).unwrap();
    let boxes = touches(&stand(&ground, 0.0));
    assert_eq!(boxes.len(), 9);
    assert!(boxes.iter().all(|b| *b == plane[0]));
}

/// Drags a foot of steel without friction over a ground, from `x` on for 0.8 s with 0.5 m/s, and pressed down with 300 N. Returns the most that
/// it was held back, in N, for how many ms that was more than 60 N, and how far it came, in m.
fn drag(xml: &str, x: f64, z: f64) -> (f64, usize, f64) {
    let foot = format!(
        r#"<body pos="{x} 0 {z}"><joint name="x" type="slide" axis="1 0 0"/><joint name="z" type="slide" axis="0 0 1"/>
        <joint name="turn" axis="0 1 0" damping="5"/><geom type="box" size="0.12 0.04 0.02" mass="5" condim="1"/></body></worldbody>
        <actuator><velocity name="go" joint="x" kv="2000"/></actuator>"#
    );
    let xml = xml
        .replace("<worldbody>", r#"<option timestep="0.001"/><worldbody>"#)
        .replace(r#"conaffinity="1""#, r#"conaffinity="1" condim="1""#)
        .replace("</worldbody>", &foot);
    let mut world = World::new(&Blueprint::from_xml(&xml).unwrap());
    let [along, up] = ["x", "z"].map(|name| world.joint(name).unwrap());
    let go = world.actuator("go").unwrap();
    world.push(up, -300.0);
    for _ in 0..300 {
        world.step().unwrap();
    }
    let start = world.position(along);
    world.command(go, 0.5);
    let mut held = Vec::new();
    for i in 0..800 {
        world.step().unwrap();
        // Until then, it is the motor that brings the foot up to speed.
        if i > 100 {
            held.push(world.force(go));
        }
    }
    (
        held.iter().copied().fold(0.0, f64::max),
        held.iter().filter(|&&force| force > 60.0).count(),
        world.position(along) - start,
    )
}

#[test]
fn a_foot_slides_over_the_ground_without_tripping() {
    // Two boxes side by side are what `Ground` avoids. This shows that the test would see them.
    let seam = EMPTY.replace(
        r#"<geom name="terrain" size="0 0 0.05" type="plane""#,
        r#"<geom type="box" size="5 2 0.5" pos="0 0 -0.5" condim="1"/><geom type="box" size="5 2 0.5" pos="10 0 -0.5""#,
    );
    let tripped = drag(&seam, 4.7, 0.021);
    assert!(tripped.0 > 50.0, "{tripped:?}");

    // Along level ground: the plane, and long boxes.
    let high = Ground::single_step(0.1).unwrap();
    let low = Ground::single_step(-0.1).unwrap();
    for (ground, x) in [
        (&Ground::level(), 4.7),
        (&low, 0.0),
        (&high, 5.3),
        (&high, 64.7),
        (&high, 80.0),
    ] {
        let slid = drag(
            &ground.put_into(EMPTY).unwrap(),
            x,
            ground.height(x) + 0.021,
        );
        assert!(
            slid.0 < 1.0 && slid.2 > 0.39,
            "{} at {x}: {slid:?}",
            ground.name()
        );
    }

    for angle in [0.05, 0.1, 0.2, -0.05, -0.1, -0.2] {
        let ground = Ground::slope(angle).unwrap();
        let xml = ground.put_into(EMPTY).unwrap();
        for (x, hollow) in [(4.7, angle > 0.0), (14.7, angle < 0.0)] {
            let slid = drag(
                &xml,
                x,
                ground.height(x) + 0.021 + 0.13 * ground.angle(x).tan().abs(),
            );
            // Uphill, 300 N need this much, and it is less where the slope begins to bend up.
            let needed = 350.0 * angle.max(0.0).tan();
            if hollow {
                assert!(slid.0 < needed + 1.0, "{angle} at {x}: {slid:?}");
            }
            // Where it bends down, the first mm of the foot gets caught for a moment, but it hardly loses any way.
            assert!(slid.2 > 0.37, "{angle} at {x}: {slid:?}");
        }
    }
}

/// How long a step of physics takes. `cargo test --release --test ground -- --ignored --nocapture`
#[test]
#[ignore = "it only measures time, which means little while something else runs"]
fn how_long_a_step_takes() {
    const BLOCK: usize = 20;
    let stairs = |count| Ground::stairs(true, 0.15, 0.3, count).unwrap();
    let grounds = [
        (Ground::level(), 0.0),
        (stairs(8), 0.0),
        (stairs(8), 6.0),
        (stairs(8), 30.0),
        (stairs(200), 0.0),
        (stairs(200), 6.0),
        (Ground::stairs(false, 0.15, 0.3, 8).unwrap(), 0.0),
        (Ground::uneven(1, 0.03).unwrap(), 0.0),
        (Ground::logs(1), 0.0),
        (Ground::slope(0.1).unwrap(), 6.0),
    ];
    // Everything else on the computer only makes it slower, so the fastest of many tries counts, for each part of the 0.2 s.
    let mut fastest = [[f64::INFINITY; 200 / BLOCK]; 10];
    for _ in 0..25 {
        for ((ground, x), fastest) in grounds.iter().zip(&mut fastest) {
            let mut world = stand(ground, *x);
            for fastest in fastest {
                let begin = Instant::now();
                for _ in 0..BLOCK {
                    world.step().unwrap();
                }
                *fastest = fastest.min(begin.elapsed().as_secs_f64() / BLOCK as f64);
            }
        }
    }
    for ((ground, x), fastest) in grounds.iter().zip(fastest) {
        let mean = fastest.iter().sum::<f64>() / fastest.len() as f64;
        let pieces = ground.patches().count();
        println!(
            "{:12} {pieces:3} pieces, at {x:4} m: {:.1} µs",
            ground.name(),
            mean * 1e6
        );
    }
}
