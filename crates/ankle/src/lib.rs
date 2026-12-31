//! The ankle exoskeleton: where everything sits on it, and its controller with all settings. The firmware, both simulations and the docs take their numbers
//! from here.
//!
//! # The frame of the device
//!
//! - The **origin** is on the axis of the actuator, in the middle of the actuator. That axis goes through the ankle. The actuator sits outside of it.
//! - **x** points forward, **y** to the left of the wearer along the axis, and **z** up along the bar. That is right-handed on both legs.
//! - **Toes up** is a turn around **-y**.
//!
//! Two parts turn against each other around that axis, so there are two such frames with the same origin. The [bar](Part::Bar) goes up to the cuff, and
//! the [plate](Part::Plate) is under the foot. Both frames are the same when the encoder reads a right angle. The bar is not the shank: the
//! cuff gives, so the leg moves by some degrees in it.
//!
//! ```text
//!        cuff
//!     lidar ┃ IMU      z
//!       ⤡   ┃ bar      ↑
//!           ┃          ┃
//!           ◉ axis     ┗━→ x      y points to the left of the wearer
//!  ▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂
//!    IMU   plate
//! ```
//!
//! # What to measure again
//!
//! **There is no device yet, so all places are guesses** from its first drawings and from a person of 1.75 m. Measure them on the real one, from the
//! axis of the actuator. An IMU that sits 1 cm elsewhere changes little. The lidar needs its height to 1 cm, and its angle to 2°.

#![no_std]

use outrigger::{
    ahead::Look,
    ankle::Hinge,
    floor::Foot,
    limits::Limits,
    need::Need,
    seeing::Seeing,
    smooth::{Settings, Smooth},
    swing::Lift,
};
use trimline::nalgebra::{UnitQuaternion, Vector3};

/// Which leg.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    /// Its actuator is on the right of the ankle.
    Right,
    /// Its actuator is on the left of the ankle.
    Left,
}

/// What a sensor is screwed to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Part {
    /// From the actuator up to the cuff.
    Bar,
    /// Under the foot.
    Plate,
}

/// Where a sensor sits, and how it is turned.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mount {
    /// What it moves with.
    pub part: Part,
    /// How far it is in front of the origin, outside of it and above it, in m. Outside is away from the other leg, so both devices are built alike.
    pub place: [f32; 3],
    /// How it is turned, in rad: around x, then around y, then around z of the device, on the right leg. With 0, its axes are those of the device.
    /// Around y, positive looks down.
    pub turn: [f32; 3],
}

impl Mount {
    /// Where it is, along x, y and z of the device, in m.
    #[must_use]
    pub fn place(&self, side: Side) -> Vector3<f32> {
        let [forward, outward, up] = self.place;
        let y = match side {
            Side::Right => -outward,
            Side::Left => outward,
        };
        Vector3::new(forward, y, up)
    }

    /// How it is turned on this leg. It takes a vector along the axes of the sensor to the same one along those of the device.
    #[must_use]
    pub fn turned(&self, side: Side) -> UnitQuaternion<f32> {
        let [roll, pitch, yaw] = self.turn;
        // In the mirror, only a turn around y stays the same.
        let mirror = match side {
            Side::Right => 1.0,
            Side::Left => -1.0,
        };
        UnitQuaternion::from_euler_angles(mirror * roll, pitch, mirror * yaw)
    }
}

/// How far the middle of the actuator is outside of the middle of the ankle, in m.
pub const OUTSIDE: f32 = 0.06;
/// How far the axis is above the lower side of the plate, in m.
pub const HEIGHT: f32 = 0.08;

/// The IMU on the plate, right below the actuator. Its axes are those of the device.
pub const PLATE_IMU: Mount = Mount {
    part: Part::Plate,
    place: [0.06, 0.0, -0.06],
    turn: [0.0; 3],
};
/// The IMU high on the bar, just below the cuff. It has the same attitude as the one on the plate, so both read the same while the ankle is at a right
/// angle.
pub const BAR_IMU: Mount = Mount {
    part: Part::Bar,
    place: [0.0, 0.005, 0.26],
    turn: [0.0; 3],
};
/// The lidar, on the outside of the bar. Its x is the middle of its view, which points forward and 55° down, past the actuator to the floor beside the foot.
///
/// Its long side is the way of walking. Straight down would show the gap below the foot best, but never the first stair.
pub const LIDAR: Mount = Mount {
    part: Part::Bar,
    place: [0.0, 0.06, 0.28],
    turn: [0.0, 0.96, 0.0],
};
/// How much the lidar sees along the way of walking and across it, in rad. Those are 55° and 42°, of an ST VL53L9CX.
pub const VIEW: [f32; 2] = [0.96, 0.733];
/// Which part of its view it uses, across, from 0 on the side of the leg to 1. The rest may show the foot and the actuator.
pub const CLEAR: [f32; 2] = [0.35, 1.0];

/// How the two IMUs sit, for [`outrigger`]. Nobody has to walk first to find that out.
#[must_use]
pub fn hinge(side: Side) -> Hinge {
    // What is along these axes of the device, as each IMU sees it.
    let seen = |mount: Mount, vector| mount.turned(side).inverse() * vector;
    let (toes_up, up) = (-Vector3::y(), Vector3::z());
    Hinge {
        on_foot: seen(PLATE_IMU, toes_up),
        on_shank: seen(BAR_IMU, toes_up),
        foot_up: seen(PLATE_IMU, up),
        shank_up: seen(BAR_IMU, up),
    }
}

/// Where things are for the map of the floor. `ball` is how far the ball of the foot is in front of the axis, in m.
#[must_use]
pub const fn foot(ball: f32) -> Foot {
    Foot {
        imu: [PLATE_IMU.place[0], PLATE_IMU.place[2]],
        ball: [ball, -HEIGHT],
        // It looks beside the foot, so it may also look behind it.
        from: -0.4,
    }
}

/// Where a zone of the lidar has hit something: forward and up from the axis along the bar, in m, as [`Seeing::see`](outrigger::seeing::Seeing::see) needs it.
///
/// `along` and `across` say where the zone looks, in rad from the middle: up along the way of walking, and outward. `far` is what it reads, in m.
/// `None` if the zone may see the device itself, or if it read nothing.
#[must_use]
pub fn point(along: f32, across: f32, far: f32) -> Option<[f32; 2]> {
    let [_, view] = VIEW;
    let share = across / view + 0.5;
    if !(far > 0.0 && far.is_finite() && (CLEAR[0]..=CLEAR[1]).contains(&share)) {
        return None;
    }
    // The same on both legs, because only forward and up count.
    let turned = |angle: f32, axis| UnitQuaternion::from_axis_angle(&axis, angle);
    let way = turned(-along, Vector3::y_axis()) * turned(-across, Vector3::z_axis()) * Vector3::x();
    let hit = LIDAR.place(Side::Right) + LIDAR.turned(Side::Right) * way * far;
    Some([hit.x, hit.z])
}

/// What the `CubeMars` AK80-8 can do: 25 N·m at most, and 10 N·m forever. The 20 s to warm up are a guess, and so is the rate. How fast it may be on a
/// person is not known yet.
pub const LIMITS: Limits = Limits {
    strongest: 25.0,
    average: 10.0,
    seconds: 20.0,
    rate: 1500.0,
};
/// It pushes at least so hard while the foot carries, in N·m. That is twice the friction of the motor.
pub const SNUG: f32 = 1.5;
/// The angle of the ankle at which the toes do not hang, in rad from a right angle on: 10°.
pub const NEUTRAL: f32 = 0.175;
/// The toes are back up after so many s. Only 0.14 to 0.15 s were safe.
pub const RETURNS: f32 = 0.15;
/// It never lifts harder than this, in N·m.
pub const LIFTS: f32 = 12.0;
/// Before a step up of 5 cm or more, the toes go up by 34° more.
pub const LOOK: Look = Look {
    raise: 0.6,
    counts: [0.02, 0.05],
    keeps: 1.5,
    from: 0.12,
};
/// It takes all of the lift if the ankle hangs by 12° on average while the leg swings, and none from 4° on.
pub const NEED: Need = Need {
    hangs: -0.21,
    fine: -0.07,
    starts: 0.0,
};

/// Who wears it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wearer {
    /// The weight of the person with both devices, in kg.
    pub kg: f32,
    /// How long the leg is from the hip to the floor, in m. It is about 0.53 times the height of the person.
    pub leg: f32,
    /// How far heel and ball of the foot are in front of the axis, and how far the axis is above the sole, in m. The heel is behind it, so it is negative.
    pub sole: [f32; 3],
    /// How heavy foot, shoe and plate are together, in kg.
    pub foot: f32,
    /// How far the middle of that is in front of the axis and above it, in m.
    pub middle: [f32; 2],
    /// How hard that is to turn around the axis, with the rotor of the motor, in kg·m².
    pub turns: f32,
    /// Whether the person is known to have drop foot. Then all of the lift is there from the first step on. If not, it comes once the toes hang.
    pub drop_foot: bool,
}

/// The controller of one leg. `share` is how much of the push it takes over, from 0 to 0.5. 0.15 is what was tested.
#[must_use]
pub fn controller(side: Side, wearer: &Wearer, share: f32) -> Seeing {
    let [heel, ball, height] = wearer.sole;
    let settings = Settings {
        kg: wearer.kg,
        leg: wearer.leg,
        heel,
        ball,
        height,
        share,
        snug: SNUG,
    };
    let lift = Lift {
        share: 1.0,
        kg: wearer.foot,
        middle: wearer.middle,
        turns: wearer.turns,
        neutral: NEUTRAL,
        returns: RETURNS,
        most: LIFTS,
    };
    let need = Need {
        starts: if wearer.drop_foot { 1.0 } else { 0.0 },
        ..NEED
    };
    let mut foot = foot(ball);
    foot.ball[1] = -height;
    // The plate is never below the sole.
    foot.imu[1] = foot.imu[1].max(0.01 - height);
    let smooth = Smooth::new(hinge(side), settings, LIMITS)
        .lifting(lift)
        .looking(LOOK)
        .as_needed(need);
    Seeing::new(smooth, foot)
}
