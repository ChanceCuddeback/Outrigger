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
//!        ↕  ┃ cuff
//!     lidar ┃          z
//!       ⤡   ┃ IMU      ↑
//!           ┃ bar      ┃
//!           ◉ axis     ┗━→ x      y points to the left of the wearer
//!  ▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂▂
//!    IMU   plate
//! ```
//!
//! # The cuff
//!
//! **The cuff may slide on the bar, for people of any size.** All sensors that the controller needs sit below it, on the part that stays, so nothing here
//! changes with it. Only an IMU on its fabric moves along, to show how far the leg moves in it. The
//! controller does not need to know where it is. Somebody of 1.50 m has about 37 cm from the ankle to the knee. So the lowest place of the cuff has to be
//! above the lidar at 22 cm, and still well below that knee. A higher cuff presses less on the leg for the same torque.
//!
//! # What to measure again
//!
//! **There is no device yet.** The place of the lidar follows from what it has to see, and those of the actuator and the IMUs are guesses.
//! Measure them on the real one, from the axis of the actuator. An IMU that sits 1 cm elsewhere changes little. The lidar may be 2° off.

#![no_std]

use outrigger::{
    ahead::Look,
    ankle::Hinge,
    bar::{Held, Load, Upright},
    floor::Foot,
    joint::Places,
    limits::Limits,
    motor::{Build, Heat},
    need::Need,
    seeing::Seeing,
    smooth::{Settings, Smooth},
    swing::Lift,
    warmth::{Cooling, Warmth},
};
use trimline::nalgebra::{ComplexField, UnitQuaternion, Vector3};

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
    /// Strapped to the leg. It slides on the bar, and gives.
    Cuff,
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
///
/// From the leg outward: 42 mm of ankle, shoe and air, 6 mm of bar, 3 mm of adapter, 9.5 mm of [sensor](SENSOR), and 44 mm of actuator. The ankle, the bar
/// and the adapter are guesses.
pub const OUTSIDE: f32 = 0.082;
/// The force and torque sensor, an SRI M3535E. It sits between the output flange of the actuator, which faces the leg, and the bar. The body of the actuator is
/// screwed to the plate. The middle axis of the sensor is the axis of the ankle.
///
/// # Why there
///
/// - **All that the leg gets goes through it,** and nothing else but the weight of the bar and the cuff. The weight of the motor does not.
/// - **On the side of the leg,** it is 56 mm from the middle of the leg. On the outer side of the actuator it would be 91 mm, and the cuff would twist it
///   1.6 times as hard.
/// - Its cable stays on the bar, with those of the IMU and the lidar. Only the cables of the motor and of the IMU on the plate cross the joint.
pub const SENSOR: Mount = Mount {
    part: Part::Bar,
    place: [0.0, -0.027, 0.0],
    turn: [0.0; 3],
};
/// What the sensor can measure along x, y and z of the device, in N, and around them, in N·m. It survives three times as much.
pub const RANGES: [f32; 6] = [200.0, 300.0, 200.0, 22.0, 30.0, 22.0];
/// How far the axis is above the lower side of the plate, in m.
pub const HEIGHT: f32 = 0.08;

/// The insole with force sensors, an [Insole FSR-12 of FSRTEK](https://www.fsrtek.com/flexible-gait-analysis-piezoresistive-insole-force-sensitive-resistor).
/// It lies on top of the plate, **between the foot and the plate**, with its end at the end of the heel. There, it feels the calf without the motor, see
/// [`outrigger::calf`].
///
/// - **There is only one size,** for a foot of about 24 cm. On larger feet, the toes reach beyond it.
/// - Its maker says ±10 % from part to part, and 2 million steps. Nothing about creep and hysteresis.
/// - The 12 cells are a matrix of 3 and 4 wires. Connect the wires that are not read to ground, or other cells mix in.
pub const INSOLE: Sheet = Sheet {
    size: [0.243, 0.08],
    cell: [0.0205, 0.011],
    rows: [0.125, 0.375, 0.625, 0.875],
    range: [0.5, 196.0],
};
/// How many cells the [insole](INSOLE) has, and in how many rows from heel to toes.
pub const CELLS: usize = 12;
/// See [`CELLS`].
pub const ROWS: usize = 4;
/// How far the insole reaches behind the point where the heel pushes on the floor, in m. A guess.
const BEHIND: f32 = 0.015;

/// The numbers of an [insole](INSOLE).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sheet {
    /// Length and width, in m.
    pub size: [f32; 2],
    /// The long and the short side of a cell, in m.
    pub cell: [f32; 2],
    /// Where the middle of each row of cells is, as a share of the length from the heel.
    ///
    /// **A guess.** The maker only says that they are spread evenly. Measure them with a ruler, because a gap between two rows right below the ball is bad: with these
    /// numbers, a simulated person whose ball pushes there fell in 7 of 48 walks, and with rows at heel, arch, ball and toes in none.
    pub rows: [f32; ROWS],
    /// The least and the most that one cell feels, in N.
    pub range: [f32; 2],
}

/// How far in front of the ankle each row of the [insole](INSOLE) is, in m. `heel` is where the heel pushes on the floor, in m in front of the ankle, so negative.
#[must_use]
pub fn rows(heel: f32) -> [f32; ROWS] {
    INSOLE
        .rows
        .map(|share| heel - BEHIND + share * INSOLE.size[0])
}

/// Adds up the three cells of each row. The cells come row by row, from the heel on.
#[must_use]
pub fn row_sums(cells: &[f32; CELLS]) -> [f32; ROWS] {
    core::array::from_fn(|row| cells[3 * row..3 * row + 3].iter().sum())
}

/// Turns the voltage of a cell into something that grows evenly with the force: how well it conducts, in µS.
///
/// The cell sits between the `supply` and the ADC, and a `resistor` in Ω between the ADC and ground. Its resistance falls with 1 / force, more or less, so the
/// voltage alone would say little above some N. `None` if the numbers make no sense, such as NaN, or a voltage at the supply. Then there is a short circuit.
#[must_use]
pub fn conducts(volts: f32, supply: f32, resistor: f32) -> Option<f32> {
    let sane = resistor > 0.0 && (0.0..0.99 * supply).contains(&volts);
    Some(1e6 * volts / (resistor * (supply - volts)))
        .filter(|conducts| sane && conducts.is_finite())
}

/// The IMU on the plate, right below the actuator. Its axes are those of the device.
pub const PLATE_IMU: Mount = Mount {
    part: Part::Plate,
    place: [0.06, -0.022, -0.06],
    turn: [0.0; 3],
};
/// The IMU on the bar, just below the lidar, on the part that does not slide with the cuff. It has the same attitude as the one on the plate, so both read
/// the same while the ankle is at a right angle. How high it sits does not matter for how fast it turns, but the check of the encoder has to know it to about a cm.
pub const BAR_IMU: Mount = Mount {
    part: Part::Bar,
    place: [0.0, -0.032, 0.19],
    turn: [0.0; 3],
};
/// The lidar, on the outside of the bar, on the part that does not slide with the cuff. Its x is the middle of its view, which points forward and 44° down.
/// Its long side is the way of walking.
///
/// # Why there
///
/// It sits as low as it can, so the cuff has room to slide above it. [`reach`] says how far ahead it sees what is on top of a step. For people from 1.50 to
/// 1.95 m, for steps of up to 196 mm, and if the lidar slips by 2° either way, three things have to hold:
///
/// 1. **The first step.** With the toes at the front of it, it sees at least 3 cm of its top, which `ahead` needs. The shank leans forward by 7°
///    when the foot lands there, and more after that.
/// 2. **The next steps.** On the stairs, the shank leans forward by up to 34°, so the lidar is lower and looks down more. `reach` has to be 16 cm there.
///    That number comes from simulated walks, and not from physics.
/// 3. **The floor at the foot.** The lower edge of the view meets it before the ball of the foot.
///
/// Below 21.5 cm, no angle does all three. 22 cm leave 44°. **If it sits higher, it has to look down more:** 45 to 50° at 25 cm, and 47 to 55° at 28 cm.
pub const LIDAR: Mount = Mount {
    part: Part::Bar,
    place: [0.0, 0.038, 0.22],
    turn: [0.0, 0.768, 0.0],
};
/// How much the lidar sees along the way of walking and across it, in rad. Those are 55° and 42°, of an ST VL53L9CX.
pub const VIEW: [f32; 2] = [0.96, 0.733];
/// Which part of its view it uses, across, from 0 on the side of the leg to 1. The rest may show the foot and the actuator.
pub const CLEAR: [f32; 2] = [0.35, 1.0];

/// Where the middle of the cuff is above the axis for somebody of 1.63 to 1.75 m, in m. It slides.
pub const CUFF: f32 = 0.30;
/// The IMU on the fabric of the cuff, at the front of the shin, where the skin is thin. Against the one on the bar, it shows how far the leg moves in the cuff.
/// Nobody knows how it sits after the cuff was put on, so a short walk has to show it (`FindHinge`).
pub const CUFF_IMU: Mount = Mount {
    part: Part::Cuff,
    place: [0.05, -OUTSIDE, CUFF],
    turn: [0.0; 3],
};
/// How heavy the cuff with its slider is, in kg. A guess.
pub const CUFF_KG: f32 = 0.25;
/// The bar with the adapter, the IMU and the lidar. A guess, so weigh it.
pub const BAR_LOAD: Load = Load {
    kg: 0.25,
    middle: 0.18,
    turns: 0.003,
};

/// What the sensor carries if the middle of the cuff is so far above the axis, in m.
#[must_use]
pub fn upright(cuff: f32) -> Upright {
    let kg = BAR_LOAD.kg + CUFF_KG;
    let middle = (BAR_LOAD.kg * BAR_LOAD.middle + CUFF_KG * cuff) / kg;
    let apart = cuff - BAR_LOAD.middle;
    Upright {
        imu: BAR_IMU.place[2],
        load: Load {
            kg,
            middle,
            // Parallel axes. The cuff on its own is about as hard to turn as a box of 10 cm.
            turns: BAR_LOAD.turns
                + CUFF_KG * 0.1 * 0.1 / 12.0
                + BAR_LOAD.kg * CUFF_KG / kg * apart * apart,
        },
    }
}

/// What the sensor shows, for [`outrigger::bar`]. `wrench` is what the actuator does to the bar: forces along x, y and z of the device in N, then torques around
/// them in N·m.
#[must_use]
pub const fn shown(wrench: &[f32; 6]) -> Held {
    // Around y, positive leans the bar forward.
    Held {
        torque: -wrench[4],
        force: -wrench[0],
    }
}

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

/// Where both IMUs are from the middle of the actuator, as each of them sees that, for [`outrigger::joint`].
#[must_use]
pub fn places(side: Side) -> Places {
    let seen = |mount: Mount| mount.turned(side).inverse() * mount.place(side);
    Places {
        foot: seen(PLATE_IMU),
        shank: seen(BAR_IMU),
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

/// How far in front of the axis this lidar sees the top of a step at least, in m, while somebody stands in front of it. That is where the upper edge of its view
/// meets that height, so it sees everything that is nearer, too, down to its lower edge.
///
/// `step` is how high the top of the step is above the axis, in m, so it is negative for a low one. `lean` is how far the bar leans forward, in rad.
/// 0 if the step is higher than the lidar, and infinite if the view goes up to the horizon.
#[must_use]
pub fn reach(lidar: &Mount, step: f32, lean: f32) -> f32 {
    let [forward, _, up] = lidar.place;
    let (sin, cos) = ComplexField::sin_cos(lean);
    let above = up * cos - forward * sin - step;
    let edge = lidar.turn[1] - VIEW[0] / 2.0 + lean;
    if above <= 0.0 {
        0.0
    } else if edge <= 0.0 {
        f32::INFINITY
    } else {
        forward * cos + up * sin + above / ComplexField::tan(edge)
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

/// How the `CubeMars` AK80-8 is built, and how it gets warm. **Nobody has measured ours yet.**
///
/// - Gears, constant, resistance, current, inertia of the rotor and friction without a load are from its datasheet. An older one has half of that inertia. But on a
///   test stand, the sister AK80-9 had 0.0092 kg·m² behind its gears ([Nesler and others 2022](https://pmc.ncbi.nlm.nih.gov/articles/PMC9427014)), and that fits the new one.
/// - How friction grows with the load is from that paper as well: 8.8 %.
/// - `softens` is chosen so that 21 A give the 25 N·m of the datasheet. The AK80-9 lost about as much.
/// - The 10 ms from 10 to 90 % of a step were measured with the AK80-9 and another driver ([Zhao and others 2024](https://pmc.ncbi.nlm.nih.gov/articles/PMC11548846/)).
///   Our `ODrive` may be faster.
/// - The heat is that of a motor of the same kind, from the code of the [Open Source Leg](https://github.com/neurobionics/opensourceleg). It fits: with the rated
///   10 N·m, the winding would end at about 100 °C.
pub const MOTOR: Build = Build {
    gear: 8.0,
    constant: 0.199,
    softens: 0.0086,
    most: 21.0,
    resistance: 0.43,
    volts: 48.0,
    follows: 0.0046,
    rotor: 1.2326e-4,
    sticks: 0.75,
    rubs: 0.088,
    heat: Heat {
        winding: 16.3,
        housing: 512.0,
        inside: 1.07,
        outside: 1.94,
    },
};

/// How warm the motor may get. 110 °C in the winding and 80 °C at the housing are where the Open Source Leg stops a motor of this kind. The maker allows air of up to
/// 50 °C, which is the worst case here.
pub const COOLING: Cooling = Cooling {
    build: MOTOR,
    winding: 110.0,
    housing: 80.0,
    air: [30.0, 10.0],
};

/// What the `CubeMars` AK80-8 can do: 25 N·m at most. Forever, it can only do 10 N·m, but that is what [`COOLING`] is for, which knows how warm it is. The average here is
/// only the second line behind that. 92 kg on stairs need 14.6 N·m (root mean square), and below 17 it would cut off their peaks. The 20 s are a guess, and so is the rate.
/// How fast it may be on a person is not known yet.
pub const LIMITS: Limits = Limits {
    strongest: 25.0,
    average: 18.0,
    seconds: 20.0,
    rate: 1500.0,
};
/// How hard the push gets on level ground, in N·m for each kg of the person. Above 83 kg, the motor cannot do that, and it stays at 25 N·m.
pub const PUSH: f32 = 0.3;
/// The share of the push that it takes over for that. People who walk make up to about 1.16 N·m per kg with their own ankle, by what the controller itself measures on all
/// grounds of `python/course`.
pub const SHARE: f32 = PUSH / 1.16;
/// The same for somebody with drop foot, for 0.2 N·m per kg. In the simulation with muscles, none of 48 walks ended in a fall with that, and 21 of 48 with 0.3. Only the push
/// on the weak leg does that, see `sim/README.md`. The more somebody needs the lift, the closer the push gets to this.
pub const WEAK_SHARE: f32 = 0.2 / 1.16;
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

/// The controller of one leg. `share` is how much of the push it takes over, from 0 to 0.5. [`SHARE`] is what was tested. Who needs the lift gets
/// at most [`WEAK_SHARE`].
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
    let mut places = places(side);
    places.foot.z = foot.imu[1];
    let smooth = Smooth::new(hinge(side), settings, LIMITS)
        .checking(places)
        .lifting(lift)
        .looking(LOOK)
        .as_needed(need)
        .sparing(WEAK_SHARE)
        .cooled(Warmth::new(COOLING));
    Seeing::new(smooth, foot)
}
