//! What the sensors of an exoskeleton read on the simulated person, with their errors.
//!
//! Each leg has an IMU on the foot and one on the shank, an insole with eight force sensors, the encoder of the motor, and a distance sensor
//! beside the ball of the foot. With [`Sensors::sit_on_device`], the IMUs sit where they do on the ankle device, and there is a small lidar on the
//! outside of its bar. There is also a force and torque sensor between actuator and bar, and an IMU on the fabric of the cuff, see [`OnBar`]. `outrigger-ankle` says where all of that is.
//!
//! # What is made up
//!
//! The noise is about that of real parts, and does not depend on what happened before. Real sensors also drift, get warm, wear out and slip.
//! None of that is in here. An IMU sits right on the bone, without skin that moves. That of the shank can sit on the frame of the exoskeleton
//! instead, see [`Sensors::frames`]. Then it turns with the frame. How quickly the frame starts to
//! turn is only in the accelerometer of a [device](Sensors::sit_on_device).

use mujoco_rs::prelude::MjtObjBase;

use outrigger_ankle::{
    BAR_IMU, CELLS, CUFF_IMU, CUFF_KG, LIDAR, Mount, OUTSIDE, PLATE_IMU, RANGES, SENSOR, VIEW,
    point, upright as on_bar,
};

use crate::{
    GRAVITY, PerSide, Side,
    exo::Readings,
    sheet::Sheet,
    world::{Blueprint, Body, Error, Joint, World},
};

/// Where the force sensors of an insole are, in m in front of the ankle. As many as in the lab of Robert Gregg.
pub const PLACES: [f64; 8] = {
    let mut places = [0.0; 8];
    let mut i = 0;
    while i < 8 {
        places[i] = -0.04 + 0.23 * i as f64 / 7.0;
        i += 1;
    }
    places
};
/// How far the ankle is in front of the origin of the heel bone, in m.
pub const ANKLE: f64 = 0.0488;
/// How far the ankle is above that origin, in m.
pub const LIFT: f64 = 0.042;
/// The foot of the model, in m from the ankle: how far the heel, the ball and the place where the toes push are in front of it, and how far it
/// is above the sole.
pub const SOLE: [f64; 4] = [-0.045, 0.135, 0.22, 0.0518];

/// An IMU, about as good as an ST LSM6DSV with little filtering.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Imu {
    /// Where it is, in m from the origin of the bone, along its axes.
    pub place: [f64; 3],
    /// How it is mounted: the axis around which it is turned, times the angle in rad.
    pub turned: [f64; 3],
    /// Standard deviation of each reading, in rad/s. The datasheet says 2.8 mdps/√Hz.
    pub gyro_noise: f64,
    /// The same of the accelerometer, in m/s². 60 µg/√Hz.
    pub accel_noise: f64,
    /// What the gyroscope reads when nothing turns, in rad/s, around each axis.
    pub gyro_offset: f64,
    /// The accelerometer reads this at most, in m/s², along each axis.
    pub range: f64,
}

impl Imu {
    /// One that sits here, with the errors of a real one.
    pub const fn new(place: [f64; 3], turned: [f64; 3]) -> Self {
        Self {
            place,
            turned,
            gyro_noise: 0.001,
            accel_noise: 0.01,
            gyro_offset: 0.01,
            range: 16.0 * GRAVITY,
        }
    }

    /// The same without noise and offset. It still cannot read more than its range.
    #[must_use]
    pub const fn perfect(self) -> Self {
        Self {
            gyro_noise: 0.0,
            accel_noise: 0.0,
            gyro_offset: 0.0,
            ..self
        }
    }

    /// Along the axes of the sensor what is `vector` along those of the bone.
    fn seen(&self, vector: [f64; 3]) -> [f64; 3] {
        let angle = dot(self.turned, self.turned).sqrt();
        turned(
            vector,
            self.turned.map(|part| part / angle.max(1e-9)),
            angle,
        )
    }

    /// Three rates in rad/s, then three pushes in m/s².
    ///
    /// It can sit on something that leans over the bone.
    fn read(
        &self,
        world: &World,
        bone: Body,
        leans: Option<Leans>,
        random: &mut Random,
    ) -> [f64; 6] {
        let (data, kind) = (world.mujoco(), MjtObjBase::mjOBJ_XBODY);
        // Both along the axes of the bone, and first how it turns, then how its origin moves. Gravity is part of the push.
        let [x, y, z, ..] = data.object_velocity(kind, bone.0, true);
        let [a, b, c, along, up, aside] = data.object_acceleration(kind, bone.0, true);
        let turn = [x, y, z];
        let (faster, outward) = (
            cross([a, b, c], self.place),
            cross(turn, cross(turn, self.place)),
        );
        let origin = [along, up, aside];
        let push = std::array::from_fn(|i| origin[i] + faster[i] + outward[i]);
        let Some(Leans { axis, ankle, frame }) = leans else {
            return self.with_errors(turn, push, random);
        };
        let turn = std::array::from_fn(|i| turn[i] + frame.rate * axis[i]);
        // It turns around the ankle, and so moves the IMU along.
        let arm = std::array::from_fn(|i| self.place[i] - ankle[i]);
        let quick = cross(axis.map(|part| part * frame.faster), arm);
        let push = std::array::from_fn(|i| push[i] + quick[i]);
        // What is still for the bone turns the other way for the frame.
        let back = |vector| turned(vector, axis, -frame.lean);
        self.with_errors(back(turn), back(push), random)
    }

    fn with_errors(&self, turn: [f64; 3], push: [f64; 3], random: &mut Random) -> [f64; 6] {
        let [a, b, c] = self
            .seen(turn)
            .map(|rate| rate + self.gyro_offset + self.gyro_noise * random.normal());
        let [x, y, z] = self
            .seen(push)
            .map(|push| (push + self.accel_noise * random.normal()).clamp(-self.range, self.range));
        [a, b, c, x, y, z]
    }
}

/// How the frame of an exoskeleton leans over the shank.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Frame {
    /// In rad, about the ankle. Positive is backwards.
    pub lean: f64,
    /// In rad/s.
    pub rate: f64,
    /// How fast that grows, in rad/s². Only the sensors on the device feel it.
    pub faster: f64,
}

/// How something leans over a bone, along the axes of that bone.
#[derive(Clone, Copy, Debug)]
struct Leans {
    /// Of the ankle, of length 1.
    axis: [f64; 3],
    /// Where the ankle is, in m from the origin of the bone.
    ankle: [f64; 3],
    frame: Frame,
}

impl Leans {
    /// Something that leans over the shank of this leg.
    fn over(world: &World, leg: &Leg, frame: Frame) -> Self {
        let axes = world.axes(leg.shank);
        let (origin, joint) = (world.place(leg.shank), world.anchor(leg.ankle));
        let from = std::array::from_fn(|i| joint[i] - origin[i]);
        let along =
            |vector| std::array::from_fn(|i| dot([axes[i], axes[3 + i], axes[6 + i]], vector));
        Self {
            axis: along(world.axis(leg.ankle)),
            ankle: along(from),
            frame,
        }
    }
}

/// Turns a vector around an axis of length 1.
fn turned(vector: [f64; 3], axis: [f64; 3], angle: f64) -> [f64; 3] {
    let (sin, cos) = angle.sin_cos();
    let (side, along) = (cross(axis, vector), dot(axis, vector) * (1.0 - cos));
    std::array::from_fn(|i| vector[i] * cos + side[i] * sin + axis[i] * along)
}

fn cross([a, b, c]: [f64; 3], [x, y, z]: [f64; 3]) -> [f64; 3] {
    [b * z - c * y, c * x - a * z, a * y - b * x]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

/// Eight cheap force sensors under a foot, from heel to toes, at [`PLACES`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Insole {
    /// What each one reads for each N, at small forces.
    pub gain: [f64; 8],
    /// Standard deviation of each reading, in N.
    pub noise: f64,
}

/// With this force on it, a sensor only reads half of it, in N.
const BENDS: f64 = 3000.0;
/// No contact of a walking person pushes harder, in N.
const HARDEST: f64 = 1e5;

impl Insole {
    /// Each sensor reads right at small forces, and there is no noise. At high forces, they still read too little.
    pub const PERFECT: Self = Self {
        gain: [1.0; 8],
        noise: 0.0,
    };

    /// Each sensor is off by up to 15 %.
    fn new(random: &mut Random) -> Self {
        Self {
            gain: std::array::from_fn(|_| 0.85 + 0.3 * random.uniform()),
            noise: 3.0,
        }
    }

    fn read(&self, world: &World, leg: &Leg, random: &mut Random) -> Result<[f64; 8], Error> {
        let apart = PLACES[1] - PLACES[0];
        let mut cells = [0.0; 8];
        // Without the plate. So it reads too little, as in `python/bench`.
        for [place, force] in pushes(world, leg, &[leg.heel, leg.toes])? {
            // Between two sensors, both feel a part of it.
            let place = place.clamp(PLACES[0], PLACES[7]);
            let at = (((place - PLACES[0]) / apart) as usize).min(PLACES.len() - 2);
            let share = (place - PLACES[at]) / apart;
            cells[at] += force * (1.0 - share);
            cells[at + 1] += force * share;
        }
        Ok(std::array::from_fn(|i| {
            let read = self.gain[i] * cells[i] / (1.0 + cells[i] / BENDS);
            (read + self.noise * random.normal()).max(0.0)
        }))
    }
}

/// Where the floor pushes on these parts of a foot, in m in front of the ankle along the sole, and how hard, in N.
fn pushes(world: &World, leg: &Leg, on: &[Body]) -> Result<Vec<[f64; 2]>, Error> {
    let (axes, origin) = (world.axes(leg.heel), world.place(leg.heel));
    let forward = [axes[0], axes[3], axes[6]];
    let mut pushes = Vec::new();
    for contact in world.contacts() {
        if !contact
            .bodies
            .iter()
            .any(|body| on.iter().any(|on| on.0 == *body))
        {
            continue;
        }
        if !(0.0..HARDEST).contains(&contact.force) {
            return Err(Error::Input(format!(
                "a contact cannot push with {} N, so contacts and forces do not belong together. Call `World::peek` before",
                contact.force
            )));
        }
        let from_heel = std::array::from_fn(|i| contact.place[i] - origin[i]);
        pushes.push([dot(forward, from_heel) - ANKLE, contact.force]);
    }
    Ok(pushes)
}

/// A small laser beside the ball of the foot, 5 cm above the sole, that looks straight down along the foot.
///
/// It reads 100 times per second, and each reading comes 10 ms late.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Distance {
    /// Standard deviation of each reading, in m.
    pub noise: f64,
    /// Which share of the readings is missing, from 0 to 1.
    pub missing: f64,
}

/// How far the distance sensor is above the sole, in m. It reads this while the person stands.
const EYE: f64 = 0.05;
/// It sees nothing that is further away, in m.
const FARTHEST: f64 = 1.3;
/// So many s are between two readings of it.
const LOOKS: f64 = 0.01;

/// How high the ground is, in m, so many m forward.
type Floor = Box<dyn Fn(f64) -> f64 + Send + Sync>;

/// How far the ground is from `place` in a `direction`, in m. `None` if it is too far.
fn ray(floor: &Floor, place: [f64; 3], direction: [f64; 3], farthest: f64) -> Option<f64> {
    // Thinner things than this can be missed, in m.
    let fine = 0.005;
    let above = |far: f64| place[2] + far * direction[2] > floor(place[0] + far * direction[0]);
    let mut near = 0.0;
    while above(near + fine) {
        near += fine;
        if near >= farthest {
            return None;
        }
    }
    let mut far = near + fine;
    for _ in 0..30 {
        let middle = f64::midpoint(near, far);
        if above(middle) {
            near = middle;
        } else {
            far = middle;
        }
    }
    Some(far)
}

impl Distance {
    fn look(
        &self,
        world: &World,
        leg: &Leg,
        floor: Option<&Floor>,
        random: &mut Random,
    ) -> Option<f64> {
        let [_, ball, _, height] = SOLE;
        let (axes, ankle) = (world.axes(leg.heel), world.anchor(leg.ankle));
        // The first axis of the bone points forward, and the second one up.
        let place: [f64; 3] = std::array::from_fn(|i| {
            ankle[i] + axes[3 * i] * ball + axes[3 * i + 1] * (EYE - height)
        });
        let up = [axes[1], axes[4], axes[7]];
        // Always both, so that all that comes later has the same errors, whatever it sees.
        let (noise, luck) = (self.noise * random.normal(), random.uniform());
        // A foot that is nearly on its side sees no floor.
        let far = Some(up[2]).filter(|up| *up > 0.1).and_then(|upright| {
            floor.map_or(Some(place[2] / upright), |floor| {
                ray(floor, place, up.map(|part| -part), FARTHEST)
            })
        })?;
        (far < FARTHEST && luck >= self.missing).then(|| (far + noise).max(0.001))
    }
}

/// The zones of the lidar along the way of walking and across it, like those of an ST VL53L9CX.
const ZONES: [usize; 2] = [24, 20];

/// A small lidar with many zones, on the outside of the bar. It sees the floor, and not the legs or the device.
///
/// What it does not have: zones that see two distances at once and mix them, light from the sun, and shiny floors.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lidar {
    /// s between two pictures.
    pub every: f64,
    /// s from the light until the controller has the picture.
    pub late: f64,
    /// Standard deviation of each distance, in m.
    pub noise: f64,
    /// By which share all distances are off.
    pub scale: f64,
    /// Which share of the zones shows nothing, from 0 to 1.
    pub missing: f64,
    /// It sees nothing that is further away, in m.
    pub farthest: f64,
}

impl Default for Lidar {
    fn default() -> Self {
        Self {
            every: 1.0 / 30.0,
            late: 0.034,
            noise: 0.008,
            scale: 0.0,
            missing: 0.05,
            farthest: 2.0,
        }
    }
}

/// A picture, as the controller gets it.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Picture {
    /// Forward and up from the axis of the actuator along the bar, in m.
    pub points: Vec<[f32; 2]>,
    /// So many steps of the physics ago the light came back.
    pub old: usize,
}

/// The lidar on one leg.
#[derive(Clone, Debug)]
struct Eye {
    lidar: Lidar,
    /// s until the next picture.
    until: f64,
    /// Pictures that are on their way, and how many steps they have been.
    coming: Vec<Picture>,
}

impl Eye {
    /// One step. Gives a picture when it arrives.
    fn look(
        &mut self,
        ankle: [f64; 3],
        axes: &[[f64; 3]; 3],
        floor: Option<&Floor>,
        out: f64,
        seconds: f64,
        random: &mut Random,
    ) -> Option<Picture> {
        for picture in &mut self.coming {
            picture.old += 1;
        }
        self.until -= seconds;
        if self.until < 0.5 * seconds {
            self.until += self.lidar.every;
            self.coming.push(Picture {
                points: self.see(ankle, axes, floor, out, random),
                old: 0,
            });
        }
        let late = (self.lidar.late / seconds).round() as usize;
        let there = self.coming.first().is_some_and(|first| first.old >= late);
        there.then(|| self.coming.remove(0))
    }

    /// `axes` are those of the bar in the room: forward, outward and up.
    fn see(
        &self,
        ankle: [f64; 3],
        axes: &[[f64; 3]; 3],
        floor: Option<&Floor>,
        out: f64,
        random: &mut Random,
    ) -> Vec<[f32; 2]> {
        let room = |[x, y, z]: [f64; 3]| -> [f64; 3] {
            std::array::from_fn(|i| axes[0][i] * x + axes[1][i] * y + axes[2][i] * z)
        };
        let [x, y, z] = LIDAR.place.map(f64::from);
        let eye = room([x, y + out, z]);
        let eye = std::array::from_fn(|i| ankle[i] + eye[i]);
        let down = f64::from(LIDAR.turn[1]);
        let zone = |i: usize, axis: usize| {
            f64::from(VIEW[axis]) * ((i as f64 + 0.5) / ZONES[axis] as f64 - 0.5)
        };
        let mut points = Vec::new();
        for along in (0..ZONES[0]).map(|i| zone(i, 0)) {
            let (up, forward) = (along - down).sin_cos();
            for across in (0..ZONES[1]).map(|i| zone(i, 1)) {
                // Always both, so that all that comes later has the same errors, whatever it sees.
                let (noise, luck) = (self.lidar.noise * random.normal(), random.uniform());
                let (outward, flat) = across.sin_cos();
                let way = room([flat * forward, outward, flat * up]);
                let far = floor.map_or_else(
                    || (way[2] < 0.0).then(|| -eye[2] / way[2]),
                    |floor| ray(floor, eye, way, self.lidar.farthest),
                );
                let seen = far
                    .filter(|far| *far < self.lidar.farthest && luck >= self.lidar.missing)
                    .and_then(|far| {
                        let read = far * (1.0 + self.lidar.scale) + noise;
                        point(along as f32, across as f32, read as f32)
                    });
                points.extend(seen);
            }
        }
        points
    }
}

/// What the cuff does to the leg.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CuffPush {
    /// The torque at the ankle, in N·m. Positive pushes the toes down.
    pub torque: f64,
    /// How far the middle of the cuff is above the ankle, in m.
    pub height: f64,
}

/// What the force and torque sensor between actuator and bar and the IMU on the fabric of the cuff read.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct OnBar {
    /// What the actuator does to the bar: forces forward, to the left of the person and up, in N, then torques around these axes, in N·m.
    pub wrench: [f64; 6],
    /// Of the IMU on the fabric: three rates in rad/s, then three pushes in m/s², along the axes of the sensor.
    pub shin: [f64; 6],
}

/// How good that sensor and the IMU on the fabric are. All of it is a guess, except [`Strains::RAW`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Strains {
    /// Standard deviation of each reading, as a share of the range.
    pub noise: f64,
    /// Each axis reads too much or too little by up to this share.
    pub scale: f64,
    /// With one axis at the end of its range, each other one is off by up to this share of its own range.
    pub leaks: f64,
    /// How far the zero of each axis is off at most, as a share of the range. That is what is left after `Bar::zero`.
    pub zero: f64,
    /// The fabric is between the leg and the bar. So it turns with the bar by this share, from 0 to 1, and with the leg by the rest.
    pub follows: f64,
}

impl Default for Strains {
    /// After it was calibrated on the device.
    fn default() -> Self {
        Self {
            noise: 0.0007,
            scale: 0.005,
            leaks: 0.005,
            zero: 0.003,
            follows: 0.2,
        }
    }
}

impl Strains {
    /// Without errors, and with an IMU that sits on the bone.
    pub const PERFECT: Self = Self {
        noise: 0.0,
        scale: 0.0,
        leaks: 0.0,
        zero: 0.0,
        follows: 0.0,
    };
    /// As SRI sells its M35 series: up to 1 % off a straight line, and up to 3 % of crosstalk.
    pub const RAW: Self = Self {
        noise: 0.0007,
        scale: 0.01,
        leaks: 0.03,
        zero: 0.003,
        follows: 0.2,
    };
}

/// So many times its range an axis shows at most.
const MOST_SHOWN: f64 = 1.2;

/// The sensor and the fabric on one leg.
#[derive(Clone, Copy, Debug)]
struct Strained {
    how: Strains,
    /// Where the errors of this sensor are between their limits, from -1 to 1: of each axis from each axis, and the zeros.
    off: [[f64; 6]; 6],
    zeros: [f64; 6],
    /// 1 on the right and -1 on the left: what is outside is to the right of the person.
    rightward: f64,
    shin: Imu,
    /// How fast the bar leaned over the leg in the last reading, in rad/s.
    rate: Option<f64>,
    random: Random,
}

impl Strained {
    /// What the bar of a real device would feel. The bar and the cuff have a weight here, though the leg does not feel it.
    fn read(&mut self, world: &World, leg: &Leg, frame: Frame, push: CuffPush) -> OnBar {
        let leans = Leans::over(world, leg, frame);
        let (axis, ankle) = (leans.axis, leans.ankle);
        let (data, kind) = (world.mujoco(), MjtObjBase::mjOBJ_XBODY);
        let [x, y, z, ..] = data.object_velocity(kind, leg.shank.0, true);
        let [a, b, c, along, up, aside] = data.object_acceleration(kind, leg.shank.0, true);
        let (turn, spin) = ([x, y, z], [a, b, c]);
        let (faster, outward) = (cross(spin, ankle), cross(turn, cross(turn, ankle)));
        let felt: [f64; 3] =
            std::array::from_fn(|i| [along, up, aside][i] + faster[i] + outward[i]);
        // Along the bar. What is still for the bone turns the other way.
        let along_bar = |vector| dot(felt, turned(vector, axis, frame.lean));
        let (ahead, upward) = (along_bar([1.0, 0.0, 0.0]), along_bar([0.0, 1.0, 0.0]));

        // Around the ankle, and forward.
        let faster = -(dot(spin, axis) + frame.faster);
        let load = on_bar(push.height as f32).load;
        let [kg, middle, turns] = [load.kg, load.middle, load.turns].map(f64::from);
        // What it takes to move the load, and what the leg gets on top.
        let forward = kg * (ahead + middle * faster) - push.torque / push.height;
        let lean = kg * middle * (ahead + middle * faster) + turns * faster - push.torque;
        // The cuff sits on the leg, and so to the inner side of the sensor. That is to the left on the right leg.
        let inside = f64::from(OUTSIDE + SENSOR.place[1]) * self.rightward;
        let cuff = f64::from(CUFF_KG) * upward;
        let true_one = [
            forward,
            0.0,
            kg * upward,
            inside * cuff,
            lean,
            inside * push.torque / push.height,
        ];
        let ranges = RANGES.map(f64::from);
        let wrench = std::array::from_fn(|i| {
            let mut share = true_one[i] / ranges[i] + self.how.zero * self.zeros[i];
            for (k, one) in true_one.iter().enumerate() {
                let most = if i == k {
                    self.how.scale
                } else {
                    self.how.leaks
                };
                share += most * self.off[i][k] * one / ranges[k];
            }
            // Beyond that, the amplifier shows no more.
            ranges[i]
                * (share + self.how.noise * self.random.normal()).clamp(-MOST_SHOWN, MOST_SHOWN)
        });
        let part = Frame {
            lean: self.how.follows * frame.lean,
            rate: self.how.follows * frame.rate,
            faster: self.how.follows * frame.faster,
        };
        let shin = self.shin;
        OnBar {
            wrench,
            shin: shin.read(
                world,
                leg.shank,
                Some(Leans {
                    frame: part,
                    ..leans
                }),
                &mut self.random,
            ),
        }
    }
}

/// Where the sensors of a leg are.
#[derive(Clone, Copy, Debug)]
struct Leg {
    heel: Body,
    toes: Body,
    /// The plate of the device. It is welded to the foot, and touches the floor as well.
    plate: Body,
    shank: Body,
    ankle: Joint,
}

impl Leg {
    fn find(world: &World, side: Side) -> Result<Self, Error> {
        let letter = side.letter();
        Ok(Self {
            heel: world.body(&format!("calcn_{letter}"))?,
            toes: world.body(&format!("toes_{letter}"))?,
            plate: world.body(&format!("Tutorial_L1_foot_attachment_{letter}"))?,
            shank: world.body(&format!("tibia_{letter}"))?,
            ankle: world.joint(&format!("ankle_angle_{letter}"))?,
        })
    }
}

/// All sensors on both legs.
pub struct Sensors {
    /// The IMUs on the foot and on the shank.
    pub imus: PerSide<[Imu; 2]>,
    /// The force sensors under the feet.
    pub insoles: PerSide<Insole>,
    /// Standard deviation of the encoders, in rad.
    pub encoder_noise: f64,
    /// The distance sensors.
    pub distance: Distance,
    /// How the frames lean, if the IMUs of the shanks sit on them. Otherwise they sit on the bones.
    pub frames: PerSide<Option<Frame>>,
    floor: Option<Floor>,
    legs: PerSide<Leg>,
    random: Random,
    /// What the distance sensors say now, and what they have just seen.
    said: PerSide<Option<f64>>,
    saw: PerSide<Option<f64>>,
    /// How long it takes until they look again, in s.
    until: f64,
    /// The lidars, and the pictures that have just arrived.
    eyes: PerSide<Option<Eye>>,
    pictures: PerSide<Option<Picture>>,
    /// What the cuffs do just now. The walker says that.
    pub pushes: PerSide<CuffPush>,
    strained: PerSide<Option<Strained>>,
    on_bars: PerSide<Option<OnBar>>,
    /// The insoles between foot and plate, if there are any, and what their cells read last, in N.
    pub sheets: PerSide<Option<Sheet>>,
    cells: PerSide<Option<[f64; CELLS]>>,
}

impl std::fmt::Debug for Sensors {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Sensors")
            .field("imus", &self.imus)
            .field("insoles", &self.insoles)
            .field("encoder_noise", &self.encoder_noise)
            .field("distance", &self.distance)
            .finish_non_exhaustive()
    }
}

/// Mounted differently on each leg, because nobody straps them on the same way twice.
const IMUS: PerSide<[Imu; 2]> = PerSide {
    right: [
        Imu::new([0.12, 0.05, 0.0], [0.4, -1.1, 0.3]),
        Imu::new([0.04, -0.2, 0.0], [-0.7, 2.0, 0.5]),
    ],
    left: [
        Imu::new([0.12, 0.05, 0.0], [-0.3, 0.8, 0.1]),
        Imu::new([0.05, -0.18, 0.0], [0.2, -0.4, 2.9]),
    ],
};

impl Sensors {
    /// Sensors with the errors of real ones. The same `seed` gives the same errors.
    ///
    /// It fails if this is not the world of the walker.
    pub fn new(world: &World, seed: u64) -> Result<Self, Error> {
        let mut random = Random::new(seed);
        Ok(Self {
            imus: IMUS,
            insoles: PerSide::new(|_| Insole::new(&mut random)),
            encoder_noise: 0.0005,
            distance: Distance {
                noise: 0.002,
                missing: 0.02,
            },
            frames: PerSide::default(),
            floor: None,
            legs: PerSide::try_new(|side| Leg::find(world, side))?,
            random,
            said: PerSide::default(),
            saw: PerSide::default(),
            until: 0.0,
            eyes: PerSide::default(),
            pictures: PerSide::default(),
            pushes: PerSide::default(),
            strained: PerSide::default(),
            on_bars: PerSide::default(),
            sheets: PerSide::default(),
            cells: PerSide::default(),
        })
    }

    /// Puts both IMUs where they sit on the ankle device, with its axes, and a lidar on the outside of its bar.
    ///
    /// The bar is the frame of the cuff. Without a cuff, it is as stiff as the shank. The ankle of this person is only 5 cm above the sole, and the
    /// device is built for 8 cm. So the IMU on the plate sits a bit higher here.
    pub fn sit_on_device(&mut self, world: &World, lidar: Lidar) {
        let mut random = Random::new(self.random.0 ^ 0x11da);
        for side in Side::BOTH {
            let (leg, out) = (self.legs[side], OUTSIDE);
            let place = |mount: Mount, bone: Body| {
                let [x, y, z] = mount.place.map(f64::from);
                let z = z.max(0.01 - SOLE[3]);
                let (axes, origin, ankle) =
                    (world.axes(bone), world.place(bone), world.anchor(leg.ankle));
                let from = std::array::from_fn(|i| ankle[i] - origin[i]);
                // Along the axes of the bone: forward, up, and to the right of the person.
                let ankle: [f64; 3] =
                    std::array::from_fn(|i| dot([axes[i], axes[3 + i], axes[6 + i]], from));
                let right = (y + f64::from(out)) * side.rightward();
                [ankle[0] + x, ankle[1] + z, ankle[2] + right]
            };
            // The axes of the sensor are those of the device: forward, to the left and up.
            let turned = [std::f64::consts::FRAC_PI_2, 0.0, 0.0];
            let [foot, shank] = &mut self.imus[side];
            (foot.place, foot.turned) = (place(PLATE_IMU, leg.heel), turned);
            (shank.place, shank.turned) = (place(BAR_IMU, leg.shank), turned);
            let off = 0.01 * (2.0 * random.uniform() - 1.0);
            self.eyes[side] = Some(Eye {
                lidar: Lidar {
                    scale: lidar.scale + off,
                    ..lidar
                },
                until: random.uniform() * lidar.every,
                coming: Vec::new(),
            });
            let mut mount = CUFF_IMU;
            mount.place[2] = self.pushes[side].height as f32;
            let mut shin = Imu::new(place(mount, leg.shank), [0.0; 3]);
            // Nobody puts on a cuff the same way twice.
            let crooked = |random: &mut Random| 0.4 * (random.uniform() - 0.5);
            let mut errors = Random::new(self.random.0 ^ 0xba5 ^ side as u64);
            shin.turned = turned.map(|part| part + crooked(&mut errors));
            let mut any = || 2.0 * errors.uniform() - 1.0;
            let off = std::array::from_fn(|_| std::array::from_fn(|_| any()));
            let zeros = std::array::from_fn(|_| any());
            self.strained[side] = Some(Strained {
                how: Strains::default(),
                off,
                zeros,
                rightward: side.rightward(),
                shin,
                rate: None,
                random: errors,
            });
        }
    }

    /// Changes how good the sensors at the joints and the IMUs on the fabric are, after [`sit_on_device`](Self::sit_on_device).
    pub fn strain(&mut self, how: Strains) {
        for strained in [&mut self.strained.right, &mut self.strained.left]
            .into_iter()
            .flatten()
        {
            if how == Strains::PERFECT {
                strained.shin = strained.shin.perfect();
            }
            strained.how = how;
        }
    }

    /// What the sensor at the joint and the IMU on the fabric said in the last [`read`](Self::read). `None` before [`sit_on_device`](Self::sit_on_device).
    pub fn on_bar(&self, side: Side) -> Option<&OnBar> {
        self.on_bars[side].as_ref()
    }

    /// What the cells of the insole between foot and plate read in the last [`read`](Self::read), in N. `None` without one.
    pub fn cells(&self, side: Side) -> Option<&[f64; CELLS]> {
        self.cells[side].as_ref()
    }

    /// The picture of the lidar that has arrived with the last [`read`](Self::read), if there is one.
    pub fn picture(&self, side: Side) -> Option<&Picture> {
        self.pictures[side].as_ref()
    }

    /// What the lidar sees of a level floor while the person stands upright and still, without noise. Empty without a lidar.
    pub fn sees_standing(&self) -> Vec<[f32; 2]> {
        let Some(eye) = &self.eyes.right else {
            return Vec::new();
        };
        let still = Eye {
            lidar: Lidar {
                noise: 0.0,
                missing: 0.0,
                scale: 0.0,
                ..eye.lidar
            },
            ..eye.clone()
        };
        let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        still.see([0.0, 0.0, SOLE[3]], &axes, None, 0.0, &mut Random::new(0))
    }

    /// Sensors without noise, offsets and wrong scales.
    ///
    /// What belongs to how they work stays: IMUs have a range, an insole reads too little at high forces, and distances come late.
    pub fn perfect(world: &World) -> Result<Self, Error> {
        Ok(Self {
            imus: PerSide::new(|side| IMUS[side].map(Imu::perfect)),
            insoles: PerSide::new(|_| Insole::PERFECT),
            encoder_noise: 0.0,
            distance: Distance {
                noise: 0.0,
                missing: 0.0,
            },
            ..Self::new(world, 0)?
        })
    }

    /// Tells the distance sensors how high the ground is, in m, so many m forward. Without this, it is 0 everywhere.
    #[must_use]
    pub fn over(self, floor: impl Fn(f64) -> f64 + Send + Sync + 'static) -> Self {
        Self {
            floor: Some(Box::new(floor)),
            ..self
        }
    }

    /// Reads all sensors, so many s after the last time.
    ///
    /// `encoders` are the true angles of the motors, in rad, toes up. Call [`World::peek`] right before this. It is an error if the forces
    /// under the feet show that nobody did, or if the time or an angle makes no sense. Then nothing is remembered.
    pub fn read(
        &mut self,
        world: &World,
        encoders: PerSide<f64>,
        seconds: f64,
    ) -> Result<PerSide<Readings>, Error> {
        if !(seconds.is_finite() && seconds > 0.0) {
            return Err(Error::Input(format!("{seconds} s is no time")));
        }
        if let Some(side) = Side::BOTH
            .into_iter()
            .find(|side| !encoders[*side].is_finite())
        {
            return Err(Error::Input(format!(
                "a motor cannot be at {} rad",
                encoders[side]
            )));
        }
        // First what can fail.
        let (legs, mut random) = (self.legs, self.random);
        let insoles =
            PerSide::try_new(|side| self.insoles[side].read(world, &legs[side], &mut random))?;
        for side in Side::BOTH {
            self.cells[side] = if let Some(sheet) = &mut self.sheets[side] {
                let leg = &legs[side];
                let floor = pushes(world, leg, &[leg.heel, leg.toes, leg.plate])?;
                Some(sheet.read(&floor, self.pushes[side].torque, seconds))
            } else {
                None
            };
        }
        // Half a step makes up for rounding.
        if self.until < 0.5 * seconds {
            for side in Side::BOTH {
                self.said[side] = self.saw[side];
                self.saw[side] =
                    self.distance
                        .look(world, &legs[side], self.floor.as_ref(), &mut random);
            }
            self.until = (self.until + LOOKS).max(0.0);
        }
        self.until -= seconds;
        for side in Side::BOTH {
            if let (Some(strained), Some(frame)) =
                (&mut self.strained[side], &mut self.frames[side])
            {
                let last = strained.rate.replace(frame.rate).unwrap_or(frame.rate);
                frame.faster = (frame.rate - last) / seconds;
            }
        }
        self.pictures = PerSide::new(|side| {
            let (eye, leg) = (self.eyes[side].as_mut()?, &legs[side]);
            let (axes, axis) = (world.axes(leg.shank), world.axis(leg.ankle));
            let lean = self.frames[side].map_or(0.0, |frame| frame.lean);
            let bone = |i: usize| turned([axes[i], axes[3 + i], axes[6 + i]], axis, lean);
            let outward = bone(2).map(|part| part * side.rightward());
            eye.look(
                world.anchor(leg.ankle),
                &[bone(0), outward, bone(1)],
                self.floor.as_ref(),
                f64::from(OUTSIDE),
                seconds,
                &mut random,
            )
        });
        let readings = PerSide::new(|side| {
            let ([foot, shank], leg) = (&self.imus[side], &legs[side]);
            let leans = self.frames[side].map(|frame| Leans::over(world, leg, frame));
            Readings {
                foot: foot.read(world, leg.heel, None, &mut random),
                shank: shank.read(world, leg.shank, leans, &mut random),
                insole: insoles[side],
                encoder: encoders[side] + self.encoder_noise * random.normal(),
                distance: self.said[side],
                seconds,
            }
        });
        self.random = random;
        self.on_bars = PerSide::new(|side| {
            let (frame, push) = (self.frames[side].unwrap_or_default(), self.pushes[side]);
            let strained = self.strained[side].as_mut()?;
            Some(strained.read(world, &legs[side], frame, push))
        });
        Ok(readings)
    }

    /// What the sensors read while the person of this blueprint stands upright and still on both feet, without noise, each 2 ms.
    ///
    /// This is worked out and not simulated. Half of the weight is in the middle between heel and ball of each foot.
    pub fn standing(&self, blueprint: &Blueprint) -> Result<PerSide<Readings>, Error> {
        let world = upright(blueprint);
        let quarter = world.mass() * GRAVITY / 2.0 / 4.0;
        PerSide::try_new(|side| {
            let leg = Leg::find(&world, side)?;
            let still = |imu: &Imu, bone| {
                let axes = world.axes(bone);
                let up = [axes[6], axes[7], axes[8]].map(|part| part * GRAVITY);
                let [x, y, z] = imu.seen(up);
                let offset = imu.gyro_offset;
                [offset, offset, offset, x, y, z]
            };
            let [foot, shank] = &self.imus[side];
            Ok(Readings {
                foot: still(foot, leg.heel),
                shank: still(shank, leg.shank),
                insole: std::array::from_fn(|i| {
                    if (1..=4).contains(&i) {
                        self.insoles[side].gain[i] * quarter
                    } else {
                        0.0
                    }
                }),
                encoder: world.position(leg.ankle),
                distance: Some(EYE),
                seconds: 0.002,
            })
        })
    }
}

/// A person who stands upright, with all joints where the model has them at first.
pub(crate) fn upright(blueprint: &Blueprint) -> World {
    let mut world = World::new(blueprint);
    world.refresh();
    world
}

/// How far the ankle of a person who stands upright is above the sole of the right foot, in m.
pub fn ankle_height(blueprint: &Blueprint) -> Result<f64, Error> {
    let world = upright(blueprint);
    let (data, name) = (world.mujoco(), "calcn_r_geom_1");
    let model = data.model();
    let unknown = || Error::Unknown {
        kind: "bone with a mesh",
        name: name.into(),
    };
    let bone = model
        .name_to_id(MjtObjBase::mjOBJ_GEOM, name)
        .ok_or_else(unknown)?;
    let mesh = usize::try_from(model.geom_dataid()[bone]).map_err(|_| unknown())?;
    let first = model.mesh_vertadr()[mesh] as usize;
    let corners = &model.mesh_vert()[first..first + model.mesh_vertnum()[mesh] as usize];
    let (axes, middle) = (data.geom_xmat()[bone], data.geom_xpos()[bone]);
    let lowest = corners
        .iter()
        .map(|corner| dot([axes[6], axes[7], axes[8]], corner.map(f64::from)))
        .fold(f64::INFINITY, f64::min);
    let ankle = world.anchor(world.joint("ankle_angle_r")?);
    Ok(ankle[2] - middle[2] - lowest)
}

/// Random numbers: `SplitMix64` by Steele, Lea and Flood, which is short, fast and good enough for noise. Not for secrets.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Random(u64);

impl Random {
    pub(crate) const fn new(seed: u64) -> Self {
        Self(seed)
    }

    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut mixed = self.0;
        mixed = (mixed ^ (mixed >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        mixed = (mixed ^ (mixed >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        mixed ^ (mixed >> 31)
    }

    /// From 0 to 1, without the 1.
    pub(crate) fn uniform(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1_u64 << 53) as f64
    }

    /// With an average of 0 and a standard deviation of 1, by the way of Box and Muller.
    pub(crate) fn normal(&mut self) -> f64 {
        let far = (-2.0 * (1.0 - self.uniform()).ln()).sqrt();
        far * (std::f64::consts::TAU * self.uniform()).cos()
    }
}
