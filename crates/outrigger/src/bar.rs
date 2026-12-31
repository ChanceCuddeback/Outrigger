//! What the leg really gets from the motor, from a force and torque sensor between the actuator and the bar.
//!
//! The current of the motor only says what the motor makes. Friction, the inertia of the rotor and slack in the cuff change that before it gets to the leg.
//! All that arrives goes through the joint between actuator and bar, so [`Bar`] measures it there.
//!
//! # The height of the cuff does not matter
//!
//! The sensor sits on the axis of the ankle. So its torque around that axis **is** the torque at the ankle, wherever the cuff pushes. The force shows how hard
//! that is, and torque divided by force shows [how high the cuff sits](Held::height).
//!
//! # What moves also pulls at the sensor
//!
//! The bar and the cuff have a weight, and swing with the leg. In a fast swing, that is about as much as a weak push. The IMU on the bar feels how it moves, so
//! that part gets subtracted. For that, it has to know the [`Load`]. Weigh it.
//!
//! # What does not work
//!
//! - **Such sensors drift,** with temperature and time. Call [`Bar::zero`] each time before somebody puts the device on.
//! - **One axis leaks into the others** (crosstalk), by some % of the range. Calibrate the sensor on the device before its readings come here.
//! - It only knows forward and backward. The sensor also shows sideways loads and twist, but those say nothing about help.
//! - Around a jolt, such as when the heel lands, it is off for some ms, because the gyroscope has to show first how fast the bar turns.
//!
//! It would fit any robot that pushes with a rod. If a second one needs it, it belongs into Trimline.

/// All that the sensor carries: the bar, all that is screwed to it, and the cuff.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Load {
    /// How heavy it is, in kg.
    pub kg: f32,
    /// How far its middle is above the axis, in m. It moves if the cuff slides.
    pub middle: f32,
    /// How hard it is to turn around its own middle, in kg·m².
    pub turns: f32,
}

/// What the sensor carries, and how far the IMU on the bar is above the axis of the actuator, in m.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Upright {
    /// The IMU, in m.
    pub imu: f32,
    /// What hangs on the sensor.
    pub load: Load,
}

/// What pushes the leg, or the bar.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Held {
    /// The torque around the axis of the ankle, in N·m. Positive pushes the toes down, as with the motor.
    pub torque: f32,
    /// How hard it pushes backward, in N.
    pub force: f32,
}

/// With less force than this, in N, the height of the cuff is mostly noise.
const ENOUGH: f32 = 15.0;

impl Held {
    /// How far above the axis the cuff pushes, in m. `None` if it hardly pushes.
    #[must_use]
    pub fn height(&self) -> Option<f32> {
        (self.force.abs() > ENOUGH).then_some(self.torque / self.force)
    }
}

/// How fast the turning gets faster follows the gyroscope within this time, in s. Shorter is noisier.
const QUICK: f32 = 0.004;
/// The zero of the sensor is the average of so many s.
const RESTS: f32 = 0.5;
/// And it takes at least so many s to know it.
const LEAST: f32 = 0.3;

/// Watches the sensor of one leg. See the [module docs](self).
#[derive(Clone, Copy, Debug)]
pub struct Bar {
    upright: Upright,
    /// What the sensor shows when nothing pulls at it: N·m and N.
    zero: [f32; 2],
    /// The last rate in rad/s, and how fast it grows in rad/s².
    rate: Option<f32>,
    faster: f32,
    /// What the sensor showed lately without the load, on average, and for how long, in s.
    lately: [f32; 2],
    seen: f32,
}

impl Bar {
    /// A sensor that shows 0 when nothing pulls at it.
    #[must_use]
    pub const fn new(upright: Upright) -> Self {
        Self {
            upright,
            zero: [0.0; 2],
            rate: None,
            faster: 0.0,
            lately: [0.0; 2],
            seen: 0.0,
        }
    }

    /// What the sensor carries. Change [`Load::middle`] if the cuff slides.
    pub const fn upright_mut(&mut self) -> &mut Upright {
        &mut self.upright
    }

    /// One reading. `shown` is what the sensor says that the actuator does to the bar. `push` is what the IMU feels forward along its axes, in m/s², with
    /// gravity in it, and `rate` how fast the bar leans further forward, in rad/s.
    ///
    /// It gives what the leg gets. `None` if something makes no sense, such as NaN. Then nothing is remembered.
    pub fn step(&mut self, shown: Held, push: f32, rate: f32, seconds: f32) -> Option<Held> {
        let good = [shown.torque, shown.force, push, rate, seconds]
            .iter()
            .all(|x| x.is_finite());
        if !good || seconds <= 0.0 {
            return None;
        }
        if let Some(last) = self.rate {
            let faster = (rate - last) / seconds;
            self.faster += (faster - self.faster) * seconds / (seconds + QUICK);
        }
        self.rate = Some(rate);

        let Upright { imu, load } = self.upright;
        // How hard one has to push the load forward, if the bar is stiff.
        let carries = load.kg * (push + (load.middle - imu) * self.faster);
        let pushed = [
            shown.torque + carries * load.middle + load.turns * self.faster,
            shown.force + carries,
        ];
        self.seen += seconds;
        let new = seconds / self.seen.min(RESTS);
        for (lately, pushed) in self.lately.iter_mut().zip(pushed) {
            *lately += (pushed - *lately) * new;
        }
        Some(Held {
            torque: pushed[0] - self.zero[0],
            force: pushed[1] - self.zero[1],
        })
    }

    /// Takes what the sensor showed in the last half second for 0. Call it while nobody wears the device and it is still, in any position.
    ///
    /// `false` if it has not seen enough yet.
    pub fn zero(&mut self) -> bool {
        let knows = self.seen >= LEAST;
        if knows {
            self.zero = self.lately;
        }
        knows
    }
}

/// What does not come back within this time, in s, is forgotten. A step takes about one.
const LEAKS: f32 = 2.0;
/// The widest movement fades within this time, in s.
const FADES: f32 = 4.0;

/// How far the leg moves in the cuff, from the gyroscope on the bar and one on the fabric of the cuff.
///
/// It sums up how much faster one turns than the other. The encoder cannot know that, because it sits on the device, too.
///
/// # What does not work
///
/// - It only knows movement. A leg that sits crooked in the cuff all the time looks like one that is straight.
/// - The fabric is between the leg and the bar, and follows both. So the leg moves more than this shows. Put the IMU where the skin is thin, at the front of
///   the shin.
/// - It does not know why. Slack and soft flesh both look like movement. [`fit`](crate::fit) can tell them apart, but only while the person sits.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Give {
    lean: f32,
    /// The furthest in both ways, lately.
    most: f32,
    least: f32,
}

impl Give {
    /// One reading: how fast the bar and the shin lean further forward, in rad/s. Both around the hinge of the ankle, see
    /// [`FindHinge`](crate::ankle::FindHinge).
    ///
    /// It gives how much further forward the leg leans than the bar, in rad, compared to the last seconds. `None` if something makes no sense, such as NaN. Then
    /// nothing is remembered.
    pub fn step(&mut self, bar: f32, shin: f32, seconds: f32) -> Option<f32> {
        if !(bar.is_finite() && shin.is_finite() && seconds.is_finite()) || seconds <= 0.0 {
            return None;
        }
        self.lean += (shin - bar) * seconds;
        self.lean *= LEAKS / (LEAKS + seconds);
        let fades = seconds / (FADES + seconds);
        self.most = (self.most + (self.lean - self.most) * fades).max(self.lean);
        self.least = (self.least + (self.lean - self.least) * fades).min(self.lean);
        Some(self.lean)
    }

    /// How far it moved from one side to the other in the last steps, in rad. It needs some steps after the start.
    ///
    /// In the simulation, it is about twice as much in a loose cuff as in a snug one.
    #[must_use]
    pub const fn moves(&self) -> f32 {
        self.most - self.least
    }
}
