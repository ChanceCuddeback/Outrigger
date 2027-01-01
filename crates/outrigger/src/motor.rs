//! What a geared electric motor really does when somebody asks it for a torque, and how warm it gets.
//!
//! It is for simulators, so that all of them have the same motor. On a device, [`current_for`](Build::current_for) says which current to ask for, and
//! [`Motor`] can estimate how warm the winding is, which no sensor there can feel.
//!
//! ```
//! use outrigger::motor::{Build, Heat, Motor};
//! use trimline::skeg::Elapsed;
//!
//! let build = Build {
//!     gear: 8.0,
//!     constant: 0.2,
//!     softens: 0.01,
//!     most: 20.0,
//!     resistance: 0.4,
//!     volts: 48.0,
//!     follows: 0.005,
//!     rotor: 1e-4,
//!     sticks: 0.5,
//!     rubs: 0.1,
//!     heat: Heat { winding: 16.0, housing: 500.0, inside: 1.0, outside: 2.0 },
//! };
//! let mut motor = Motor::new(build, 25.0);
//! let current = build.current_for(10.0).unwrap();
//! for _ in 0..50 {
//!     motor.step(current, 0.0, Elapsed::seconds(0.002));
//! }
//! let now = motor.step(current, 0.0, Elapsed::seconds(0.002)).unwrap();
//! assert!((now.torque - 10.0).abs() < 0.01);
//! // The gears may hold back this much of it.
//! assert!((now.drag - 1.5).abs() < 0.01);
//! ```
//!
//! # How it works
//!
//! 1. **Current.** The driver brings the current to what was asked for, within some ms. The motor works against the battery while it turns, so there is a speed
//!    beyond which no current flows.
//! 2. **Torque.** It grows with the current, but less and less, because the iron is full of magnetism at some point. Warm magnets are weaker, too.
//! 3. **Friction.** The gears hold against every motion, a bit without any load, and more the more they carry.
//! 4. **Heat.** Current warms the winding. That warms the housing, and that the air. The winding gets hot within half a minute, and the housing within half an
//!    hour. Warm copper resists more, so it gets even warmer.
//!
//! The inertia of the rotor is not in the torque. The simulator has to turn it: add [`Build::inertia`] to the joint, and hold against its motion with
//! [`Pushed::drag`].
//!
//! # What does not work
//!
//! - The battery always has the same voltage.
//! - Friction does not depend on speed or warmth, and holds as hard at rest as in motion.
//! - The teeth of the gears have no play, and nothing in the motor bends.
//! - Only the current makes heat. What iron and bearings add is left out. At the speed of an ankle, that is little.
//! - The heat goes to still air. A motor in a tight cover gets warmer, and one in the wind stays cooler.

use trimline::{nalgebra::ComplexField, skeg::Elapsed};

/// How a motor with its gears is built. All numbers are positive. Torques and speeds are behind the gears, unless it says something else.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Build {
    /// How many times slower the gears make it.
    pub gear: f64,
    /// Before the gears, for a small current, in N·m/A. It is also how hard the motor works against the battery, in V·s/rad.
    pub constant: f64,
    /// By which share each A makes that less, in 1/A. (Saturation)
    pub softens: f64,
    /// The largest current, in A.
    pub most: f64,
    /// Of the winding at 25 °C, in Ω, so that current² · resistance is the heat in W.
    pub resistance: f64,
    /// Of the battery, in V.
    pub volts: f64,
    /// How long the driver takes for 63 % of a new current, in s.
    pub follows: f64,
    /// The inertia of the rotor itself, before the gears, in kg·m².
    pub rotor: f64,
    /// Friction without a load, in N·m.
    pub sticks: f64,
    /// Friction for each N·m that the motor makes.
    pub rubs: f64,
    /// How it gets warm.
    pub heat: Heat,
}

/// How a motor gets warm and cools down.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Heat {
    /// What warms the winding by 1 K, in J.
    pub winding: f64,
    /// What warms the housing by 1 K, in J.
    pub housing: f64,
    /// How much warmer the winding is than the housing, in K for each W.
    pub inside: f64,
    /// How much warmer the housing is than the air, in K for each W.
    pub outside: f64,
}

/// What a motor does at one moment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pushed {
    /// What the motor makes behind the gears, in N·m, before friction. Positive in the direction of a positive current.
    pub torque: f64,
    /// How hard the gears hold against any motion at most, in N·m.
    pub drag: f64,
    /// In A.
    pub current: f64,
    /// How much heat the winding makes, in W.
    pub loss: f64,
    /// How warm the winding is, in °C.
    pub winding: f64,
    /// How warm the housing is, in °C. That is what somebody can touch.
    pub housing: f64,
}

/// A motor while it runs. See the [module docs](self).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Motor {
    build: Build,
    /// In °C.
    air: f64,
    current: f64,
    winding: f64,
    housing: f64,
}

/// How much more copper resists, and how much weaker magnets of neodymium get, for each K above 25 °C.
pub(crate) const COPPER: f64 = 0.00393;
const MAGNETS: f64 = 0.0011;
pub(crate) const COLD: f64 = 25.0;
/// A longer step than this, in s, makes no sense for a motor.
const LONGEST_STEP: f64 = 1.0;

impl Build {
    /// The inertia of the rotor behind the gears, in kg·m².
    #[must_use]
    pub fn inertia(&self) -> f64 {
        self.rotor * self.gear * self.gear
    }

    /// What a cold motor makes with this current in A, in N·m, before friction.
    #[must_use]
    pub fn torque_of(&self, current: f64) -> f64 {
        let current = current.clamp(-self.most.abs(), self.most.abs());
        self.gear * self.constant * (1.0 - self.softens * current.abs()) * current
    }

    /// The current for this torque in N·m, in A. If that is too much, it is the largest current. `None` if the torque is not a number, or infinite.
    #[must_use]
    pub fn current_for(&self, torque: f64) -> Option<f64> {
        if !torque.is_finite() {
            return None;
        }
        // It solves torque = k (1 - s i) i.
        let even = torque.abs() / (self.gear * self.constant);
        let left = 1.0 - 4.0 * self.softens * even;
        let current = if left > 0.0 {
            2.0 * even / (1.0 + ComplexField::sqrt(left))
        } else {
            self.most
        };
        Some(current.min(self.most).copysign(torque))
    }
}

impl Motor {
    /// A motor without current, as warm as the air, in °C.
    #[must_use]
    pub const fn new(build: Build, air: f64) -> Self {
        Self {
            build,
            air,
            current: 0.0,
            winding: air,
            housing: air,
        }
    }

    /// The same, but warm already, in °C.
    #[must_use]
    pub const fn warmed(mut self, winding: f64, housing: f64) -> Self {
        self.winding = winding;
        self.housing = housing;
        self
    }

    /// How it is built.
    #[must_use]
    pub const fn build(&self) -> &Build {
        &self.build
    }

    /// How warm the winding is, in °C.
    #[must_use]
    pub const fn winding(&self) -> f64 {
        self.winding
    }

    /// How warm the housing is, in °C.
    #[must_use]
    pub const fn housing(&self) -> f64 {
        self.housing
    }

    /// Lets some time pass. `current` is what the driver was asked for, in A, and `rate` how fast the joint turns in the direction of a positive torque, in rad/s.
    ///
    /// `None` if a number makes no sense, such as NaN, or the time is longer than 1 s. Then nothing is remembered.
    pub fn step(&mut self, current: f64, rate: f64, time: Elapsed<f64>) -> Option<Pushed> {
        let seconds = time.since_last;
        if !(time.is_valid() && seconds <= LONGEST_STEP) {
            return None;
        }
        let Build {
            gear,
            constant,
            resistance,
            volts,
            follows,
            sticks,
            rubs,
            heat,
            most,
            ..
        } = self.build;
        let resists = resistance * (1.0 + COPPER * (self.winding - COLD));
        let against = gear * constant * rate;
        // What the battery can push through the winding, in both directions.
        let wanted = current
            .clamp(-most.abs(), most.abs())
            .min((volts - against) / resists)
            .max((-volts - against) / resists);
        let share = 1.0 - ComplexField::exp(-seconds / follows);
        let now = self.current + (wanted - self.current) * share;
        let loss = now * now * resists;
        let inside = (self.winding - self.housing) / heat.inside;
        let outside = (self.housing - self.air) / heat.outside;
        let next = Self {
            current: now,
            winding: self.winding + (loss - inside) * seconds / heat.winding,
            housing: self.housing + (inside - outside) * seconds / heat.housing,
            ..*self
        };
        let torque = self.build.torque_of(now) * (1.0 - MAGNETS * (next.housing - COLD));
        let pushed = Pushed {
            torque,
            drag: sticks + rubs * torque.abs(),
            current: now,
            loss,
            winding: next.winding,
            housing: next.housing,
        };
        let numbers = [current, torque, pushed.drag, next.winding, next.housing];
        numbers.into_iter().all(f64::is_finite).then(|| {
            *self = next;
            pushed
        })
    }
}
