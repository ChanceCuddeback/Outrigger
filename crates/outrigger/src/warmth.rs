//! How warm the motor is, and how much of the push it can still afford. The winding gets too hot long before anybody feels it from outside.
//!
//! ```
//! use outrigger::{motor::{Build, Heat}, warmth::{Cooling, Warmth}};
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
//! let mut warmth = Warmth::new(Cooling { build, winding: 110.0, housing: 80.0, air: [30.0, 10.0] });
//! // The thermistor of the motor says 40 °C.
//! warmth.feel(40.0);
//! // The controller wants 10 N·m of push now, and nothing to hold the toes up.
//! let [push, lift] = warmth.shares([10.0, 0.0], 0.0, 0.002);
//! assert_eq!([push, lift], [1.0, 1.0]);
//! // That is what the motor does then.
//! warmth.spend(10.0 * push, 0.002);
//! ```
//!
//! # How it works
//!
//! 1. **Three temperatures.** Current heats the winding, that the housing, and that the air. A Kalman filter keeps all three, and how unsure it is. It knows the heat
//!    from the torque that the motor makes. The thermistor corrects it, and only then does it learn how warm the air is, and how much of the winding's warmth gets to the
//!    thermistor.
//! 2. **A budget.** So much heat, in W, may come now on average that neither winding nor housing ever gets beyond its limit:
//!
//!    ```text
//!    for the winding: (limit - winding) · C / 10 s  + (winding - housing) / R
//!    for the housing: (limit - housing) · C / 300 s + (housing - air) / R
//!    ```
//!
//!    The first part is what it can still store, and the second what flows away anyway. The closer to the limit, the less of the first part is left. At the limit,
//!    only as much may come as flows away. (That is a control barrier function.) The smaller one of both counts. Where it is unsure, it takes the worse case.
//! 3. **Nobody should fall for the sake of a housing.** Toes that hang make people trip, so the lift gets its heat first, and the push the rest. In the simulations, people
//!    with drop foot also need the push: with a third of it, 5 of 6 fell. So the more somebody depends on the device, the less the housing counts, and the lift never
//!    gets less for it. The winding always counts.
//! 4. **The whole push gets smaller,** and not only its peak, so it keeps its natural shape. Heat goes with the square of the torque, so a push of 70 % makes half of the
//!    heat.
//!
//! All of it changes within seconds, and nothing is switched. **Warn the person as soon as the share of the push falls.** Who stops for some minutes gets all of it back.
//!
//! # What does not work
//!
//! - It never measures the housing. If that is built other than it thinks, the housing can get some K warmer than its limit.
//! - Nobody can tell from a thermistor that reads too little whether it sits further outside, or the winding cools better than it should. It goes by the numbers of the
//!   motor then, which is the safer one.
//! - Without a thermistor, it does not know if the motor is still hot from before. Then it begins carefully, and takes the air for warm.
//! - A thermistor that has come off reads too little. Then it goes by the torque alone, which is off by 10 K or more.
//! - It makes mistakes less bad, and no device safe. Let the motor driver switch off on its own if the thermistor gets beyond the limit.
//! - Each leg cares for its own motor. If one is hotter, both push differently.

use trimline::{
    nalgebra::{ComplexField, Matrix1, Matrix1x4, Matrix4, Vector1, Vector4},
    skeg::kalman::{Estimate, LinearMotion, Motion, Offset, Prediction, RootEstimate},
};

use crate::{
    motor::{Build, COLD, COPPER},
    smooth::fades,
};

/// A motor, and how warm it may get.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cooling {
    /// How the motor is built.
    pub build: Build,
    /// The limit of the winding, in °C.
    pub winding: f32,
    /// The limit of the housing, in °C.
    pub housing: f32,
    /// How warm the air usually is, and how far it may be off from that (standard deviation), in °C and K.
    pub air: [f32; 2],
}

/// What is known about a motor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Temperatures {
    /// In °C.
    pub winding: f32,
    /// In °C.
    pub housing: f32,
    /// In °C.
    pub air: f32,
    /// How far each of them may be off, in K. (Standard deviation)
    pub unsure: [f32; 3],
}

/// Keeps one motor cool. See the [module docs](self).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Warmth {
    cooling: Cooling,
    /// Winding, housing and air, in °C, and how much more than it thinks the thermistor sees of what the winding is warmer than the housing, as a share.
    known: RootEstimate<f32, 4>,
    /// The same by the torque alone. It never listens to the thermistor, and so it notices if that is broken.
    deaf: RootEstimate<f32, 4>,
    /// The heat in J that is not in there yet, and for how long it came, in s.
    waits: [f32; 2],
    /// How long ago the thermistor was read, in s.
    unread: f32,
    /// What push and lift would heat on average if they got all that they want, in W.
    wanted: [f32; 2],
    /// What push and lift may heat together, in W: for the sake of winding and housing, and of the winding alone.
    budget: [f32; 2],
}

/// The estimate moves on after so many s. Nothing gets warm faster than that.
const EVERY: f32 = 0.5;
/// Within so many s, winding and housing may come close to their limits. Shorter than that, and each step would make the push go up and down. The second one has to be
/// much longer than the 17 s that the winding needs to pass a change on.
const SOON: [f32; 2] = [10.0, 300.0];
/// What push and lift want gets averaged over this time, in s. That is some strides.
const STRIDES: f32 = 10.0;
/// How fast the budget may follow, in s. Each reading of the thermistor is a bit off.
const CALMS: f32 = 3.0;
/// By this share, the flow of heat may be other than the numbers of the motor say.
const WRONG: f32 = 0.2;
/// After this time, in s, the air can be another one, because somebody went outside.
const AIR: f32 = 600.0;
/// How far a thermistor is off, in K.
const READS: f32 = 3.0;
/// Readings within so many s are off by about the same.
const ALIKE: f32 = 5.0;
/// Nobody knows where exactly the thermistor sits. It may see less or more of what the winding is warmer than the housing, by this share.
const SITS: f32 = 0.4;
/// How much warmer than the air the housing may be at the start, and the winding than that, in K.
const STARTS: [f32; 2] = [20.0, 20.0];
/// A thermistor that reads less or more than this, in °C, is broken.
const SANE: core::ops::RangeInclusive<f32> = -30.0..=200.0;
/// A thermistor that reads less than the torque alone says counts less from the first number of standard deviations on, and not at all from the second one on.
const COLDER: (f32, f32) = (1.0, 2.0);
/// It takes the worse case by so many standard deviations. With 2, it takes away much more of the push than it has to, and that makes people with drop foot fall.
const SURE: f32 = 1.0;
/// A longer step than this, in s, is no time that a motor ran.
const LONGEST_STEP: f32 = 86_400.0;

impl Warmth {
    /// For a motor of which nobody knows yet how warm it is. If a number makes no sense, there is never anything left for a torque.
    #[must_use]
    pub fn new(cooling: Cooling) -> Self {
        let [air, apart] = cooling.air;
        let [housing, winding] = STARTS;
        let (air_var, housing_var) = (apart * apart, apart * apart + housing * housing);
        // If the air is warmer, so are housing and winding.
        #[rustfmt::skip]
        let covariance = Matrix4::new(
            housing_var + winding * winding, housing_var, air_var, 0.0,
            housing_var, housing_var, air_var, 0.0,
            air_var, air_var, air_var, 0.0,
            0.0, 0.0, 0.0, SITS * SITS,
        );
        let known = RootEstimate::new(Estimate::new(Vector4::new(air, air, air, 0.0), covariance));
        let mut new = Self {
            cooling,
            known,
            deaf: known,
            waits: [0.0; 2],
            unread: f32::INFINITY,
            wanted: [0.0; 2],
            budget: [f32::NAN; 2],
        };
        let Build {
            resistance, heat, ..
        } = cooling.build;
        let sane = [
            resistance,
            heat.winding,
            heat.housing,
            heat.inside,
            heat.outside,
        ]
        .iter()
        .all(|number| number.is_finite() && *number > 0.0)
            && [cooling.winding, cooling.housing, air]
                .iter()
                .all(ComplexField::is_finite)
            && apart.is_finite()
            && apart >= 0.0;
        if sane {
            new.budget = new.affords();
        }
        new
    }

    /// How warm everything is.
    #[must_use]
    pub fn knows(&self) -> Temperatures {
        let now = self.known.estimate();
        Temperatures {
            winding: now.mean[0],
            housing: now.mean[1],
            air: now.mean[2],
            unsure: [0, 1, 2].map(|i| now.sigma(i)),
        }
    }

    /// Takes a reading of the thermistor in the motor, in °C. It can come as rarely as it likes. What no thermistor reads, such as NaN, changes nothing.
    pub fn feel(&mut self, celsius: f32) {
        if !SANE.contains(&celsius) {
            return;
        }
        self.catch_up();
        // One that has come off reads too little. So the further below it is from what the torque alone says, the less it counts.
        let deaf = self.deaf.estimate();
        let colder = (deaf.mean[0] - celsius) / ComplexField::hypot(deaf.sigma(0), READS);
        let counts = fades(colder, COLDER);
        if counts <= 0.0 || self.unread <= 0.0 {
            return;
        }
        let [winding, housing, _, more]: [f32; 4] = self.known.estimate().mean.into();
        let off = celsius - winding - more * (winding - housing);
        // Readings that come soon after each other are off by the same.
        let alike = (ALIKE / self.unread).max(1.0);
        self.unread = 0.0;
        self.known = Prediction::from_root(&self.known)
            .correct(
                Vector1::new(off),
                Matrix1x4::new(1.0 + more, -more, 0.0, winding - housing),
                Matrix1::new(READS * READS * alike / counts),
                &mut Offset::default(),
            )
            .known();
    }

    /// Which shares of a push and of a lift the motor can afford, each from 0 to 1. Both torques are in N·m, with any sign, and what the controller wants right now.
    /// `depends` says from 0 to 1 how much the person needs the device to stay up. `seconds` is how long ago it was asked the last time.
    ///
    /// Both are 0 if a number makes no sense, such as NaN. Then nothing is remembered.
    pub fn shares(&mut self, [push, lift]: [f32; 2], depends: f32, seconds: f32) -> [f32; 2] {
        let (Some(push), Some(lift)) = (self.heats(push), self.heats(lift)) else {
            return [0.0; 2];
        };
        if !(0.0..=LONGEST_STEP).contains(&seconds) || depends.is_nan() {
            return [0.0; 2];
        }
        for (mean, now) in self.wanted.iter_mut().zip([push, lift]) {
            *mean += (now - *mean) * new(seconds, STRIDES);
        }
        let affords = self.affords();
        for (budget, now) in self.budget.iter_mut().zip(affords) {
            *budget += (now - *budget) * new(seconds, CALMS);
        }
        let ([push, lift], [both, winding]) = (self.wanted, self.budget);
        let may = both + (winding - both) * depends.clamp(0.0, 1.0);
        [share(may - lift, push), share(winding, lift)]
    }

    /// Notes what the motor did for so many s, in N·m. Nonsense changes nothing.
    pub fn spend(&mut self, torque: f32, seconds: f32) {
        let Some(heat) = self.heats(torque) else {
            return;
        };
        if !(seconds > 0.0 && seconds <= LONGEST_STEP) {
            return;
        }
        self.waits[0] += heat * seconds;
        self.waits[1] += seconds;
        self.unread += seconds;
        if self.waits[1] >= EVERY {
            self.catch_up();
        }
    }

    /// The heat of this torque, in W, in a winding that is as warm as now. `None` if something makes no sense.
    fn heats(&self, torque: f32) -> Option<f32> {
        let current = self.cooling.build.current_for(f64::from(torque))? as f32;
        let warmer = self.known.estimate().mean[0] - COLD as f32;
        let resists = self.cooling.build.resistance as f32 * (1.0 + COPPER as f32 * warmer);
        let heat = current * current * resists.max(0.0);
        (heat.is_finite() && self.budget[0].is_finite()).then_some(heat)
    }

    /// How much heat may come now, in W: for the sake of winding and housing, and of the winding alone.
    fn affords(&self) -> [f32; 2] {
        let Cooling {
            build,
            winding,
            housing,
            ..
        } = self.cooling;
        let heat = build.heat;
        let now = self.knows();
        let deaf = self.deaf.estimate();
        // The worse case, and never much colder than the torque alone says.
        let worse = |mean: f32, i: usize| {
            (mean + SURE * now.unsure[i]).max(deaf.mean[i] - COLDER.0 * deaf.sigma(i))
        };
        // If the thermistor sees more than it should, the winding is really that warm.
        let more = self.known.estimate().mean[3].max(0.0) * (now.winding - now.housing).max(0.0);
        let for_winding = (winding - worse(now.winding, 0) - more) * heat.winding as f32 / SOON[0]
            + (now.winding - now.housing) / heat.inside as f32;
        let for_housing = (housing - worse(now.housing, 1)) * heat.housing as f32 / SOON[1]
            + (now.housing - worse(now.air, 2)) / heat.outside as f32;
        [for_winding.min(for_housing), for_winding].map(|budget| budget.max(0.0))
    }

    /// Moves the estimate on to now.
    fn catch_up(&mut self) {
        let [joule, seconds] = core::mem::take(&mut self.waits);
        if seconds <= 0.0 {
            return;
        }
        let heat = self.cooling.build.heat;
        let [inside, outside] = [heat.inside, heat.outside].map(|k| k as f32);
        let [stores, holds] = [heat.winding, heat.housing].map(|c| c as f32);
        let [usual, apart] = self.cooling.air;
        let [fills, leaks] = [inside * stores, outside * holds].map(ComplexField::recip);
        let passes = 1.0 / (inside * holds);
        #[rustfmt::skip]
        let rates = Matrix4::new(
            -fills, fills, 0.0, 0.0,
            passes, -passes - leaks, leaks, 0.0,
            0.0, 0.0, -1.0 / AIR, 0.0,
            0.0, 0.0, 0.0, 0.0,
        );
        // So much that after a long time, each difference is as unsure as the numbers of the motor are.
        let drifts = |apart: f32, slow: f32| 2.0 * apart * apart / slow;
        let drive = Vector4::new(joule / seconds / stores, 0.0, usual / AIR, 0.0);
        for known in [&mut self.known, &mut self.deaf] {
            let mean = known.estimate().mean;
            let density = Matrix4::from_diagonal(&Vector4::new(
                drifts(WRONG * (mean[0] - mean[1]), inside * stores),
                drifts(WRONG * (mean[1] - mean[2]), outside * holds),
                drifts(apart, AIR),
                0.0,
            ));
            let step = LinearMotion::new(rates, density)
                .with_drive(drive)
                .step(&mean, seconds);
            *known = known.moved(&step);
        }
    }
}

/// How much of a new value counts after so many s.
fn new(seconds: f32, slow: f32) -> f32 {
    seconds / (slow + seconds)
}

/// Which share of a torque makes only `left` of the `heat` that all of it would.
fn share(left: f32, heat: f32) -> f32 {
    if left >= heat {
        1.0
    } else {
        ComplexField::sqrt(left.max(0.0) / heat)
    }
}
