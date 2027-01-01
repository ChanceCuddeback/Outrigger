//! The cuff on the shank, and the flesh under it.
//!
//! An exoskeleton pushes on flesh, and not on bone. First the cuff has to cross its slack. Then it squeezes the flesh, which gets stiffer the
//! more it is squeezed (Fung's law), gives in further with time (creep), and gives back less energy than it took. So the ankle gets another
//! torque than the motor makes, and gets it later. And the encoder of the motor does not read the angle of the ankle.
//!
//! # Who pushes whom
//!
//! There are three parts, which all turn about the ankle: the foot, the shank, and the frame of the exoskeleton.
//!
//! - The **motor** sits between foot and frame. It turns the frame backwards, against the shank, and pushes the toes down just as hard.
//! - The **cuff** sits between frame and shank.
//!
//! Two angles say where everything is: that of the ankle (foot against shank), and that of the motor (foot against frame), which is what the
//! encoder reads. The flesh only feels their difference: `ankle - encoder` is how far the shank leans over the frame.
//!
//! The torque of the motor changes the angle of the motor only. It gets to the ankle through the frame, the cuff and the shank, and there is no
//! other way. So **what reaches the ankle is the torque of the cuff**, and
//!
//! ```text
//! rotor · acceleration of the encoder = cuff - motor - drag, where the drag works against the motion
//! ```
//!
//! Once nothing speeds up, the cuff has the torque of the motor, less the drag if the motor pushes the frame along, and more if the ankle
//! pushes it back. While nothing moves, it is somewhere in between, because the drag also holds (stiction).
//!
//! # How much arrives, and when
//!
//! With [`Cuff::default`], the ankle held still, and a half wave of 25 N·m that lasts 0.3 s (see `a_bump_arrives_later_and_smaller` in the
//! tests):
//!
//! - For 19 ms, nothing arrives. 3 ms of that are the drag, and 16 ms the slack. The motor makes 5 N·m by then.
//! - Then the rotor hits the leg, with up to 14 N·m for about 2 ms.
//! - After that the ankle gets what the motor makes, less the drag: 24.3 N·m at most.
//! - The encoder is off by up to 4.6°.
//!
//! # Flesh with muscles in it
//!
//! [`Cuff::default`] is as it always was: slack, and the same flesh all around. [`Cuff::strapped`] knows more:
//!
//! - **Two sides.** The shin is firmer than the calf. The motor presses the frame against the shin when it pushes the toes down.
//! - **How tight it is.** A strap squeezes both sides all the time. Then there is no slack, both sides resist, and squeezed flesh is firmer.
//! - **Muscles.** While they work, the flesh over them gets firmer and swells towards the strap. [`Worn::tense`] says how active they are.
//!
//! Each side is still a spring that gets stiffer, a damper and a creeping part. Activation multiplies the spring and moves where it begins.
//!
//! # What the numbers come from
//!
//! | What | Here | Measured |
//! | --- | --- | --- |
//! | How stiff, at rest | 3.2 kN/m for both sides when they just touch, 4.1 at 30 mmHg | 2.0 to 5.3 across the arm (a review); 1.4 for the shank in motion, with a wide spread (2022); about 2.5 follows from what a soft exosuit took up at the shank (Yandell 2017) |
//! | Tighter is stiffer | 1.96 times at 100 mmHg, in a straight line | The same, along the upper arm of 25 people (Langlois 2020) |
//! | A muscle at full force | Twice as stiff | Shank: about 2 (2022). Calf: 1.48 (Vannah and Childress 1996). Forearm: 4.2 (Zheng and Mak 1999) |
//! | In between | In a straight line with the activation | Soleus: 16, 36 and 58 kPa at 0, 40 and 80 % (2022) |
//! | How much it swells | 1 mm behind, 0.5 mm in front | The calf gets about 3 mm more around while walking (2023). The rest is a guess |
//! | Creep and damping | As in [`Cuff::default`] | No agreement: from less than 10 % to 95 % of the force goes away |
//!
//! Shin 1.25 and calf 0.75 times as stiff as the average is a guess, as are height and area of the cuff. Links are in
//! `docs/plans/sim-flesh.md`.
//!
//! # What does not work
//!
//! - It is not a model of the tissue: skin, fat and muscle are one spring, and the pressure is the same all over a side.
//! - The strap does not give, and does not slip along the leg. That happens, and takes energy as well.
//! - Nobody has measured a cuff on a shank with known tightness **and** known activation. So the parts are measured, but not all of it together.
//!
//! - The frame itself has no weight here. Add it to the shank in the model of the body. Only the rotor resists.
//! - The cuff only turns. It does not slide along the leg. In [`Cuff::default`], shin and calf are equally soft.
//! - The numbers for stiffening and creep are guesses.
//! - The damping is there all at once when the cuff touches, as in the course. So a rotor that runs through the slack hits the leg with a jolt,
//!   which is probably harder than a real one.
//! - The torque holds for one whole step of the physics. At steps of 2 ms, a foot of 0.015 kg·m² starts to shake from about 4000 N·m/rad on,
//!   without damping from 2500 on, and a lighter one earlier. The cuff on its own never does.

use outrigger_ankle::MOTOR;

/// How a cuff and the flesh under it behave.
///
/// All numbers must be finite and not negative, and `stiffness`, `relaxation` and `rotor` more than 0. If not, [`Worn`] does nothing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cuff {
    /// How far the frame turns to each side before the cuff touches, in rad. `outrigger::fit` measures both sides together, so twice as much.
    pub slack: f64,
    /// Of cuff and flesh when they have just touched, in N·m/rad, if one pushes slowly. That is what `outrigger::fit` measures.
    pub stiffness: f64,
    /// How the stiffness grows, in 1/rad: by this many N·m/rad for each N·m that it already holds. At 0 it stays the same. It stops growing at
    /// [`Cuff::STIFFEST`].
    pub stiffening: f64,
    /// How much stiffer it is if one pushes quickly, as a share: with 0.3, it is 1.3 times as stiff at first. At 0 it does not creep.
    pub creep: f64,
    /// How long it takes until most of that is gone while the squeeze stays the same, in s. (The relaxation time of a standard linear solid)
    pub relaxation: f64,
    /// What resists fast squeezing, in N·m·s/rad. Only while the flesh is squeezed.
    pub damping: f64,
    /// The inertia of the rotor, as felt at the ankle, in kg·m².
    pub rotor: f64,
    /// The friction in motor and gears without a load, in N·m. It also holds while nothing moves. With a load there is more of it, see
    /// [`Worn::hold`].
    pub drag: f64,
    /// How hard the strap squeezes each side when nothing else pushes, in N·m. With more than 0, there is no slack.
    pub tight: f64,
    /// The flesh in front, on the shin. It gets squeezed when the motor pushes the toes down.
    pub front: Flank,
    /// The flesh behind, on the calf.
    pub back: Flank,
    /// Whether the IMU of the shank sits on the frame, and turns with it. Otherwise it sits on the bone.
    pub carries_imu: bool,
    /// How far it is above the ankle, in m. It is in the numbers above already, so this only says where the bar feels the push.
    pub height: f64,
}

/// What is special about the flesh on one side of the leg.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Flank {
    /// How stiff it is at rest, as a share of [`Cuff::stiffness`].
    pub share: f64,
    /// How much stiffer it is when the muscle under it is fully active, as a share: with 1, it is twice as stiff.
    pub firmer: f64,
    /// How far the muscle swells towards the cuff when it is fully active, in rad.
    pub bulge: f64,
}

impl Default for Flank {
    /// As stiff as the cuff says, whatever the muscle does.
    fn default() -> Self {
        Self {
            share: 1.0,
            firmer: 0.0,
            bulge: 0.0,
        }
    }
}

/// How a cuff is strapped on, for [`Cuff::strapped`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Strap {
    /// How hard it presses on the skin when the leg rests, in mmHg. At 0, it is loose.
    pub pressure: f64,
    /// How much room there is on each side if it is loose, in m.
    pub gap: f64,
    /// How far the cuff is above the ankle, in m.
    pub height: f64,
    /// How much skin each side presses on, in m².
    pub area: f64,
}

impl Default for Strap {
    /// 30 mmHg, in the middle of what was measured on the shins of somebody who walks in an exoskeleton (25 and 40, Tamez-Duque and others
    /// 2015), 10 cm high and 12 cm wide. Height and area are guesses.
    fn default() -> Self {
        Self {
            pressure: 30.0,
            gap: 0.005,
            height: 0.3,
            area: 0.012,
        }
    }
}

impl Strap {
    /// Pa in a mmHg.
    const MMHG: f64 = 133.322;

    /// The pressure on the skin, in mmHg, where a side of the cuff holds this torque, in N·m. The average over all of it. At an edge, it is more.
    pub fn pressure_at(&self, torque: f64) -> f64 {
        torque / (self.height * self.area * Self::MMHG)
    }

    fn torque(&self) -> f64 {
        self.pressure * Self::MMHG * self.area * self.height
    }
}

impl Default for Cuff {
    /// The numbers of `python/course/person.py`. Rotor and drag are those of the motor, see [`outrigger_ankle::MOTOR`]. Slack, stiffness and damping are
    /// guesses already. `stiffening`, `creep` and `relaxation` are guesses that are made here: at 25 N·m it is 1.5 times as stiff as at first,
    /// and it creeps a little for about a second.
    fn default() -> Self {
        Self {
            slack: 1.5_f64.to_radians(),
            stiffness: 300.0,
            stiffening: 6.0,
            creep: 0.3,
            relaxation: 0.5,
            damping: 3.0,
            rotor: MOTOR.inertia(),
            drag: MOTOR.sticks,
            tight: 0.0,
            front: Flank::default(),
            back: Flank::default(),
            carries_imu: false,
            height: 0.3,
        }
    }
}

impl Cuff {
    /// It gets at most this many times as stiff as at first. Then the bone is near, and it stays that stiff.
    pub const STIFFEST: f64 = 10.0;

    /// With what one can measure on a leg: how far the cuff is above the ankle, in m, and how stiff the flesh is there, in N/m. The rest as
    /// in [`Cuff::default`].
    ///
    /// Turning by 1 rad moves the cuff by `lever`, and its force pushes with the same `lever`. So the lever counts twice.
    ///
    /// ```
    /// use outrigger_sim::cuff::Cuff;
    ///
    /// // 1 kg squeezes it by about 3 mm.
    /// assert!((Cuff::on_flesh(0.3, 3300.0).stiffness - 297.0).abs() < 1e-9);
    /// ```
    #[must_use]
    pub fn on_flesh(lever: f64, stiffness: f64) -> Self {
        Self {
            stiffness: stiffness * lever * lever,
            height: lever,
            ..Self::default()
        }
    }

    /// A cuff on a shank, front and back, from what was measured on people. See [the module docs](self#what-the-numbers-come-from).
    ///
    /// The IMU of the shank sits on its frame. Rotor and drag are those of [`Cuff::default`].
    #[must_use]
    pub fn strapped(strap: Strap) -> Self {
        let lever = strap.height;
        // N/m of each side, on average, when it just touches.
        let soft = 1600.0;
        // 1/m. A strap of 100 mmHg makes it 1.96 times as stiff.
        let stiffening = 0.96 * soft / (100.0 * Strap::MMHG * 0.012);
        Self {
            slack: if strap.pressure > 0.0 {
                0.0
            } else {
                strap.gap / lever
            },
            stiffness: soft * lever * lever,
            stiffening: stiffening * lever,
            // Both sides resist now, so each one does half.
            damping: 1.5,
            tight: strap.torque(),
            front: Flank {
                share: 1.25,
                firmer: 1.0,
                bulge: 0.0005 / lever,
            },
            back: Flank {
                share: 0.75,
                firmer: 1.0,
                bulge: 0.001 / lever,
            },
            carries_imu: true,
            height: strap.height,
            ..Self::default()
        }
    }

    /// The flesh on one side, if the muscle under it is this active, as if it were on both.
    fn flank(&self, flank: &Flank, active: f64) -> Self {
        Self {
            stiffness: self.stiffness * flank.share * (1.0 + flank.firmer * active),
            ..*self
        }
    }

    fn is_valid(&self) -> bool {
        let positive = [
            self.stiffness,
            self.relaxation,
            self.rotor,
            self.front.share,
            self.back.share,
        ];
        let others = [
            self.slack,
            self.stiffening,
            self.creep,
            self.damping,
            self.drag,
            self.tight,
            self.front.firmer,
            self.front.bulge,
            self.back.firmer,
            self.back.bulge,
        ];
        positive.iter().all(|x| x.is_finite() && *x > 0.0)
            && others.iter().all(|x| x.is_finite() && *x >= 0.0)
    }

    /// From which squeeze on it does not get stiffer.
    fn limit(&self) -> f64 {
        Self::STIFFEST.ln() / self.stiffening
    }

    /// What the flesh holds in the long run, in N·m. (Fung: k/a·(exp(a·x) - 1))
    fn holds(&self, squeeze: f64) -> f64 {
        let soft = squeeze.min(self.limit());
        let bent = self.stiffening * soft;
        let curve = if bent > 0.0 {
            bent.exp_m1() / bent
        } else {
            1.0
        };
        self.stiffness * (soft * curve + Self::STIFFEST * (squeeze - soft))
    }

    /// How stiff it is then, in N·m/rad.
    fn slope(&self, squeeze: f64) -> f64 {
        self.stiffness * (self.stiffening * squeeze.min(self.limit())).exp()
    }

    /// The energy that this takes, in J.
    fn energy(&self, squeeze: f64) -> f64 {
        let soft = squeeze.min(self.limit());
        let bent = self.stiffening * soft;
        // (exp(x) - 1 - x)/x², which has no correct digits left for small x.
        let curve = if bent < 0.01 {
            0.5 + bent * (1.0 / 6.0 + bent * (1.0 / 24.0 + bent * (1.0 / 120.0 + bent / 720.0)))
        } else {
            (bent.exp_m1() - bent) / (bent * bent)
        };
        let hard = squeeze - soft;
        self.stiffness * soft * soft * curve
            + hard * (self.holds(soft) + self.stiffness * Self::STIFFEST * hard / 2.0)
    }

    /// Which squeeze holds this torque.
    fn squeeze_for(&self, torque: f64) -> f64 {
        let grown = self.stiffening * torque / self.stiffness;
        let most = Self::STIFFEST - 1.0;
        if grown > most {
            return self.limit() + (grown - most) / (self.stiffening * Self::STIFFEST);
        }
        let curve = if grown > 0.0 {
            grown.ln_1p() / grown
        } else {
            1.0
        };
        torque / self.stiffness * curve
    }

    /// The energy of the same curve, but over the torque and not over the squeeze. (Legendre transform)
    fn energy_for(&self, torque: f64) -> f64 {
        let squeeze = self.squeeze_for(torque);
        torque * squeeze - self.energy(squeeze)
    }
}

/// How a small step is calculated.
#[derive(Clone, Copy, PartialEq)]
enum Way {
    /// With averages over the step. It loses no energy that it should not lose, but shakes if something is faster than the step. (Midpoint
    /// rule)
    Exact,
    /// With what is there at the end of the step. It never shakes, but takes too much energy away. (Backward Euler)
    Calm,
}

/// The flesh on one side of the leg.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Flesh {
    /// rad.
    squeeze: f64,
    /// The torque that it has got used to, in N·m. It follows [`Cuff::holds`], but late.
    used_to: f64,
}

/// What the flesh does in a small step that ends with some squeeze.
#[derive(Clone, Copy)]
struct Push {
    /// N·m.
    torque: f64,
    /// How it grows with the squeeze at the end.
    slope: f64,
    /// [`Cuff::holds`] in this step.
    holds: f64,
    used_to: f64,
}

impl Flesh {
    fn push(&self, cuff: &Cuff, squeeze: f64, seconds: f64, way: Way) -> Push {
        let gets_used = -(-seconds / cuff.relaxation).exp_m1();
        let damping = cuff.damping / seconds;
        let slowed = damping * (squeeze - self.squeeze);
        let stiff = 1.0 + cuff.creep;
        match way {
            Way::Calm => {
                let holds = cuff.holds(squeeze);
                Push {
                    torque: stiff * holds - cuff.creep * self.used_to + slowed,
                    slope: stiff * cuff.slope(squeeze) + damping,
                    holds,
                    used_to: self.used_to + gets_used * (holds - self.used_to),
                }
            }
            Way::Exact => {
                // The average on the way there. (Simpson's rule)
                let middle = f64::midpoint(self.squeeze, squeeze);
                let holds =
                    (cuff.holds(self.squeeze) + 4.0 * cuff.holds(middle) + cuff.holds(squeeze))
                        / 6.0;
                let slope = (2.0 * cuff.slope(middle) + cuff.slope(squeeze)) / 6.0;
                let used_to = self.used_to + gets_used * (holds - self.used_to);
                Push {
                    torque: stiff * holds - cuff.creep * f64::midpoint(self.used_to, used_to)
                        + slowed,
                    slope: (stiff - cuff.creep * gets_used / 2.0) * slope + damping,
                    holds,
                    used_to,
                }
            }
        }
    }

    /// Where it goes if nothing touches it. It comes back late, so a dent stays for a while.
    fn alone(&self, cuff: &Cuff, seconds: f64, way: Way) -> f64 {
        let push = |squeeze| {
            let push = self.push(cuff, squeeze, seconds, way);
            (push.torque, push.slope)
        };
        if push(0.0).0 >= 0.0 {
            return 0.0;
        }
        let most = self.squeeze.max(cuff.squeeze_for(self.used_to));
        root(push, 0.0, most, self.squeeze)
    }

    /// The average torque on the cuff, never less than 0, and how it grows, while the cuff goes `from` one place `to` another. Places are
    /// squeezes, and less than 0 if the cuff would not even touch flesh without a dent.
    fn against(&self, cuff: &Cuff, from: f64, to: f64, seconds: f64, way: Way) -> (f64, f64) {
        let push = self.push(cuff, to.max(0.0), seconds, way);
        let touched = from >= self.squeeze;
        if push.torque <= 0.0 || (to < 0.0 && !touched) {
            // The cuff leaves faster than the flesh comes back.
            return (0.0, 0.0);
        }
        // They touch only for a part of the way.
        if to < 0.0 {
            let share = self.squeeze / (from - to);
            return (push.torque * share, push.torque * share / (from - to));
        }
        if touched {
            return (push.torque, push.slope);
        }
        let (dent, way_there) = (self.alone(cuff, seconds, way), to - from);
        if dent <= from {
            return (push.torque, push.slope);
        }
        let share = (to - dent) / way_there;
        (
            push.torque * share,
            push.slope * share + push.torque * (dent - from) / (way_there * way_there),
        )
    }

    /// Moves on, and gives the heat in J. `torque` is what [`Self::against`] gave.
    fn go(
        &mut self,
        cuff: &Cuff,
        (from, to): (f64, f64),
        torque: f64,
        seconds: f64,
        way: Way,
    ) -> f64 {
        let mut squeeze = to.max(0.0);
        if self.push(cuff, squeeze, seconds, way).torque < 0.0 {
            squeeze = self.alone(cuff, seconds, way);
        }
        let push = self.push(cuff, squeeze, seconds, way);
        let further = squeeze - self.squeeze;
        let at = match way {
            Way::Exact => f64::midpoint(self.squeeze, squeeze),
            Way::Calm => squeeze,
        };
        let slowed = cuff.damping * further * further / seconds;
        let crept = at * (push.used_to - self.used_to)
            - (cuff.energy_for(push.used_to) - cuff.energy_for(self.used_to));
        // About 0, unless the calm way was taken.
        let calmed = push.holds * further - (cuff.energy(squeeze) - cuff.energy(self.squeeze));
        // About 0, unless the cuff met flesh that was still coming back.
        let met = torque * (to - from) - push.torque * further;
        *self = Self {
            squeeze,
            used_to: push.used_to,
        };
        slowed + cuff.creep * crept + (1.0 + cuff.creep) * calmed + met
    }

    /// J. What the creeping part holds is never negative. (Fenchel and Young)
    fn stored(&self, cuff: &Cuff) -> f64 {
        let energy = cuff.energy(self.squeeze);
        energy + cuff.creep * (energy + cuff.energy_for(self.used_to) - self.used_to * self.squeeze)
    }
}

/// Where a function that only grows is 0, between `low` and `high`. It gives the value and the slope. (Newton's method, and halving where
/// that jumps too far)
fn root(function: impl Fn(f64) -> (f64, f64), mut low: f64, mut high: f64, guess: f64) -> f64 {
    let mut x = guess.clamp(low, high);
    for _ in 0..60 {
        let (value, slope) = function(x);
        if value > 0.0 {
            high = x;
        } else {
            low = x;
        }
        let mut next = x - value / slope;
        // Also if it is not a number.
        if !(next >= low && next <= high) {
            next = f64::midpoint(low, high);
        }
        let done = (next - x).abs() <= 1e-15 + 1e-14 * x.abs();
        x = next;
        if done {
            break;
        }
    }
    x
}

/// A cuff on a leg, with a motor. See the [module docs](self).
///
/// ```
/// use outrigger_sim::cuff::{Cuff, Worn};
///
/// let mut worn = Worn::new(Cuff::default(), 0.0);
/// let mut torque = 0.0;
/// for _ in 0..5000 {
///     torque = worn.step(20.0, 0.0, 0.0, 0.002);
/// }
/// // The drag keeps a bit of it, and the frame has turned a few degrees, though the ankle has not.
/// assert!((torque - 19.25).abs() < 0.01);
/// assert!(worn.angle() < -0.07);
/// ```
#[derive(Clone, Copy, Debug)]
pub struct Worn {
    cuff: Cuff,
    /// Of the motor, in rad and rad/s, toes up.
    angle: f64,
    rate: f64,
    /// Where the last step expected the ankle, in rad. Nothing if it has not seen it yet.
    ankle: Option<f64>,
    /// That which pushes the toes down when it is squeezed, and the other one.
    flesh: [Flesh; 2],
    lost: f64,
    /// How active the muscles in front and behind are, now and from the next step on.
    active: [f64; 2],
    wanted: [f64; 2],
    /// The flesh in front and behind, as stiff as it is now.
    flanks: [Cuff; 2],
    /// From how far on the cuff touches a leg at rest, in rad. Negative if it is strapped on tightly.
    gaps: [f64; 2],
    /// How far the muscles have swollen at the start and at the end of a small step, in rad.
    swollen: [(f64, f64); 2],
    /// What each side holds, in N·m, on average over the last step.
    holds: [f64; 2],
    worked: f64,
}

/// How much of a swing, in rad, and how much of the damping goes into one small step.
const FINE: (f64, f64) = (0.2, 0.5);
/// One step has at most this many small ones. If that is not enough, it goes the calm way.
const MOST: f64 = 32.0;

impl Worn {
    /// With the leg in the middle of the slack. The angle of the ankle is in rad, toes up. If it is not a number, the first good one counts.
    #[must_use]
    pub fn new(cuff: Cuff, ankle: f64) -> Self {
        let ankle = Some(ankle).filter(|ankle| ankle.is_finite());
        let flanks = [&cuff.front, &cuff.back].map(|flank| cuff.flank(flank, 0.0));
        // Somebody has worn it for a while, so the flesh has got used to it.
        let tight = cuff.is_valid() && cuff.tight > 0.0;
        let dents = flanks.map(|flank| {
            if tight {
                flank.squeeze_for(cuff.tight)
            } else {
                0.0
            }
        });
        Self {
            cuff,
            angle: ankle.unwrap_or(0.0),
            rate: 0.0,
            ankle,
            flesh: dents.map(|squeeze| Flesh {
                squeeze,
                used_to: if tight { cuff.tight } else { 0.0 },
            }),
            lost: 0.0,
            active: [0.0; 2],
            wanted: [0.0; 2],
            flanks,
            gaps: dents.map(|squeeze| if tight { -squeeze } else { cuff.slack }),
            swollen: [(0.0, 0.0); 2],
            holds: [cuff.tight; 2],
            worked: 0.0,
        }
    }

    /// How active the muscles under the cuff are from the next step on, from 0 to 1: in front that of the shin, and behind the calf. It makes the
    /// flesh firmer, and lets it swell. What is not a number changes nothing.
    pub fn tense(&mut self, front: f64, back: f64) {
        for (wanted, active) in self.wanted.iter_mut().zip([front, back]) {
            if active.is_finite() {
                *wanted = active.clamp(0.0, 1.0);
            }
        }
    }

    /// How hard motor and gears hold against any motion from the next step on, in N·m. What is not a number or less than 0 changes nothing.
    pub fn hold(&mut self, drag: f64) {
        if drag.is_finite() && drag >= 0.0 {
            self.cuff.drag = drag;
        }
    }

    /// The flesh gets firmer or softer at once, and keeps its shape. The muscles pay for that.
    fn firm_up(&mut self) {
        for (i, flank) in [self.cuff.front, self.cuff.back].into_iter().enumerate() {
            if self.wanted[i].to_bits() == self.active[i].to_bits() {
                continue;
            }
            let before = self.flesh[i].stored(&self.flanks[i]);
            let firmer = self.cuff.flank(&flank, self.wanted[i]);
            self.flesh[i].used_to *= firmer.stiffness / self.flanks[i].stiffness;
            self.flanks[i] = firmer;
            self.worked += self.flesh[i].stored(&firmer) - before;
        }
    }

    /// Moves on by some `seconds`, and gives the N·m that reach the ankle in this time, on average. Positive pushes the toes down, as with the
    /// `motor`.
    ///
    /// The ankle is where it is at the start of the step, in rad and rad/s, toes up. The step goes on from there with the same speed.
    ///
    /// If something is not a number, or no time passes, it stays where it was and gives 0. Same if the cuff makes no sense. For another place or
    /// another person, start a new one: this one would take a jump of the ankle for a hard push.
    pub fn step(&mut self, motor: f64, ankle: f64, ankle_rate: f64, seconds: f64) -> f64 {
        let good = [motor, ankle, ankle_rate, seconds]
            .iter()
            .all(|x| x.is_finite());
        if !good || seconds <= 0.0 || !self.cuff.is_valid() {
            return 0.0;
        }
        let mut next = *self;
        let torque = next.advance(motor, ankle, ankle_rate, seconds);
        let numbers = [
            torque,
            next.angle,
            next.rate,
            next.lost,
            next.worked,
            next.stored(),
        ];
        // Inputs can be so large that nothing sensible comes out.
        if !numbers.iter().all(|x| x.is_finite()) {
            return 0.0;
        }
        *self = next;
        torque
    }

    fn advance(&mut self, motor: f64, ankle: f64, ankle_rate: f64, seconds: f64) -> f64 {
        match self.ankle {
            Some(expected) => self.shift(ankle - expected),
            None => self.angle = ankle,
        }
        self.firm_up();
        let bulges = [self.cuff.front.bulge, self.cuff.back.bulge];
        let swells: [(f64, f64); 2] =
            std::array::from_fn(|i| (bulges[i] * self.active[i], bulges[i] * self.wanted[i]));
        self.active = self.wanted;
        let (begin, end) = (ankle, ankle + ankle_rate * seconds);
        self.ankle = Some(end);

        let cuff = &self.cuff;
        let reach = self.squeeze() + (end - begin).abs() + self.rate.abs() * seconds;
        // Strapped on tightly, both sides push at once.
        let [front, back] = self.flanks.map(|flank| flank.slope(reach));
        let (slope, damping) = if cuff.tight > 0.0 {
            (front + back, 2.0 * cuff.damping)
        } else {
            (front.max(back), cuff.damping)
        };
        let swing = ((1.0 + cuff.creep) * slope / cuff.rotor).sqrt();
        let needed = (seconds * (swing / FINE.0).max(damping / cuff.rotor / FINE.1)).ceil();
        let way = if needed > MOST { Way::Calm } else { Way::Exact };
        let steps = needed.clamp(1.0, MOST);
        let (count, short) = (steps as u32, seconds / steps);

        let (mut from, mut sum) = (begin, 0.0);
        let mut holds = [0.0; 2];
        for i in 1..=count {
            let to = if i == count {
                end
            } else {
                begin + (end - begin) * f64::from(i) / steps
            };
            let at = |(old, new): (f64, f64), i: u32| old + (new - old) * f64::from(i) / steps;
            self.swollen = swells.map(|swell| (at(swell, i - 1), at(swell, i)));
            let torques = self.small_step(motor, (from, to), short, way);
            sum += torques[0] - torques[1];
            for (held, torque) in holds.iter_mut().zip(torques) {
                *held += torque;
            }
            from = to;
        }
        self.holds = holds.map(|held| held / steps);
        sum / steps
    }

    /// The ankle is not quite where the last step expected it, because its speed has changed since. The flesh goes along at once.
    ///
    /// Without this, or if the next step had to catch up, the torque would be late, and a stiff cuff would shake a light foot.
    fn shift(&mut self, further: f64) {
        let lean = self.ankle.unwrap_or(self.angle) - self.angle;
        let bulges = [self.cuff.front.bulge, self.cuff.back.bulge];
        for (i, (flesh, way)) in self.flesh.iter_mut().zip([1.0, -1.0]).enumerate() {
            let gap = self.gaps[i] - bulges[i] * self.active[i];
            let (before, now) = (way * lean - gap, way * (lean + further) - gap);
            if before >= flesh.squeeze || now > flesh.squeeze {
                flesh.squeeze = now.max(0.0);
            }
        }
    }

    /// While the ankle goes from one angle to another. It gives what the front and the back hold.
    fn small_step(&mut self, motor: f64, ankle: (f64, f64), seconds: f64, way: Way) -> [f64; 2] {
        let before = *self;
        let torques = self.small_step_by(motor, ankle, seconds, way);
        if way == Way::Exact && self.lost < before.lost - 1e-9 {
            // The cuff hit flesh that was still coming back, and averages would make energy out of nothing.
            *self = before;
            return self.small_step_by(motor, ankle, seconds, Way::Calm);
        }
        torques
    }

    fn small_step_by(&mut self, motor: f64, ankle: (f64, f64), seconds: f64, way: Way) -> [f64; 2] {
        let (rate, friction) = self.next_rate(motor, ankle, seconds, way);
        let moved = self.moved(rate, seconds, way);
        if way == Way::Exact && friction * moved < 0.0 {
            // It turned around on the way, where averages would make the friction push.
            return self.small_step_by(motor, ankle, seconds, Way::Calm);
        }
        let places = self.places(ankle, moved);
        let (torques, _) = self.torques(places, seconds, way);
        self.lost += friction * moved;
        if way == Way::Calm {
            self.lost += self.cuff.rotor * (rate - self.rate).powi(2) / 2.0;
        }
        for (i, (place, torque)) in places.into_iter().zip(torques).enumerate() {
            self.lost += self.flesh[i].go(&self.flanks[i], place, torque, seconds, way);
            self.worked += torque * (self.swollen[i].1 - self.swollen[i].0);
        }
        self.angle += moved;
        self.rate = rate;
        torques
    }

    /// The rate of the motor at the end of a small step, and the friction.
    fn next_rate(&self, motor: f64, ankle: (f64, f64), seconds: f64, way: Way) -> (f64, f64) {
        let inertia = self.cuff.rotor / seconds;
        // What is missing without friction. It grows with the rate.
        let missing = |rate: f64| {
            let places = self.places(ankle, self.moved(rate, seconds, way));
            let (torques, slope) = self.torques(places, seconds, way);
            let share = if way == Way::Exact { 0.5 } else { 1.0 };
            (
                inertia * (rate - self.rate) + motor - torques[0] + torques[1],
                inertia + slope * share * seconds,
            )
        };
        let (still, _) = missing(0.0);
        if still.abs() <= self.cuff.drag {
            return (0.0, -still);
        }
        let friction = -self.cuff.drag.copysign(still);
        let furthest = -(still + friction) / inertia;
        let rate = root(
            |rate| {
                let (missing, slope) = missing(rate);
                (missing + friction, slope)
            },
            furthest.min(0.0),
            furthest.max(0.0),
            self.rate,
        );
        (rate, friction)
    }

    fn moved(&self, rate: f64, seconds: f64, way: Way) -> f64 {
        seconds
            * match way {
                Way::Exact => f64::midpoint(self.rate, rate),
                Way::Calm => rate,
            }
    }

    /// Where the cuff starts and ends on each side, as squeezes, if the motor moves so far.
    fn places(&self, ankle: (f64, f64), moved: f64) -> [(f64, f64); 2] {
        let (from, to) = (ankle.0 - self.angle, ankle.1 - (self.angle + moved));
        let [front, back] = self.swollen;
        // How far the cuff is from a leg that is as thick as now.
        let gaps = |i: usize, (old, new): (f64, f64)| (self.gaps[i] - old, self.gaps[i] - new);
        let (front, back) = (gaps(0, front), gaps(1, back));
        [
            (from - front.0, to - front.1),
            (-from - back.0, -to - back.1),
        ]
    }

    /// Of both sides, and how much more there is for each rad that the shank leans further.
    fn torques(&self, places: [(f64, f64); 2], seconds: f64, way: Way) -> ([f64; 2], f64) {
        let [down, up] = [0, 1].map(|i| {
            let (from, to) = places[i];
            self.flesh[i].against(&self.flanks[i], from, to, seconds, way)
        });
        ([down.0, up.0], down.1 + up.1)
    }

    /// What the encoder of the motor reads, in rad, toes up: the foot against the frame. While the flesh is squeezed, that is not the angle of
    /// the ankle.
    pub fn angle(&self) -> f64 {
        self.angle
    }

    /// How fast that changes, in rad/s.
    pub fn rate(&self) -> f64 {
        self.rate
    }

    /// How far the flesh is squeezed, in rad, never less than 0. On the side where it is more. After a hard push it stays more than 0 for a
    /// while, though nothing touches it.
    pub fn squeeze(&self) -> f64 {
        self.flesh[0].squeeze.max(self.flesh[1].squeeze)
    }

    /// The energy in the flesh, in J. What the rotor has is not in there.
    pub fn stored(&self) -> f64 {
        self.flesh
            .iter()
            .zip(&self.flanks)
            .map(|(flesh, flank)| flesh.stored(flank))
            .sum()
    }

    /// What has become heat since the start, in flesh and gears, in J.
    pub fn lost(&self) -> f64 {
        self.lost
    }

    /// What the muscles put into the flesh since the start, because it got firmer or thicker, in J. Less than 0 if they got something back.
    pub fn worked(&self) -> f64 {
        self.worked
    }

    /// How hard the cuff presses in front and behind, in N·m about the ankle, on average over the last step. Their difference is what reaches the
    /// ankle. [`Strap::pressure_at`] says what that is on the skin.
    pub fn holds(&self) -> [f64; 2] {
        self.holds
    }

    /// The cuff.
    pub fn worn(&self) -> &Cuff {
        &self.cuff
    }
}
