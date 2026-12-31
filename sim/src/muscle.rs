//! Muscles: how hard they pull, and tendons that stretch.
//!
//! MuJoCo has muscles, but their tendons never stretch. The tendon of a real calf (Achilles tendon) stretches by a centimeter or two while the
//! body rolls over the foot. It stores energy like a spring, and gives it back when the foot pushes off. A motor at the ankle takes over a part of
//! that, so without the spring one cannot tell what the motor really helps with.
//!
//! A [`Fiber`] is one muscle with its tendon. [`Shape`] says what it is like and gets read from the model, and [`Tendon`] says if the tendon
//! stretches:
//!
//! - [`Tendon::Stiff`] is the muscle of MuJoCo, up to rounding.
//! - [`Tendon::Elastic`] puts a spring in line with the same muscle (Hill-type muscle).
//!
//! # How to use it
//!
//! The model has to let go of its own muscles. [`pullers`] turns each into something that only pulls as hard as it is told to. Then, in each
//! step, let MuJoCo work out how long the muscles are *now*, ask the fibers, and let MuJoCo do the rest:
//!
//! ```no_run
//! use outrigger_sim::{muscle::{Fiber, Shape, Tendon, pullers, reach}, world::{Blueprint, World}};
//! # fn main() -> Result<(), outrigger_sim::world::Error> {
//! // The numbers of the muscles are only in the model as it was.
//! let before = World::new(&Blueprint::from_file("walker.xml")?);
//! let shape = Shape::of(&before, before.actuator("soleus_r")?)?;
//!
//! let mut world = World::new(&Blueprint::from_file_with("walker.xml", |xml| pullers(&xml))?);
//! let soleus = world.actuator("soleus_r")?;
//! let seconds = world.time_step();
//! world.refresh();
//! let mut fiber = Fiber::new(shape, Tendon::Elastic { strain: 0.1 }, reach(&world, soleus).length, 0.01);
//! for _ in 0..500 {
//!     world.mujoco_mut().step1();
//!     let now = reach(&world, soleus);
//!     let force = fiber.step(0.5, now.length, now.speed, seconds);
//!     world.command(soleus, -force); // Muscles pull, and that is negative.
//!     world.mujoco_mut().step2();
//! }
//! # Ok(()) }
//! ```
//!
//! # What it leaves out
//!
//! - Fibers pull straight along the tendon. In real calves they are at an angle to it (pennation), and their tendon gets a bit less of the pull.
//! - Tendons give back all that was put in. Real ones lose a part of it as heat.
//! - Fibers do not get tired, and what they burn is not worked out.

use mujoco_rs::prelude::{MjtBias, MjtDyn, MjtGain, MjtObjBase};

use crate::{
    reflex::Muscle,
    world::{Actuator, Error, World},
};

/// What MuJoCo uses instead of 0 where it divides.
const TINY: f64 = 1e-15;

/// How long a muscle is with its tendon, from bone to bone.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Reach {
    /// In m.
    pub length: f64,
    /// How fast it gets longer, in m/s.
    pub speed: f64,
}

/// How long a muscle of the world is. As new as what MuJoCo worked out last, see [`World`].
pub fn reach(world: &World, muscle: Actuator) -> Reach {
    let data = world.mujoco();
    let out = data.model().actuator_outadr()[muscle.0] as usize;
    Reach {
        length: data.actuator_length()[out],
        speed: data.actuator_velocity()[out],
    }
}

/// What a muscle is like: how strong, how long, and how fast.
///
/// "Usual length" is the length of the fibers at which they pull hardest (optimal fiber length).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shape {
    /// N.
    strongest: f64,
    /// The usual length, in m.
    usual: f64,
    /// Length of the tendon if it does not stretch, in m.
    tendon: f64,
    /// Below this length the fibers cannot pull, in usual lengths.
    shortest: f64,
    /// Nor above this one.
    longest: f64,
    /// Fibers that shorten this fast cannot pull, in usual lengths per s.
    fastest: f64,
    /// How hard stretched fibers pull without any activation. Half of it in the middle between the usual and the longest length.
    passive: f64,
    /// How hard active fibers pull at most while they get longer. Both as shares of `strongest`.
    braking: f64,
    /// How long it takes to get active, in s.
    rise: f64,
    /// How long it takes to relax, in s.
    fall: f64,
    /// Over which difference between excitation and activation one time turns into the other.
    smoothing: f64,
    traits: Traits,
}

/// What can be different about our own muscles, to find out what matters. At first, relaxed fibers pull half as hard as in
/// MuJoCo. Everything else is as there, or as the search for the first elastic walker had it. [`Traits::MUJOCO`] is without that.
///
/// This is for studies of the model. It is not for tuning a walker: a person cannot choose any of it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Traits {
    /// How hard fibers resist at the fastest speed, as a share of the strongest pull (parallel damping). 0.01 at first. Millard and others
    /// (Journal of Biomechanical Engineering, 2013) take 0.1, and found 0.016 for the soleus of a rat. Only counts with an elastic tendon.
    pub damping: f64,
    /// At which share of the strongest pull an elastic tendon is as long as the stiff one. [`USUAL_PULL`] at first.
    pub same_at: f64,
    /// How the pull depends on the speed.
    pub speeds: Speeds,
    /// Muscles take so many times as long to wake up and to relax. 1 at first, which is 10 and 40 ms.
    pub slower: f64,
    /// Relaxed fibers that get stretched pull so many times as hard as in MuJoCo. 0.5 at first.
    ///
    /// The muscles of this model are stiffer here than those of others: at 1.2 usual lengths they pull with 0.05 to 0.18 of their strongest
    /// pull, depending on the muscle. The curve of Thelen (Journal of Biomechanical Engineering, 2003) for young adults gives 0.03. Walkers
    /// with elastic tendons stay up far more often with 0.5, but not with 0.75 or 0.35. So the direction comes from measurements, and the
    /// number itself was picked because it works best.
    pub passive: f64,
}

impl Traits {
    /// Those of MuJoCo. A [`Shape`] that was just read has them, and `walkers/elastic.txt` was tuned with them.
    pub const MUJOCO: Self = Self {
        damping: DAMPING,
        same_at: USUAL_PULL,
        speeds: Speeds::MuJoCo,
        slower: 1.0,
        passive: 1.0,
    };
}

impl Default for Traits {
    fn default() -> Self {
        Self {
            passive: 0.5,
            ..Self::MUJOCO
        }
    }
}

/// How the pull of active fibers depends on their speed (force-velocity curve).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Speeds {
    /// Two parabolas. Close to standstill, fibers lose twice the share of the pull that their speed is of the fastest.
    #[default]
    MuJoCo,
    /// The hyperbola of Hill, as in the muscles that the reflexes were made for (Geyer, Seyfarth and Blickhan, Proceedings of the Royal Society
    /// B, 2003): close to standstill, fibers that shorten lose six times that share, and those that get stretched gain even more. How hard
    /// they pull at most stays that of the model.
    Hill,
}

/// How bent Hill's curve is, and how much steeper it is for fibers that get longer. Both from Geyer and others (2003).
const HILL: f64 = 5.0;
const STEEPER: f64 = 7.56;

impl Shape {
    /// The same muscle with these traits instead of its usual ones. A trait that makes no sense is an error.
    pub fn with(mut self, traits: Traits) -> Result<Self, Error> {
        let Traits {
            damping,
            same_at,
            slower,
            passive,
            ..
        } = traits;
        // Written so that NaN is wrong as well.
        let sound = damping > 0.0
            && damping <= 1.0
            && same_at > 0.0
            && same_at < 1.0
            && slower > 0.0
            && slower <= 100.0
            && (0.0..=100.0).contains(&passive);
        if !sound {
            return Err(Error::Input(format!("no muscle can be like {traits:?}")));
        }
        self.traits = traits;
        Ok(self)
    }

    /// Reads a muscle of the model.
    ///
    /// The world must be the one with MuJoCo's own muscles, from before [`pullers`]. Something else than a muscle is an error, and so is a
    /// muscle whose numbers make no sense or that has a limit of its force. Lengths come out right only if the model says over which range the
    /// muscle works (`lengthrange`).
    pub fn of(world: &World, muscle: Actuator) -> Result<Self, Error> {
        let model = world.mujoco().model();
        let i = muscle.0;
        let name = model.id_to_name(MjtObjBase::mjOBJ_ACTUATOR, i);
        let name = name.unwrap_or("without a name");
        let wrong = |what: &str| Err(Error::Input(format!("the actuator {name:?} {what}")));
        if model.actuator_dyntype()[i] != MjtDyn::mjDYN_MUSCLE
            || model.actuator_gaintype()[i] != MjtGain::mjGAIN_MUSCLE
            || model.actuator_biastype()[i] != MjtBias::mjBIAS_MUSCLE
        {
            return wrong("is no muscle");
        }
        let numbers = &model.actuator_gainprm()[i][..9];
        if numbers != &model.actuator_biasprm()[i][..9] {
            return wrong(
                "has other numbers for its passive pull (biasprm) than for its active one (gainprm)",
            );
        }
        if model.actuator_forcelimited()[i] {
            return wrong("has a limit of its force, which only MuJoCo's own muscles know");
        }
        let out = model.actuator_outadr()[i] as usize;
        let &[
            from,
            to,
            force,
            scale,
            shortest,
            longest,
            fastest,
            passive,
            braking,
        ] = numbers
        else {
            return wrong("has too few numbers");
        };
        let [low, high] = model.actuator_lengthrange()[out];
        let [rise, fall, smoothing] = [0, 1, 2].map(|k| model.actuator_dynprm()[i][k]);
        let usual = (high - low) / (to - from);
        let shape = Self {
            strongest: if force < 0.0 {
                scale / model.actuator_acc0()[out].max(TINY)
            } else {
                force
            },
            usual,
            tendon: low - from * usual,
            shortest,
            longest,
            fastest,
            passive,
            braking,
            rise,
            fall,
            smoothing,
            traits: Traits::MUJOCO,
        };
        // Written so that NaN is wrong as well.
        let sound = [
            shape.usual > 1e-6 && shape.usual < 1e3,
            shape.tendon.abs() < 1e3,
            shape.strongest >= 0.0 && shape.strongest < 1e12,
            shape.shortest >= 0.0 && shape.shortest < 1.0,
            shape.longest > 1.0 && shape.longest < 1e3,
            shape.fastest > 1e-6 && shape.fastest < 1e6,
            shape.passive >= 0.0 && shape.passive < 1e3,
            shape.braking >= 1.0 && shape.braking < 1e3,
            shape.rise > 0.0 && shape.rise < 1e3,
            shape.fall > 0.0 && shape.fall < 1e3,
            shape.smoothing >= 0.0 && shape.smoothing < 1e3,
        ];
        if sound.contains(&false) {
            return wrong("has numbers that no muscle can have");
        }
        Ok(shape)
    }

    /// How hard the fibers can pull without getting longer or shorter (maximum isometric force), in N.
    pub const fn strongest(&self) -> f64 {
        self.strongest
    }

    /// The length of the fibers at which they pull hardest (optimal fiber length), in m.
    pub const fn usual_length(&self) -> f64 {
        self.usual
    }

    /// How long the tendon is if it does not stretch, in m.
    pub const fn tendon_length(&self) -> f64 {
        self.tendon
    }

    /// How hard active fibers of this length can pull, from 0 to 1 (active force-length curve), and how that changes with the length.
    fn at_length(&self, length: f64) -> (f64, f64) {
        if length < self.shortest || length > self.longest {
            return (0.0, 0.0);
        }
        // Four pieces of parabolas, up from 0 to 1 and down again. Each is worked out from the end where it is flat.
        let below = f64::midpoint(self.shortest, 1.0);
        let above = f64::midpoint(1.0, self.longest);
        let (from, width, foot) = if length <= below {
            (self.shortest, below - self.shortest, true)
        } else if length <= 1.0 {
            (1.0, 1.0 - below, false)
        } else if length <= above {
            (1.0, above - 1.0, false)
        } else {
            (self.longest, self.longest - above, true)
        };
        let width = width.max(TINY);
        let x = (length - from) / width;
        if foot {
            (0.5 * x * x, x / width)
        } else {
            (1.0 - 0.5 * x * x, -x / width)
        }
    }

    /// How much of that is left at a speed, given in shares of the fastest, longer is positive (force-velocity curve), and how that changes.
    fn at_speed(&self, speed: f64) -> (f64, f64) {
        let more = self.braking - 1.0;
        if speed <= -1.0 {
            (0.0, 0.0)
        } else if self.traits.speeds == Speeds::Hill {
            if speed <= 0.0 {
                let below = 1.0 - HILL * speed;
                ((1.0 + speed) / below, (1.0 + HILL) / (below * below))
            } else if speed < 1.0 {
                let steep = STEEPER * HILL;
                let below = 1.0 + steep * speed;
                (
                    self.braking - more * (1.0 - speed) / below,
                    more * (1.0 + steep) / (below * below),
                )
            } else {
                (self.braking, 0.0)
            }
        } else if speed <= 0.0 {
            ((speed + 1.0) * (speed + 1.0), 2.0 * (speed + 1.0))
        } else if speed <= more {
            let left = more - speed;
            let more = more.max(TINY);
            (self.braking - left * left / more, 2.0 * left / more)
        } else {
            (self.braking, 0.0)
        }
    }

    /// How hard fibers pull that only get stretched (passive force-length curve), and how that changes with the length.
    fn at_rest(&self, length: f64) -> (f64, f64) {
        let width = (0.5 * (self.longest - 1.0)).max(TINY);
        let x = (length - 1.0) / width;
        let most = self.passive * self.traits.passive;
        if x <= 0.0 {
            (0.0, 0.0)
        } else if x <= 1.0 {
            (most * 0.5 * x * x, most * x / width)
        } else {
            (most * (x - 0.5), most / width)
        }
    }

    /// How fast the activation changes, in 1/s (activation dynamics).
    fn waking(&self, excitation: f64, activation: f64) -> f64 {
        let missing = excitation.clamp(0.0, 1.0) - activation;
        let slower = 0.5 + 1.5 * activation.clamp(0.0, 1.0);
        let (rise, fall) = (
            self.traits.slower * self.rise * slower,
            self.traits.slower * self.fall / slower,
        );
        let time = if self.smoothing < TINY {
            if missing > 0.0 { rise } else { fall }
        } else {
            let x = (missing / self.smoothing + 0.5).clamp(0.0, 1.0);
            fall + (rise - fall) * x * x * x * (3.0 * x * (2.0 * x - 5.0) + 10.0)
        };
        missing / time.max(TINY)
    }
}

/// If the tendon stretches.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Tendon {
    /// It does not. Then the muscle is that of MuJoCo.
    #[default]
    Stiff,
    /// It is a spring: first soft, then stiffer (exponential toe region), and from a third of the strongest pull on straight. This is the
    /// curve of Thelen (Journal of Biomechanical Engineering, 2003).
    ///
    /// It starts to pull at a length that is a bit shorter than that of the stiff tendon (tendon slack length), because the model was made for
    /// stiff ones: at [`USUAL_PULL`] of the strongest pull the stretched tendon is as long as the stiff one. There, both pull equally hard
    /// at any length of the muscle. With less pull, the fibers are longer than with the stiff tendon, and with more they are shorter. The
    /// usual length of the fibers stays the same.
    ///
    /// A muscle whose stiff tendon has no length, as MuJoCo makes them up by default, stays stiff.
    Elastic {
        /// How much longer the tendon is at the strongest pull than when it starts to pull, as a share of its length: 0.1 is 10 %. From
        /// 1e-6 to 1. With anything else, the tendon stays stiff. See [`Tendon::of`] for good values.
        strain: f64,
    },
}

/// At which share of the strongest pull an elastic tendon is as long as the stiff one, see [`Tendon::Elastic`].
///
/// At the lengths and activations of the recorded walk, muscles that hold still pull equally hard with both to about 1 % of their strongest pull.
/// The soleus is off by 2 % and the flexor of the toes by 3.5 %.
pub const USUAL_PULL: f64 = 0.3;

impl Tendon {
    /// How much the tendon of a muscle of the leg stretches in a healthy adult, as far as we know.
    ///
    /// | Muscle | `strain` | Source |
    /// | --- | --- | --- |
    /// | Soleus, gastrocnemius | 0.10 | Arnold and others (Journal of Experimental Biology, 2013) tried 0.033 to 0.12 for these two. Walking and running came closest to measurements with 0.10. |
    /// | All others | 0.049 | Rajagopal and others (IEEE Transactions on Biomedical Engineering, 2016) use it for all tendons that stretch in their model. Arnold and others use 0.04. |
    ///
    /// Older models take 0.033 for all of them. The Achilles tendon differs a lot between people, so try 0.06 to 0.12 if a result depends
    /// on it.
    pub const fn of(muscle: Muscle) -> Self {
        Self::Elastic {
            strain: match muscle {
                Muscle::Sol | Muscle::Gas => 0.10,
                _ => 0.049,
            },
        }
    }
}

/// How bent the soft part of the tendon's curve is (shape factor of the toe region), and at which share of the strongest pull it ends.
const BEND: f64 = 3.0;
const SOFT_UP_TO: f64 = 0.33;

/// How hard fibers resist when they get longer or shorter at the fastest speed, as a share of the strongest pull (parallel damping).
///
/// Without it, nothing would say how fast fibers move that do not pull, such as those with a slack tendon. Millard and others (Journal of
/// Biomechanical Engineering, 2013) take 0.1. That is more than the steps here need, and would move elastic muscles away from stiff ones, which
/// have none.
const DAMPING: f64 = 0.01;

/// The tendon as a spring. Forces are shares of the strongest pull.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Spring {
    /// The length at which it starts to pull, in m.
    slack: f64,
    /// Up to this stretch it is soft, in m.
    soft: f64,
    /// Force per stretch after that, in 1/m.
    stiffness: f64,
    /// Force of the soft part without the exponential.
    base: f64,
}

impl Spring {
    /// `None` if the tendon stays stiff.
    fn new(shape: &Shape, tendon: Tendon) -> Option<Self> {
        let Tendon::Elastic { strain } = tendon else {
            return None;
        };
        if !(1e-6..=1.0).contains(&strain) || shape.tendon <= 1e-6 {
            return None;
        }
        let base = SOFT_UP_TO / BEND.exp_m1();
        // Both parts have the same slope where they meet, and the pull is 1 at `strain`.
        let slope = base * BEND * BEND.exp();
        let soft = strain / (1.0 + (1.0 - SOFT_UP_TO) / slope);
        let same_at = shape.traits.same_at;
        let usual = if same_at <= SOFT_UP_TO {
            soft * (same_at / base).ln_1p() / BEND
        } else {
            soft * (1.0 + (same_at - SOFT_UP_TO) / slope)
        };
        let slack = shape.tendon / (1.0 + usual);
        Some(Self {
            slack,
            soft: soft * slack,
            stiffness: slope / (soft * slack),
            base,
        })
    }

    /// How hard it pulls at a length in m, and how that changes, per m.
    fn pull(&self, length: f64) -> (f64, f64) {
        let stretch = length - self.slack;
        if stretch <= 0.0 {
            (0.0, 0.0)
        } else if stretch <= self.soft {
            let grown = (BEND * stretch / self.soft).exp_m1();
            let pull = self.base * grown;
            (pull, self.base * (grown + 1.0) * BEND / self.soft)
        } else {
            let pull = SOFT_UP_TO + self.stiffness * (stretch - self.soft);
            (pull, self.stiffness)
        }
    }

    /// What is stored in it at a length, in m. Times the strongest pull that is an energy.
    fn stored(&self, length: f64) -> f64 {
        let stretch = length - self.slack;
        let soft = stretch.clamp(0.0, self.soft);
        let more = (stretch - self.soft).max(0.0);
        let grown = (BEND * soft / self.soft).exp_m1();
        self.base * (self.soft / BEND * grown - soft)
            + more * (SOFT_UP_TO + 0.5 * self.stiffness * more)
    }
}

/// One muscle with its tendon.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fiber {
    shape: Shape,
    /// `None` if the tendon is stiff.
    spring: Option<Spring>,
    activation: f64,
    /// Of muscle and tendon together, in m.
    length: f64,
    /// Of the fibers alone, in m.
    fibers: f64,
    /// How fast they get longer, in m/s.
    stretching: f64,
    /// How fast the tendon gets longer, in m/s.
    tendon_speed: f64,
    /// N.
    force: f64,
}

/// The longest and the fastest that anything can be, in m and m/s. More is taken for an error.
const HUGE: f64 = 1e3;

impl Fiber {
    /// A muscle that holds still: the fibers pull as hard as the tendon.
    ///
    /// `length` is that of muscle and tendon together, in m, and `activation` goes from 0 to 1. If one of them is no number, the muscle starts
    /// relaxed, or with fibers of their usual length.
    pub fn new(shape: Shape, tendon: Tendon, length: f64, activation: f64) -> Self {
        let spring = Spring::new(&shape, tendon);
        let activation = if activation.is_nan() {
            0.0
        } else {
            activation.clamp(0.0, 1.0)
        };
        let length = if length.abs() <= HUGE {
            length
        } else {
            shape.tendon + shape.usual
        };
        let mut fiber = Self {
            shape,
            spring,
            activation,
            length,
            fibers: length - shape.tendon,
            stretching: 0.0,
            tendon_speed: 0.0,
            force: 0.0,
        };
        if let Some(spring) = spring {
            let taut = ((length - spring.slack) / shape.usual).max(0.0);
            let still = root(0.0, taut, taut, |x| {
                let (active, more_active) = shape.at_length(x);
                let (passive, more_passive) = shape.at_rest(x);
                let (pull, stiffness) = spring.pull(length - x * shape.usual);
                (
                    activation * active + passive - pull,
                    activation * more_active + more_passive + stiffness * shape.usual,
                )
            });
            fiber.fibers = still * shape.usual;
            fiber.force = shape.strongest * spring.pull(length - fiber.fibers).0;
        } else {
            fiber.force = fiber.stiff_force(0.0);
        }
        fiber
    }

    /// How hard the muscle pulls now, in N, never less than 0. Then lets time pass for its activation, as MuJoCo does.
    ///
    /// - `excitation`: how strongly the nerves excite it, from 0 to 1.
    /// - `length`: how long muscle and tendon are together now, in m.
    /// - `speed`: how fast that grows now, in m/s. With an elastic tendon it only has to be a number: what counts is how much `length` changed
    ///   since the last call.
    /// - `seconds`: how long a step is, from 1 ns to 1 s. The activation is only exact to the step (Euler's method), so stay well below the 5
    ///   ms in which muscles wake up. The fibers behind an elastic tendon stay calm with any step.
    ///
    /// With numbers that make no sense, nothing changes, and the last force stays.
    pub fn step(&mut self, excitation: f64, length: f64, speed: f64, seconds: f64) -> f64 {
        if !(excitation.is_finite()
            && length.abs() <= HUGE
            && speed.abs() <= HUGE
            && (1e-9..=1.0).contains(&seconds))
        {
            return self.force;
        }
        let before = self.fibers;
        if let Some(spring) = self.spring {
            self.fibers = self.stretched(&spring, length, seconds);
            self.stretching = (self.fibers - before) / seconds;
            self.tendon_speed = (length - self.length) / seconds - self.stretching;
            self.length = length;
            self.force = self.shape.strongest * spring.pull(length - self.fibers).0;
        } else {
            self.length = length;
            self.fibers = length - self.shape.tendon;
            self.stretching = speed;
            self.force = self.stiff_force(speed);
        }
        let waking = self.shape.waking(excitation, self.activation);
        // The limits only matter if a step is longer than the muscle takes to wake up.
        self.activation = (self.activation + seconds * waking).clamp(0.0, 1.0);
        self.force
    }

    /// The force of the fibers alone, in N.
    fn stiff_force(&self, speed: f64) -> f64 {
        let shape = &self.shape;
        let length = self.fibers / shape.usual;
        let active = shape.at_length(length).0;
        let moving = shape.at_speed(speed / (shape.usual * shape.fastest)).0;
        shape.strongest * (self.activation * active * moving + shape.at_rest(length).0)
    }

    /// How long the fibers are at the end of a step, in m, so that they then pull exactly as hard as the tendon (backward Euler).
    ///
    /// The other way around, with the speed from the start of the step, fibers would swing wildly: they follow the tendon within less than a
    /// step.
    fn stretched(&self, spring: &Spring, length: f64, seconds: f64) -> f64 {
        let shape = &self.shape;
        // In usual lengths from here on.
        let before = self.fibers / shape.usual;
        let farthest = shape.fastest * seconds;
        // Fibers at `low` are shorter than they can get: they do not pull, and the damping pushes back. Those at `high` pull, and their
        // tendon is slack.
        let low = (before - farthest).clamp(0.0, 1.0);
        let high = before.max((length - spring.slack) / shape.usual);
        // Most likely, they go on as before.
        let likely = before + self.stretching * seconds / shape.usual;
        let after = root(low, high, likely, |x| {
            let speed = (x - before) / farthest;
            let (active, more_active) = shape.at_length(x);
            let (moving, more_moving) = shape.at_speed(speed);
            let (passive, more_passive) = shape.at_rest(x);
            let (pull, stiffness) = spring.pull(length - x * shape.usual);
            (
                self.activation * active * moving + passive + shape.traits.damping * speed - pull,
                self.activation * (more_active * moving + active * more_moving / farthest)
                    + more_passive
                    + shape.traits.damping / farthest
                    + stiffness * shape.usual,
            )
        });
        after * shape.usual
    }

    /// How hard the muscle pulls, in N, as of the last [`step`](Self::step).
    pub const fn force(&self) -> f64 {
        self.force
    }

    /// How active the muscle is, from 0 to 1. After a [`step`](Self::step) it is already that of the next one.
    pub const fn activation(&self) -> f64 {
        self.activation
    }

    /// How long the fibers are without the tendon, in m. Below 0 if the muscle is shorter than its stiff tendon.
    pub const fn fiber_length(&self) -> f64 {
        self.fibers
    }

    /// How fast the fibers get longer, in m/s.
    pub const fn fiber_speed(&self) -> f64 {
        self.stretching
    }

    /// How much energy the stretched tendon holds, in J. Always 0 for a stiff one.
    pub fn tendon_energy(&self) -> f64 {
        self.spring.map_or(0.0, |spring| {
            self.shape.strongest * spring.stored(self.length - self.fibers)
        })
    }

    /// How much power the fibers give, in W. Positive while they pull and get shorter, negative while they brake.
    pub fn fiber_power(&self) -> f64 {
        -self.force * self.stretching
    }

    /// How much power the tendon gives back, in W. Negative while it gets stretched. Together with [`fiber_power`](Self::fiber_power) it is
    /// what the bones get.
    pub fn tendon_power(&self) -> f64 {
        -self.force * self.tendon_speed
    }
}

/// Finds where a curve goes from negative to positive between `low` and `high` (Newton's method, and halving where that jumps too far).
///
/// `curve` gives the height and the slope. Ends after at most 100 tries, and normally after a few.
fn root(mut low: f64, mut high: f64, start: f64, curve: impl Fn(f64) -> (f64, f64)) -> f64 {
    let mut x = start.clamp(low, high);
    let mut moved = high - low;
    for _ in 0..100 {
        let (height, slope) = curve(x);
        let jump = height / slope;
        if height == 0.0 || jump.abs() <= 1e-14 * (1.0 + x) {
            break;
        }
        if height > 0.0 {
            high = x;
        } else {
            low = x;
        }
        let guess = x - jump;
        // A slope of 0 makes a guess that is no number, and that is not inside.
        let next = if low < guess && guess < high && jump.abs() < 0.5 * moved {
            guess
        } else {
            low + 0.5 * (high - low)
        };
        moved = (next - x).abs();
        if moved == 0.0 {
            break;
        }
        x = next;
    }
    x
}

/// Turns every muscle of a model into something that only pulls as hard as it is told to: the force is the command, in N, and to pull it has
/// to be negative. Everything else stays, also names, tendons and motors.
///
/// Reads and returns MuJoCo's XML. Muscles are found if they are written as `<muscle>` or as `<general>` with `dyntype="muscle"`, there or in
/// their class. Files that the model includes are not looked at. A model without muscles is an error.
///
/// Keyframes (`<key>`) lose their activations, because nothing in the model has one anymore.
pub fn pullers(xml: &str) -> Result<String, Error> {
    let tags = tags(xml)?;
    let classes = Classes::of(&tags);
    let mut text = String::with_capacity(xml.len());
    let mut copied = 0;
    let mut found = false;
    let mut among_actuators = false;
    for tag in &tags {
        let new = match tag.name {
            "actuator" => {
                among_actuators = tag.kind == Kind::Open;
                continue;
            }
            "/actuator" => {
                among_actuators = false;
                continue;
            }
            "key" if tag.get("act").is_some() => tag.write("key", &["act"], ""),
            "/muscle" if among_actuators => "</general>".into(),
            "general" | "muscle" if among_actuators && classes.is_muscle(tag) => {
                found = true;
                tag.puller()
            }
            _ => continue,
        };
        text.push_str(&xml[copied..tag.start]);
        text.push_str(&new);
        copied = tag.end;
    }
    if !found {
        return Err(Error::Input("the model has no muscles".into()));
    }
    text.push_str(&xml[copied..]);
    Ok(text)
}

/// What only a muscle has.
const OF_MUSCLES: [&str; 23] = [
    "dyntype",
    "dynprm",
    "gaintype",
    "gainprm",
    "biastype",
    "biasprm",
    "ctrllimited",
    "ctrlrange",
    "lengthrange",
    "actlimited",
    "actrange",
    "actdim",
    "actearly",
    "timeconst",
    "tausmooth",
    "range",
    "force",
    "scale",
    "lmin",
    "lmax",
    "vmax",
    "fpmax",
    "fvmax",
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Open,
    Close,
    /// `<tag/>`
    Whole,
}

/// A tag of an XML text.
struct Tag<'a> {
    /// With `/` in front if it closes.
    name: &'a str,
    kind: Kind,
    /// Names and values as they are in the text.
    attributes: Vec<(&'a str, &'a str)>,
    /// Where it is in the text.
    start: usize,
    end: usize,
}

impl Tag<'_> {
    fn get(&self, name: &str) -> Option<&str> {
        self.attributes
            .iter()
            .find(|(key, _)| *key == name)
            .map(|(_, value)| *value)
    }

    fn write(&self, name: &str, without: &[&str], with: &str) -> String {
        let mut text = format!("<{name}");
        for (key, value) in &self.attributes {
            if !without.contains(key) {
                let quote = if value.contains('"') { "'" } else { "\"" };
                text.extend([" ", key, "=", quote, value, quote]);
            }
        }
        text.push_str(with);
        text.push_str(if self.kind == Kind::Whole { " />" } else { ">" });
        text
    }

    fn puller(&self) -> String {
        self.write(
            "general",
            &OF_MUSCLES,
            r#" dyntype="none" gaintype="fixed" gainprm="1" biastype="none" ctrllimited="false""#,
        )
    }
}

/// All tags of an XML text, without comments and declarations.
fn tags(xml: &str) -> Result<Vec<Tag<'_>>, Error> {
    let broken = |at: usize| {
        let line = xml[..at].matches('\n').count() + 1;
        Error::Input(format!("the XML is broken in line {line}"))
    };
    let mut tags = Vec::new();
    let mut at = 0;
    while let Some(next) = xml[at..].find('<') {
        let start = at + next;
        let rest = &xml[start..];
        let skipped = [
            ("<!--", "-->"),
            ("<![CDATA[", "]]>"),
            ("<?", "?>"),
            ("<!", ">"),
        ]
        .into_iter()
        .find(|(open, _)| rest.starts_with(open));
        if let Some((open, close)) = skipped {
            let length = rest[open.len()..]
                .find(close)
                .ok_or_else(|| broken(start))?;
            at = start + open.len() + length + close.len();
            continue;
        }
        let mut quote = None;
        let end = rest.find(|c| {
            if quote == Some(c) {
                quote = None;
            } else if quote.is_none() && (c == '"' || c == '\'') {
                quote = Some(c);
            }
            quote.is_none() && c == '>'
        });
        at = start + end.ok_or_else(|| broken(start))? + 1;
        let inside = &xml[start + 1..at - 1];
        let (inside, whole) = inside
            .strip_suffix('/')
            .map_or((inside, false), |inside| (inside, true));
        let name = inside.split_whitespace().next().unwrap_or("");
        let mut attributes = Vec::new();
        let mut left = inside[name.len()..].trim();
        while !left.is_empty() {
            let (key, value) = left.split_once('=').ok_or_else(|| broken(start))?;
            let value = value.trim_start();
            let quote = value.chars().next().filter(|c| matches!(c, '"' | '\''));
            let (value, more) = quote
                .and_then(|quote| value[1..].split_once(quote))
                .ok_or_else(|| broken(start))?;
            attributes.push((key.trim(), value));
            left = more.trim_start();
        }
        tags.push(Tag {
            name,
            kind: if name.starts_with('/') {
                Kind::Close
            } else if whole {
                Kind::Whole
            } else {
                Kind::Open
            },
            attributes,
            start,
            end: at,
        });
    }
    Ok(tags)
}

/// The classes of a model (`<default>`), as far as they say what is a muscle.
struct Classes<'a>(Vec<Class<'a>>);

struct Class<'a> {
    name: &'a str,
    /// The class around it. That of the outermost one is itself.
    around: usize,
    /// `None` if it does not say.
    muscle: Option<bool>,
}

impl<'a> Classes<'a> {
    fn of(tags: &'a [Tag<'a>]) -> Self {
        let mut classes: Vec<Class<'a>> = Vec::new();
        let mut inside: Vec<usize> = Vec::new();
        for tag in tags {
            match tag.name {
                "default" => {
                    // Everything outside of a class belongs to the first one, which is called `main` if it has no other name.
                    let name = tag.get("class");
                    let old = classes.iter().position(|class| match name {
                        Some(name) => class.name == name,
                        None => inside.is_empty(),
                    });
                    let i = old.unwrap_or(classes.len());
                    if old.is_none() {
                        classes.push(Class {
                            name: name.unwrap_or("main"),
                            around: inside.last().copied().unwrap_or(0),
                            muscle: None,
                        });
                    }
                    if tag.kind == Kind::Open {
                        inside.push(i);
                    }
                }
                "/default" => {
                    inside.pop();
                }
                _ => {
                    let Some(&i) = inside.last() else { continue };
                    match tag.name {
                        "muscle" => classes[i].muscle = Some(true),
                        "general" => {
                            if let Some(kind) = tag.get("dyntype") {
                                classes[i].muscle = Some(kind == "muscle");
                            }
                        }
                        "motor" | "position" | "velocity" | "intvelocity" | "damper"
                        | "cylinder" => classes[i].muscle = Some(false),
                        _ => {}
                    }
                }
            }
        }
        Self(classes)
    }

    /// If an actuator is a muscle.
    fn is_muscle(&self, tag: &Tag<'_>) -> bool {
        if tag.name == "muscle" {
            return true;
        }
        if let Some(kind) = tag.get("dyntype") {
            return kind == "muscle";
        }
        let named = tag
            .get("class")
            .and_then(|name| self.0.iter().position(|class| class.name == name));
        let mut i = named.unwrap_or(0);
        while let Some(class) = self.0.get(i) {
            if let Some(muscle) = class.muscle {
                return muscle;
            }
            if class.around == i {
                break;
            }
            i = class.around;
        }
        false
    }
}
