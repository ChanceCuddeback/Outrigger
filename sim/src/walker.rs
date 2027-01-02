//! A person of 22 muscles who walks in a plane and wears an exoskeleton on each leg.
//!
//! A step of the [`Walker`] takes 20 ms: the nerves feel, the reflexes excite the muscles, and then MuJoCo makes 10 steps of 2 ms. The motors
//! get a new torque in each of those. With other [`Nerves`], the reflexes answer more often than once in a step.
//!
//! This follows the walker of [MyoAssist](https://github.com/neumovelab/myoassist) (Apache License 2.0) with 22 muscles, in 2D and without
//! delays, and the one in `python/bench` that puts another device on it. It was changed: it is rewritten in Rust, and only has what is used
//! here. Because of where it comes from, this file is under the Apache License 2.0 alone.

use std::collections::VecDeque;
use std::f64::consts::{FRAC_PI_2, FRAC_PI_3, PI};
use std::path::{Path, PathBuf};

use crate::adapt::{Adapting, Factors, Rates, Stride};
use crate::cuff::{Cuff, Worn};
use crate::exo::{Exo, Readings};
use crate::ground::Ground;
use crate::look::{Look, Looking};
use crate::muscle::{Fiber, Shape, Tendon, Traits, pullers, reach};
use crate::nerves::{Lines, Nerves};
use crate::reflex::{Aim, Drive, Gains, LegSenses, Muscle, Reflexes, Senses};
use crate::sensors::{CuffPush, Frame, Lidar, Sensors};
use crate::sheet::Sheet;
use crate::stride::Meter;
use crate::world::{Actuator, Blueprint, Body, Error, Joint, Sensor, World};
use crate::{GRAVITY, PerSide, Side};
use outrigger::motor::{Build, Motor};
use outrigger_ankle::{MOTOR, ROWS};
use trimline::skeg::Elapsed;

/// A cuff that is stiffer than this, in N·m/rad, makes the light foot shake in the air at steps of 2 ms.
const STIFFEST_CUFF: f64 = 1000.0;
/// How often the motors get a new torque in each step of the muscles.
pub(crate) const TURNS: usize = 10;
/// How long a step of the physics has to be, in s. The numbers of the walkers were found with it.
pub const TURN: f64 = 0.002;
/// How often the thermistor in a motor gets read, in s.
const THERMISTOR: f64 = 1.0;
/// How long a step of the muscles is, in s.
pub const STEP: f64 = 0.02;
/// Averages of a [`Walk`] begin after this time, in s, because the first steps are not like the others.
const SETTLED: f64 = 3.0;
/// When [`Settings::drop_foot`] begins, in s. The first steps are not normal ones.
pub const DROPS: f64 = 5.0;
/// If the pelvis is lower than this above the ground, in m, the person fell.
const FALLEN: f64 = 0.65;
/// MyoAssist takes this for gravity when it turns forces into shares of the weight, in m/s². The physics has 9.81.
const ROUNDED_GRAVITY: f64 = 9.8;
/// A heel is on the floor if it carries more than this share of the weight.
const TOUCH: f64 = 0.1;

/// What the muscles are made of.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[non_exhaustive]
pub enum Muscles {
    /// Those of MuJoCo, with tendons that do not stretch. The walkers of MyoAssist were found with them.
    #[default]
    MuJoCo,
    /// Our own ones, with tendons that stretch and give energy back. See [`crate::muscle`].
    Elastic {
        /// How much the Achilles tendon stretches at the strongest pull of the calf, as a share of its length. 0.10 fits people best, see
        /// [`Tendon::of`].
        achilles: f64,
        /// The same for all other tendons. 0.049 is usual.
        others: f64,
    },
    /// Our own ones, each with a tendon of its own. To find out what matters.
    Made(Made),
}

/// Muscles of which everything can be chosen.
///
/// Tendons are in the order of [`Muscle::ALL`], and stretch by this share at the strongest pull. 0 is a stiff one.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Made {
    /// What pulls at the bones.
    pub strain: [f64; 11],
    /// What the nerves feel: the force that muscles with these tendons would have at the same excitation and length. Normally the same.
    pub felt: [f64; 11],
    /// What the fibers are like.
    pub traits: Traits,
}

impl Muscles {
    /// Tendons that stretch as much as those of people, as far as we know.
    pub const ELASTIC: Self = Self::Elastic {
        achilles: 0.10,
        others: 0.049,
    };

    /// The same muscles with other traits. Those of MuJoCo stay as they are, because nobody can change them.
    #[must_use]
    pub fn with(self, traits: Traits) -> Self {
        self.made()
            .map_or(self, |made| Self::Made(Made { traits, ..made }))
    }

    /// Everything about them, if they are our own.
    pub fn made(self) -> Option<Made> {
        match self {
            Self::MuJoCo => None,
            Self::Elastic { achilles, others } => {
                let strain = Muscle::ALL.map(|muscle| match muscle {
                    Muscle::Sol | Muscle::Gas => achilles,
                    _ => others,
                });
                Some(Made {
                    strain,
                    felt: strain,
                    traits: Traits::default(),
                })
            }
            Self::Made(made) => Some(made),
        }
    }
}

/// A body and the ground under it. Any number of [`Walker`]s can be made from it, which is much faster than reading the model again.
#[derive(Clone, Debug)]
pub struct Person {
    blueprint: Blueprint,
    /// The muscles, if they are not those of MuJoCo.
    own: Option<PerSide<[(Shape, Tendon); 11]>>,
    /// Those that the nerves feel, if they are others.
    felt: Option<PerSide<[(Shape, Tendon); 11]>>,
    ground: Ground,
}

impl Person {
    /// Reads the model and puts it on this ground.
    pub fn new(ground: Ground, muscles: Muscles) -> Result<Self, Error> {
        let original = Blueprint::from_file_with(model(), |xml| ground.put_into(&xml))?;
        let Some(made) = muscles.made() else {
            return Ok(Self {
                blueprint: original,
                own: None,
                felt: None,
                ground,
            });
        };
        let stiff = matches!(muscles, Muscles::Made(_));
        for strain in made.strain.into_iter().chain(made.felt) {
            if !((1e-6..=1.0).contains(&strain) || stiff && strain == 0.0) {
                return Err(Error::Input(format!(
                    "a tendon cannot stretch by {strain} of its length"
                )));
            }
        }
        let world = World::new(&original);
        let make = |strains: [f64; 11]| {
            PerSide::try_new(|side| {
                let mut made_ones = Vec::with_capacity(11);
                for (strain, place) in strains.into_iter().zip(self::muscles(&world, side)?) {
                    let tendon = if strain == 0.0 {
                        Tendon::Stiff
                    } else {
                        Tendon::Elastic { strain }
                    };
                    made_ones.push((Shape::of(&world, place)?.with(made.traits)?, tendon));
                }
                Ok::<_, Error>(std::array::from_fn(|i| made_ones[i]))
            })
        };
        let own = make(made.strain)?;
        let other = |(felt, strain): (&f64, &f64)| felt.to_bits() != strain.to_bits();
        let felt = made
            .felt
            .iter()
            .zip(&made.strain)
            .any(other)
            .then(|| make(made.felt))
            .transpose()?;
        let blueprint = Blueprint::from_file_with(model(), |xml| pullers(&ground.put_into(&xml)?))?;
        Ok(Self {
            blueprint,
            own: Some(own),
            felt,
            ground,
        })
    }

    /// The ground.
    pub fn ground(&self) -> &Ground {
        &self.ground
    }
}

/// A model that was changed by hand, with the muscles of MuJoCo. It has to be level.
impl From<Blueprint> for Person {
    fn from(blueprint: Blueprint) -> Self {
        Self {
            blueprint,
            own: None,
            felt: None,
            ground: Ground::level(),
        }
    }
}

/// Where the model of the person is.
pub fn model() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("models/walker/walker.xml")
}

/// The muscles whose activation at the start is in the [`Numbers`], in that order. The others start at the least.
const AT_START: [Muscle; 9] = [
    Muscle::Glu,
    Muscle::Hfl,
    Muscle::Ham,
    Muscle::Rf,
    Muscle::Bfsh,
    Muscle::Gas,
    Muscle::Sol,
    Muscle::Vas,
    Muscle::Ta,
];

/// 81 numbers that make a person walk in one way. A search finds them.
///
/// The first 51 say how strong the reflexes are. The next 8 are the pose at the start and how fast it goes, and 18 more how active the muscles
/// are then. The last 4 are for a motor of MyoAssist that is not used here.
///
/// Somebody who looks where to step has a [`Look`] too. In a file, its numbers come after the 81, and without them it is somebody who does not
/// look.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Numbers(pub [f64; 81], pub Look);

/// Where in the [`Numbers`] it says how strongly the soleus and the flexor of the toes answer to their own force.
const SOLEUS: usize = 14;
const TOES: usize = 15;

impl Numbers {
    /// How many there are, with those of the [`Look`].
    pub const COUNT: usize = 81 + Look::COUNT;

    /// All of them: first the 81, and then those of the [`Look`].
    pub fn all(&self) -> [f64; Self::COUNT] {
        let look = self.1.numbers();
        std::array::from_fn(|i| if i < 81 { self.0[i] } else { look[i - 81] })
    }

    /// The other way round.
    pub fn from_all(all: &[f64; Self::COUNT]) -> Self {
        Self(
            std::array::from_fn(|i| all[i]),
            Look::from_numbers(&std::array::from_fn(|i| all[81 + i])),
        )
    }

    /// Reads them from a text file, with spaces or new lines in between.
    pub fn read(path: impl AsRef<Path>) -> Result<Self, Error> {
        let path = path.as_ref();
        let wrong = |what: String| Error::Input(format!("{}: {what}", path.display()));
        let numbers = std::fs::read_to_string(path)?
            .split_whitespace()
            .map(|word| match word.parse::<f64>() {
                Ok(number) if number.is_finite() => Ok(number),
                _ => Err(wrong(format!("{word:?} is not a number"))),
            })
            .collect::<Result<Vec<_>, _>>()?;
        let look = match numbers.get(81..) {
            Some([]) => Some(Look::default()),
            // Somebody who sees edges only.
            Some(more) if more.len() == Look::EDGES => {
                let mut all = [0.0; Look::COUNT];
                all[..Look::EDGES].copy_from_slice(more);
                Some(Look::from_numbers(&all))
            }
            Some(more) => more.try_into().ok().map(Look::from_numbers),
            None => None,
        };
        match (numbers.first_chunk(), look) {
            (Some(first), Some(look)) => Ok(Self(*first, look)),
            _ => Err(wrong(format!(
                "a walker has 81 numbers, or {} if it looks where to step, and not {}",
                81 + Look::COUNT,
                numbers.len()
            ))),
        }
    }

    /// Writes them into a text file, one in each line. Reading it again gives exactly the same numbers.
    pub fn write(&self, path: impl AsRef<Path>) -> Result<(), Error> {
        let look = self.1.numbers();
        let look = if self.1.is_blind() { &[][..] } else { &look };
        let lines: Vec<_> = self.0.iter().chain(look).map(f64::to_string).collect();
        Ok(std::fs::write(path, lines.join("\n") + "\n")?)
    }

    /// Those that say how strong the reflexes are, for [`Gains::from_numbers`].
    pub fn reflexes(&self) -> [f64; 51] {
        std::array::from_fn(|i| self.0[i])
    }

    /// Where to start a search for somebody with tendons that stretch, from a walker that was found with stiff ones.
    ///
    /// Two muscles have to answer to their own force differently (`tendon gains` works it out from the walks of `level` and `tutorial`):
    ///
    /// - **The soleus less:** times `1 - 0.25 √achilles`, so 0.92 for a tendon that stretches by 10 %. With little pull, the fibers behind a soft
    ///   tendon are longer, so they pull harder, and as they answer to that, the calf would pull too early.
    /// - **The flexor of the toes more:** times `1 + 140 others²`, so 1.34 for 4.9 %. It pulls with all it has, its tendon is 8 times as long as
    ///   its fibers, and so these get too short.
    ///
    /// `achilles` and `others` are those of [`Muscles::Elastic`], up to 0.12 and 0.05. More than that was not tried, and is an error. With 0,
    /// nothing changes.
    ///
    /// **This replaces no search.** Of 80 trials, each with other numbers that are up to 1 % away, walkers with tendons of 0.10 pass 8 % with
    /// the rule and 1 % without it. With stiff tendons they pass 29 %.
    pub fn for_tendons(&self, achilles: f64, others: f64) -> Result<Self, Error> {
        if !((0.0..=0.12).contains(&achilles) && (0.0..=0.05).contains(&others)) {
            return Err(Error::Input(format!(
                "there is no rule for tendons that stretch by {achilles} and {others}"
            )));
        }
        let mut numbers = *self;
        numbers.0[SOLEUS] *= 1.0 - 0.25 * achilles.sqrt();
        numbers.0[TOES] *= 1.0 + 140.0 * others * others;
        Ok(numbers)
    }

    /// Puts the person into the pose at the start.
    fn pose(&self, world: &mut World) -> Result<(), Error> {
        // Each number is so many times `spread` degrees away from `middle`.
        let start = &self.0[51..];
        let angle = |i: usize, spread: f64, middle: f64| {
            start[i] * spread * PI / 180.0 + middle * PI / 180.0
        };
        for (name, value) in [
            ("pelvis_tilt", angle(0, 1.0, -16.0)),
            ("hip_flexion_r", angle(1, 5.0, -15.0)),
            ("hip_flexion_l", angle(2, 5.0, 20.0)),
            ("knee_angle_r", angle(3, 5.0, -30.0)),
            ("knee_angle_l", angle(4, 5.0, -10.0)),
            ("ankle_angle_r", angle(5, 5.0, -5.0)),
            ("ankle_angle_l", angle(6, 5.0, -8.0)),
        ] {
            world.set_position(world.joint(name)?, value);
        }
        world.set_speed(world.joint("pelvis_tx")?, start[7] * 0.1 + 1.4);
        Ok(())
    }

    /// How active each muscle is at the start, from 0 to 1.
    fn activations(&self) -> PerSide<[f64; 11]> {
        let mut active = PerSide::new(|_| [0.01; 11]);
        for (side, numbers) in Side::BOTH.into_iter().zip(self.0[59..].as_chunks::<9>().0) {
            for (muscle, number) in AT_START.into_iter().zip(numbers) {
                active[side][muscle as usize] = (number * 0.01).clamp(0.0, 1.0);
            }
        }
        active
    }
}

/// What the exoskeleton adds to a leg. The numbers are for one side.
///
/// The motor is the one of [`outrigger::motor`]: it needs some ms for a new torque, and gets weaker when it is warm. Without a
/// rotor it is a perfect one that does at once what it was told to, and only has the friction without a load. That is how it was until December 2026, and some
/// walkers learned to walk with that.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Device {
    /// kg on the shank, at the ankle: motor, its board and a bracket. A guess.
    pub motor: f64,
    /// kg on the shank. A guess.
    pub cuff: f64,
    /// kg on the foot. A guess.
    pub foot: f64,
    /// The highest torque in N·m. That of the `CubeMars` AK80-8.
    pub strongest: f64,
    /// N·m of friction in motor and gears without a load. From its datasheet, like the next two, see [`outrigger_ankle::MOTOR`].
    pub drag: f64,
    /// More friction for each N·m that the motor makes.
    pub rubs: f64,
    /// The inertia of the rotor as felt at the ankle, in kg·m².
    pub rotor: f64,
    /// s from a reading until the motor pushes. A guess.
    pub delay: f64,
    /// What the left leg's device has of the right one's weight and friction. 0 is a device for one leg.
    pub left: f64,
}

impl Default for Device {
    fn default() -> Self {
        Self {
            motor: 0.75,
            cuff: 0.25,
            foot: 0.5,
            strongest: 25.0,
            drag: MOTOR.sticks,
            rubs: MOTOR.rubs,
            rotor: MOTOR.inertia(),
            delay: 0.004,
            left: 1.0,
        }
    }
}

impl Device {
    /// What MyoAssist's tutorial has on both legs. The walker `tutorial` was found with it.
    pub const TUTORIAL: Self = Self {
        motor: 0.325,
        cuff: 0.09,
        foot: 0.75,
        strongest: 25.0,
        drag: 0.0,
        rubs: 0.0,
        rotor: 0.0,
        delay: 0.004,
        left: 1.0,
    };

    /// A device that is `share` of the way from this one to the other.
    #[must_use]
    pub fn between(&self, other: &Self, share: f64) -> Self {
        let mix = |a: f64, b: f64| a + (b - a) * share;
        Self {
            motor: mix(self.motor, other.motor),
            cuff: mix(self.cuff, other.cuff),
            foot: mix(self.foot, other.foot),
            strongest: mix(self.strongest, other.strongest),
            drag: mix(self.drag, other.drag),
            rubs: mix(self.rubs, other.rubs),
            rotor: mix(self.rotor, other.rotor),
            delay: mix(self.delay, other.delay),
            left: mix(self.left, other.left),
        }
    }

    /// The motor of a leg that has `carries` of the device, or `None` for a perfect one. `drag` is its friction without a load, in N·m.
    fn drive(&self, drag: f64, carries: f64, [air, winding, housing]: [f64; 3]) -> Option<Motor> {
        let build = Build {
            sticks: drag * carries,
            rubs: self.rubs * carries,
            ..MOTOR
        };
        (self.rotor > 0.0).then(|| Motor::new(build, air).warmed(winding, housing))
    }

    /// Puts it on both legs, in place of the tutorial's.
    fn put_on(&self, blueprint: &mut Blueprint, cuffed: bool) -> Result<(), Error> {
        let sizes = [
            self.motor,
            self.cuff,
            self.foot,
            self.strongest,
            self.drag,
            self.rubs,
            self.rotor,
            self.delay,
            self.left,
        ];
        if !sizes.iter().all(|size| size.is_finite() && *size >= 0.0) {
            return Err(Error::Input(format!(
                "no number of a device can be negative or infinite: {self:?}"
            )));
        }
        for side in Side::BOTH {
            let (letter, carries) = match side {
                Side::Right => ('r', 1.0),
                Side::Left => ('l', self.left),
            };
            for (part, mass) in [
                ("actuator", self.motor),
                ("shin_cuff", self.cuff),
                ("foot_attachment", self.foot),
            ] {
                let body = blueprint.body(&format!("Tutorial_L1_{part}_{letter}"))?.0;
                let model = blueprint.model_mut();
                // MuJoCo does not allow exactly nothing.
                let share = (mass * carries).max(1e-3) / model.body_mass()[body];
                model.body_mass_mut()[body] *= share;
                for inertia in &mut model.body_inertia_mut()[body] {
                    *inertia *= share;
                }
            }
            let ankle = blueprint.joint(&format!("ankle_angle_{letter}"))?;
            // A cuff has the friction and the rotor of the motor in it.
            let carries = if cuffed { 0.0 } else { carries };
            let model = blueprint.model_mut();
            model.dof_frictionloss_mut()[ankle.speed] += self.drag * carries;
            model.dof_armature_mut()[ankle.speed] += self.rotor * carries;
            // The tutorial's motors only push the toes down. A motor that drives the ankle directly can lift them, too.
            let motor = blueprint.actuator(motor_name(side))?.0;
            let model = blueprint.model_mut();
            // The walker itself keeps to the highest torque. A rotor that hits the cuff can push harder for a moment.
            let spare = if cuffed { 20.0 } else { 1.0 };
            let most = spare * self.strongest / model.actuator_gainprm()[motor][0];
            model.actuator_ctrlrange_mut()[motor] = [-most, most];
        }
        Ok(())
    }
}

const fn motor_name(side: Side) -> &'static str {
    match side {
        Side::Right => "Exo_R",
        Side::Left => "Exo_L",
    }
}

/// Somebody pushes the person at the pelvis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Push {
    /// When it begins, in s since the start.
    pub time: f64,
    /// How hard, in N. Forward is positive.
    pub force: f64,
    /// For how long, in s.
    pub seconds: f64,
}

/// How a person walks, apart from the reflexes.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Settings {
    /// What the person wears.
    pub device: Device,
    /// What is between the motor and the leg. Without one, the motor sits right on the joint. With one, the drag is that of the cuff, and not that
    /// of the device. More than 1000 N·m/rad is an error, because the foot would shake at steps of 2 ms.
    pub cuff: Option<Cuff>,
    /// How steep it is, in rad. Uphill is positive. See [`Ground::slope`] for a floor that is really tilted.
    ///
    /// Gravity is tilted instead of the floor. So heights, and the lean that the nerves feel, are measured from the floor and not from upright.
    /// [`plumb`](Self::plumb) puts the lean right.
    pub slope: f64,
    /// Whether the nerves feel the lean of the trunk against true upright if gravity is tilted, as the inner ear does.
    ///
    /// Without it, they feel it against the floor, as in MyoAssist: uphill, somebody who stands upright seems to lean forward by the slope. It
    /// also moves where the leg should land, which is measured from upright. It changes nothing if gravity is not tilted, and
    /// [`Ground::slope`] does not need it.
    pub plumb: bool,
    /// How much the nerves feel of how fast the trunk leans over, from 0 to 1.
    ///
    /// MyoAssist reads the turning about the wrong axis, which is always 0 in a plane. So its walkers never had this reflex, and 0 is right for
    /// them. A walker needs to be tuned with it, with `tune --balance yes`.
    pub balance: f64,
    /// How often the reflexes answer, and how late. A walker needs to be tuned with it.
    pub nerves: Nerves,
    /// A push, if there is one.
    pub push: Option<Push>,
    /// How much faster the walk begins than the numbers of the walker say, in m/s.
    pub faster: f64,
    /// Where the noise of the sensors begins. The same number gives the same walk.
    pub seed: u64,
    /// Drop foot on the right leg, from [`DROPS`] on: the muscle on the shin only gets this share of what the nerves send. The muscle itself stays strong,
    /// as after a damaged nerve at the start.
    pub drop_foot: Option<f64>,
    /// How warm the air is, and winding and housing of the motors at the start, in °C. 25 °C if nothing else is said.
    pub warm: Option<[f64; 3]>,
}

/// What a leg did in one step of the physics.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Leg {
    /// Angle of the ankle in rad. Toes up is positive.
    pub ankle: f64,
    /// How fast that changes, in rad/s.
    pub ankle_rate: f64,
    /// How hard the floor pushes against the foot, in N.
    pub load: f64,
    /// What the motor does, in N·m. Positive pushes the toes down.
    pub torque: f64,
    /// How much of that reaches the ankle, in N·m. Without a cuff, all of it, and the drag comes on top.
    pub helped: f64,
    /// What the muscles do at the ankle, in N·m. Positive pushes the toes down.
    pub own: f64,
    /// The angle of the motor in rad, toes up. Without a cuff, it is that of the ankle.
    pub encoder: f64,
    /// How hard the cuff presses on the shin and on the calf, in N·m about the ankle. See [`Worn::holds`].
    pub presses: [f64; 2],
}

/// One step of the physics.
///
/// Angles and speeds are those at `time`. If the controller does not need readings, `load` and `own` are 2 ms older, because MuJoCo works them
/// out while it steps.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Row {
    /// s since the start.
    pub time: f64,
    /// How fast the pelvis moves forward, in m/s.
    pub speed: f64,
    /// What each leg does.
    pub legs: PerSide<Leg>,
}

/// One step of the muscles, which is 20 ms.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Moment {
    /// s since the start, at its end.
    pub time: f64,
    /// The steps of the physics in it.
    pub rows: [Row; TURNS],
    /// The average of the squares of how active all muscles are, from 0 to 1.
    pub effort: f64,
    /// The same of soleus and gastrocnemius of both legs.
    pub calf: f64,
    /// Whether each heel came down.
    pub heels: PerSide<bool>,
    /// The stride of each leg that ended here, if one did. See [`crate::stride`].
    pub strides: PerSide<Option<Stride>>,
    /// Whether the person is on the floor, or leans by more than 60°.
    pub fell: bool,
}

/// A whole walk.
///
/// The averages begin 3 s after the start. If it was over before, they are those of all of it.
#[derive(Clone, Debug, PartialEq)]
pub struct Walk {
    /// All steps of the physics, 500 for each second.
    pub rows: Vec<Row>,
    /// When the person fell, in s since the start. A simulation that breaks down counts as a fall.
    pub fell: Option<f64>,
    /// How often a heel came down.
    pub footsteps: usize,
    /// The average over time of the squares of how active all muscles are, from 0 to 1.
    pub effort: f64,
    /// The same of soleus and gastrocnemius of both legs.
    pub calf: f64,
    /// How fast it went on average, in m/s.
    pub speed: f64,
    /// Every stride of each leg, the first one from its first landing to the second.
    pub strides: PerSide<Vec<Strode>>,
}

/// A stride of a [`Walk`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Strode {
    /// When it ended, in s since the start.
    pub time: f64,
    /// What the leg did.
    pub stride: Stride,
    /// The average in this time of the squares of how active the soleus and gastrocnemius of both legs were, from 0 to 1.
    pub calf: f64,
    /// By how much the reflexes of the leg were multiplied in it. 1 for somebody who does not learn.
    pub factors: Factors,
}

/// An average that is empty at first.
#[derive(Clone, Copy, Debug, Default)]
struct Average {
    sum: f64,
    count: usize,
}

impl Average {
    fn add(&mut self, value: f64) {
        self.sum += value;
        self.count += 1;
    }

    /// The average, or that of `other` if nothing was added.
    fn or(self, other: Self) -> f64 {
        let used = if self.count > 0 { self } else { other };
        used.sum / used.count.max(1) as f64
    }
}

/// Where everything of a leg is in the model.
#[derive(Clone, Copy, Debug)]
struct Parts {
    muscles: [Actuator; 11],
    /// How hard each muscle can pull, in N.
    strongest: [f64; 11],
    motor: Actuator,
    /// What the motor does at a command of 1, in N·m.
    motor_gain: f64,
    hip: Joint,
    knee: Joint,
    ankle: Joint,
    toes: Joint,
    talus: Body,
    heel_load: Sensor,
    toes_load: Sensor,
}

impl Parts {
    fn find(world: &World, side: Side, own: Option<&[(Shape, Tendon); 11]>) -> Result<Self, Error> {
        let letter = side.letter();
        let joint = |name: &str| world.joint(&format!("{name}_{letter}"));
        let load = |name: &str| world.sensor(&format!("{letter}_{name}"));
        let muscles = muscles(world, side)?;
        let motor = world.actuator(motor_name(side))?;
        Ok(Self {
            muscles,
            strongest: own.map_or_else(
                || muscles.map(|muscle| world.gains(muscle)[2]),
                |own| own.map(|(shape, _)| shape.strongest()),
            ),
            motor,
            motor_gain: world.gains(motor)[0],
            hip: joint("hip_flexion")?,
            knee: joint("knee_angle")?,
            ankle: joint("ankle_angle")?,
            toes: joint("mtp_angle")?,
            talus: world.body(&format!("talus_{letter}"))?,
            heel_load: load("foot")?,
            toes_load: load("toes")?,
        })
    }
}

/// The muscles of a leg in the order of [`Muscle::ALL`].
fn muscles(world: &World, side: Side) -> Result<[Actuator; 11], Error> {
    let mut found = [Actuator(0); 11];
    for (muscle, place) in Muscle::ALL.into_iter().zip(&mut found) {
        *place = world.actuator(&format!("{}_{}", muscle.name(), side.letter()))?;
    }
    Ok(found)
}

/// Someone who gets used to the motors while walking.
#[derive(Debug)]
struct Learner {
    adapting: Adapting,
    /// The reflexes at first. The factors go onto these.
    first: PerSide<Gains>,
}

impl Learner {
    /// After a stride, it changes the reflexes for the next one.
    fn note(&mut self, strides: &PerSide<Option<Stride>>, reflexes: &mut Reflexes) {
        for side in Side::BOTH {
            if let Some(stride) = &strides[side] {
                self.adapting.stride(side, stride);
            }
        }
        // The legs may share what they learn, so a stride of one can change both.
        for side in Side::BOTH {
            let factors = self.adapting.factors(side);
            let (first, gains) = (&self.first[side], &mut reflexes.gains_mut()[side]);
            gains.sol_force = first.sol_force * factors.calf;
            gains.gas_force = first.gas_force * factors.calf;
            gains.glu_force = first.glu_force * factors.glutes;
            gains.vas_force = first.vas_force * factors.vasti;
        }
    }
}

/// A person who walks.
///
/// After an [`Error`], the person is in a state that means nothing. Make a new one.
#[derive(Debug)]
pub struct Walker {
    world: World,
    ground: Ground,
    parts: PerSide<Parts>,
    /// The muscles, if they are not those of MuJoCo, and how strongly they are excited now.
    fibers: Option<PerSide<[Fiber; 11]>>,
    /// Muscles that pull at nothing. The nerves feel these instead, if there are any.
    felt: Option<PerSide<[Fiber; 11]>>,
    excited: Drive,
    /// Only for legs that wear a device.
    cuffs: PerSide<Option<Worn>>,
    learner: Option<Learner>,
    meters: PerSide<Meter>,
    pelvis: Body,
    balance: f64,
    /// So much of the lean over the floor is the slope and no lean, in rad.
    sloping: f64,
    forward: Joint,
    push: Option<Push>,
    reflexes: Reflexes,
    nerves: Nerves,
    /// What the nerves have not brought yet, if they are not at once.
    lines: Option<Lines>,
    aim: PerSide<Aim>,
    looking: Option<Looking>,
    sensors: Sensors,
    /// Torques in N·m that the controller already wants, but the motor does not have yet.
    waiting: PerSide<VecDeque<f64>>,
    /// `None` for perfect ones.
    motors: PerSide<Option<Motor>>,
    /// What reached the ankles in the last step, in N·m.
    helped: PerSide<f64>,
    /// See [`Settings::drop_foot`].
    drops: Option<f64>,
    strongest: f64,
    /// Whether each heel was on the floor.
    on_floor: PerSide<bool>,
    ankle_height: f64,
    /// Of the person with both devices, in kg.
    mass: f64,
}

impl Walker {
    /// A person at the start of a walk: the left foot is on the floor, and the right one swings.
    ///
    /// The floor has to be at a height of 0 there.
    pub fn new(person: &Person, numbers: &Numbers, settings: &Settings) -> Result<Self, Error> {
        if !numbers
            .0
            .iter()
            .chain(&numbers.1.numbers())
            .all(|number| number.is_finite())
        {
            return Err(Error::Input(
                "a number of the walker is not finite".to_owned(),
            ));
        }
        let push = settings
            .push
            .map_or([0.0; 3], |push| [push.time, push.force, push.seconds]);
        if !push
            .iter()
            .chain([&settings.faster])
            .all(|number| number.is_finite())
        {
            return Err(Error::Input(
                "a push or a change of the pace is not finite".to_owned(),
            ));
        }
        settings.nerves.check()?;
        if !settings.slope.is_finite() || settings.slope.abs() >= FRAC_PI_2 {
            return Err(Error::Input(format!(
                "nobody can walk on a slope of {} rad",
                settings.slope
            )));
        }
        if let Some(cuff) = settings
            .cuff
            .filter(|cuff| !(0.0..=STIFFEST_CUFF).contains(&cuff.stiffness))
        {
            return Err(Error::Input(format!(
                "a cuff can have up to {STIFFEST_CUFF} N·m/rad here, and not {}",
                cuff.stiffness
            )));
        }
        let mut blueprint = person.blueprint.clone();
        settings
            .device
            .put_on(&mut blueprint, settings.cuff.is_some())?;
        let (sin, cos) = settings.slope.sin_cos();
        let options = blueprint.model_mut().opt_mut();
        options.gravity = [-GRAVITY * sin, 0.0, -GRAVITY * cos];
        if (options.timestep - TURN).abs() > 1e-9 {
            return Err(Error::Input(format!(
                "a step of the physics has to take {TURN} s, and not {} s",
                options.timestep
            )));
        }
        let mut world = World::new(&blueprint);
        let parts = PerSide::try_new(|side| {
            Parts::find(&world, side, person.own.as_ref().map(|own| &own[side]))
        })?;

        // With all joints at 0, the feet are flat on the floor.
        world.refresh();
        let ankle_height = world.anchor(parts.right.ankle)[2] - world.lowest("calcn_r_geom_1")?;

        world.pose("walk_left")?;
        numbers.pose(&mut world)?;
        let pace = world.joint("pelvis_tx")?;
        world.set_speed(pace, world.speed(pace) + settings.faster);
        let active = numbers.activations();
        if person.own.is_none() {
            for side in Side::BOTH {
                for (muscle, active) in parts[side].muscles.into_iter().zip(active[side]) {
                    world.set_activation(muscle, active);
                }
            }
        }
        world.refresh();
        // The lowest foot just touches the floor.
        let mut lowest = f64::INFINITY;
        for name in ["r_foot", "r_toes", "l_foot", "l_toes"] {
            lowest = lowest.min(world.spot(world.site(&format!("{name}_touch"))?)[2]);
        }
        let height = world.joint("pelvis_ty")?;
        world.set_position(height, world.position(height) - lowest);
        world.refresh();

        let fibers = |of: &Option<PerSide<[(Shape, Tendon); 11]>>| {
            of.as_ref().map(|own| {
                PerSide::new(|side| {
                    std::array::from_fn(|i| {
                        let (shape, tendon) = own[side][i];
                        Fiber::new(
                            shape,
                            tendon,
                            reach(&world, parts[side].muscles[i]).length,
                            active[side][i],
                        )
                    })
                })
            })
        };
        let (fibers, felt) = (fibers(&person.own), fibers(&person.felt));
        let cuffs = settings.cuff.map_or_else(PerSide::default, |cuff| {
            PerSide::new(|side| {
                let carries = if side == Side::Right {
                    1.0
                } else {
                    settings.device.left
                };
                let cuff = Cuff {
                    rotor: cuff.rotor * carries,
                    drag: cuff.drag * carries,
                    ..cuff
                };
                (carries > 0.0).then(|| Worn::new(cuff, world.position(parts[side].ankle)))
            })
        });
        if let Some(fibers) = &fibers {
            // So that the first thing the nerves feel is a body whose muscles pull already.
            for side in Side::BOTH {
                for (muscle, fiber) in parts[side].muscles.into_iter().zip(&fibers[side]) {
                    world.command(muscle, -fiber.force());
                }
            }
            world.refresh();
        }
        let sensors = Sensors::new(&world, settings.seed)?;
        let ground = person.ground.clone();
        let floor = ground.clone();

        let motors = PerSide::new(|side| {
            let drag = settings.cuff.map_or(settings.device.drag, |cuff| cuff.drag);
            let carries = if side == Side::Right {
                1.0
            } else {
                settings.device.left
            };
            settings
                .device
                .drive(drag, carries, settings.warm.unwrap_or([25.0; 3]))
        });
        let late = (settings.device.delay / TURN).round() as usize;
        let mut walker = Self {
            pelvis: world.body("pelvis")?,
            balance: settings.balance,
            sloping: if settings.plumb { settings.slope } else { 0.0 },
            forward: world.joint("pelvis_tx")?,
            push: settings.push,
            reflexes: Reflexes::new(
                PerSide::new(|_| Gains::from_numbers(&numbers.reflexes())),
                Side::Right,
            )
            .with_lag(settings.nerves.lag()),
            nerves: settings.nerves,
            lines: Lines::new(settings.nerves),
            aim: PerSide::default(),
            looking: None,
            sensors: sensors.over(move |x| floor.height(x)),
            ground,
            fibers,
            felt,
            excited: Drive::default(),
            cuffs,
            learner: None,
            meters: PerSide::new(|_| Meter::new(world.mass() * GRAVITY)),
            waiting: PerSide::new(|_| VecDeque::from(vec![0.0; late])),
            motors,
            helped: PerSide::default(),
            strongest: settings.device.strongest,
            drops: settings.drop_foot,
            on_floor: PerSide::default(),
            ankle_height,
            mass: world.mass(),
            parts,
            world,
        };
        walker.look(numbers.1);
        Ok(walker)
    }

    /// Lets the person look where to step in this way from now on. See [`crate::look`]. All 0 is somebody who does not look.
    pub fn look(&mut self, look: Look) {
        self.looking = (!look.is_blind()).then(|| Looking::new(look));
    }

    /// Lets the person get used to the motors while walking, from stride to stride. See [`crate::adapt`].
    ///
    /// The person first learns how it is without help, for some strides. So the motors should start later, or the person has to be told with
    /// [`Adapting::used_to`].
    pub fn learn(&mut self, adapting: Adapting) {
        self.learner = Some(Learner {
            adapting,
            first: *self.reflexes.gains(),
        });
    }

    /// The same with these rates.
    pub fn learn_at(&mut self, rates: Rates) {
        self.learn(Adapting::new(rates));
    }

    /// What the person has learned: how strong the reflexes are now, compared with those at first.
    pub fn learned(&self) -> PerSide<Factors> {
        self.learner
            .as_ref()
            .map_or_else(PerSide::default, |learner| {
                PerSide::new(|side| learner.adapting.factors(side))
            })
    }

    /// The ground.
    pub fn ground(&self) -> &Ground {
        &self.ground
    }

    /// Our own muscle, if they are not those of MuJoCo.
    pub fn fiber(&self, side: Side, muscle: Muscle) -> Option<&Fiber> {
        self.fibers
            .as_ref()
            .map(|fibers| &fibers[side][muscle as usize])
    }

    /// The muscle that the nerves feel instead of [`fiber`](Self::fiber), if they feel another one. See [`Made::felt`].
    pub fn felt(&self, side: Side, muscle: Muscle) -> Option<&Fiber> {
        self.felt.as_ref().map(|felt| &felt[side][muscle as usize])
    }

    /// The cuff on a leg, if there is one.
    pub fn cuff(&self, side: Side) -> Option<&Worn> {
        self.cuffs[side].as_ref()
    }

    /// What the nerves send to this muscle now, from 0 to 1.
    pub fn excitement(&self, side: Side, muscle: Muscle) -> f64 {
        self.excited[side][muscle as usize]
    }

    /// The bones, the muscles and the floor.
    pub fn world(&self) -> &World {
        &self.world
    }

    /// The reflexes, to change how strong they are during a walk.
    pub fn reflexes_mut(&mut self) -> &mut Reflexes {
        &mut self.reflexes
    }

    /// Where the person wants to put the feet, on top of what the reflexes do. For stairs, for example.
    pub fn aim_mut(&mut self) -> &mut PerSide<Aim> {
        &mut self.aim
    }

    /// The sensors.
    pub fn sensors(&self) -> &Sensors {
        &self.sensors
    }

    /// Puts an insole with force sensors on both plates, with its rows at these places, in m in front of the ankle. See [`Sheet`].
    pub fn lie_on_plate(&mut self, seed: u64, rows: [f64; ROWS]) {
        self.sensors.sheets = PerSide {
            right: Some(Sheet::new(2 * seed, rows)),
            left: Some(Sheet::new(2 * seed + 1, rows)),
        };
    }

    /// Puts the IMUs where they sit on the ankle device, and a lidar on it. See [`Sensors::sit_on_device`].
    pub fn sit_on_device(&mut self, lidar: Lidar) {
        self.feel_pushes();
        self.sensors.sit_on_device(&self.world, lidar);
    }

    /// The sensors, to change how good they are or what ground they see.
    pub fn sensors_mut(&mut self) -> &mut Sensors {
        &mut self.sensors
    }

    /// What the sensors read while this person stands upright and still. Controllers need it to learn how the sensors are mounted.
    pub fn standing(&self) -> Result<PerSide<Readings>, Error> {
        self.sensors.standing(&self.world.blueprint())
    }

    /// How far the ankle is above the sole, in m.
    pub fn ankle_height(&self) -> f64 {
        self.ankle_height
    }

    /// How heavy the person is with both devices, in kg.
    pub fn weight(&self) -> f64 {
        self.mass
    }

    /// What the nerves feel now.
    pub fn senses(&self) -> Senses {
        let world = &self.world;
        let load = |side: Side| {
            let parts = &self.parts[side];
            (world.read(parts.heel_load) + world.read(parts.toes_load))
                / (self.mass * ROUNDED_GRAVITY)
        };
        Senses {
            lean: self.lean() - self.sloping,
            lean_rate: self.balance * self.lean_rate(),
            pelvis: world.place(self.pelvis)[0],
            pelvis_speed: world.velocity(self.pelvis)[0],
            legs: PerSide::new(|side| {
                let (parts, other) = (&self.parts[side], &self.parts[side.other()]);
                LegSenses {
                    other_ankle: world.place(other.talus)[0],
                    other_ankle_speed: world.velocity(other.talus)[0],
                    load: load(side),
                    other_load: load(side.other()),
                    hip: PI - world.position(parts.hip),
                    knee: PI + world.position(parts.knee),
                    ankle: FRAC_PI_2 - world.position(parts.ankle),
                    toes: FRAC_PI_2 - world.position(parts.toes),
                    hip_rate: -world.speed(parts.hip),
                    knee_rate: world.speed(parts.knee),
                    force: std::array::from_fn(|muscle| self.pull(side, muscle)),
                }
            }),
        }
    }

    /// How far the trunk leans forward over the floor, in rad, from -π/2 to π/2.
    fn lean(&self) -> f64 {
        let [w, x, y, z] = self.world.quaternion(self.pelvis);
        (2.0 * (w * y - z * x)).clamp(-1.0, 1.0).asin()
    }

    /// How fast that changes, in rad/s.
    fn lean_rate(&self) -> f64 {
        self.world.turning(self.pelvis)[1]
    }

    /// What the nerves tell the muscles for the next 20 ms, from 0 to 1.
    fn excite(&mut self, drive: &Drive) {
        let mut drive = *drive;
        if let Some(share) = self.drops.filter(|_| self.world.time() >= DROPS) {
            drive.right[Muscle::Ta as usize] *= share;
        }
        self.excited = drive;
        if self.fibers.is_some() {
            return;
        }
        for side in Side::BOTH {
            for (muscle, excitation) in self.parts[side].muscles.into_iter().zip(drive[side]) {
                self.world.command(muscle, excitation);
            }
        }
    }

    /// Lets our own muscles pull for the next 2 ms.
    fn contract(&mut self) {
        let Some(fibers) = &mut self.fibers else {
            return;
        };
        self.world.look();
        for side in Side::BOTH {
            for (i, fiber) in fibers[side].iter_mut().enumerate() {
                let muscle = self.parts[side].muscles[i];
                let now = reach(&self.world, muscle);
                let pull = fiber.step(self.excited[side][i], now.length, now.speed, TURN);
                self.world.command(muscle, -pull);
                if let Some(felt) = &mut self.felt {
                    felt[side][i].step(self.excited[side][i], now.length, now.speed, TURN);
                }
            }
        }
    }

    /// How hard a muscle pulls, as a share of the most that it can.
    fn pull(&self, side: Side, muscle: usize) -> f64 {
        let parts = &self.parts[side];
        if let Some(fibers) = self.felt.as_ref().or(self.fibers.as_ref()) {
            return fibers[side][muscle].force() / parts.strongest[muscle];
        }
        -self.world.force(parts.muscles[muscle]) / parts.strongest[muscle]
    }

    /// How active a muscle is, from 0 to 1.
    fn activation(&self, side: Side, muscle: usize) -> f64 {
        match &self.fibers {
            Some(fibers) => fibers[side][muscle].activation(),
            None => self.world.activation(self.parts[side].muscles[muscle]),
        }
    }

    /// Lets the motor push the ankle with this torque in N·m. Positive pushes the toes down.
    fn push(&mut self, side: Side, torque: f64) {
        let parts = &self.parts[side];
        // In the model, toes up is positive.
        self.world.command(parts.motor, -torque / parts.motor_gain);
    }

    /// Tells the sensors what the cuffs did in the last step.
    fn feel_pushes(&mut self) {
        let bare = Cuff::default();
        self.sensors.pushes = PerSide::new(|side| CuffPush {
            torque: self.helped[side],
            height: self.cuffs[side].as_ref().map_or(&bare, Worn::worn).height,
        });
    }

    /// What the sensors read now. If the controller does not need them, only the angles of the motors and the time are there.
    fn readings(&mut self, feels: bool) -> Result<PerSide<Readings>, Error> {
        let motors = PerSide::new(|side| match &self.cuffs[side] {
            Some(cuff) => cuff.angle(),
            None => self.world.position(self.parts[side].ankle),
        });
        if feels {
            self.world.peek();
            for side in Side::BOTH {
                self.sensors.frames[side] = self.cuffs[side]
                    .as_ref()
                    .filter(|cuff| cuff.worn().carries_imu)
                    .map(|cuff| Frame {
                        lean: self.world.position(self.parts[side].ankle) - cuff.angle(),
                        rate: self.world.speed(self.parts[side].ankle) - cuff.rate(),
                        faster: 0.0,
                    });
            }
            self.feel_pushes();
            return self.sensors.read(&self.world, motors, TURN);
        }
        Ok(PerSide::new(|side| Readings {
            foot: [0.0; 6],
            shank: [0.0; 6],
            insole: [0.0; 8],
            encoder: motors[side],
            distance: None,
            seconds: TURN,
        }))
    }

    /// Walks on for 20 ms.
    pub fn step(&mut self, exo: &mut (impl Exo + ?Sized)) -> Result<Moment, Error> {
        let moment = self.go(None, exo)?;
        if let Some(learner) = &mut self.learner {
            learner.note(&moment.strides, &mut self.reflexes);
        }
        Ok(moment)
    }

    /// Goes on for 20 ms with muscles that something else than the reflexes excites. The reflexes do not notice that this time passes.
    pub fn step_with(
        &mut self,
        drive: &Drive,
        exo: &mut (impl Exo + ?Sized),
    ) -> Result<Moment, Error> {
        self.go(Some(drive), exo)
    }

    /// The reflexes answer to what there is to feel now.
    fn answer(&mut self) -> Drive {
        let mut senses = self.senses();
        if let Some(lines) = &mut self.lines {
            senses = lines.feel(senses);
        }
        match &mut self.looking {
            Some(looking) => looking.step(&mut self.reflexes, &senses, &self.aim, &self.ground),
            None => self.reflexes.step(&senses, &self.aim),
        }
    }

    /// Goes on for 20 ms, with this drive or with that of the reflexes.
    fn go(
        &mut self,
        given: Option<&Drive>,
        exo: &mut (impl Exo + ?Sized),
    ) -> Result<Moment, Error> {
        let mut rows = [Row::default(); TURNS];
        let mut drive = given.copied().unwrap_or_default();
        for (i, row) in rows.iter_mut().enumerate() {
            let answers = given.is_none() && i % self.nerves.every == 0;
            if answers {
                // Forces and loads stay those of the last step, in each of these answers.
                self.world.look();
                drive = self.answer();
            }
            match &mut self.lines {
                Some(lines) if given.is_none() => {
                    let arrived = lines.tell(drive);
                    self.excite(&arrived);
                }
                _ if answers || i == 0 => self.excite(&drive),
                _ => {}
            }
            *row = self.turn(exo)?;
        }
        if self.nerves.every == TURNS {
            self.world.refresh();
        } else {
            // Half as much work, and then no answer feels newer forces than the others.
            self.world.look();
        }
        let (mut all, mut calf) = (Average::default(), Average::default());
        for side in Side::BOTH {
            for muscle in Muscle::ALL {
                let active = self.activation(side, muscle as usize).powi(2);
                all.add(active);
                if matches!(muscle, Muscle::Sol | Muscle::Gas) {
                    calf.add(active);
                }
            }
        }
        let on_floor = PerSide::new(|side| {
            self.world.read(self.parts[side].heel_load) > TOUCH * (self.mass * ROUNDED_GRAVITY)
        });
        let before = std::mem::replace(&mut self.on_floor, on_floor);
        let heels = PerSide::new(|side| on_floor[side] && !before[side]);
        let mut strides = PerSide::default();
        for side in Side::BOTH {
            for row in &rows {
                let over = self.meters[side].note(&row.legs[side], all.or(all), TURN);
                strides[side] = over.or(strides[side]);
            }
        }
        // From the lowest ground under the feet and the pelvis. Halfway up a step, the pelvis is over the edge before the last foot has followed.
        let ground = [self.pelvis, self.parts.right.talus, self.parts.left.talus]
            .map(|body| self.ground.height(self.world.place(body)[0]))
            .into_iter()
            .fold(f64::INFINITY, f64::min);
        let height = self.world.place(self.pelvis)[2] - ground;
        Ok(Moment {
            time: self.world.time(),
            rows,
            effort: all.or(all),
            calf: calf.or(calf),
            heels,
            strides,
            fell: height < FALLEN || self.lean().abs() > FRAC_PI_3,
        })
    }

    /// One step of the physics, with a new torque for each motor.
    fn turn(&mut self, exo: &mut (impl Exo + ?Sized)) -> Result<Row, Error> {
        let readings = self.readings(exo.feels())?;
        let mut row = Row {
            time: self.world.time(),
            speed: self.world.speed(self.forward),
            legs: PerSide::default(),
        };
        for side in Side::BOTH {
            if let Some(on_bar) = self.sensors.on_bar(side) {
                exo.touch(side, on_bar);
            }
            if let Some(cells) = self.sensors.cells(side) {
                exo.press(side, cells);
            }
            let wanted = exo.torque(side, &readings[side]);
            if let Some(picture) = self.sensors.picture(side) {
                exo.see(side, &picture.points, picture.old);
            }
            if !wanted.is_finite() {
                return Err(Error::Input(format!(
                    "the controller wants a torque of {wanted} N·m"
                )));
            }
            let waiting = &mut self.waiting[side];
            waiting.push_back(wanted);
            let mut torque = waiting
                .pop_front()
                .unwrap_or(0.0)
                .clamp(-self.strongest, self.strongest);
            let parts = &self.parts[side];
            let (ankle, rate) = (
                self.world.position(parts.ankle),
                self.world.speed(parts.ankle),
            );
            if let Some(motor) = &mut self.motors[side] {
                let turns = self.cuffs[side].as_ref().map_or(rate, Worn::rate);
                // The torque pushes the toes down, and the angle grows when they go up.
                let current = motor.build().current_for(torque);
                let step = |current| motor.step(current, -turns, Elapsed::seconds(TURN));
                let Some(pushed) = current.and_then(step) else {
                    return Err(Error::Input(format!("no motor turns with {turns} rad/s")));
                };
                torque = pushed.torque;
                if (self.world.time() / THERMISTOR).fract() < TURN / THERMISTOR {
                    exo.warm(side, pushed.winding);
                }
                match &mut self.cuffs[side] {
                    Some(cuff) => cuff.hold(pushed.drag),
                    None => self.world.hold(parts.ankle, pushed.drag),
                }
            }
            // The muscles right under the cuff.
            let shin = self.activation(side, Muscle::Ta as usize);
            let calf = f64::midpoint(
                self.activation(side, Muscle::Gas as usize),
                self.activation(side, Muscle::Sol as usize),
            );
            let (helped, encoder, presses) = match &mut self.cuffs[side] {
                Some(cuff) => {
                    // Where the encoder was when the controller read it.
                    let encoder = cuff.angle();
                    cuff.tense(shin, calf);
                    (cuff.step(torque, ankle, rate, TURN), encoder, cuff.holds())
                }
                None => (torque, ankle, [0.0; 2]),
            };
            row.legs[side] = Leg {
                ankle: self.world.position(parts.ankle),
                ankle_rate: self.world.speed(parts.ankle),
                load: self.world.read(parts.heel_load) + self.world.read(parts.toes_load),
                torque,
                helped,
                encoder,
                presses,
                own: self.world.force(parts.motor) - self.world.actuated(parts.ankle),
            };
            self.helped[side] = helped;
            self.push(side, helped);
        }
        if let Some(push) = self.push {
            let now = self.world.time() - push.time + TURN / 2.0;
            let force = if (0.0..push.seconds).contains(&now) {
                push.force
            } else {
                0.0
            };
            self.world.push(self.forward, force);
        }
        self.contract();
        self.world.step()?;
        Ok(row)
    }

    /// Walks on for so many seconds, or until the person falls.
    pub fn walk(&mut self, exo: &mut (impl Exo + ?Sized), seconds: f64) -> Result<Walk, Error> {
        if !seconds.is_finite() || seconds < 0.0 {
            return Err(Error::Input(format!("nobody can walk for {seconds} s")));
        }
        let steps = (seconds / STEP).round() as usize;
        let mut rows = Vec::with_capacity(steps.min(100_000) * TURNS);
        let (mut fell, mut footsteps) = (None, 0);
        // Each one for all of the walk, and for what comes after the start.
        let [mut effort, mut calf, mut speed] = [[Average::default(); 2]; 3];
        let mut strides = PerSide::<Vec<Strode>>::default();
        let mut calves = PerSide::<Average>::default();
        for _ in 0..steps {
            let factors = self.learned();
            let moment = match self.step(exo) {
                Ok(moment) => moment,
                Err(Error::BrokeDown { time }) => {
                    fell = Some(time);
                    break;
                }
                Err(other) => return Err(other),
            };
            for row in &moment.rows {
                speed[0].add(row.speed);
                if row.time > SETTLED {
                    speed[1].add(row.speed);
                }
            }
            effort[0].add(moment.effort);
            calf[0].add(moment.calf);
            // The first step that begins after the start.
            if moment.rows[0].time > SETTLED - TURN / 2.0 {
                effort[1].add(moment.effort);
                calf[1].add(moment.calf);
            }
            for side in Side::BOTH {
                if let Some(stride) = moment.strides[side] {
                    let calf = std::mem::take(&mut calves[side]);
                    strides[side].push(Strode {
                        time: moment.time,
                        stride,
                        calf: calf.or(calf),
                        factors: factors[side],
                    });
                }
                calves[side].add(moment.calf);
            }
            rows.extend(moment.rows);
            footsteps += usize::from(moment.heels.right || moment.heels.left);
            if moment.fell {
                fell = Some(moment.time);
                break;
            }
        }
        Ok(Walk {
            rows,
            fell,
            footsteps,
            effort: effort[1].or(effort[0]),
            calf: calf[1].or(calf[0]),
            speed: speed[1].or(speed[0]),
            strides,
        })
    }
}
