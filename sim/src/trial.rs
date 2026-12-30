//! Trials that tell how sturdy a walker is: pushes, slopes, bumps and long walks. And where it can walk: steps, stairs and ramps.
//!
//! One walk on level ground says little, because a tiny change can end it. So a walker has to pass many different ones. They are made up from a
//! number, and the same number gives the same trials. **Search with some numbers, and judge with others,** or the result is only good at the trials that
//! it has seen.

use crate::ground::Ground;
use crate::setup::{Place, Setup};
use crate::walker::{Muscles, Numbers, Person, Push, Walk};
use crate::world::Error;

/// What makes a trial hard.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// A push forward or backward against the pelvis, for 0.1 s.
    Push,
    /// Uphill or downhill, by tilting gravity.
    Slope,
    /// Low steps at uneven distances.
    Bumps,
    /// Nothing but a long walk that begins a little faster or slower.
    Long,
    /// One step up.
    StepUp,
    /// One step down.
    StepDown,
    /// Eight stairs up, as deep as the setup says.
    StairsUp,
    /// Eight stairs down, as deep as the setup says.
    StairsDown,
    /// A ramp up, which one can see. It is much steeper than a [`Slope`](Self::Slope).
    RampUp,
    /// A ramp down.
    RampDown,
}

impl Kind {
    /// Those that tell how sturdy somebody is on ground that is nearly level.
    pub const ALL: [Self; 4] = [Self::Push, Self::Slope, Self::Bumps, Self::Long];
    /// Those that tell where somebody can walk.
    pub const GROUND: [Self; 7] = [
        Self::StepUp,
        Self::StepDown,
        Self::StairsUp,
        Self::StairsDown,
        Self::RampUp,
        Self::RampDown,
        Self::Bumps,
    ];
    /// Those that go up, for a search that only changes how somebody climbs.
    pub const UP: [Self; 3] = [Self::StepUp, Self::StairsUp, Self::RampUp];
    /// Those that go down.
    pub const DOWN: [Self; 3] = [Self::StepDown, Self::StairsDown, Self::RampDown];

    /// Its name.
    pub const fn name(self) -> &'static str {
        match self {
            Self::Push => "push",
            Self::Slope => "slope",
            Self::Bumps => "bumps",
            Self::Long => "long",
            Self::StepUp => "step up",
            Self::StepDown => "step down",
            Self::StairsUp => "stairs up",
            Self::StairsDown => "stairs down",
            Self::RampUp => "ramp up",
            Self::RampDown => "ramp down",
        }
    }
}

impl Kind {
    /// Whether it is about steps or stairs.
    pub const fn is_steps(self) -> bool {
        matches!(
            self,
            Self::StepUp | Self::StepDown | Self::StairsUp | Self::StairsDown
        )
    }

    /// Whether somebody has to get to another place, and not only to stay up.
    pub const fn is_way(self) -> bool {
        self.is_steps() || matches!(self, Self::RampUp | Self::RampDown)
    }
}

/// One walk that a walker has to get through.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Trial {
    /// What makes it hard.
    pub kind: Kind,
    /// How hard: N·s for a push, positive forward; rad for a slope; m for bumps, steps and stairs, always positive; m/s for how much faster a long walk begins.
    pub size: f64,
    /// When a push begins, in s. For steps and stairs, how many m of level ground come before them.
    pub time: f64,
    /// Which bumps.
    pub seed: u64,
    /// How long the walk is, in s.
    pub seconds: f64,
}

/// How a [`Trial`] went.
#[derive(Clone, Debug)]
pub struct Outcome {
    /// Whether the person got through it: did not fall, and got to the end if it is a way: 2 m behind the last edge of steps, or 8 m up or down a ramp.
    pub passed: bool,
    /// How much of it the person got through, from 0 to 1.
    pub share: f64,
    /// The walk.
    pub walk: Walk,
}

/// The hardest trials: 30 N·s, 3°, 3 cm, 0.1 m/s, steps and stairs of 15 cm, and ramps of 12°.
const HARDEST: [f64; 10] = [
    30.0, 0.052_36, 0.03, 0.1, 0.15, 0.15, 0.15, 0.15, 0.209_44, 0.209_44,
];

/// Random numbers from 0 to 1 (splitmix64).
struct Dice(u64);

impl Dice {
    fn throw(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut x = self.0;
        x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((x ^ (x >> 31)) >> 11) as f64 / (1_u64 << 53) as f64
    }
}

impl Trial {
    /// Makes one up. `hard` is from 0 to 1, where 1 is as hard as the hardest of the [`exam`].
    fn made_up(kind: Kind, hard: f64, dice: &mut Dice) -> Self {
        let sign = if dice.throw() < 0.5 { -1.0 } else { 1.0 };
        let most = HARDEST[kind as usize];
        Self {
            kind,
            size: if kind.is_steps() {
                // Lower ones cannot be made.
                (most * hard).max(0.01)
            } else if kind == Kind::Bumps || kind.is_way() {
                most * hard
            } else {
                sign * most * hard
            },
            // Anywhere in a stride, after the first steps.
            time: if kind.is_way() { 4.0 } else { 5.0 } + 1.2 * dice.throw(),
            seed: (dice.throw() * 1e9) as u64,
            seconds: if kind == Kind::Long { 40.0 } else { 15.0 },
        }
    }

    /// What it does to a setup.
    pub fn put_into(&self, setup: &mut Setup) {
        setup.seconds = self.seconds;
        match self.kind {
            Kind::Push => {
                setup.settings.push = Some(Push {
                    time: self.time,
                    force: self.size / 0.1,
                    seconds: 0.1,
                });
            }
            Kind::Slope => setup.settings.slope += self.size,
            Kind::Bumps => setup.place = Place::Uneven(self.size.max(0.001), self.seed),
            Kind::Long => setup.settings.faster += self.size,
            Kind::StepUp => setup.place = Place::Step(self.size),
            Kind::StepDown => setup.place = Place::Step(-self.size),
            Kind::StairsUp => setup.place = Place::Stairs(self.size),
            Kind::StairsDown => setup.place = Place::Stairs(-self.size),
            Kind::RampUp => setup.place = Place::Slope(self.size),
            Kind::RampDown => setup.place = Place::Slope(-self.size),
        }
        if self.kind.is_way() {
            setup.run_up = self.time;
        }
    }

    /// The body on the ground of this trial, or nothing if it is level. It takes as long to make as walking for a second, so whoever needs it more than
    /// once should keep it for [`outcome`](Self::outcome).
    pub fn person(&self, setup: &Setup) -> Result<Option<Person>, Error> {
        if self.kind != Kind::Bumps && !self.kind.is_way() {
            return Ok(None);
        }
        let mut setup = setup.clone();
        self.put_into(&mut setup);
        setup.person().map(Some)
    }

    /// Lets somebody walk through it, and says how it went. `person` is the body on this ground.
    pub fn outcome(
        &self,
        setup: &Setup,
        numbers: &Numbers,
        person: &Person,
    ) -> Result<Outcome, Error> {
        let mut setup = setup.clone();
        self.put_into(&mut setup);
        let (walk, walker) = setup.walk(person, numbers, None)?;
        if !self.kind.is_way() {
            let share = walk.fell.map_or(1.0, |time| (time / self.seconds).min(1.0));
            return Ok(Outcome {
                passed: walk.fell.is_none(),
                share,
                walk,
            });
        }
        // From one step in front of it to 2 m behind the last edge, or to 8 m on the ramp, which is most of it.
        let goal = if self.kind.is_steps() {
            setup.last_edge() + 2.0
        } else {
            setup.run_up + 8.0
        };
        let (from, to) = (self.time - 0.7, goal);
        let share = ((walker.senses().pelvis - from) / (to - from)).clamp(0.0, 1.0);
        Ok(Outcome {
            passed: walk.fell.is_none() && share >= 1.0,
            share,
            walk,
        })
    }

    /// Lets somebody walk through it. A walk that cannot even begin counts as a fall at once.
    pub fn walk(&self, setup: &Setup, numbers: &Numbers, level: &Person) -> Result<Walk, Error> {
        let mut setup = setup.clone();
        self.put_into(&mut setup);
        // Only bumps need another ground.
        if self.kind == Kind::Bumps {
            let ground = Ground::uneven(self.seed, self.size.max(0.001))?;
            setup.walk(&Person::new(ground, setup.muscles)?, numbers, None)
        } else {
            setup.walk(level, numbers, None)
        }
        .map(|(walk, _)| walk)
    }
}

/// The trials that everybody is judged by: for each [`Kind`], 5 grades from a fifth of the hardest up to the hardest, with `each` trials.
///
/// Judge with a `seed` that no search has used. By agreement, searches use those below 1000.
pub fn exam(seed: u64, each: usize) -> Vec<Trial> {
    exam_of(&Kind::ALL, seed, each)
}

/// The same with these kinds, such as [`Kind::GROUND`].
pub fn exam_of(kinds: &[Kind], seed: u64, each: usize) -> Vec<Trial> {
    let mut dice = Dice(seed ^ 0x5EED);
    let mut all = Vec::with_capacity(5 * kinds.len() * each);
    for &kind in kinds {
        for grade in 1..=5 {
            for _ in 0..each {
                all.push(Trial::made_up(kind, f64::from(grade) / 5.0, &mut dice));
            }
        }
    }
    all
}

/// `count` trials for a round of a search, with all of `kinds` in turn. `hard` says how hard each kind may be at most, from 0 to 1.
pub fn lesson(kinds: &[Kind], seed: u64, count: usize, hard: impl Fn(Kind) -> f64) -> Vec<Trial> {
    let mut dice = Dice(seed ^ 0x1E55_0415);
    (0..count)
        .map(|i| {
            let kind = kinds[i % kinds.len()];
            let hard = hard(kind) * (0.3 + 0.7 * dice.throw());
            let mut trial = Trial::made_up(kind, hard, &mut dice);
            // Shorter than in the exam, because a search needs many. Most falls come within 5 s after what caused them.
            trial.time -= if kind.is_way() { 1.0 } else { 2.5 };
            trial.seconds = match kind {
                Kind::Push => 9.0,
                Kind::Slope | Kind::Bumps | Kind::StepUp | Kind::StepDown => 10.0,
                Kind::StairsUp | Kind::StairsDown | Kind::RampUp | Kind::RampDown => 12.0,
                Kind::Long => 14.0,
            };
            trial
        })
        .collect()
}

/// The same reflexes, start and activations, each number changed by chance by up to this share. The same `seed` gives the same ones.
pub fn shaken(numbers: &Numbers, share: f64, seed: u64) -> Numbers {
    let mut numbers = *numbers;
    let mut dice = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15);
    for number in &mut numbers.0 {
        // xorshift
        dice ^= dice << 13;
        dice ^= dice >> 7;
        dice ^= dice << 17;
        let chance = (dice >> 11) as f64 / (1_u64 << 53) as f64;
        *number *= 1.0 + share * (2.0 * chance - 1.0);
    }
    numbers
}

/// The muscles that a change has to work with: those of MuJoCo, and tendons that stretch less, as much as usual, and more.
pub const MODELS: [(&str, Muscles); 4] = [
    ("stiff", Muscles::MuJoCo),
    (
        "elastic 0.08",
        Muscles::Elastic {
            achilles: 0.08,
            others: 0.049,
        },
    ),
    ("elastic 0.10", Muscles::ELASTIC),
    (
        "elastic 0.12",
        Muscles::Elastic {
            achilles: 0.12,
            others: 0.049,
        },
    ),
];
