//! Looking where to step.
//!
//! The [reflexes](crate::reflex) are blind. A person who comes to a curb sees it, lifts the foot higher, makes the last steps a little longer or
//! shorter, and pushes harder. [`Look`] does that with a few numbers, and [`Looking`] remembers where the feet are.
//!
//! # How it works
//!
//! 1. A foot that swings will come down one usual step in front of the other one. The usual step is learned from those before.
//! 2. That gives two heights. **Over** is how far the foot has to be lifted on its way. **Rise** is how much higher the foot stands then than the
//!    other one, and it is negative on the way down.
//! 3. Each number of a [`Look`] says how much something changes for every 10 cm of one of them: a target of the leg that swings, or how strongly
//!    a muscle of the leg that stands answers to its own force.
//! 4. If the foot would come down on an edge, the leg aims for the closest place where all of it fits. If that will happen up to two steps
//!    later, each step until then does its share.
//!
//! 5. A gait for level ground does not climb. So everything that the reflexes go by shifts with the **grade**: how much higher the ground is
//!    about one step ahead than half a step behind. Uphill and downhill have 51 numbers each.
//!
//! It never moves the body itself. All that it can do is change what the reflexes aim for and how strongly they answer.
//!
//! # What does not work
//!
//! - `walkers/ground.txt` gets up and down most ramps of 2.4°, and hardly any steeper than 5°. It falls on stairs, even on very low ones.
//! - It hardly aims its feet. The number for that stayed small, and larger ones by hand did not help.
//! - A floor that is tilted as a whole does not look steep.
//! - It sees the ground perfectly, and at once. People look about two steps ahead, and make errors.
//! - `walkers/looks.txt` gets over most single steps of up to 5 cm upwards and 2 cm downwards. It falls on stairs and on steps of 10 cm.
//! - The numbers were found by hand and by a search. That they are like those of people is not shown.
//! - Most falls come one to three steps behind the edge, because the trunk swings and the reflexes do not catch it. Looking does not help there.
//! - It thinks that feet are as long as those of the model.
//! - Where no foothold is long enough for the foot, it takes the middle.

use crate::ground::Ground;
use crate::reflex::{Aim, Gains, Reflexes, Senses};
use crate::{PerSide, Side};

/// How far the heel is behind the ankle, in m, with a little to spare.
const HEEL: f64 = 0.06;
/// How far the tips of the toes are in front of the ankle, in m, with a little to spare.
const TOES: f64 = 0.21;
/// How long a step is before the first one was seen, in m.
const STEP: f64 = 0.7;
/// How many steps it plans.
const STEPS: usize = 3;
/// The heights count per so many m.
const PER: f64 = 0.1;
/// Higher than this, in m, nothing changes any more.
const HIGHEST: f64 = 0.3;
/// The grade is measured from so far behind the pelvis to so far in front of it, in m. Together, that is one stride.
const BEHIND: f64 = 0.5;
const AHEAD: f64 = 0.9;
/// The grade counts per so much: 0.1 is 10 cm for each m.
const STEEP: f64 = 0.1;
/// Steeper than this, nothing changes any more. It is 31°, as steep as stairs in a house.
const STEEPEST: f64 = 0.6;
/// The targets never move further than this, in rad.
const MOST: Aim = Aim {
    leg: 0.5,
    knee: 0.9,
    ankle: 0.6,
};

/// How a person answers to edges on the ground. All 0 is somebody who does not look.
///
/// Each number is for 10 cm. Those for targets are in rad, and as in [`Aim`], negative ones reach further, bend more and lift the toes. The
/// others are shares: 0.5 makes an answer half as strong again.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Look {
    /// Over: where the leg should land.
    pub over_leg: f64,
    /// Over: how far the knee bends in swing.
    pub over_knee: f64,
    /// Over: how high the toes get lifted.
    pub over_ankle: f64,
    /// Over: how strongly the hip pulls the leg forward.
    pub over_hip: f64,
    /// What happens for each 10 cm that a foot stands higher than the other one.
    pub up: Change,
    /// What happens for each 10 cm that it stands lower.
    pub down: Change,
    /// How much further back the leg should land, in rad, for each 10 cm that the foot would come down too far in front.
    pub place: f64,
    /// What gets added to the 51 numbers of the reflexes for each 10 % of grade uphill, in the order of [`Gains::from_numbers`].
    pub uphill: [f64; 51],
    /// The same downhill.
    pub downhill: [f64; 51],
}

impl Default for Look {
    fn default() -> Self {
        Self::from_numbers(&[0.0; Self::COUNT])
    }
}

/// The part of a [`Look`] that is for one direction, up or down.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Change {
    /// Where the leg that swings there should land, in rad.
    pub leg: f64,
    /// How straight the knee is when it lands there, in rad.
    pub landing: f64,
    /// Where its toes should be when it lands there, in rad.
    pub toes: f64,
    /// How far the trunk leans forward while one foot is higher, in rad.
    pub lean: f64,
    /// How strongly the gluteus of the leg that stands there answers to its force.
    pub glu: f64,
    /// The same for the vasti.
    pub vas: f64,
    /// How strongly the calf of the other leg pushes while this one swings there.
    pub push: f64,
}

impl Change {
    const COUNT: usize = 7;

    const fn numbers(&self) -> [f64; Self::COUNT] {
        [
            self.leg,
            self.landing,
            self.toes,
            self.lean,
            self.glu,
            self.vas,
            self.push,
        ]
    }

    const fn from_numbers([leg, landing, toes, lean, glu, vas, push]: [f64; Self::COUNT]) -> Self {
        Self {
            leg,
            landing,
            toes,
            lean,
            glu,
            vas,
            push,
        }
    }
}

impl Look {
    /// How many numbers it has.
    pub const COUNT: usize = Self::EDGES + 2 * 51;
    /// How many of them are about edges. They come first, and files with only these work too.
    pub const EDGES: usize = 5 + 2 * Change::COUNT;

    /// All of them, in the order in which they are written here.
    pub fn numbers(&self) -> [f64; Self::COUNT] {
        let mut all = [0.0; Self::COUNT];
        let over = [
            self.over_leg,
            self.over_knee,
            self.over_ankle,
            self.over_hip,
        ];
        let numbers = over
            .into_iter()
            .chain(self.up.numbers())
            .chain(self.down.numbers())
            .chain([self.place])
            .chain(self.uphill)
            .chain(self.downhill);
        for (place, number) in all.iter_mut().zip(numbers) {
            *place = number;
        }
        all
    }

    /// The other way round.
    pub fn from_numbers(numbers: &[f64; Self::COUNT]) -> Self {
        let change = |from: usize| Change::from_numbers(std::array::from_fn(|i| numbers[from + i]));
        Self {
            over_leg: numbers[0],
            over_knee: numbers[1],
            over_ankle: numbers[2],
            over_hip: numbers[3],
            up: change(4),
            down: change(4 + Change::COUNT),
            place: numbers[4 + 2 * Change::COUNT],
            uphill: std::array::from_fn(|i| numbers[Self::EDGES + i]),
            downhill: std::array::from_fn(|i| numbers[Self::EDGES + 51 + i]),
        }
    }

    /// Whether this person does not look at all.
    pub fn is_blind(&self) -> bool {
        *self == Self::default()
    }
}

/// What a person sees for one leg, in m.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Seen {
    /// How far the foot has to be lifted on its way. 0 for a leg that stands.
    pub over: f64,
    /// How much higher the foot stands than the other one, or will stand after it swung. Negative is lower.
    pub rise: f64,
    /// How much further in front the foot should come down than it would.
    pub shift: f64,
}

/// Somebody who looks while walking: a [`Look`], and where the feet are.
#[derive(Clone, Debug)]
pub struct Looking {
    look: Look,
    /// Where each ankle was when the foot stood last, in m. Empty until it did.
    feet: PerSide<Option<f64>>,
    /// Whether each leg swung the last time.
    swung: PerSide<bool>,
    /// How long a step usually is, in m.
    step: f64,
}

impl Looking {
    /// Before the first step.
    pub fn new(look: Look) -> Self {
        Self {
            look,
            feet: PerSide::default(),
            swung: PerSide::default(),
            step: STEP,
        }
    }

    /// What it goes by.
    pub const fn look(&self) -> &Look {
        &self.look
    }

    /// Looks at the ground. `swings` says which legs are in the air. Call it for each step of the reflexes.
    pub fn see(
        &mut self,
        senses: &Senses,
        swings: PerSide<bool>,
        ground: &Ground,
    ) -> PerSide<Seen> {
        let ankle = |side: Side| senses.legs[side.other()].other_ankle;
        if !Side::BOTH.iter().all(|side| ankle(*side).is_finite()) {
            return PerSide::default();
        }
        for side in Side::BOTH {
            if swings[side] {
                continue;
            }
            if self.swung[side]
                && let Some(other) = self.feet[side.other()]
            {
                // Something like a stumble is no usual step.
                let step = (ankle(side) - other).clamp(0.3, 1.0);
                self.step = f64::midpoint(self.step, step);
            }
            self.feet[side] = Some(ankle(side));
        }
        self.swung = swings;
        PerSide::new(|side| {
            let stood = |side: Side| self.feet[side].unwrap_or_else(|| ankle(side));
            let (own, other) = (stood(side), stood(side.other()));
            let under = ground.height(other);
            if !swings[side] {
                return Seen {
                    rise: ground.height(own) - under,
                    ..Seen::default()
                };
            }
            // A foot that is already further than planned comes down later.
            let planned = (other + self.step).max(ankle(side));
            let shift = shift(ground, planned, self.step);
            let lands = planned + shift;
            // Every 2 cm is enough, because steps are not shorter than that.
            let far = lands + TOES;
            let highest = (0..200)
                .map(|i| own + 0.02 * f64::from(i))
                .take_while(|x| *x < far)
                .map(|x| ground.height(x))
                .fold(ground.height(far), f64::max);
            Seen {
                over: (highest - ground.height(own)).max(0.0),
                rise: ground.height(lands) - under,
                shift,
            }
        })
    }

    /// What the reflexes should aim for, and how they should answer, for these gains and what was [seen](Self::see).
    pub fn answer(
        &self,
        seen: &PerSide<Seen>,
        swings: PerSide<bool>,
        gains: &PerSide<Gains>,
    ) -> (PerSide<Aim>, PerSide<Gains>) {
        let look = &self.look;
        // Up and down have numbers of their own.
        let by = |rise: f64| {
            let change = if rise < 0.0 { &look.down } else { &look.up };
            (change, tenths(rise.abs()))
        };
        let aims = PerSide::new(|side| {
            if !swings[side] {
                return Aim::default();
            }
            let Seen { over, rise, shift } = seen[side];
            let (over, (change, rise)) = (tenths(over), by(rise));
            // Further forward is a smaller angle.
            let leg = look.over_leg * over + change.leg * rise - look.place * shift / PER;
            Aim {
                leg: within(leg, MOST.leg),
                knee: within(look.over_knee * over, MOST.knee),
                ankle: within(look.over_ankle * over + change.toes * rise, MOST.ankle),
            }
        });
        let gains = PerSide::new(|side| {
            let mut gains = gains[side];
            let (change, rise) = by(seen[side].rise);
            if swings[side] {
                gains.hfl_leg *= factor(look.over_hip * tenths(seen[side].over));
                gains.knee_landing += within(change.landing * rise, MOST.knee);
                return gains;
            }
            gains.glu_force *= factor(change.glu * rise);
            gains.vas_force *= factor(change.vas * rise);
            gains.lean += within(change.lean * rise, MOST.leg);
            if swings[side.other()] {
                let (change, rise) = by(seen[side.other()].rise);
                let push = factor(change.push * rise);
                gains.sol_force *= push;
                gains.gas_force *= push;
            }
            gains
        });
        (aims, gains)
    }

    /// How steep the ground looks around somebody whose pelvis is at `x`: height for each m, uphill positive. A floor that is level but tilted as
    /// a whole does not show. The numbers are for somebody who comes from level ground, and with them such a walk would start in the wrong gait.
    pub fn grade(x: f64, ground: &Ground) -> f64 {
        let rise = ground.height(x + AHEAD) - ground.height(x - BEHIND);
        within(rise / (AHEAD + BEHIND), STEEPEST)
    }

    /// Shifts the reflexes to those for this grade.
    pub fn climb(&self, gains: &mut Gains, grade: f64) {
        // On level ground, not even a rounding error may change.
        if grade > 0.0 {
            gains.add(&self.look.uphill, grade / STEEP);
        } else if grade < 0.0 {
            gains.add(&self.look.downhill, -grade / STEEP);
        }
    }

    /// Lets the reflexes answer once while the person looks. Afterwards, they are as strong as before. `aim` comes on top.
    pub fn step(
        &mut self,
        reflexes: &mut Reflexes,
        senses: &Senses,
        aim: &PerSide<Aim>,
        ground: &Ground,
    ) -> crate::reflex::Drive {
        let swings = PerSide::new(|side| reflexes.swinging(side));
        let seen = self.see(senses, swings, ground);
        let before = *reflexes.gains();
        let (aims, mut gains) = self.answer(&seen, swings, &before);
        let grade = Self::grade(senses.pelvis, ground);
        for side in Side::BOTH {
            self.climb(&mut gains[side], grade);
        }
        *reflexes.gains_mut() = gains;
        let drive = reflexes.step(
            senses,
            &PerSide::new(|side| Aim {
                leg: aim[side].leg + aims[side].leg,
                knee: aim[side].knee + aims[side].knee,
                ankle: aim[side].ankle + aims[side].ankle,
            }),
        );
        *reflexes.gains_mut() = before;
        drive
    }
}

/// So many times 10 cm, up to [`HIGHEST`].
fn tenths(height: f64) -> f64 {
    height.min(HIGHEST) / PER
}

/// Not further than `most`. What is no number changes nothing.
const fn within(x: f64, most: f64) -> f64 {
    if x.is_nan() {
        0.0
    } else {
        x.clamp(-most, most)
    }
}

/// How many times as strong. Never less than nothing, and never more than 3 times.
const fn factor(more: f64) -> f64 {
    1.0 + within(more, 2.0).max(-1.0)
}

/// How far a foot that would come down at `planned` should move, so that it and the next ones do not come down on an edge.
fn shift(ground: &Ground, planned: f64, step: f64) -> f64 {
    for i in 0..STEPS {
        let place = planned + step * i as f64;
        let off = foothold(ground, place) - place;
        if off.abs() > 1e-9 {
            return off / (i + 1) as f64;
        }
    }
    0.0
}

/// The closest place for the ankle where the whole foot has room between two edges, or the middle between them if there is no such place.
fn foothold(ground: &Ground, place: f64) -> f64 {
    let mut best = f64::INFINITY;
    let mut begin = f64::NEG_INFINITY;
    let mut x = place - 1.0;
    loop {
        let edge = ground.next_edge(x);
        let end = edge.map_or(f64::INFINITY, |edge| edge.x);
        let (first, last) = (begin + HEEL, end - TOES);
        let here = if first <= last {
            place.clamp(first, last)
        } else {
            f64::midpoint(first, last)
        };
        if (here - place).abs() < (best - place).abs() {
            best = here;
        }
        let Some(edge) = edge else {
            return best;
        };
        if edge.x > place + 1.0 {
            return best;
        }
        (begin, x) = (edge.far, edge.far);
    }
}
