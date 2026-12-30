//! How fast the nerves are: how often the reflexes answer, and how late.
//!
//! The walkers of MyoAssist were found with reflexes that answer every 20 ms, because its walker makes 10 steps of the physics for each answer.
//! That has nothing to do with people. Those never wait for a next answer, but each signal takes its time to the spine and back. S. Song and
//! H. Geyer (The Journal of Physiology, 2015) let the reflexes answer in each step, with delays. [`Nerves`] can do both.
//!
//! # The same delay for everything
//!
//! What is felt every 20 ms and then held for 20 ms is 10 ms late on average, and never the same: it depends on when in those 20 ms the heel
//! came down. So walkers that were found that way fall if the answers come every 2 ms without any delay. With all senses 10 to 12 ms late, they
//! walk on, without new numbers. And two walks that begin almost the same mostly stay together for longer.
//!
//! With `sturdy --exam 2000 --each 8`, `elastic` passes 41, 36 and 32 % with `--nerves 2:10` and tendons of 0.08, 0.10 and 0.12, and 11, 13 and
//! 8 % without. `level` with stiff muscles gains nothing: 42 % with `--nerves 2:12`, and 41 % without.
//!
//! # The delays of people
//!
//! They are those of `create_delay_struct` in `reflex_ctrl.py` of MyoAssist, which MyoAssist itself switches off. One way takes 3 ms from the hip, 5 ms
//! from the knee and 10 ms from the ankle, and what goes over the brain takes 15 ms more:
//!
//! | Signal | Delay to the nerves |
//! | --- | --- |
//! | angle and force at the hip | 3 ms |
//! | angle and force at the knee, load on a leg | 5 ms |
//! | angle and force at the ankle and the toes | 10 ms |
//! | lean of the trunk, place of the pelvis | 18 ms |
//! | where the other ankle is | 40 ms |
//!
//! The way back to a muscle takes as long as that to its joint. Which leg swings next takes 30 ms to decide.
//!
//! # What does not work
//!
//! - No walker walks with all of the delays of people yet. They fall in the first step. `elastic` walks with a quarter of them and `2:9:0.25`.
//! - The best delay is narrow: with 14 ms instead of 10, `elastic` falls almost always.
//! - The load has a single delay here. In MyoAssist, how much a leg carries takes 3 ms, and whether it stands 5 ms.
//! - The force that a muscle has now is known one step of the physics late, because MuJoCo works it out while it steps. That is taken off the
//!   delays, so with none at all, forces and loads are still 2 ms old. Only an answer every 20 ms gets those of this moment.

use std::collections::VecDeque;

use crate::PerSide;
use crate::reflex::{Drive, LegSenses, Muscle, Senses};
use crate::walker::{TURN, TURNS};
use crate::world::Error;

/// So long it takes from "this leg swings next" until it lets go, in s. The walkers were found with it: it was one answer.
const DECIDES: f64 = 0.02;
/// The same with the delays of people.
const DECIDES_LATE: f64 = 0.03;
/// One way between the spine and the hip, the knee and the ankle, in s.
const HIP: f64 = 0.003;
const KNEE: f64 = 0.005;
const ANKLE: f64 = 0.010;
/// The way over the brain, on top, in s.
const BRAIN: f64 = 0.015;
/// The longest delay, in s.
const LONGEST: f64 = ANKLE + 2.0 * BRAIN;

/// How fast the nerves are.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Nerves {
    /// So many steps of the physics, of 2 ms each, lie between two answers of the reflexes: 1, 2, 5 or 10. In between, the muscles stay
    /// excited as they are.
    pub every: usize,
    /// So much later all senses arrive, in s, from 0 to 0.05. 0.012 is right for walkers that were found with an answer every 20 ms.
    pub late: f64,
    /// On top of that, how long the signals are under way, as a share of the time that they take in people. From 0 to 2.
    pub people: f64,
}

/// Those that the walkers were found with: an answer every 20 ms, and no delays.
impl Default for Nerves {
    fn default() -> Self {
        Self {
            every: TURNS,
            late: 0.0,
            people: 0.0,
        }
    }
}

impl Nerves {
    /// Those of `walkers/sturdy.txt`: an answer every 2 ms, to what was 10 ms ago.
    pub const STURDY: Self = Self {
        every: 1,
        late: 0.010,
        people: 0.0,
    };

    /// Whether they can be.
    pub(crate) fn check(&self) -> Result<(), Error> {
        if self.every == 0 || !TURNS.is_multiple_of(self.every) {
            return Err(Error::Input(format!(
                "the reflexes can answer every 1, 2, 5 or 10 steps, and not every {}",
                self.every
            )));
        }
        if !(0.0..=0.05).contains(&self.late) || !(0.0..=2.0).contains(&self.people) {
            return Err(Error::Input(format!(
                "the nerves can be up to 0.05 s late, and take up to 2 times as long as those of people, and not {self:?}"
            )));
        }
        Ok(())
    }

    /// After so many answers, a leg that was chosen to swing next lets go.
    pub(crate) fn lag(&self) -> usize {
        let seconds = DECIDES + (DECIDES_LATE - DECIDES) * self.people.min(1.0);
        ((seconds / (self.every as f64 * TURN)).round() as usize).max(1)
    }
}

/// How late each muscle is, one way, in s.
const fn way(muscle: Muscle) -> f64 {
    match muscle {
        Muscle::Glu | Muscle::Ham | Muscle::Hfl | Muscle::Rf => HIP,
        Muscle::Bfsh | Muscle::Vas => KNEE,
        Muscle::Gas | Muscle::Sol | Muscle::Ta | Muscle::Fdl | Muscle::Edl => ANKLE,
    }
}

/// Signals that are still under way.
#[derive(Clone, Debug)]
pub struct Lines {
    nerves: Nerves,
    /// What was felt at each answer, the newest first.
    felt: VecDeque<Senses>,
    /// What was told to the muscles in each step of the physics, the newest first.
    told: VecDeque<Drive>,
}

impl Lines {
    /// Before the first step. Without a delay, there are none.
    pub fn new(nerves: Nerves) -> Option<Self> {
        (nerves.late > 0.0 || nerves.people > 0.0).then(|| Self {
            nerves,
            felt: VecDeque::new(),
            told: VecDeque::new(),
        })
    }

    /// Takes what there is to feel now, once for each answer, and gives what has arrived. Before the start, everything was as in the first
    /// moment.
    pub fn feel(&mut self, now: Senses) -> Senses {
        let Nerves {
            every,
            late,
            people,
        } = self.nerves;
        let period = every as f64 * TURN;
        remember(&mut self.felt, now, (late + LONGEST * people) / period);
        let after = |seconds: f64, of: &dyn Fn(&Senses) -> f64| {
            past(&self.felt, (late + seconds * people) / period, of)
        };
        // Known one step late anyway.
        let force = |seconds: f64, of: &dyn Fn(&Senses) -> f64| {
            let ago = (late + seconds * people - TURN).max(0.0);
            past(&self.felt, ago / period, of)
        };
        Senses {
            lean: after(HIP + BRAIN, &|s| s.lean),
            lean_rate: after(HIP + BRAIN, &|s| s.lean_rate),
            pelvis: after(HIP + BRAIN, &|s| s.pelvis),
            pelvis_speed: after(HIP + BRAIN, &|s| s.pelvis_speed),
            legs: PerSide::new(|side| LegSenses {
                other_ankle: after(LONGEST, &|s| s.legs[side].other_ankle),
                other_ankle_speed: after(LONGEST, &|s| s.legs[side].other_ankle_speed),
                load: force(KNEE, &|s| s.legs[side].load),
                other_load: force(KNEE, &|s| s.legs[side].other_load),
                hip: after(HIP, &|s| s.legs[side].hip),
                knee: after(KNEE, &|s| s.legs[side].knee),
                ankle: after(ANKLE, &|s| s.legs[side].ankle),
                toes: after(ANKLE, &|s| s.legs[side].toes),
                hip_rate: after(HIP, &|s| s.legs[side].hip_rate),
                knee_rate: after(KNEE, &|s| s.legs[side].knee_rate),
                force: Muscle::ALL
                    .map(|muscle| force(way(muscle), &|s| s.legs[side].force[muscle as usize])),
            }),
        }
    }

    /// Takes what the reflexes tell the muscles, once for each step of the physics, and gives what has arrived there.
    pub fn tell(&mut self, now: Drive) -> Drive {
        let share = self.nerves.people;
        remember(&mut self.told, now, ANKLE * share / TURN);
        PerSide::new(|side| {
            Muscle::ALL.map(|muscle| {
                past(&self.told, way(muscle) * share / TURN, |drive: &Drive| {
                    drive[side][muscle as usize]
                })
            })
        })
    }
}

/// Puts the newest one in front, and forgets what is older than `most`.
fn remember<T>(line: &mut VecDeque<T>, now: T, most: f64) {
    line.push_front(now);
    line.truncate(most.ceil() as usize + 1);
}

/// What it was so many entries ago. In between two of them, on the line from one to the other.
fn past<T>(line: &VecDeque<T>, ago: f64, of: impl Fn(&T) -> f64) -> f64 {
    let at = |i: usize| line.get(i).or_else(|| line.back()).map_or(f64::NAN, &of);
    // 0.005 / 0.001 may be a little less than 5.
    let whole = (ago + 1e-9).floor();
    let rest = (ago - whole).max(0.0);
    let newer = at(whole as usize);
    if rest < 1e-9 {
        newer
    } else {
        newer + (at(whole as usize + 1) - newer) * rest
    }
}
