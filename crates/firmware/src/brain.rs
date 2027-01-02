//! The controller of one leg, with all that it has to hear about.

use embassy_time::{Duration, Instant};
use outrigger::{
    calf::{Calf, Felt},
    seeing::{BLIND, Seeing},
};
use outrigger_ankle::{CELLS, ROWS, SHARE, Side, Wearer, controller, hinge, row_sums, rows};
use surf::{Ride, Sample};
use trimline::skeg::{Controller, Elapsed};

use crate::{
    check::{Check, Missing, STILL},
    event::{Event, Motion, Picture},
    word::{BYTES, Word},
};

/// A word is sent with every fifth reading, so 100 times per second.
const SPEAKS: u8 = 5;
/// After so long without a new word, the other device counts as silent. Those are three words.
const SILENT: Duration = Duration::from_millis(30);
/// So many readings it remembers, to find out how old a picture is. That is 128 ms, and a picture takes about 34.
const KEPT: usize = 64;
/// So long after the button was pressed, in s, the device tries to begin.
const PATIENCE: f32 = 10.0;

/// What the device is doing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stage {
    /// It cannot begin. The motor is off.
    Missing(Missing),
    /// All is fine. It waits for somebody to press the button, and then for [`STILL`] s. The motor is off.
    Ready,
    /// The motor follows the controller.
    Runs,
    /// It has stopped, and only begins again after it was switched off and on.
    Stopped,
}

/// For a light, a screen or a log.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Status {
    /// What it is doing.
    pub stage: Stage,
    /// What the controller wants from the motor, in N·m. Positive pushes the toes down.
    pub torque: f32,
    /// How far the controller trusts its sensors, from 0 to 1.
    pub trust: f32,
    /// Which shares of push and lift the motor can afford. If the first one falls, it is warm, and time for a break.
    pub shares: [f32; 2],
    /// What the insole says about the calf. `None` without one.
    pub felt: Option<Felt>,
    /// How many pictures were too old to use.
    pub old_pictures: u32,
    /// How many words were garbled, repeated, or from the wrong leg.
    pub bad_words: u32,
}

/// What comes out of one event.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Out {
    /// For the motor, in N·m at the ankle. Positive pushes the toes down. The timestamp is that of the reading. `None` before the device has begun, and
    /// after it has stopped, so the motor stays off.
    pub torque: Option<Sample<f32>>,
    /// For the other device.
    pub word: Option<[u8; BYTES]>,
    /// For people.
    pub status: Option<Sample<Status>>,
    /// The other device has stopped while this one runs, so this one has to stop as well.
    pub stop: bool,
}

/// Turns [events](Event) into torque. It has no clock and touches no hardware, so a test can give it anything.
///
/// It begins once somebody pressed the button and [everything was fine](Missing) for [`STILL`] s. The insole only measures, and never steers.
#[derive(Clone, Debug)]
pub struct Brain {
    side: Side,
    square: f32,
    seeing: Seeing,
    check: Check,
    calf: Calf<ROWS>,
    felt: Option<Felt>,
    /// How firmly the foot is on the floor, by the last reading.
    hold: Option<f32>,
    /// When the last cells were read.
    pressed: Option<Instant>,
    /// When the last readings were taken, and where the next one goes.
    times: [Option<Instant>; KEPT],
    next: usize,
    /// The last new word, and when it came.
    heard: Option<Sample<Word>>,
    /// The number of the next word, and how many readings until then.
    number: u16,
    until: u8,
    /// How much longer it tries to begin, and for how long all was fine, in s.
    patience: f32,
    fine: f32,
    stage: Stage,
    old_pictures: u32,
    bad_words: u32,
}

impl Brain {
    /// For the device on this leg. `square` is what the encoder reads with a right angle between foot and bar, in rad. Measure that once for each device.
    #[must_use]
    pub fn new(side: Side, wearer: &Wearer, square: f32) -> Self {
        Self {
            side,
            square,
            seeing: controller(side, wearer, SHARE),
            check: Check::new(hinge(side), square),
            calf: Calf::new(rows(wearer.sole[0]), wearer.kg),
            felt: None,
            hold: None,
            pressed: None,
            times: [None; KEPT],
            next: 0,
            heard: None,
            number: 0,
            until: 0,
            patience: 0.0,
            fine: 0.0,
            stage: Stage::Missing(Missing::Reading),
            old_pictures: 0,
            bad_words: 0,
        }
    }

    /// The controller inside, to look at.
    #[must_use]
    pub const fn seeing(&self) -> &Seeing {
        &self.seeing
    }

    /// The last reading.
    fn last(&self) -> Option<Instant> {
        self.times[(self.next + KEPT - 1) % KEPT]
    }

    /// What the other device said, if that is not too old at this moment.
    fn other(&self, at: Instant) -> Option<Word> {
        let heard = self.heard?;
        (at.saturating_duration_since(heard.at) < SILENT).then_some(heard.value)
    }

    fn word(&mut self) -> [u8; BYTES] {
        self.number = self.number.wrapping_add(1);
        let smooth = self.seeing.smooth();
        let finite = |number: f32| if number.is_finite() { number } else { 0.0 };
        Word {
            side: self.side,
            number: self.number,
            hold: self.hold.filter(|hold| hold.is_finite()),
            rise: finite(smooth.rise()),
            needed: finite(smooth.needed()),
            force: self
                .felt
                .and_then(|felt| felt.force)
                .filter(|force| force.is_finite()),
            halted: self.stage == Stage::Stopped,
        }
        .encode()
    }

    fn moves(&mut self, motion: &Sample<Motion>) -> Option<Out> {
        let at = motion.at;
        let since = match self.last() {
            // Twice the same moment, or a clock that went back. If that goes on, the motor hears nothing, and stops.
            Some(last) if at <= last => return None,
            Some(last) => seconds(at - last),
            None => 0.0,
        };
        let other = self.other(at);
        if let Some(word) = &other {
            let smooth = self.seeing.smooth_mut();
            smooth.hear(word.rise);
            smooth.hear_need(word.needed);
        }
        let Motion { imus, encoder } = &motion.value;
        let hold = other.and_then(|word| word.hold);
        let answer = self
            .seeing
            .step(imus, *encoder, hold, Elapsed::seconds(since))?;
        self.hold = answer.hold;
        self.times[self.next] = Some(at);
        self.next = (self.next + 1) % KEPT;
        let stop = self.begins(&motion.value, other.as_ref(), since);
        let word = self.until == 0;
        self.until = if word { SPEAKS - 1 } else { self.until - 1 };
        let status = Status {
            stage: self.stage,
            torque: answer.torque,
            trust: answer.trust,
            shares: self.seeing.smooth().shares(),
            felt: self.felt,
            old_pictures: self.old_pictures,
            bad_words: self.bad_words,
        };
        Some(Out {
            torque: (self.stage == Stage::Runs).then_some(motion.map(|_| answer.torque)),
            word: word.then(|| self.word()),
            status: Some(motion.map(|_| status)),
            stop,
        })
    }

    /// Finds out whether the device may run. Returns whether it has to stop.
    fn begins(&mut self, motion: &Motion, other: Option<&Word>, since: f32) -> bool {
        if self.stage == Stage::Stopped {
            return false;
        }
        let other_stopped = other.is_some_and(|word| word.halted);
        if self.stage == Stage::Runs && other_stopped {
            return true;
        }
        // The motion first, because the map of the floor is wrong if an IMU is.
        let missing = self.check.look(motion).or_else(|| {
            if self.seeing.floor().old() >= BLIND {
                Some(Missing::Picture)
            } else if other.is_none() {
                Some(Missing::Other)
            } else {
                other_stopped.then_some(Missing::OtherStopped)
            }
        });
        self.fine = if missing.is_some() {
            0.0
        } else {
            self.fine + since
        };
        if self.stage != Stage::Runs {
            self.stage = missing.map_or(Stage::Ready, Stage::Missing);
        }
        if self.patience > 0.0 {
            self.patience -= since;
            if self.fine >= STILL && self.seeing.stand_square(self.square) {
                self.stage = Stage::Runs;
                self.patience = 0.0;
            }
        }
        false
    }

    fn sees(&mut self, picture: &Sample<Picture>) {
        // The controller counts in readings. Those after the picture say how old it is.
        let known = self.times.iter().flatten();
        let old = known.clone().filter(|time| **time > picture.at).count();
        if known.count() == old {
            self.old_pictures = self.old_pictures.saturating_add(1);
        } else {
            self.seeing.see(picture.value.points(), old);
        }
    }

    fn hears(&mut self, bytes: &Sample<[u8; BYTES]>) {
        let word = Word::decode(&bytes.value).ok();
        let last = self.heard.map(|heard| heard.value.number);
        let new = word.filter(|word| word.side != self.side && Some(word.number) != last);
        if let Some(word) = new {
            self.heard = Some(bytes.map(|_| word));
        } else {
            self.bad_words = self.bad_words.saturating_add(1);
        }
    }

    fn feels(&mut self, cells: &Sample<[f32; CELLS]>) {
        let since = self.pressed.map_or(0.0, |last| {
            seconds(cells.at.saturating_duration_since(last))
        });
        self.pressed = Some(cells.at);
        self.calf
            .hear(self.other(cells.at).and_then(|word| word.force));
        self.felt = self
            .calf
            .step(&row_sums(&cells.value), Elapsed::seconds(since));
    }
}

fn seconds(time: Duration) -> f32 {
    time.as_micros() as f32 * 1e-6
}

impl Ride<Event> for Brain {
    type Out = Out;

    fn ride(&mut self, event: Event) -> Option<Out> {
        match event {
            Event::Motion(motion) => return self.moves(&motion),
            Event::Picture(picture) => self.sees(&picture),
            Event::Word(bytes) => self.hears(&bytes),
            Event::Cells(cells) => self.feels(&cells),
            Event::Warmth(celsius) => self.seeing.smooth_mut().feel_warmth(celsius),
            Event::Stand => (self.patience, self.fine) = (PATIENCE, 0.0),
            Event::Halted => {
                self.stage = Stage::Stopped;
                // At once, because there may be no further reading.
                return Some(Out {
                    word: Some(self.word()),
                    ..Out::default()
                });
            }
        }
        None
    }
}
