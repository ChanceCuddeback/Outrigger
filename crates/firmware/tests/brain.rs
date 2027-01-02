//! When the device begins, and when not. Without any clock.

use embassy_time::{Duration, Instant};
use outrigger_ankle::{LOOK, Side};
use outrigger_firmware::{Brain, Event, Missing, Motion, Out, Picture, Stage, Word};
use recordings::{
    made_up::Dice,
    worn::{SQUARE, WEARER, Worn},
};
use surf::{Ride, Sample};
use trimline::nalgebra::Vector3;

/// Somebody who stands still forever, with one device and what the other one says.
struct Bench {
    brain: Brain,
    dice: Dice,
    /// The number of the next reading.
    i: u64,
    /// What the other device says. It counts up by itself.
    other: Word,
    talks: bool,
    shows: bool,
    /// Changes what the sensors read.
    spoil: fn(&mut Motion),
}

impl Bench {
    fn new() -> Self {
        Self {
            brain: Brain::new(Side::Right, &WEARER, SQUARE),
            dice: Dice(3),
            i: 0,
            other: Word {
                side: Side::Left,
                number: 0,
                hold: Some(1.0),
                rise: 0.0,
                needed: 0.0,
                force: None,
                halted: false,
            },
            talks: true,
            shows: true,
            spoil: |_| {},
        }
    }

    /// One reading, 2 ms after the last one.
    fn step(&mut self) -> Out {
        self.i += 1;
        let (leg, at) = (
            Worn { stands: 1e9 },
            Instant::from_millis(1000 + 2 * self.i),
        );
        if self.talks && self.i.is_multiple_of(5) {
            self.other.number = self.other.number.wrapping_add(1);
            let word = Sample::new(at, self.other.encode());
            assert_eq!(self.brain.ride(Event::Word(word)), None);
        }
        if self.shows && self.i.is_multiple_of(16) {
            let picture = Picture::new(leg.picture(0.0, &mut self.dice));
            let light = at - Duration::from_millis(34);
            self.brain.ride(Event::Picture(Sample::new(light, picture)));
        }
        let (imus, encoder) = leg.motion(0.0, &mut self.dice);
        let mut motion = Motion { imus, encoder };
        (self.spoil)(&mut motion);
        let out = self.brain.ride(Event::Motion(Sample::new(at, motion)));
        out.expect("every reading gets an answer")
    }

    /// So many s, and what it did at the end.
    fn stage(&mut self, seconds: f64) -> Stage {
        let mut last = None;
        for _ in 0..(seconds / 0.002) as usize {
            let out = self.step();
            let stage = out.status.unwrap().value.stage;
            assert_eq!(out.torque.is_some(), stage == Stage::Runs, "{stage:?}");
            last = Some(stage);
        }
        last.unwrap()
    }
}

#[test]
fn begins_a_second_after_the_button() {
    let mut bench = Bench::new();
    assert_eq!(
        bench.stage(3.0),
        Stage::Ready,
        "nobody has pressed the button"
    );
    bench.brain.ride(Event::Stand);
    assert_eq!(bench.stage(0.9), Stage::Ready);
    assert_eq!(bench.stage(0.2), Stage::Runs);
}

/// The button was pressed, and it waits forever.
#[track_caller]
fn never_begins(mut bench: Bench, why: Missing) {
    bench.stage(0.5);
    bench.brain.ride(Event::Stand);
    assert_eq!(bench.stage(5.0), Stage::Missing(why));
}

#[test]
fn does_not_begin_if_anything_is_wrong() {
    let spoiled = |spoil| Bench {
        spoil,
        ..Bench::new()
    };
    never_begins(
        spoiled(|motion| motion.encoder = f32::NAN),
        Missing::Reading,
    );
    never_begins(
        spoiled(|motion| *motion = Motion::NOTHING),
        Missing::Reading,
    );
    never_begins(spoiled(|motion| motion.encoder += 0.15), Missing::Encoder);
    never_begins(spoiled(|motion| motion.encoder -= 0.15), Missing::Encoder);
    never_begins(
        spoiled(|motion| motion.imus[1].gyro.y += 0.5),
        Missing::Still,
    );
    // An IMU that is mounted upside down, and one that is not connected and reads 0.
    never_begins(
        spoiled(|motion| motion.imus[0].accel *= -1.0),
        Missing::Upright,
    );
    never_begins(
        spoiled(|motion| motion.imus[0].accel = Vector3::zeros()),
        Missing::Still,
    );
    never_begins(
        Bench {
            shows: false,
            ..Bench::new()
        },
        Missing::Picture,
    );
    never_begins(
        Bench {
            talks: false,
            ..Bench::new()
        },
        Missing::Other,
    );
    let mut stopped = Bench::new();
    stopped.other.halted = true;
    never_begins(stopped, Missing::OtherStopped);
    let mut same = Bench::new();
    same.other.side = Side::Right;
    never_begins(same, Missing::Other);
}

#[test]
fn a_link_that_repeats_an_old_word_is_silent() {
    let mut bench = Bench::new();
    assert_eq!(bench.stage(1.0), Stage::Ready);
    bench.talks = false;
    let word = bench.other.encode();
    for _ in 0..50 {
        let at = Instant::from_millis(1000 + 2 * bench.i);
        bench.brain.ride(Event::Word(Sample::new(at, word)));
        bench.step();
    }
    let status = bench.step().status.unwrap().value;
    assert_eq!(status.stage, Stage::Missing(Missing::Other));
    assert_eq!(status.bad_words, 50);
}

#[test]
fn an_old_press_of_the_button_does_not_count() {
    let mut bench = Bench::new();
    bench.talks = false;
    bench.brain.ride(Event::Stand);
    bench.stage(11.0);
    bench.talks = true;
    assert_eq!(bench.stage(5.0), Stage::Ready);
}

#[test]
fn stops_with_the_other_device_and_says_so_if_it_was_stopped_itself() {
    let mut bench = Bench::new();
    bench.brain.ride(Event::Stand);
    assert_eq!(bench.stage(2.0), Stage::Runs);
    bench.other.halted = true;
    assert!((0..5).any(|_| bench.step().stop));

    let out = bench.brain.ride(Event::Halted).unwrap();
    assert!(Word::decode(&out.word.unwrap()).unwrap().halted);
    // For good, whatever the button and the other device say.
    bench.other.halted = false;
    bench.brain.ride(Event::Stand);
    assert_eq!(bench.stage(3.0), Stage::Stopped);
}

#[test]
fn a_clock_that_stands_still_gives_no_torque() {
    let mut bench = Bench::new();
    bench.brain.ride(Event::Stand);
    assert_eq!(bench.stage(2.0), Stage::Runs);
    let (imus, encoder) = Worn { stands: 1e9 }.motion(0.0, &mut Dice(1));
    let again = Sample::new(
        Instant::from_millis(1000 + 2 * bench.i),
        Motion { imus, encoder },
    );
    assert_eq!(bench.brain.ride(Event::Motion(again)), None);
}

#[test]
fn a_picture_that_is_too_old_gets_counted_and_not_used() {
    let mut bench = Bench::new();
    bench.shows = false;
    bench.stage(1.0);
    let picture = Picture::new(Worn { stands: 1e9 }.picture(0.0, &mut Dice(1)));
    assert!(picture.points().len() > 300, "{}", picture.points().len());
    let late = Instant::from_millis(1000 + 2 * bench.i - 200);
    bench.brain.ride(Event::Picture(Sample::new(late, picture)));
    let status = bench.step().status.unwrap().value;
    assert_eq!(status.old_pictures, 1);
    assert_eq!(status.stage, Stage::Missing(Missing::Picture));
}

#[test]
fn hears_of_a_step_that_only_the_other_lidar_sees() {
    let mut bench = Bench::new();
    bench.stage(1.0);
    assert!(bench.brain.seeing().smooth().raise().abs() < 1e-3);
    bench.other.rise = 0.18;
    bench.stage(0.1);
    // From 5 cm on, the toes go up in full.
    let raise = bench.brain.seeing().smooth().raise();
    assert!((raise - LOOK.raise).abs() < 1e-3, "{raise}");
}
