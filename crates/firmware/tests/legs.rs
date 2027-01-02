//! Two devices on one person, with all riders, in simulated time. Each test is one story of some s.

use std::sync::{Mutex, PoisonError};

use embassy_futures::{
    join::{join, join3, join5},
    select::select,
};
use embassy_time::{Duration, Instant, Timer};
use outrigger_ankle::{CELLS, INSOLE, SHARE, controller, rows};
use outrigger_firmware::{BYTES, Brain, Device, Motion, Picture, SILENCE, Stage, Status};
use recordings::{
    made_up::{Dice, Touch},
    worn::{LEG, SQUARE, WEARER, Worn, both},
};
use surf::{
    Pass, Rider, Sample, Sink, Source,
    halt::SafeState,
    sim::{Sim, World},
    time::{Sampler, Sensor},
};
use trimline::skeg::Elapsed;

/// There is one clock, so there is one story at a time.
static CLOCK: Mutex<()> = Mutex::new(());

/// Until then, the person stands, in s.
const STANDS: f64 = 3.0;
/// When somebody presses both buttons, in s.
const PRESSED: f64 = 0.5;
/// A moment in which the right leg pushes hard, in s. The story knows it, see `pushes_when_it_should`.
const PUSHES: f64 = STANDS + 5.0 * 1.1 + 0.15;
/// The light of the lidar came back so long before the picture is there.
const LATE: Duration = Duration::from_millis(34);

#[derive(Clone, Copy, Debug, PartialEq)]
enum Fault {
    Silence,
    OtherStopped,
    Button,
}

/// What breaks on the way, and from when to when, in s. Everything but the link only breaks on the right leg.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Trouble {
    Nothing,
    /// The bus of the IMUs hangs, so there are no readings at all.
    Hangs(f64, f64),
    /// The driver says that it could not read.
    Nan(f64, f64),
    Dark(f64, f64),
    /// No word gets through, either way.
    Unplugged(f64, f64),
    /// Somebody presses the stop button.
    Stop(f64),
}

impl Trouble {
    fn now(self, kind: fn(f64, f64) -> Self) -> bool {
        let (Self::Hangs(from, to)
        | Self::Nan(from, to)
        | Self::Dark(from, to)
        | Self::Unplugged(from, to)) = self
        else {
            return false;
        };
        kind(from, to) == self && (from..to).contains(&now())
    }
}

fn now() -> f64 {
    Instant::now().as_micros() as f64 * 1e-6
}

/// What a motor did.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Turned {
    /// When, in s.
    time: f64,
    torque: f32,
}

/// What the world remembers of each leg.
#[derive(Clone, Debug, Default)]
struct Seen {
    /// What the motor does now, in N·m.
    torque: f32,
    /// The same every 2 ms.
    turned: Vec<Turned>,
    status: Vec<Sample<Status>>,
    /// When it was made safe, in s.
    safe: Option<f64>,
}

#[derive(Debug, Default)]
struct Person([Seen; 2]);

impl World for Person {
    fn step(&mut self, _: Duration) {
        if Instant::now().as_micros().is_multiple_of(2000) {
            for leg in &mut self.0 {
                leg.turned.push(Turned {
                    time: now(),
                    torque: leg.torque,
                });
            }
        }
    }
}

struct Imus(Worn, Trouble, Dice);

impl Sensor for Imus {
    type Value = Motion;

    async fn read(&mut self) -> Motion {
        while self.1.now(Trouble::Hangs) {
            Timer::after_millis(1).await;
        }
        if self.1.now(Trouble::Nan) {
            return Motion::NOTHING;
        }
        let (imus, encoder) = self.0.motion(now(), &mut self.2);
        Motion { imus, encoder }
    }
}

/// 30 pictures per second, each of them some time ago.
async fn look(leg: Worn, trouble: Trouble, mut to: impl Sink<Sample<Picture>>) {
    let mut dice = Dice(9);
    loop {
        Timer::after_millis(33).await;
        if Instant::now() > Instant::MIN + LATE && !trouble.now(Trouble::Dark) {
            let light = Instant::now() - LATE;
            let points = leg.picture(light.as_micros() as f64 * 1e-6, &mut dice);
            to.put(Sample::new(light, Picture::new(points))).await;
        }
    }
}

/// How much of the weight is on this foot, and where, in m in front of the ankle.
fn load(own: Worn, other: Worn) -> (f64, f64) {
    let force = match (own.touch(now()), other.touch(now())) {
        (Touch::Air, _) => 0.0,
        (_, Touch::Air) => 1.0,
        _ => 0.5,
    };
    let center = match own.touch(now()) {
        Touch::Heel => LEG.heel,
        Touch::Ball => LEG.ball,
        _ => 0.05,
    };
    (force, center)
}

/// An insole that conducts 3 µS for each N, with the force between the two rows that are next to it.
async fn press(own: Worn, other: Worn, mut to: impl Sink<Sample<[f32; CELLS]>>) {
    let places = rows(WEARER.sole[0]).map(f64::from);
    loop {
        Timer::after_millis(10).await;
        let (force, center) = load(own, other);
        let between = f64::from(INSOLE.size[0]) / 4.0;
        let cells = std::array::from_fn(|cell| {
            let share = (1.0 - (places[cell / 3] - center).abs() / between).max(0.0);
            (3.0 * force * 75.0 * 9.81 * share / 3.0) as f32
        });
        to.put(Sample::new(Instant::now(), cells)).await;
    }
}

/// A wire that takes 1 ms.
struct Wire<S>(S, Trouble);

impl<S: Sink<Sample<[u8; BYTES]>>> Sink<[u8; BYTES]> for Wire<S> {
    async fn put(&mut self, word: [u8; BYTES]) {
        Timer::after_millis(1).await;
        if !self.1.now(Trouble::Unplugged) {
            self.0.put(Sample::new(Instant::now(), word)).await;
        }
    }
}

struct Motor(Sim<Person>, usize);

impl Sink<Sample<f32>> for Motor {
    async fn put(&mut self, torque: Sample<f32>) {
        // To compute, and to send it to the motor's driver.
        Timer::after_millis(1).await;
        self.0.with(|person| person.0[self.1].torque = torque.value);
    }
}

impl SafeState for Motor {
    async fn make_safe(&mut self) {
        self.0.with(|person| {
            let leg = &mut person.0[self.1];
            (leg.torque, leg.safe) = (0.0, Some(now()));
        });
    }
}

struct Story {
    /// Right, then left.
    legs: [Seen; 2],
    causes: [Option<Fault>; 2],
}

/// Both legs for so many s.
fn tell(seconds: u64, trouble: Trouble) -> Story {
    let _alone = CLOCK.lock().unwrap_or_else(PoisonError::into_inner);
    let sim = Sim::new(Person::default(), Duration::from_millis(1));
    let person = sim.clone();
    sim.run(async move |_| {
        let devices = [const { Device::<Fault>::new() }; 2];
        let worn = both(STANDS);
        let leg = |i: usize| {
            let (device, (side, leg), other) = (&devices[i], worn[i], worn[1 - i].1);
            let own = if i == 0 || matches!(trouble, Trouble::Unplugged(..)) {
                trouble
            } else {
                Trouble::Nothing
            };
            let imus = Imus(leg, own, Dice(5 + i as u64));
            let (person, motor) = (person.clone(), Motor(person.clone(), i));
            let log = async move {
                let mut status = device.status();
                loop {
                    let status = status.next().await;
                    person.with(|person| person.0[i].status.push(status));
                }
            };
            let sensors = join3(
                Rider::new(
                    Sampler::every(Duration::from_millis(2), imus),
                    Pass,
                    device.motion(),
                )
                .run(),
                look(leg, own, device.pictures()),
                press(leg, other, device.cells()),
            );
            let wire = Wire(devices[1 - i].heard(), own);
            join5(
                sensors,
                log,
                device
                    .control(Brain::new(side, &WEARER, SQUARE), Fault::OtherStopped)
                    .run(),
                device.drive(motor, Fault::Silence).run(),
                Rider::new(device.said(), Pass, wire).run(),
            )
        };
        let story = async {
            Timer::at(Instant::from_millis((PRESSED * 1e3) as u64)).await;
            join(devices[0].button().put(()), devices[1].button().put(())).await;
            if let Trouble::Stop(at) = trouble {
                Timer::at(Instant::from_micros((at * 1e6) as u64)).await;
                devices[0].halt().trip(Fault::Button);
            }
            Timer::at(Instant::from_secs(seconds)).await;
        };
        Box::pin(select(join(leg(0), leg(1)), story)).await;
        Story {
            legs: person.with(|person| person.0.clone()),
            causes: [0, 1].map(|i| devices[i].halt().cause()),
        }
    })
}

impl Seen {
    /// The largest and the smallest torque within these times, in N·m.
    fn range(&self, from: f64, to: f64) -> (f32, f32) {
        let within = self.turned.iter().filter(|x| (from..to).contains(&x.time));
        let all: Vec<f32> = within.map(|x| x.torque).collect();
        assert_ne!(all.len(), 0);
        let most = all.iter().copied().fold(f32::MIN, f32::max);
        (most, all.iter().copied().fold(f32::MAX, f32::min))
    }

    fn stage(&self, at: f64) -> Stage {
        let before = |status: &&Sample<Status>| status.at.as_micros() as f64 * 1e-6 <= at;
        self.status.iter().rfind(before).unwrap().value.stage
    }
}

#[test]
fn pushes_when_it_should() {
    let story = tell(15, Trouble::Nothing);
    assert_eq!(story.causes, [None; 2]);
    for (leg, (side, worn)) in story.legs.iter().zip(both(STANDS)) {
        // Still for a second after the button.
        assert_eq!(leg.stage(PRESSED + 0.9), Stage::Ready);
        assert_eq!(leg.stage(PRESSED + 1.1), Stage::Runs);
        assert_eq!(leg.range(0.0, PRESSED + 1.0), (0.0, 0.0));
        // 1.16 N·m per kg is what people make at most.
        let most = SHARE * 1.16 * WEARER.kg;
        let (peak, _) = leg.range(8.0, 15.0);
        assert!(
            (0.5 * most..1.05 * most).contains(&peak),
            "{side:?}: {peak}"
        );
        for turned in leg.turned.iter().filter(|x| x.time > 8.0) {
            // The torque comes some ms after the reading.
            assert!(
                !worn.swings(turned.time - 0.004) || turned.torque < 0.5,
                "{side:?}: {turned:?}"
            );
        }
    }
    let (torque, _) = story.legs[0].range(PUSHES, PUSHES + 0.01);
    assert!(torque > 5.0, "the other stories need a push here: {torque}");
}

/// The controllers on their own, which get everything at once and never wait.
fn without_firmware(seconds: f64) -> [Vec<f32>; 2] {
    const OLD: usize = 17;
    let mut legs = both(STANDS).map(|(side, worn)| {
        (
            controller(side, &WEARER, SHARE),
            worn,
            Dice(5),
            Some(1.0),
            vec![],
        )
    });
    for i in 1..=(seconds / 0.002) as usize {
        let time = i as f64 * 0.002;
        let others = [legs[1].3, legs[0].3];
        for ((device, worn, dice, hold, torques), other) in legs.iter_mut().zip(others) {
            let (imus, encoder) = worn.motion(time, dice);
            let answer = device
                .step(&imus, encoder, other, Elapsed::seconds(0.002))
                .unwrap();
            if i > OLD && i % 16 == 0 {
                let points = worn.picture((i - OLD) as f64 * 0.002, dice);
                device.see(&points, OLD);
            }
            if i == 750 {
                assert!(device.stand_square(SQUARE));
            }
            *hold = answer.hold.or(Some(1.0));
            torques.push(answer.torque);
        }
    }
    legs.map(|leg| leg.4)
}

#[test]
fn the_firmware_changes_nothing_but_a_delay() {
    let story = tell(15, Trouble::Nothing);
    for (leg, alone) in story.legs.iter().zip(without_firmware(15.0)) {
        let (mut off, mut all, mut count) = (0.0, 0.0, 0);
        for turned in leg.turned.iter().filter(|x| x.time > 8.0) {
            // The command is there 1 ms after the reading, so the motor has it at the next look.
            let i = (turned.time / 0.002).round() as usize;
            let Some(alone) = i.checked_sub(2).and_then(|i| alone.get(i)) else {
                continue;
            };
            off += (turned.torque - alone).powi(2);
            all += alone.powi(2);
            count += 1;
        }
        let (off, all) = ((off / count as f32).sqrt(), (all / count as f32).sqrt());
        println!("{off} of {all} N·m");
        assert!(all > 3.0 && off < 0.05 * all, "{off} of {all} N·m");
    }
}

#[test]
fn the_insole_feels_the_calf_and_does_not_steer() {
    let story = tell(40, Trouble::Nothing);
    let [own, other] = both(STANDS).map(|(_, worn)| worn);
    // While the foot is flat and the other one in the air, all of the weight is 5 cm in front of the ankle.
    let truth = 75.0 * 9.81 * 0.05;
    let mut seen = 0;
    for status in &story.legs[0].status {
        let time = status.at.as_micros() as f64 * 1e-6;
        let before = time - 0.02;
        if time > 30.0
            && [time, before].map(|t| (own.touch(t), other.touch(t)))
                == [(Touch::Flat, Touch::Air); 2]
        {
            let felt = status.value.felt.unwrap();
            assert!(
                (felt.calf - truth).abs() < 0.15 * truth,
                "{felt:?}, {truth}"
            );
            // It is never sure without the force on the other foot, which comes over the link.
            assert!(felt.sure > 0.5, "{felt:?}");
            seen += 1;
        }
    }
    assert!(seen > 500, "{seen}");
}

#[test]
fn a_bus_that_hangs_stops_both_motors() {
    let story = tell(12, Trouble::Hangs(PUSHES, 99.0));
    assert_eq!(
        story.causes,
        [Some(Fault::Silence), Some(Fault::OtherStopped)]
    );
    let [right, left] = story.legs;
    // The last reading may have been 2 ms ago, and the command took 1 ms.
    let limit = SILENCE.as_micros() as f64 * 1e-6 + 0.002;
    assert!(right.safe.unwrap() - PUSHES <= limit, "{:?}", right.safe);
    // The word takes 1 ms, and the other leg hears it with its next reading.
    let later = left.safe.unwrap() - right.safe.unwrap();
    assert!((0.0..=0.005).contains(&later), "{later}");
    assert_eq!(right.range(PUSHES + limit + 0.002, 12.0), (0.0, 0.0));
    assert_eq!(left.range(PUSHES + limit + 0.01, 12.0), (0.0, 0.0));
}

#[test]
fn the_stop_button_of_one_leg_stops_both() {
    let story = tell(12, Trouble::Stop(PUSHES));
    assert_eq!(
        story.causes,
        [Some(Fault::Button), Some(Fault::OtherStopped)]
    );
    for leg in &story.legs {
        assert!(leg.safe.unwrap() - PUSHES < 0.006, "{:?}", leg.safe);
        assert_eq!(leg.range(PUSHES + 0.008, 12.0), (0.0, 0.0));
    }
}

#[test]
fn bad_readings_let_go_and_then_it_goes_on() {
    let story = tell(25, Trouble::Nan(PUSHES, PUSHES + 0.05));
    assert_eq!(story.causes, [None; 2]);
    let right = &story.legs[0];
    // 1500 N·m/s are 3 N·m with each reading, so 25 N·m are gone after 17 ms.
    assert_eq!(right.range(PUSHES + 0.022, PUSHES + 0.05), (0.0, 0.0));
    assert!(right.range(20.0, 25.0).0 > 10.0, "it never came back");
}

#[test]
fn without_a_link_or_a_picture_it_lets_go_softly_and_comes_back() {
    for trouble in [
        Trouble::Unplugged(PUSHES, PUSHES + 3.0),
        Trouble::Dark(PUSHES, PUSHES + 3.0),
    ] {
        let story = tell(25, trouble);
        assert_eq!(story.causes, [None; 2], "{trouble:?}");
        let right = &story.legs[0];
        let (most, least) = right.range(PUSHES + 1.0, PUSHES + 3.0);
        assert!(most < 0.01 && least > -0.01, "{trouble:?}: {most} {least}");
        assert!(
            right.range(20.0, 25.0).0 > 10.0,
            "{trouble:?}: it never came back"
        );
        // No more than the limits allow, and 1 ms of them more, because the command may come between two looks.
        for two in right.turned.windows(2) {
            let jump = (two[1].torque - two[0].torque).abs();
            assert!(jump < 1500.0 * 0.004 + 0.01, "{trouble:?}: {two:?}");
        }
    }
}
