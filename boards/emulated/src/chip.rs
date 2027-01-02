//! Somebody stands, presses the button and walks. Then the bus of the IMUs hangs. The first thing that is wrong ends the program with an error.

use core::{
    cell::Cell,
    future::pending,
    hint::black_box,
    panic::PanicInfo,
    sync::atomic::{AtomicBool, AtomicU32, Ordering::Relaxed},
};

use cortex_m_semihosting::{
    debug::{self, EXIT_FAILURE, EXIT_SUCCESS},
    hprintln,
};
use critical_section::Mutex;
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Timer};
use outrigger_ankle::{Side, Wearer};
use outrigger_firmware::{
    BYTES, Brain, Device, Event, Motion, Picture, SILENCE, STILL, Stage, Status, Word,
};
use surf::{
    Pass, Ride, Rider, Sample, Sink, Source,
    halt::SafeState,
    launch,
    time::{Sampler, Sensor},
};
use trimline::{imu::Imu, nalgebra::Vector3};

/// Of the leg in `recordings::worn`.
const WEARER: Wearer = Wearer {
    kg: 75.0,
    leg: 0.93,
    sole: [-0.06, 0.135, 0.083],
    foot: 1.3,
    middle: [0.05, -0.05],
    turns: 0.02,
    drop_foot: false,
};
const SQUARE: f32 = 1.3;

/// 7 numbers for each reading: first one of the leg that stands, and then those of one stride, every 2 ms.
static MOTION: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/motion.bin"));
/// The pictures of one stride, every 22 ms, with 312 points each.
static PICTURES: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/pictures.bin"));
const POINTS: usize = 312;
const STRIDE: u64 = 1_100_000;
/// From the light to the picture.
const LATE: Duration = Duration::from_millis(34);
/// The person begins to walk after so long.
const WALKS: Instant = Instant::from_millis(3_000);

#[derive(Clone, Copy, Debug, PartialEq)]
enum Fault {
    Silence,
    Stuck,
    OtherStopped,
}

static DEVICE: Device<Fault> = Device::new();
/// The bus of the IMUs does not answer anymore.
static HANGS: AtomicBool = AtomicBool::new(false);
static FED: AtomicU32 = AtomicU32::new(0);

/// What the motor was told.
#[derive(Clone, Copy)]
struct Turned {
    now: f32,
    /// The largest torque so far, and the largest one while the leg swings, in N·m.
    most: f32,
    swings: f32,
    /// The longest time from a reading to its torque.
    late: Duration,
    safe: Option<Instant>,
}

static TURNED: Mutex<Cell<Turned>> = Mutex::new(Cell::new(Turned {
    now: 0.0,
    most: 0.0,
    swings: 0.0,
    late: Duration::MIN,
    safe: None,
}));

fn turned() -> Turned {
    critical_section::with(|cs| TURNED.borrow(cs).get())
}

fn number(from: &[u8], i: usize) -> f32 {
    f32::from_le_bytes([0, 1, 2, 3].map(|byte| from[4 * i + byte]))
}

/// How long the leg has walked within this stride, in µs. `None` while it stands.
fn walked(at: Instant) -> Option<u64> {
    Some(at.checked_duration_since(WALKS)?.as_micros() % STRIDE)
}

fn motion(at: Instant) -> Motion {
    let row = walked(at).map_or(0, |micros| 1 + (micros / 2_000) as usize);
    let of = |i: usize| number(MOTION, 7 * row + i);
    let imu = |i: usize| Imu {
        gyro: Vector3::new(0.0, of(i), 0.0),
        accel: Vector3::new(of(i + 1), 0.0, of(i + 2)),
    };
    Motion {
        imus: [imu(0), imu(3)],
        encoder: of(6),
    }
}

/// The last picture whose light was back at that moment.
fn picture(at: Instant) -> Sample<Picture> {
    let (row, ago) = walked(at).map_or((0, 0), |micros| (micros / 22_000, micros % 22_000));
    let from = 2 * POINTS * row as usize;
    let point = |i: usize| [0, 1].map(|axis| number(PICTURES, from + 2 * i + axis));
    Sample::new(
        at - Duration::from_micros(ago),
        Picture::new((0..POINTS).map(point)),
    )
}

struct Imus;

impl Sensor for Imus {
    type Value = Motion;

    async fn read(&mut self) -> Motion {
        if HANGS.load(Relaxed) {
            pending::<()>().await;
        }
        motion(Instant::now())
    }
}

struct Lidar;

impl Source for Lidar {
    type Item = Sample<Picture>;

    async fn next(&mut self) -> Self::Item {
        Timer::after_millis(22).await;
        picture(Instant::now().max(Instant::MIN + LATE) - LATE)
    }
}

/// What the left device says. Its foot is half a stride behind, so its heel lands a moment before the right one leaves the floor.
fn said(now: Instant, number: u16) -> Sample<[u8; BYTES]> {
    // The right heel has landed 0.25 s before the table begins. So the left one lands after 0.3 s, and leaves 0.64 s later.
    let stands = walked(now).is_none_or(|micros| (300_000..940_000).contains(&micros));
    let word = Word {
        side: Side::Left,
        number,
        hold: Some(if stands { 1.0 } else { 0.0 }),
        rise: 0.0,
        needed: 0.0,
        force: None,
        halted: false,
    };
    Sample::new(now, word.encode())
}

/// The left device, with the number of its last word.
struct Other(u16);

impl Source for Other {
    type Item = Sample<[u8; BYTES]>;

    async fn next(&mut self) -> Self::Item {
        Timer::after_millis(10).await;
        self.0 = self.0.wrapping_add(1);
        said(Instant::now(), self.0)
    }
}

struct Motor;

impl Sink<Sample<f32>> for Motor {
    async fn put(&mut self, torque: Sample<f32>) {
        let late = Instant::now() - torque.at;
        // In the middle of the swing. It takes some steps to learn how the foot is tilted, as on a computer.
        let swings = torque.at > WALKS + Duration::from_secs(5)
            && walked(torque.at).is_some_and(|at| (500_000..700_000).contains(&at));
        critical_section::with(|cs| {
            let cell = TURNED.borrow(cs);
            let mut turned = cell.get();
            turned.now = torque.value;
            turned.most = turned.most.max(torque.value);
            if swings {
                turned.swings = turned.swings.max(torque.value);
            }
            turned.late = turned.late.max(late);
            cell.set(turned);
        });
    }
}

impl SafeState for Motor {
    async fn make_safe(&mut self) {
        critical_section::with(|cs| {
            let cell = TURNED.borrow(cs);
            cell.set(Turned {
                now: 0.0,
                safe: Some(Instant::now()),
                ..cell.get()
            });
        });
    }
}

#[embassy_executor::task]
async fn supervise() {
    let every = Duration::from_millis(50);
    let halt = DEVICE.halt();
    let not_safe = halt.supervise(every, every, Fault::Stuck, || {
        FED.fetch_add(1, Relaxed);
    });
    panic!("the motor is not off: {:?}", not_safe.await);
}

fn brain() -> Brain {
    Brain::new(Side::Right, &WEARER, SQUARE)
}

async fn status() -> Status {
    // The newest one is there at once, and the one after it is fresh.
    let mut status = DEVICE.status();
    status.next().await;
    status.next().await.value
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let Some(chip) = cortex_m::Peripherals::take() else {
        panic!("somebody else has the timer");
    };
    crate::clock::start(chip.SYST);

    launch!(
        spawner,
        acquire = Rider::new(
            Sampler::every(Duration::from_millis(2), Imus),
            Pass,
            DEVICE.motion()
        )
    );
    launch!(spawner, look = Rider::new(Lidar, Pass, DEVICE.pictures()));
    launch!(spawner, hear = Rider::new(Other(0), Pass, DEVICE.heard()));
    launch!(
        spawner,
        control = DEVICE.control(brain(), Fault::OtherStopped)
    );
    launch!(spawner, drive = DEVICE.drive(Motor, Fault::Silence));
    Timer::after_millis(1).await;
    spawner.spawn(supervise().expect("it runs once"));

    Timer::at(Instant::from_millis(1_000)).await;
    assert_eq!(status().await.stage, Stage::Ready);
    DEVICE.button().put(()).await;
    Timer::after_millis((STILL * 1e3) as u64 + 100).await;
    assert_eq!(status().await.stage, Stage::Runs);
    hprintln!("ok: it begins {} s after the button", STILL);

    Timer::at(WALKS + Duration::from_secs(8)).await;
    let (now, walked) = (status().await, turned());
    assert!(now.trust > 0.9, "{now:?}");
    assert!(
        walked.most > 10.0 && walked.most < 25.0,
        "{} N·m",
        walked.most
    );
    assert!(walked.swings < 0.5, "{} N·m in the air", walked.swings);
    let lost = DEVICE.lost();
    assert_eq!(DEVICE.halt().cause(), None);
    hprintln!(
        "ok: it pushes with up to {:.1} N·m, and {:.2} in the air",
        walked.most,
        walked.swings
    );
    hprintln!(
        "    the torque comes {} us after the reading at most, {:?}",
        walked.late.as_micros(),
        lost
    );
    assert!(lost.motion == 0 && lost.pictures == 0 && lost.words == 0);

    // Just while it pushes.
    while turned().now < 10.0 {
        Timer::after_millis(1).await;
    }
    HANGS.store(true, Relaxed);
    let hung = Instant::now();
    Timer::after(SILENCE + Duration::from_millis(5)).await;
    let (cause, safe) = (DEVICE.halt().cause(), turned().safe);
    assert_eq!(cause, Some(Fault::Silence));
    let Some(safe) = safe else {
        panic!("the motor still pushes");
    };
    let word = Word::decode(&DEVICE.said().next().await);
    assert!(word.is_ok_and(|word| word.halted), "{word:?}");
    hprintln!(
        "ok: without readings, the motor is off after {} us, and the other leg hears of it",
        (safe - hung).as_micros()
    );

    let fed = FED.load(Relaxed);
    Timer::after_secs(1).await;
    assert!(FED.load(Relaxed) > fed + 10 && turned().now == 0.0);
    hprintln!("ok: the watchdog gets fed, because the motor is off");
    measure();
    debug::exit(EXIT_SUCCESS);
}

/// How many instructions something takes. It is always the same number, because the emulator takes 8 ns for each.
fn instructions(work: impl FnOnce()) -> u32 {
    let start = Instant::now();
    work();
    ((Instant::now() - start).as_micros() * 1_000 / 8) as u32
}

/// What each reading and each picture costs. Somebody stands for 1.5 s, and then walks for two strides. The second one counts.
fn measure() {
    let mut brain = brain();
    let (mut steps, mut looks, mut runs) = ((0, 0), (0, 0), false);
    brain.ride(Event::Stand);
    for i in 0..750 + 2 * 550_u16 {
        let (at, counts) = (
            WALKS - Duration::from_millis(1_500) + Duration::from_millis(2 * u64::from(i)),
            i >= 750 + 550,
        );
        if i % 5 == 0 {
            brain.ride(Event::Word(said(at, i)));
        }
        let reading = Event::Motion(Sample::new(at, motion(at)));
        let cost = instructions(|| {
            runs =
                black_box(brain.ride(black_box(reading))).is_some_and(|out| out.torque.is_some());
        });
        if counts {
            assert!(runs, "it costs less before it has begun");
            steps = (steps.0 + cost, steps.1.max(cost));
        }
        if i % 11 == 10 {
            let picture = Event::Picture(picture(at));
            let cost = instructions(|| {
                black_box(brain.ride(black_box(picture)));
            });
            if counts {
                looks = (looks.0 + cost, looks.1.max(cost));
            }
        }
    }
    hprintln!(
        "{:>7} instructions for a reading, {} at most",
        steps.0 / 550,
        steps.1
    );
    hprintln!(
        "{:>7} instructions for a picture, {} at most",
        looks.0 / 50,
        looks.1
    );
    for (what, bytes) in [
        ("the controller", size_of::<Brain>()),
        ("the waves", size_of::<Device<Fault>>()),
        ("one event", size_of::<Event>()),
    ] {
        hprintln!("{:>7} bytes: {}", bytes, what);
    }
}

#[panic_handler]
fn panic(info: &PanicInfo) -> ! {
    hprintln!("{}", info);
    debug::exit(EXIT_FAILURE);
    loop {
        cortex_m::asm::wfi();
    }
}
