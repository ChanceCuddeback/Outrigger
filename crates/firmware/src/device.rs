//! The waves of one device, and the riders that they connect.

use embassy_time::Duration;
use outrigger_ankle::CELLS;
use surf::{
    Either, Merge, Pass, Rider, Sample, Sink, Source,
    halt::{Guarded, Halt, SafeState},
    wave::{Latest, LatestRx, LatestTx, Overflow, Queue, QueueRx, QueueTx},
};

use crate::{
    brain::{Brain, Out, Status},
    event::{Event, Motion, Picture},
    word::BYTES,
};

/// The motor is switched off for good if it gets no command for so long. Those are 10 readings. Until then, it goes on with the last one.
pub const SILENCE: Duration = Duration::from_millis(20);

/// Everything that one device needs between its drivers, its controller and its motor. Put it into a `static`.
///
/// `F` is your type for the cause of a stop. It needs at least the three that [`control`](Self::control) and [`drive`](Self::drive) ask for, and the one for
/// `Halt::supervise`. Add those of your board, such as a fault of the motor's driver.
#[derive(Debug)]
pub struct Device<F: Clone> {
    halt: Halt<F, 1>,
    motion: Queue<Sample<Motion>, 2>,
    pictures: Queue<Sample<Picture>, 1>,
    heard: Queue<Sample<[u8; BYTES]>, 2>,
    cells: Latest<Sample<[f32; CELLS]>, 1>,
    warmth: Latest<f32, 1>,
    button: Queue<(), 1>,
    torque: Latest<Sample<f32>, 1>,
    said: Latest<[u8; BYTES], 1>,
    status: Latest<Sample<Status>, 2>,
}

/// What was thrown away because the controller was too slow.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Lost {
    /// Readings of the IMUs and the encoder. Now and then one does no harm.
    pub motion: u32,
    /// Pictures.
    pub pictures: u32,
    /// Words of the other device.
    pub words: u32,
}

impl<F: Clone> Device<F> {
    /// Nothing has arrived yet.
    #[must_use]
    pub const fn new() -> Self {
        // Old readings are worth nothing, so the oldest ones go first.
        Self {
            halt: Halt::new(),
            motion: Queue::new(Overflow::DropOldest),
            pictures: Queue::new(Overflow::DropOldest),
            heard: Queue::new(Overflow::DropOldest),
            cells: Latest::new(),
            warmth: Latest::new(),
            button: Queue::new(Overflow::DropOldest),
            torque: Latest::new(),
            said: Latest::new(),
            status: Latest::new(),
        }
    }

    /// Stops the motor for good. Trip it from anywhere, such as from a stop button or if the motor's driver reports a fault. Give it to `supervise`, so that it feeds the
    /// watchdog.
    ///
    /// The rider of [`control`](Self::control) is the one that waits in its `tripped`, so do not wait there yourself. Look at its `cause`.
    pub const fn halt(&self) -> &Halt<F, 1> {
        &self.halt
    }

    /// For the rider that reads IMUs and encoder, 500 times per second.
    pub const fn motion(&self) -> QueueTx<'_, Sample<Motion>, 2> {
        self.motion.tx()
    }

    /// For the rider that reads the lidar.
    pub const fn pictures(&self) -> QueueTx<'_, Sample<Picture>, 1> {
        self.pictures.tx()
    }

    /// For the rider that hears the other device.
    pub const fn heard(&self) -> QueueTx<'_, Sample<[u8; BYTES]>, 2> {
        self.heard.tx()
    }

    /// For the rider that reads the insole. A device without one never uses it.
    pub fn cells(&self) -> LatestTx<'_, Sample<[f32; CELLS]>, 1> {
        self.cells.tx()
    }

    /// For the rider that reads the thermistor in the motor, in °C.
    pub fn warmth(&self) -> LatestTx<'_, f32, 1> {
        self.warmth.tx()
    }

    /// For the button that says: I stand still on level ground.
    pub const fn button(&self) -> QueueTx<'_, (), 1> {
        self.button.tx()
    }

    /// For the rider that speaks to the other device. Only one.
    pub fn said(&self) -> LatestRx<'_, [u8; BYTES], 1> {
        self.said.rx()
    }

    /// For a light, a screen or a log. At most two.
    pub fn status(&self) -> LatestRx<'_, Sample<Status>, 2> {
        self.status.rx()
    }

    /// What was lost so far.
    pub fn lost(&self) -> Lost {
        Lost {
            motion: self.motion.lost(),
            pictures: self.pictures.lost(),
            words: self.heard.lost(),
        }
    }

    /// The rider with the controller. It trips the [`halt`](Self::halt) with `other_stopped` if the other device has stopped while this one runs.
    ///
    /// It is not guarded, so it goes on after a stop and tells the other device.
    pub fn control(
        &self,
        brain: Brain,
        other_stopped: F,
    ) -> Rider<Inputs<'_, F>, Brain, Outputs<'_, F>> {
        Rider::new(
            Inputs(Merge::new(
                Merge::new(self.motion.rx(), &self.halt),
                Merge::new(
                    Merge::new(self.pictures.rx(), self.heard.rx()),
                    Merge::new(
                        self.cells.rx(),
                        Merge::new(self.warmth.rx(), self.button.rx()),
                    ),
                ),
            )),
            brain,
            Outputs {
                halt: &self.halt,
                other_stopped,
                torque: self.torque.tx(),
                said: self.said.tx(),
                status: self.status.tx(),
            },
        )
    }

    /// The rider with the motor. It gets its first command once the device has begun. From then on, it trips the [`halt`](Self::halt) with `silence` if there is no
    /// command for [`SILENCE`].
    ///
    /// The `motor` gets the torque at the ankle in N·m, where positive pushes the toes **down**. Its encoder counts toes **up** as positive, so take care of
    /// the sign. `make_safe` has to let go: no torque, and not a brake.
    pub fn drive<M>(
        &self,
        motor: M,
        silence: F,
    ) -> Guarded<'_, LatestRx<'_, Sample<f32>, 1>, Pass, M, F, 1>
    where
        M: Sink<Sample<f32>> + SafeState,
    {
        Rider::new(self.torque.rx(), Pass, motor)
            .guarded_by(&self.halt)
            .trip_if_idle(SILENCE, silence)
    }
}

impl<F: Clone> Default for Device<F> {
    fn default() -> Self {
        Self::new()
    }
}

/// Everything that the controller hears, as [`Event`]s.
#[derive(Debug)]
#[expect(clippy::type_complexity, reason = "it is only written once")]
pub struct Inputs<'a, F: Clone>(
    Merge<
        Merge<QueueRx<'a, Sample<Motion>, 2>, &'a Halt<F, 1>>,
        Merge<
            Merge<QueueRx<'a, Sample<Picture>, 1>, QueueRx<'a, Sample<[u8; BYTES]>, 2>>,
            Merge<
                LatestRx<'a, Sample<[f32; CELLS]>, 1>,
                Merge<LatestRx<'a, f32, 1>, QueueRx<'a, (), 1>>,
            >,
        >,
    >,
);

impl<F: Clone> Source for Inputs<'_, F> {
    type Item = Event;

    async fn next(&mut self) -> Event {
        use Either::{First, Second};
        match self.0.next().await {
            First(First(motion)) => Event::Motion(motion),
            First(Second(_)) => Event::Halted,
            Second(First(First(picture))) => Event::Picture(picture),
            Second(First(Second(word))) => Event::Word(word),
            Second(Second(First(cells))) => Event::Cells(cells),
            Second(Second(Second(First(celsius)))) => Event::Warmth(celsius),
            Second(Second(Second(Second(())))) => Event::Stand,
        }
    }
}

/// Where everything goes that the controller says.
#[derive(Debug)]
pub struct Outputs<'a, F: Clone> {
    halt: &'a Halt<F, 1>,
    other_stopped: F,
    torque: LatestTx<'a, Sample<f32>, 1>,
    said: LatestTx<'a, [u8; BYTES], 1>,
    status: LatestTx<'a, Sample<Status>, 2>,
}

impl<F: Clone> Sink<Out> for Outputs<'_, F> {
    async fn put(&mut self, out: Out) {
        // What stops the motor comes first.
        if out.stop {
            self.halt.trip(self.other_stopped.clone());
        }
        if let Some(torque) = out.torque {
            self.torque.put(torque).await;
        }
        if let Some(word) = out.word {
            self.said.put(word).await;
        }
        if let Some(status) = out.status {
            self.status.put(status).await;
        }
    }
}
