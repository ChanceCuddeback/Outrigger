//! An insole between the foot and the plate of the device: how hard the calf pulls.
//!
//! While the foot is flat on the floor, it does not move, so no IMU can tell how hard the calf works. But the calf presses the foot down in front of
//! the ankle, and the force times its distance to the ankle is the torque of the calf. **The motor is not in it,** because it pushes on the plate, and the
//! plate on the floor. An insole below the plate would feel both together.
//!
//! # How it finds its scale
//!
//! Force sensors of this kind (FSRs) are cheap and thin, and off by 10 % and more. They also cover only a part of the sole, and nobody knows which share of the
//! force that is. But both feet together always carry the weight, more or less. So:
//!
//! 1. For the first 3 s on the floor, it guesses that each foot carries half of the weight on average.
//! 2. From then on, a small Kalman filter changes the scale of each row of cells, so that the force on this foot is what the
//!    [other device](Calf::hear) leaves over.
//! 3. It remembers how far off that was lately. People bob up and down, so it is always off a bit, by about 15 % at a normal pace. But that is the same in each step,
//!    whichever foot carries. If it is off by more while *this* foot carries than while the other one does, this insole is wrong, such as with a dead cell, and not
//!    [`sure`](Felt::sure).
//!    Nor is it if the weight is off by so much that nobody bobs like that.
//!
//! # What does not work
//!
//! - **It needs the other device.** Without it, it is never sure.
//! - **It does not notice if both insoles are wrong in the same way,** such as with the same row dead in both.
//! - **A poor layout stays poor.** If force gets between the rows, they read too little, and it gets less sure.
//! - It does not feel forces along the sole. They turn the foot as well, a bit.
//! - Straps that pull the foot onto the plate press on the cells, too. Put them on loosely, or there is some torque in the air.
//! - Whoever holds on to a handrail carries less. That looks as if the cells read too little.

use trimline::{
    imu::GRAVITY,
    nalgebra::{ComplexField, Matrix1, RowSVector, SMatrix, SVector, Vector1},
    skeg::{
        Controller, Elapsed,
        kalman::{Estimate, LinearMotion, Motion, Offset, Prediction, RootEstimate},
    },
};

use crate::smooth::fades;

/// What the insole says.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Felt {
    /// How hard the calf pulls the toes down, in N·m.
    pub calf: f32,
    /// How much of the weight is on this foot, where 1 is all of it. Give that to the [other device](Calf::hear). `None` before it knows a scale.
    pub force: Option<f32>,
    /// How sure it is of the calf, from 0 to 1.
    pub sure: f32,
}

/// Turns what `N` rows of cells read into the torque of the calf.
#[derive(Clone, Copy, Debug)]
pub struct Calf<const N: usize> {
    /// In m in front of the ankle.
    places: [f32; N],
    /// Of the person, in N.
    weight: f32,
    other: Option<f32>,
    state: CalfState<N>,
}

/// What [`Calf`] remembers.
#[derive(Clone, Copy, Debug)]
pub struct CalfState<const N: usize> {
    /// The sum of all rows on average, and for how long, in s.
    first: (f32, f32),
    /// What each row has to be multiplied with, on top of the same scale for all.
    scales: RootEstimate<f32, N>,
    /// The sums of readings and of the force on the other foot times the time, and that time. Until the next correction.
    since: ([f32; N], f32, f32),
    /// How far the weight was off lately, squared: while this foot carried, and while the other one did.
    off: [f32; 2],
    /// Since when the other device is silent, in s.
    alone: f32,
}

/// For so long, both feet are taken to carry the same, in s.
const FIRST: f32 = 3.0;
/// The scales are corrected so often, in s.
const EVERY: f32 = 0.1;
/// At first, the scale of each row may be off by this share.
const UNKNOWN: f32 = 0.6;
/// The same for scales from an earlier walk.
const KNOWN: f32 = 0.3;
/// It starts as if the weight had been off by this share.
const PROVES: f32 = 0.4;
/// The cells wear out, creep and get warm. So much may change in one second, as a share.
const CHANGES: f32 = 0.02;
/// People bob up and down, so the floor does not push with exactly their weight. For the scales, that counts as off by this share. It is more than it is, because it is
/// the same in each step and not by chance.
const BOBS: f32 = 0.4;
/// When a heel lands hard, the floor may push with some times the weight for a moment. So nothing more than this share counts for the scales.
const LANDS: f32 = 0.3;
/// The same for how far off it was lately. This has to be above [`NONSENSE`].
const SPIKES: f32 = 0.5;
/// How far the scale of a row may be from that for all.
const SCALES: (f32, f32) = (0.5, 2.0);
/// It remembers for so long how far the weight was off, in s.
const LATELY: f32 = 2.0;
/// How much more the weight may be off while this foot carries than while the other one does, as a share of it. Sure up to the first number, and not sure at all
/// from the second one on.
const WRONG: (f32, f32) = (0.15, 0.25);
/// The same for how far it is off at all. At a normal pace, people bob by about 0.18, and by more if they are fast. Cells that do not lie where the foot
/// pushes look like that as well.
const NONSENSE: (f32, f32) = (0.3, 0.45);
/// After so many s without the other device, it gets less sure, and lets go.
const SILENT: (f32, f32) = (0.1, 0.3);
/// After a longer gap than this, in s, what was added up is thrown away.
const LONGEST_GAP: f32 = 0.1;

impl<const N: usize> Calf<N> {
    /// `places` says how far in front of the ankle the middle of each row is, in m. `kg` is the weight of the person. If one of them makes no sense, it is never sure.
    #[must_use]
    pub fn new(places: [f32; N], kg: f32) -> Self {
        let sane = kg > 0.0 && kg.is_finite() && places.iter().all(ComplexField::is_finite);
        let known = Estimate::new(
            SVector::repeat(1.0),
            SMatrix::from_diagonal_element(UNKNOWN * UNKNOWN),
        );
        Self {
            places: if sane { places } else { [0.0; N] },
            weight: if sane { kg * GRAVITY as f32 } else { 0.0 },
            other: None,
            state: CalfState {
                first: (0.0, 0.0),
                scales: RootEstimate::new(known),
                since: ([0.0; N], 0.0, 0.0),
                off: [1.0, 0.0],
                alone: f32::MAX,
            },
        }
    }

    /// Starts with the [scales](Self::scales) of an earlier walk in place of nothing. It is not sure before they fit for some steps.
    ///
    /// Scales that make no sense, such as NaN or negative ones, are the same as none.
    #[must_use]
    pub fn knowing(mut self, scales: [f32; N]) -> Self {
        let common = scales.iter().sum::<f32>() / N as f32;
        if common.is_finite() && common > 0.0 && scales.iter().all(|scale| *scale >= 0.0) {
            self.state.first = (0.5 / common, FIRST);
            self.state.scales = RootEstimate::new(Estimate::new(
                SVector::from_fn(|i, _| scales[i] / common),
                SMatrix::from_diagonal_element(KNOWN * KNOWN),
            ));
            self.state.off = [PROVES * PROVES, 0.0];
        }
        self
    }

    /// Hears from the other device how much of the weight is on its foot, which is its [`force`](Felt::force). `None` if it is silent or does not know.
    pub fn hear(&mut self, force: Option<f32>) {
        self.other = force.filter(ComplexField::is_finite);
    }

    /// What each row is multiplied with to get a share of the weight. `None` before it knows.
    #[must_use]
    pub fn scales(&self) -> Option<[f32; N]> {
        let common = self.common()?;
        let scales = self.state.scales.estimate().mean;
        Some(core::array::from_fn(|i| common * scales[i]))
    }

    /// The same scale for all rows, from the first seconds.
    fn common(&self) -> Option<f32> {
        let (average, seconds) = self.state.first;
        (seconds >= FIRST && average > 0.0 && self.weight > 0.0).then_some(0.5 / average)
    }

    /// Makes the force on this foot fit to what the other foot leaves over.
    fn correct(&mut self, common: f32) {
        let (sums, other, seconds) =
            core::mem::replace(&mut self.state.since, ([0.0; N], 0.0, 0.0));
        let rows = RowSVector::<f32, N>::from_fn(|_, i| common * sums[i] / seconds);
        // Each row wanders on its own.
        let wander = SMatrix::from_diagonal_element(CHANGES * CHANGES);
        let before = self.state.scales.estimate().mean;
        let known = self
            .state
            .scales
            .moved(&LinearMotion::new(SMatrix::zeros(), wander).step(&before, seconds));
        let other = other / seconds;
        let own = (rows * known.estimate().mean)[0];
        let off = 1.0 - other - own;
        let missed = off.clamp(-SPIKES, SPIKES);
        // What is left over by one foot is carried by the other one.
        for (known, carries) in self.state.off.iter_mut().zip([1.0 - other, 1.0 - own]) {
            let counts = seconds * carries.clamp(0.0, 1.0);
            *known += (missed * missed - *known) * counts / (counts + 0.5 * LATELY);
        }
        let fused = Prediction::from_root(&known)
            .correct(
                Vector1::new(off.clamp(-LANDS, LANDS)),
                rows,
                Matrix1::new(BOBS * BOBS),
                &mut Offset::default(),
            )
            .known();
        let fused = fused.estimate();
        // No cell reads less if more is on it. Without this, a row that feels little may get a negative scale, to explain why somebody bobs.
        self.state.scales = RootEstimate::new(Estimate::new(
            fused.mean.map(|scale| scale.clamp(SCALES.0, SCALES.1)),
            fused.covariance,
        ));
    }
}

impl<const N: usize> Controller for Calf<N> {
    type Scalar = f32;
    /// What each row reads, in any unit, as long as it grows with the force and is 0 without any.
    type Input = [f32; N];
    type Output = Felt;
    type State = CalfState<N>;

    /// `None` if one of the readings or the time makes no sense, such as NaN or a negative force.
    fn step(&mut self, readings: &[f32; N], time: Elapsed<f32>) -> Option<Felt> {
        let seconds = time.since_last;
        if !time.is_valid()
            || !readings
                .iter()
                .all(|reading| (0.0..f32::MAX).contains(reading))
        {
            return None;
        }
        if seconds > LONGEST_GAP {
            self.state.since = ([0.0; N], 0.0, 0.0);
        }
        self.state.alone = if self.other.is_some() {
            0.0
        } else {
            (self.state.alone + seconds).min(f32::MAX)
        };
        let sum: f32 = readings.iter().sum();
        let Some(common) = self.common() else {
            let (average, seen) = &mut self.state.first;
            // Without any time, there is nothing to average. The very first reading may be like that.
            if seconds > 0.0 && (sum > 0.0 || *seen > 0.0) {
                *seen += seconds;
                *average += (sum - *average) * seconds / *seen;
            }
            return Some(Felt {
                calf: 0.0,
                force: None,
                sure: 0.0,
            });
        };
        if let Some(other) = self.other.filter(|_| seconds <= LONGEST_GAP) {
            let (sums, others, since) = &mut self.state.since;
            for (sum, reading) in sums.iter_mut().zip(readings) {
                *sum += reading * seconds;
            }
            *others += other * seconds;
            *since += seconds;
            if *since >= EVERY {
                self.correct(common);
            }
        }
        let scales = self.state.scales.estimate().mean;
        let (force, calf) = readings.iter().zip(&self.places).zip(scales.iter()).fold(
            (0.0, 0.0),
            |(force, calf), ((reading, place), scale)| {
                let on = common * scale * reading;
                (force + on, calf + on * place)
            },
        );
        let [own, others] = self.state.off;
        let worse = ComplexField::sqrt((own - others).max(0.0));
        let all = ComplexField::sqrt(own);
        Some(Felt {
            calf: self.weight * calf,
            force: Some(force),
            sure: fades(worse, WRONG) * fades(all, NONSENSE) * fades(self.state.alone, SILENT),
        })
    }

    fn state(&self) -> Self::State {
        self.state
    }

    fn restore(&mut self, state: Self::State) {
        self.state = state;
    }
}
