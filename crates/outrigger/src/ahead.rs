//! Sees a step up before the foot gets there, with a small lidar on the shank.
//!
//! [`clearance`](crate::clearance) lifts the toes higher after they came too low. So it cannot help on the first stair. [`Ahead`] looks at the floor in
//! front of the foot, and lifts the toes before.
//!
//! 1. Each picture of the lidar is a list of points, forward and up from the ankle along the shank. The shank was tilted when the light came back,
//!    so the points get turned by the tilt **of that moment**, not of now.
//! 2. That gives the height of the floor in slices of 3 cm. A **step up** is where the floor beyond a slice is higher than before it. A slope of 6° rises by
//!    1 cm over that distance, and a stair by 15 cm.
//! 3. The [`rise`](Ahead::rise) follows the highest step in view, and fades within a second. The higher it is, the higher the toes go, up to a limit. There is
//!    no kind of ground in it, and nothing jumps.
//!
//! It does not say how much room the toes will have. A lidar on the shank cannot know that: on stairs, the foot lands two steps higher, which is about as
//! high as the lidar, and the shank tips forward and looks down. It sees the step in between.
//!
//! # What does not work
//!
//! - Whoever walks up to a wall, a box or a table leg gets lifted toes for the next step. That does no harm, but it is wrong.
//! - Sun, glass, water and shiny floors give no points or false ones. Trousers that hang in front of the lidar make it blind. Then nothing happens here,
//!   and [`clearance`](crate::clearance) does what it can.
//! - It sees no holes and no steps down.
//! - A step may look lower than it is, by up to a quarter, if many points are on its front.
//!
//! The first two parts would fit any robot. If a second one needs them, they belong into Trimline.

use trimline::nalgebra::ComplexField;

/// What to do about a step up.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Look {
    /// How much higher the toes go for a high step, in rad. With 0, it does nothing.
    pub raise: f32,
    /// Below the first height, in m, a step counts as flat. From the second one on, it counts in full. The first has to be well above the noise.
    pub counts: [f32; 2],
    /// After so long without seeing a step, in s, about a third of it is left.
    pub keeps: f32,
    /// How far in front of the ankle it begins to look, in m. The own foot has to be nearer than that.
    pub from: f32,
}

impl Look {
    /// Never lifts the toes.
    pub const NONE: Self = Self {
        raise: 0.0,
        counts: [0.03, 0.08],
        keeps: 1.0,
        from: 0.2,
    };
}

/// How long a slice of the floor is, in m, and how many of them there are. Together 90 cm.
const SLICE: f32 = 0.03;
const SLICES: usize = 30;
/// If anything is higher than this, in m, the picture does not count. It shows no step, but the own knee or a table.
const HIGHEST: f32 = 0.3;
/// So many points make a slice.
const ENOUGH: f32 = 3.0;
/// The tilt of the shank is kept for so many moments. With 500 per second, that is 0.25 s.
const KEPT: usize = 128;
/// How much a new picture counts if it shows a higher step. The rest is what was there before, so one bad picture does not do much.
const NEW: f32 = 0.5;

/// Watches the floor in front of one foot.
#[derive(Clone, Copy, Debug)]
pub struct Ahead {
    look: Look,
    /// The last tilts of the shank, in rad, and where the next one goes.
    tilts: [f32; KEPT],
    next: usize,
    /// How far the lidar leans back when the tilt is 0, in rad, and how steep the floor looked in the last pictures.
    lean: f32,
    floor: f32,
    rise: f32,
    /// What the lidar on the other leg sees, in m.
    told: f32,
}

impl Ahead {
    /// Has seen nothing yet.
    #[must_use]
    pub const fn new(look: Look) -> Self {
        Self {
            look,
            tilts: [0.0; KEPT],
            next: 0,
            lean: 0.0,
            floor: 0.0,
            rise: 0.0,
            told: 0.0,
        }
    }

    /// The highest step up that it has seen lately, in m. It fades.
    #[must_use]
    pub const fn rise(&self) -> f32 {
        self.rise
    }

    /// How far the lidar leans back when the shank is upright, in rad, as learned from somebody who stands.
    #[must_use]
    pub const fn lean(&self) -> f32 {
        self.lean
    }

    /// How much higher than usual the toes should go, in rad.
    #[must_use]
    pub fn raise(&self) -> f32 {
        let [from, to] = self.look.counts;
        let share = ((self.rise.max(self.told) - from) / (to - from)).clamp(0.0, 1.0);
        let raise = self.look.raise * share * share * (3.0 - 2.0 * share);
        if raise.is_finite() { raise } else { 0.0 }
    }

    /// Learns how the lidar sits, from a person who stands still on level ground: the floor that it sees has to be level.
    ///
    /// Call it after some pictures. `tilt` is how far the shank leans back at that moment, in rad. With bent knees, it leans forward, and that is no lidar
    /// that sits crooked. A number that makes no sense counts as upright.
    pub fn stand(&mut self, tilt: f32) {
        let tilt = if tilt.is_finite() { tilt } else { 0.0 };
        // The last pictures were turned by what was known then. Before somebody stood for the first time, that is 0.
        let last = self.tilts[(self.next + KEPT - 1) % KEPT];
        self.lean += last - tilt - self.floor;
        self.tilts = [tilt; KEPT];
        (self.floor, self.rise) = (0.0, 0.0);
    }

    /// Hears the [`rise`](Self::rise) of the other leg, in m. In front of the first stair, the foot that stands is one step nearer to it than the one that has to
    /// get over it next, so its lidar sees it earlier. A number that makes no sense counts as no step.
    pub fn hear(&mut self, rise: f32) {
        self.told = if rise.is_finite() { rise } else { 0.0 };
    }

    /// Forgets the steps that it has seen, but not how the lidar sits. After a gap in time, nobody knows where the foot is.
    pub const fn forget(&mut self) {
        self.told = 0.0;
        self.rise = 0.0;
    }

    /// One moment. `tilt` is how far the shank leans back, in rad: 0 if it is upright, and negative if the knee is in front of the ankle.
    pub fn step(&mut self, tilt: f32, seconds: f32) {
        let last = self.tilts[(self.next + KEPT - 1) % KEPT];
        self.tilts[self.next] = if tilt.is_finite() { tilt } else { last };
        self.next = (self.next + 1) % KEPT;
        if self.look.keeps > 0.0 && seconds > 0.0 {
            self.rise *= self.look.keeps / (self.look.keeps + seconds);
        }
    }

    /// One picture. The points are forward and up from the ankle along the shank, in m. `old` is how many moments ago the light came back.
    ///
    /// Points that make no sense, such as NaN, are left out.
    pub fn see(&mut self, points: &[[f32; 2]], old: usize) {
        let tilt = self.lean + self.tilts[(self.next + KEPT - 1 - old.min(KEPT - 1)) % KEPT];
        if let Some(steep) = steepness(points, tilt, self.look.from) {
            self.floor += NEW * (steep - self.floor);
        }
        let rise = step_up(points, tilt, self.look.from);
        self.rise += NEW * (rise - self.rise).max(0.0);
    }
}

/// How steep the floor in one picture is, in rad, from the line that fits its points best. `None` with too few points.
fn steepness(points: &[[f32; 2]], tilt: f32, from: f32) -> Option<f32> {
    let (sin, cos) = ComplexField::sin_cos(tilt);
    let (mut count, mut sums) = (0.0_f32, [0.0_f32; 4]);
    for [ahead, up] in points {
        let (x, z) = (ahead * cos - up * sin, ahead * sin + up * cos);
        if x.is_finite() && z.is_finite() && x >= from && x < from + SLICE * SLICES as f32 {
            count += 1.0;
            for (sum, new) in sums.iter_mut().zip([x, z, x * x, x * z]) {
                *sum += new;
            }
        }
    }
    let [x, z, xx, xz] = sums.map(|sum| sum / count);
    let spread = xx - x * x;
    (count >= 5.0 * ENOUGH && spread > SLICE * SLICE)
        .then(|| ComplexField::atan((xz - x * z) / spread))
}

/// The highest step up in one picture, in m, or 0. It looks from `from` on, in m in front of the ankle.
#[must_use]
pub fn step_up(points: &[[f32; 2]], tilt: f32, from: f32) -> f32 {
    let (sin, cos) = ComplexField::sin_cos(tilt);
    // The sum of the heights, and how many there are.
    let mut slices = [(0.0_f32, 0.0_f32); SLICES];
    for [ahead, up] in points {
        // Toes that go up turn the shank backward, so forward becomes up.
        let (forward, height) = (ahead * cos - up * sin, ahead * sin + up * cos);
        let slice = (forward - from) / SLICE;
        if slice.is_finite() && height.is_finite() && slice >= 0.0 && slice < SLICES as f32 {
            let slice = &mut slices[slice as usize];
            *slice = (slice.0 + height, slice.1 + 1.0);
        }
    }
    // The floor just before a slice and just beyond it. The slice between may have an edge in it, and points on the front of the step.
    let floor = |slices: &[(f32, f32)]| {
        let (sum, count) = slices
            .iter()
            .fold((0.0, 0.0), |sum, one| (sum.0 + one.0, sum.1 + one.1));
        (count >= ENOUGH).then_some(sum / count)
    };
    let most = slices
        .windows(5)
        .filter_map(|part| Some(floor(&part[3..])? - floor(&part[..2])?))
        .fold(0.0, f32::max);
    if most < HIGHEST { most } else { 0.0 }
}
