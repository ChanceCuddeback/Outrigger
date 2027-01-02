//! How far the ball of the foot is above the floor, from a small lidar on the device and the IMUs, without a sensor on the foot.
//!
//! That lidar sits on the bar at the shank, and does not see the floor below the foot. But the foot lands where the lidar has looked a moment before. So [`Floor`] keeps a
//! map of the last meters: one height for each 2 cm on the way forward. It also follows the foot over that map.
//!
//! 1. **The way of the foot.** The accelerometer on the foot is summed up twice. That is good to some mm for one step. While the foot lies still,
//!    its speed is 0, so the errors do not grow from step to step.
//! 2. **The map.** Each picture is turned by the tilt of the shank, and put where the ankle was **when the light came back**. So a slow picture is no
//!    late one: the IMUs know what has happened since.
//! 3. **They correct each other.** Where a picture shows floor that is in the map already, both should be at the same height. If they are not, the foot
//!    is a bit higher or lower than thought.
//! 4. The [gap](Floor::gap) is the height of the ball minus that of the map below it.
//!
//! # What does not work
//!
//! - Floor that was never in view has no height, and the next one in the map counts. That happens after a sharp turn, or a step to the side.
//! - If somebody walks where the lidar has not looked for more than 2.5 m, the map is empty.
//! - A lidar on the side sees the floor beside the foot. If that is higher or lower, such as on a curb along the way, the gap is wrong.
//! - Something that moves, such as a dog, stays in the map until the lidar sees that place again.
//! - It knows only forward and up. On a ramp that somebody crosses at an angle, the floor below the foot differs from that in the map.
//!
//! The map would fit any robot with legs. If a second one needs it, it belongs into Trimline.

use trimline::nalgebra::ComplexField;

/// Where things are on the foot, forward and up from the ankle, in m.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Foot {
    /// The IMU on the foot.
    pub imu: [f32; 2],
    /// The ball of the foot, at the sole.
    pub ball: [f32; 2],
    /// How far in front of the ankle it begins to look, in m. The own toes have to be nearer than that.
    pub from: f32,
}

/// How long a slice of the map is, in m, and how many there are. Together 2.56 m.
const SLICE: f32 = 0.02;
const SLICES: usize = 128;
/// The same number, for slices that may lie behind.
const AROUND: i32 = 128;
/// The last poses are kept for so many moments. With 500 per second, that is 0.25 s.
const KEPT: usize = 128;
/// So many points of the past count in one slice. More makes it slow to change, and fewer noisy.
const COUNTS: f32 = 8.0;
/// A point that is so far in front of the ankle, in m, counts half as much as one just below. An error of the tilt moves it up or down by more.
const FAR: f32 = 0.15;
/// If a picture and the map differ by more than this, in m, it counts as this much, so one wrong point does not do much. It may not be left out: then a
/// foot that is lost would never be found.
const DIFFERS: f32 = 0.3;
/// How much a picture corrects the height of the foot, and its speed, for each m that it is off.
const CORRECTS: f32 = 0.6;
const SPEEDS: f32 = 3.0;
/// While the foot lies still, its speed goes to 0 within this time, in s.
const STOPS: f32 = 0.01;
/// While the ball stays, the speed follows within this time, in s, if the gap is much smaller than the second number, in m.
const ROLLS: f32 = 0.09;
const NEAR: f32 = 0.007;
/// The floor gives way below the foot within this time, in s, and the foot sinks to it if it stands, but slowly from a gap of the second one on, in m.
const TOUCHES: f32 = 0.001;
const STRAYS: f32 = 0.04;
/// So much slower it closes a larger gap.
const SLOW: f32 = 0.05;
/// The floor below the ball follows the map within this time, in s, if the ball is higher than the second one, in m. The lower, the slower.
const FOLLOWS: f32 = 0.015;
const AWAY: f32 = 0.09;
/// After a longer gap than this, in s, it starts anew.
pub(crate) const LONGEST_GAP: f32 = 0.1;
/// So far beyond where it begins to look, the floor has to be level while somebody stands, in m. The first pictures need some of that floor.
const LEVEL: f32 = 0.3;
/// How far to look for a slice that is known, in slices.
const NEXT: i32 = 10;

/// The height of one slice of the floor, in m, from how many points, and which slice it is.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Slice {
    height: f32,
    count: f32,
    number: i32,
}

/// A map of the floor in front of one foot, and where the foot is on it.
#[derive(Clone, Copy, Debug)]
pub struct Floor {
    foot: Foot,
    map: [Slice; SLICES],
    /// Where the ankle is by the IMUs alone, forward and up in m, and the tilt of the shank, for the last moments. The newest is before `next`.
    past: [[f32; 3]; KEPT],
    next: usize,
    /// How many of them there are.
    known: usize,
    /// How far the IMU on the foot has come, in m, and how fast it is, in m/s.
    at: [f32; 2],
    speed: [f32; 2],
    /// What the pictures have corrected so far, in m.
    fixed: f32,
    /// For how long there was no picture, in s.
    old: f32,
    tilt: f32,
    /// How freely the foot moves, from 0 to 1. While it stands, a picture changes the map, and not the foot.
    free: f32,
    /// How high the floor below the ball is in the map, in m. `None` before a picture has shown it.
    under: Option<f32>,
}

/// Turns forward and up by `tilt`, in rad. If the toes go up, forward becomes up.
fn turn(point: [f32; 2], tilt: f32) -> [f32; 2] {
    turn_by(point, ComplexField::sin_cos(tilt))
}

/// The same with the sine and the cosine of the tilt.
fn turn_by([x, z]: [f32; 2], (sin, cos): (f32, f32)) -> [f32; 2] {
    [x * cos - z * sin, x * sin + z * cos]
}

/// Where a slice is kept. The map goes around, so a slice that is far behind gives its place to one ahead.
fn index(number: i32) -> usize {
    number.rem_euclid(AROUND).unsigned_abs() as usize
}

fn slice(x: f32) -> i32 {
    ComplexField::floor(x / SLICE) as i32
}

impl Floor {
    /// Knows nothing yet. Call [`stand`](Self::stand) before use.
    #[must_use]
    pub const fn new(foot: Foot) -> Self {
        Self {
            foot,
            map: [Slice {
                height: 0.0,
                count: 0.0,
                number: i32::MIN,
            }; SLICES],
            past: [[0.0; 3]; KEPT],
            next: 0,
            known: 0,
            at: [0.0; 2],
            speed: [0.0; 2],
            fixed: 0.0,
            old: f32::INFINITY,
            tilt: 0.0,
            free: 0.0,
            under: None,
        }
    }

    /// Somebody stands with a flat foot on level ground. So the floor is known up to 30 cm in front of where it begins to look, and the rest is empty.
    pub fn stand(&mut self) {
        *self = Self {
            old: self.old,
            ..Self::new(self.foot)
        };
        self.at = self.foot.imu;
        self.under = Some(self.foot.ball[1]);
        let far = slice(self.foot.from.max(0.0) + LEVEL);
        for number in -far..=far {
            self.map[index(number)] = Slice {
                height: self.foot.ball[1],
                count: COUNTS,
                number,
            };
        }
    }

    /// One moment. `push` is what pushes the IMU on the foot forward and up without gravity, in m/s², see
    /// [`foot_push`](crate::ankle::JointAngle::foot_push). `tilts` are those of foot and shank, in rad. `still` says from 0 to 1 how surely the
    /// foot does not move.
    ///
    /// Bad numbers change nothing.
    pub fn step(
        &mut self,
        push: [f32; 2],
        tilts: [f32; 2],
        rate: f32,
        [still, stays, sure]: [f32; 3],
        seconds: f32,
    ) {
        let numbers = [
            push[0], push[1], tilts[0], tilts[1], rate, still, stays, sure, seconds,
        ];
        if !numbers.iter().all(ComplexField::is_finite) || seconds <= 0.0 {
            return;
        }
        if seconds > LONGEST_GAP {
            // Nobody knows where the foot went, until a picture shows the floor.
            *self = Self::new(self.foot);
            self.at = turn(self.foot.imu, tilts[0]);
        }
        // While the ball stays on the floor, the foot turns around it.
        let near = self
            .gap()
            .map_or(0.0, |gap| 1.0 - (gap / NEAR).clamp(0.0, 1.0));
        self.free = 1.0 - near * stays.clamp(0.0, 1.0);
        // In the push-off, the foot stops to turn for a moment, too, but not to move. So this only counts near the floor.
        let stops = near * still.clamp(0.0, 1.0) * seconds / (seconds + STOPS);
        let rolls = (1.0 - self.free) * seconds / (seconds + ROLLS);
        let [x, z] = turn(
            [
                self.foot.imu[0] - self.foot.ball[0],
                self.foot.imu[1] - self.foot.ball[1],
            ],
            tilts[0],
        );
        let around = [-rate * z, rate * x];
        for (((at, speed), push), around) in self
            .at
            .iter_mut()
            .zip(&mut self.speed)
            .zip(push)
            .zip(around)
        {
            let last = *speed;
            *speed = last + push * seconds;
            *speed += (around - *speed) * rolls;
            *speed *= 1.0 - stops;
            *at += last.midpoint(*speed) * seconds;
        }
        self.tilt = tilts[0];
        let [x, z] = turn(self.foot.imu, tilts[0]);
        self.past[self.next] = [self.at[0] - x, self.at[1] - z, tilts[1]];
        self.next = (self.next + 1) % KEPT;
        self.known = (self.known + 1).min(KEPT);
        self.old += seconds;
        self.touch(still, sure, seconds);
    }

    /// The floor below the ball. In the air, it is that of the map. But a foot that stands on it knows it better, and cannot go through it.
    fn touch(&mut self, still: f32, sure: f32, seconds: f32) {
        let ([ahead, up], within) = (self.ball(), |time| seconds / (seconds + time));
        let seen = self.near(slice(ahead));
        let Some(under) = self.under else {
            self.under = seen;
            return;
        };
        let gap = up - under;
        // A foot that lies still close to the floor is on it. Further up, somebody may hold it there, and it takes the shank tipping over it, too.
        let strays = gap / STRAYS;
        let close = 1.0 / (1.0 + strays * strays * strays * strays);
        let gives = if gap < 0.0 {
            1.0
        } else {
            (still * close + SLOW * sure * (1.0 - close)).clamp(0.0, 1.0)
        };
        let mut under = under + gap * gives * within(TOUCHES);
        if let Some(floor) = seen {
            let away = (gap / AWAY).clamp(0.0, 1.0);
            under += (floor - under) * away * within(FOLLOWS);
        }
        self.under = Some(under);
    }

    /// One picture. The points are forward and up from the ankle along the shank, in m. `old` is how many moments ago the light came back, and
    /// `lean` how far the lidar leans back when the shank is upright, in rad.
    ///
    /// Points that make no sense, such as NaN, are left out.
    pub fn see(&mut self, points: &[[f32; 2]], old: usize, lean: f32) {
        // Older than what is known, such as from before a gap.
        if old >= self.known {
            return;
        }
        let [x, z, tilt] = self.past[(self.next + KEPT - 1 - old) % KEPT];
        // Once for all points, because this takes a chip longer than all the rest.
        let sin_cos = ComplexField::sin_cos(tilt + lean);
        let place = |point: &[f32; 2]| {
            let [ahead, up] = turn_by(*point, sin_cos);
            (up.is_finite() && ahead >= self.foot.from).then_some((
                [x + ahead, z + up],
                1.0 / (1.0 + ahead * ahead / (FAR * FAR)),
            ))
        };
        let (mut sum, mut all, mut count) = (0.0, 0.0, 0.0);
        for ([ahead, up], weight) in points.iter().filter_map(place) {
            if let Some(height) = self.height(slice(ahead)) {
                let error = up + self.fixed - height;
                sum += weight * error.clamp(-DIFFERS, DIFFERS);
                all += weight * error;
                count += weight;
            }
        }
        if count >= 1.0 && (all / count).abs() > DIFFERS {
            // The foot is lost. So the map begins anew with this picture, and the speed at 0.
            self.map = Self::new(self.foot).map;
            self.under = None;
            self.speed = [0.0; 2];
        } else if count >= 1.0 {
            let error = sum / count;
            self.fixed -= CORRECTS * self.free * error;
            self.speed[1] -= SPEEDS * self.free * error;
        }
        let mut seen = 0;
        for ([ahead, up], weight) in points.iter().filter_map(place) {
            let number = slice(ahead);
            let slice = &mut self.map[index(number)];
            if slice.number != number {
                *slice = Slice {
                    height: 0.0,
                    count: 0.0,
                    number,
                };
            }
            slice.count = (slice.count + weight).min(COUNTS);
            slice.height += (up + self.fixed - slice.height) * weight / slice.count;
            seen += 1;
        }
        if seen >= 10 {
            self.old = 0.0;
        }
    }

    fn height(&self, number: i32) -> Option<f32> {
        let slice = &self.map[index(number)];
        (slice.number == number && slice.count > 0.0).then_some(slice.height)
    }

    /// The height of this slice of the map, or of the next one that is known, in m.
    fn near(&self, number: i32) -> Option<f32> {
        (0..=NEXT).find_map(|far| {
            self.height(number + far)
                .or_else(|| self.height(number - far))
        })
    }

    /// Where the ball is in the map, forward and up, in m.
    fn ball(&self) -> [f32; 2] {
        let ([x, z], [ahead, up]) = (self.ankle(), turn(self.foot.ball, self.tilt));
        [x + ahead, z + up]
    }

    /// How far the ball is above the floor, in m. `None` before a picture has shown the floor.
    #[must_use]
    pub fn gap(&self) -> Option<f32> {
        Some(self.ball()[1] - self.under?)
    }

    /// For how long there was no good picture, in s.
    #[must_use]
    pub const fn old(&self) -> f32 {
        self.old
    }

    /// Where the ankle is in the map now, forward and up, in m.
    #[must_use]
    pub fn ankle(&self) -> [f32; 2] {
        let [x, z, _] = self.past[(self.next + KEPT - 1) % KEPT];
        [x, z + self.fixed]
    }
}
