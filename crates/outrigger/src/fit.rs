//! How well the exoskeleton sits: slack, give and friction.
//!
//! The person sits, with the leg relaxed and the foot in the air. The motor pushes slowly one way and then the other, see [`Sweep`].
//! [`FitCheck`] watches how far the frame turns against the shank:
//!
//! - **Slack.** The frame turns, and nothing holds it, until the cuff touches the leg.
//! - **Give.** Then the cuff and the flesh give in, more with more torque.
//! - **Friction.** On the way back, the same torque holds a bit more than on the way there.
//!
//! Do this each time somebody puts the device on. A cuff with more slack than last time is loose. It needs no sensor in the cuff.
//!
//! It does not say whether the cuff sits at the right place, or whether it hurts.

/// How the motor pushes during the check: up to `strongest` and back, then the same the other way, again and again.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sweep {
    /// In N·m. About 6 are enough, and do not hurt.
    pub strongest: f32,
    /// How long one round takes, in s. At least 6, or the leg swings along.
    pub seconds: f32,
}

impl Sweep {
    /// The torque that pushes the toes down, in N·m, so many s after the start.
    #[must_use]
    pub fn torque(&self, time: f32) -> f32 {
        let round = (time / self.seconds).max(0.0) % 1.0;
        let way = if round < 0.25 {
            4.0 * round
        } else if round < 0.75 {
            2.0 - 4.0 * round
        } else {
            4.0 * round - 4.0
        };
        self.strongest * way
    }
}

/// What came out.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fit {
    /// How far the frame turns from one side to the other before the cuff holds it, in rad.
    pub slack: f32,
    /// How stiff cuff and leg are after that, in N·m/rad.
    pub stiffness: f32,
    /// The friction in motor and gears, in N·m.
    pub friction: f32,
}

/// Sums for a straight line through points: how many, x, y, x², and x times y.
#[derive(Clone, Copy, Debug, Default)]
struct Line([f64; 5]);

impl Line {
    fn add(&mut self, x: f64, y: f64) {
        for (sum, value) in self.0.iter_mut().zip([1.0, x, y, x * x, x * y]) {
            *sum += value;
        }
    }

    /// Where it is at 0, and its slope.
    fn fit(&self) -> Option<(f64, f64)> {
        let [n, x, y, xx, xy] = self.0;
        let spread = n * xx - x * x;
        if n < 50.0 || spread <= 0.0 {
            return None;
        }
        let slope = (n * xy - x * y) / spread;
        Some(((y - slope * x) / n, slope))
    }
}

/// Watches a [`Sweep`]. See the [module docs](self).
#[derive(Clone, Copy, Debug)]
pub struct FitCheck {
    sweep: Sweep,
    /// First pushing the toes down and then up, and in each of them on the way there and on the way back.
    lines: [[Line; 2]; 2],
    last: Option<f32>,
}

/// Between these shares of the strongest torque it looks on the way there: from where the cuff surely touches.
const THERE: (f32, f32) = (0.4, 1.0);
/// And on the way back. Right after the turn, friction holds everything still.
const BACK: (f32, f32) = (0.1, 0.5);
/// With more friction than this share of the strongest torque, the sweep is too weak, or the cuff does not hold at all.
const STUCK: f32 = 0.27;

impl FitCheck {
    /// For a motor that does this sweep.
    #[must_use]
    pub fn new(sweep: Sweep) -> Self {
        Self {
            sweep,
            lines: [[Line::default(); 2]; 2],
            last: None,
        }
    }

    /// Watches one reading: the torque of the motor in N·m, and the angle of the ankle in rad, by the encoder of the motor and by the
    /// IMUs. Both angles are positive with the toes up. It skips what is not a number.
    pub fn add(&mut self, torque: f32, encoder: f32, ankle: f32) {
        if !(torque.is_finite() && encoder.is_finite() && ankle.is_finite()) {
            return;
        }
        let last = self.last.replace(torque);
        let Some(last) = last.filter(|last| (last - torque).abs() > 0.0) else {
            return;
        };
        let back = torque.abs() < last.abs();
        let (least, most) = if back { BACK } else { THERE };
        let share = torque.abs() / self.sweep.strongest;
        if share < least || share > most {
            return;
        }
        // How far the shank leans over the frame, to the side to which the motor pushes it.
        let over = (ankle - encoder) * torque.signum();
        // In f64, because small differences of large sums count.
        self.lines[usize::from(torque < 0.0)][usize::from(back)]
            .add(f64::from(torque.abs()), f64::from(over));
    }

    /// What it has found. `None` before one whole round, if the cuff does not hold at all, or if the
    /// friction is so strong that this sweep cannot tell.
    #[must_use]
    pub fn fit(&self) -> Option<Fit> {
        let [mut slack, mut give, mut loop_] = [0.0; 3];
        for [there, back] in &self.lines {
            let ((at_there, slope_there), (at_back, slope_back)) = (there.fit()?, back.fit()?);
            // Friction shifts the two ways apart, by the same amount up and down.
            slack += f64::midpoint(at_there, at_back);
            give += f64::midpoint(slope_there, slope_back) / 2.0;
            loop_ += (at_back - at_there) / 2.0;
        }
        let friction = loop_ / 2.0 / give;
        if give <= 1e-5 || friction > f64::from(STUCK * self.sweep.strongest) {
            return None;
        }
        // Noise can make slack and friction a bit smaller than nothing.
        Some(Fit {
            slack: slack.max(0.0) as f32,
            stiffness: (1.0 / give) as f32,
            friction: friction.max(0.0) as f32,
        })
    }
}
