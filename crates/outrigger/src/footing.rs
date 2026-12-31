//! Finds out which part of the foot stands on the floor, from the IMU on the foot alone.
//!
//! The part that touches the floor does not move. So this works out how fast heel and ball move. If one of them stands still, the foot is on
//! the floor, and the floor pushes there. It needs no phase of a step, and works on stairs and slopes.
//!
//! The speed of the IMU is the sum of what it feels. Such a sum drifts away within a second or so. But in each step, there is a moment when
//! the foot stands still, and the sum starts anew.
//!
//! While the heel comes up, the foot turns around the ball. That shows where the ball is, so [`Footing`] learns that by least squares.
//!
//! # With a distance sensor
//!
//! A small laser that looks at the floor makes this better. It sits beside the ball of the foot, and looks straight down along the foot. While
//! the ball is on the floor, it always reads the same, even if the heel is up. So if it reads more, the foot is in the air. That shows sooner
//! that a foot has left the floor, and it tells a foot that is held still in the air from one that stands.
//!
//! It can only say that a foot is **not** on the floor. If it sees nothing, or always the same, everything works as without it. If it wrongly sees
//! a large distance, as over the edge of a stair, the foot counts as in the air, and the motor does not push.
//!
//! # What does not work
//!
//! - **It does not know how much the foot carries,** with or without a distance sensor. The foot of somebody who sits looks like that of somebody who stands.
//! - It takes about 25 ms to notice that the foot has landed, and 50 ms that it has left the floor.
//! - It does not trust a foot that lands without any jolt, because a foot that dangles looks the same. So somebody who tiptoes gets no help.
//! - A foot that slides is taken for one in the air.

use trimline::{
    nalgebra::{ComplexField, Matrix2, Vector2},
    skeg::{Controller, Elapsed},
};

/// What touches the floor.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Contact {
    /// Nothing, as far as one can tell.
    Air,
    /// The foot has just landed, and is not flat yet.
    Heel,
    /// All of the sole.
    #[default]
    Flat,
    /// The heel is up.
    Ball,
}

/// The shape of a foot with its shoe, in m. All of it is seen from the ankle, with the foot level.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sole {
    /// How far the heel is in front. It is behind, so this is negative.
    pub heel: f32,
    /// How far the ball is in front, around which the foot turns when the heel comes up. A guess is enough, because it gets learned.
    pub ball: f32,
    /// How far in front the floor pushes when the heel is up. That is at the ball, or some cm further under the toes.
    pub tip: f32,
    /// How far the ankle is above the sole.
    pub height: f32,
    /// How far the IMU is in front of the ankle, and how far above it. Below is negative.
    pub imu: [f32; 2],
    /// How far the distance sensor is in front of the ankle, if there is one. The best place is beside the ball.
    pub eye: f32,
}

/// How the foot moves.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Motion {
    /// How far the toes point up from level, in rad.
    pub tilt: f32,
    /// How fast that changes, in rad/s.
    pub rate: f32,
    /// What pushes the IMU forward and up in the room, without gravity, in m/s².
    pub push: [f32; 2],
    /// How much further the floor is from the distance sensor than while standing, in m. `None` without a sensor, or if it sees nothing.
    pub gap: Option<f32>,
}

/// Where the floor pushes under a flat foot, in m in front of the ankle.
///
/// Ankle and foot of people act like a wheel under the shank. The more the shank leans forward, by `lean` in rad, the further the wheel has
/// rolled. This is called the roll-over shape. For walking, its `radius` is about 0.3 times the length of the leg, and hardly depends on speed
/// or load (Hansen, Childress and Knox, 2004). While people stand and sway, it is much larger.
///
/// `offset` says where it pushes with an upright shank, and `height` how far the ankle is above the floor. All in m.
#[must_use]
pub fn arc(lean: f32, radius: f32, offset: f32, height: f32) -> f32 {
    let (sin, cos) = ComplexField::sin_cos(lean);
    offset * cos + (radius - height) * sin
}

/// Watches one foot. See the [module docs](self).
#[derive(Clone, Copy, Debug)]
pub struct Footing {
    /// As it was given.
    start: Sole,
    state: FootingState,
}

/// What [`Footing`] remembers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FootingState {
    contact: Contact,
    /// Of the IMU, in m/s.
    speed: Vector2<f32>,
    /// What was taken away from the speed lately, in m/s.
    taken: Vector2<f32>,
    /// For how long the foot was calm, and one of its ends slow, in s.
    calm: f32,
    slow: f32,
    /// The tilt of the ground, in rad.
    ground: f32,
    /// Whether it was flat since it landed.
    was_flat: bool,
    /// For how long the distance sensor has seen the foot in the air, and for how long it has seen nothing, in s.
    seen: f32,
    blind: f32,
    /// For how long it has seen the floor right under the ball, in s.
    near: f32,
    /// How long ago the foot has landed, in s.
    landed: f32,
    /// How long ago the last jolt was, in s, and whether the foot had one when it landed.
    jolt: f32,
    firm: bool,
    /// The place of the ball as the IMU sees it, in m.
    ball: Vector2<f32>,
    /// Sums of the least squares for that: how much is known, and what.
    known: Matrix2<f32>,
    sum: Vector2<f32>,
    turn: Option<Turn>,
}

/// A heel that comes up.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Turn {
    /// How long already, in s, and in how many readings.
    seconds: f32,
    count: f32,
    /// The speed of the IMU since then, in m/s.
    speed: Vector2<f32>,
    /// What the speed for each m would have been at the start.
    first: Matrix2<f32>,
    known: Matrix2<f32>,
    sum: Vector2<f32>,
    /// The sum of the squares of the speeds, in m²/s².
    squares: f32,
}

/// A foot that turns slower than this, in rad/s, and is pushed less than this, in m/s², for so long, in s, stands still.
const CALM: (f32, f32, f32) = (1.2, 5.0, 0.016);
/// If the foot is tilted by more than the first, in rad, it has to be calm for so long, in s, before it counts as ground.
const STEEP: f32 = 0.2;
const SURELY: f32 = 0.08;
/// While the foot stands, the speed of its pivot goes back to 0 within about this time, in s.
const LEAK: f32 = 0.04;
/// What was taken away for that during this time, in s, may have been a real speed after all.
const LATELY: f32 = 0.06;
/// If the pivot moves faster than this, in m/s, the foot has left the floor.
const LEAVES: f32 = 0.8;
/// But for so long after it has landed, in s, it may bounce with up to this speed, in m/s.
const BOUNCES: (f32, f32) = (0.1, 2.5);
/// A foot in the air lands if one end is slower than this, in m/s, for so long, in s.
const LANDS: (f32, f32) = (0.4, 0.01);
/// Or if it gets a hit of more than this, in m/s², while one end is slower than this, in m/s, and the toes go down.
const HIT: (f32, f32) = (40.0, 1.5);
/// The heel is up, or the toes, if the foot is turned by more than this against the ground, in rad.
const UP: f32 = 0.05;
/// Toes that go up by more than this after the foot was flat, in rad, belong to a foot that has left the floor.
const TOES_UP: f32 = 0.15;
/// A foot that lands feels a push of more than this, in m/s², not longer ago than this, in s. If not, it may dangle in the air.
const JOLT: (f32, f32) = (15.0, 0.3);
/// If the ball is further from the floor than this, in m, the foot has left it.
const BALL_GAP: f32 = 0.012;
/// If the heel is further than the first, in m, it has not landed yet. A heel is round, and the ground may have a new tilt. So the more the foot
/// is tilted, the more it may be: by the second for each m along the floor.
const HEEL_GAP: (f32, f32) = (0.02, 0.2);
/// The distance sensor has to say so for this long, in s, so that a single wrong reading does not matter.
const SEES: f32 = 0.006;
/// If it sees the floor right under the ball for so long, in s, and the foot is slow, the foot has landed.
const NEAR: f32 = 0.03;
/// After a hard landing, it does not count for so long, in s, because it is late.
const SETTLES: f32 = 0.05;
/// If it sees nothing, the last thing it saw counts for so long, in s.
const BLIND: f32 = 0.05;
/// How fast it learns the tilt of the ground, in s.
const GROUND: f32 = 0.03;
/// To learn where the ball is, it watches the heel for so long at least and at most, in s.
const WATCH: (f32, f32) = (0.06, 0.12);
/// How sure the first guess of the ball is, in m, and the speed of the IMU, in m/s.
const GUESS: f32 = 0.03;
const NOISE: f32 = 0.05;
/// If a turn around one point leaves more than this unexplained, in m/s, nothing gets learned from it. Toes bend, so it cannot be 0.
const ROUGH: f32 = 0.12;
/// How much of what it knew it keeps in each step, and how much of the first guess stays for ever.
const KEEPS: (f32, f32) = (0.8, 0.2);
/// How far the ball can be in front of the ankle, in m.
const BALL: (f32, f32) = (0.06, 0.20);
/// After a longer gap than this, in s, it starts anew.
const LONGEST_GAP: f32 = 0.1;

/// The speed of a place on the foot for each m that it is away, if the foot is tilted and turns.
fn turning(tilt: f32, rate: f32) -> Matrix2<f32> {
    let (sin, cos) = ComplexField::sin_cos(tilt);
    Matrix2::new(-sin, -cos, cos, -sin) * rate
}

impl Footing {
    /// For a foot that stands flat.
    #[must_use]
    pub fn new(sole: Sole) -> Self {
        let ball = Vector2::new(sole.ball - sole.imu[0], -sole.height - sole.imu[1]);
        let known = Matrix2::identity() / (GUESS * GUESS);
        let state = FootingState {
            contact: Contact::Flat,
            speed: Vector2::zeros(),
            taken: Vector2::zeros(),
            calm: 0.0,
            slow: 0.0,
            ground: 0.0,
            was_flat: true,
            seen: 0.0,
            blind: f32::INFINITY,
            near: 0.0,
            landed: f32::INFINITY,
            jolt: f32::INFINITY,
            firm: true,
            ball,
            known,
            sum: known * ball,
            turn: None,
        };
        Self { start: sole, state }
    }

    /// The shape of the foot, with the ball where it is by now. The tip keeps its distance to the ball.
    #[must_use]
    pub fn sole(&self) -> Sole {
        let place = self.state.ball.x + self.start.imu[0];
        // Nonsense stays out, whatever the numbers were at the start.
        let ball = if place.is_finite() {
            place.max(BALL.0).min(BALL.1)
        } else {
            self.start.ball
        };
        Sole {
            ball,
            tip: self.start.tip + ball - self.start.ball,
            ..self.start
        }
    }

    /// The tilt of the ground where the foot stood flat last, in rad. Uphill is positive.
    #[must_use]
    pub const fn ground(&self) -> f32 {
        self.state.ground
    }

    /// Learns the place of the ball while the heel comes up.
    fn learn(&mut self, before: Contact, motion: &Motion, seconds: f32) {
        let state = &mut self.state;
        let now = turning(motion.tilt, motion.rate);
        if state.contact == Contact::Ball && before != Contact::Ball {
            let zero = (Matrix2::zeros(), Vector2::zeros());
            state.turn = Some(Turn {
                seconds: 0.0,
                count: 0.0,
                speed: zero.1,
                first: now,
                known: zero.0,
                sum: zero.1,
                squares: 0.0,
            });
        }
        let Some(mut turn) = state.turn else {
            return;
        };
        turn.seconds += seconds;
        turn.count += 1.0;
        turn.speed += Vector2::from(motion.push) * seconds;
        // The ball stands still, so the IMU moves as if it turned around it.
        let row = turn.first - now;
        turn.known += row.transpose() * row;
        turn.sum += row.transpose() * turn.speed;
        turn.squares += turn.speed.norm_squared();
        if state.contact == Contact::Ball && turn.seconds <= WATCH.1 {
            state.turn = Some(turn);
            return;
        }
        state.turn = None;
        if turn.seconds > WATCH.0 {
            // How far the speed is off if the ball is where this turn alone says. If that is much, the foot did not turn around one point.
            let own =
                turn.known + Matrix2::identity() * (turn.count * NOISE * NOISE / (GUESS * GUESS));
            let Some(place) = own.try_inverse().map(|inverse| {
                inverse * (turn.sum + state.ball * (turn.count * NOISE * NOISE / (GUESS * GUESS)))
            }) else {
                return;
            };
            let left = turn.squares - 2.0 * place.dot(&turn.sum) + place.dot(&(turn.known * place));
            if left > turn.count * ROUGH * ROUGH {
                return;
            }
            let counts = 1.0 / (turn.count * NOISE * NOISE);
            state.known = state.known * KEEPS.0 + turn.known * counts;
            state.sum = state.sum * KEEPS.0 + turn.sum * counts;
            let guess = Vector2::new(
                self.start.ball - self.start.imu[0],
                -self.start.height - self.start.imu[1],
            );
            let stays = KEEPS.1 / (GUESS * GUESS);
            if let Some(inverse) = (state.known + Matrix2::identity() * stays).try_inverse() {
                state.ball = inverse * (state.sum + guess * stays);
            }
        }
    }
}

impl Controller for Footing {
    type Scalar = f32;
    type Input = Motion;
    type Output = Contact;
    type State = FootingState;

    /// `None` if something is not a number.
    fn step(&mut self, motion: &Motion, time: Elapsed<f32>) -> Option<Contact> {
        let numbers = [motion.tilt, motion.rate, motion.push[0], motion.push[1]];
        if !(time.is_valid() && numbers.iter().all(ComplexField::is_finite)) {
            return None;
        }
        let seconds = time.since_last;
        let sole = self.sole();
        let state = &mut self.state;
        if seconds > LONGEST_GAP {
            // Whatever happened meanwhile, only a foot that is calm shows where it stands.
            (state.contact, state.calm, state.slow, state.turn) = (Contact::Air, 0.0, 0.0, None);
            (state.speed, state.taken) = (Vector2::from_element(LEAVES), Vector2::zeros());
            (state.jolt, state.firm) = (f32::INFINITY, false);
            return Some(Contact::Air);
        }
        let push = Vector2::from(motion.push);
        let strength = push.norm();
        state.speed += push * seconds;
        state.landed += seconds;
        state.jolt = if strength > JOLT.0 {
            0.0
        } else {
            state.jolt + seconds
        };
        let calm = motion.rate.abs() < CALM.0 && strength < CALM.1;
        state.calm = if calm { state.calm + seconds } else { 0.0 };

        let speed = |place: f32, imu: Vector2<f32>| {
            imu + turning(motion.tilt, motion.rate)
                * Vector2::new(place - sole.imu[0], -sole.height - sole.imu[1])
        };
        let (heel, ball) = (speed(sole.heel, state.speed), speed(sole.ball, state.speed));
        let before = state.contact;
        let turned = motion.tilt - state.ground;
        // How far heel and ball are from the floor, if it goes on as under the sensor.
        let away = motion.gap.filter(ComplexField::is_finite).map(|gap| {
            let slant = ComplexField::tan(turned.clamp(-1.0, 1.0));
            gap.min(gap - (sole.eye - sole.ball) * slant) > BALL_GAP
                && gap - (sole.eye - sole.heel) * slant > HEEL_GAP.0 + HEEL_GAP.1 * slant.abs()
        });
        match away {
            Some(away) => {
                state.blind = 0.0;
                state.seen = if away { state.seen + seconds } else { 0.0 };
            }
            None => state.blind += seconds,
        }
        let sees = state.blind < BLIND;
        let close = motion.gap.is_some_and(|gap| gap.abs() < BALL_GAP);
        state.near = if close {
            state.near + seconds
        } else if motion.gap.is_some() || !sees {
            0.0
        } else {
            state.near
        };
        // In a hard landing, the foot falls faster than the sensor can follow. Then the IMU knows better.
        let lands = (strength > HIT.0 && motion.rate < 0.0) || state.landed < SETTLES;
        let flies = sees && state.seen > SEES && !lands;
        // Somebody may pause with the heel up. That is no new ground.
        let clear = state.was_flat || motion.tilt < -STEEP;
        let heel_up = state.contact == Contact::Ball && clear && turned < -UP;
        // A foot that slows down for a moment in the air is tilted more than any ground.
        let long = if before == Contact::Air && motion.tilt.abs() > STEEP {
            SURELY
        } else {
            CALM.2
        };
        if flies {
            if before != Contact::Air {
                state.speed += state.taken;
                state.taken = Vector2::zeros();
            }
            (state.contact, state.was_flat, state.slow, state.calm) =
                (Contact::Air, false, 0.0, 0.0);
        } else if state.calm > long && !heel_up {
            state.contact = Contact::Flat;
            state.was_flat = true;
            state.speed *= 1.0 - (seconds / 0.01).min(1.0);
            // Only a foot that stands shows how the ground is tilted.
            if state.firm || state.jolt < JOLT.1 {
                let share = if before == Contact::Flat {
                    seconds / (seconds + GROUND)
                } else {
                    1.0
                };
                state.ground += (motion.tilt - state.ground) * share;
            }
        } else if before == Contact::Air {
            let pivot = if heel.norm() < ball.norm() {
                heel
            } else {
                ball
            };
            state.slow = if pivot.norm() < LANDS.0 {
                state.slow + seconds
            } else {
                0.0
            };
            let hit = strength > HIT.0 && pivot.norm() < HIT.1 && motion.rate < 0.0;
            // A foot that swings by may come this close, but is much faster.
            let found = state.near > NEAR && pivot.norm() < HIT.1;
            if state.slow > LANDS.1 || hit || found {
                (state.contact, state.was_flat, state.slow) = (Contact::Heel, false, 0.0);
                (state.speed, state.taken) = (state.speed - pivot, Vector2::zeros());
                state.landed = 0.0;
            }
        } else {
            state.contact = if turned < -UP {
                Contact::Ball
            } else if turned > UP && !state.was_flat {
                Contact::Heel
            } else {
                Contact::Flat
            };
            let pivot = if state.contact == Contact::Heel {
                heel
            } else {
                ball
            };
            let leaves = if state.landed < BOUNCES.0 {
                BOUNCES.1
            } else {
                LEAVES
            };
            let toes_up = state.was_flat && turned > TOES_UP;
            if toes_up || (pivot + state.taken).norm() > leaves {
                // What was taken away was a real speed.
                (state.speed, state.taken) = (state.speed + state.taken, Vector2::zeros());
                (state.contact, state.was_flat, state.slow) = (Contact::Air, false, 0.0);
            } else {
                let fix = pivot * (seconds / LEAK).min(1.0);
                state.speed -= fix;
                state.taken = (state.taken + fix) * (LATELY / (LATELY + seconds));
            }
        }
        if state.contact == Contact::Air {
            state.firm = false;
        } else if state.jolt < JOLT.1 || (sees && state.seen == 0.0) {
            // The sensor sees the floor, so there is no doubt.
            state.firm = true;
        }
        self.learn(before, motion, seconds);
        Some(if self.state.firm {
            self.state.contact
        } else {
            Contact::Air
        })
    }

    fn state(&self) -> FootingState {
        self.state
    }

    fn restore(&mut self, state: FootingState) {
        self.state = state;
    }
}
