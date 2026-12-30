//! What the programs `walk` and `tune` can be told: who walks where, with what.

use std::path::PathBuf;
use std::str::FromStr;

use crate::adapt::Rates;
use crate::cuff::Cuff;
use crate::exo::{Assisted, Exo, Fit, Off, Proportional, Reactive, Readings, Rolling, Wearer};
use crate::ground::Ground;
use crate::walker::{Device, Muscles, Numbers, Person, Settings, Walk, Walker};
use crate::world::Error;
use crate::{PerSide, Side};

/// What the options are, for a program to print.
pub const OPTIONS: &str = "Options:
  --ground G    level, uphill:DEGREES, downhill:DEGREES, stairs-up:RISE, stairs-down:RISE, step:HEIGHT, uneven:MOST, logs (heights in m)
  --run-up M    so many m of level ground come first. 5 at first
  --tilt D      tilts gravity by so many degrees instead, uphill is positive, as MyoAssist does
  --muscles M   stiff (those of MuJoCo) or elastic, or elastic:STRAIN of the Achilles tendon
  --cuff yes    puts slack and flesh between the motor and the leg
  --balance yes the nerves feel how fast the trunk leans over. Only for walkers that were tuned with it
  --device D    ours or tutorial
  --exo E       off, timed:N·m, pjmc:N·m/kg, shaping:SHARE, reactive:SHARE, rolling:SHARE, seeing:SHARE
  --after S     the motors start so many s after the person
  --ramp S      the motors take so many s until they do all that the controller wants. 0 at first
  --until S     the motors stop at once, so many s after the start of the walk
  --learn N     the person gets used to the motors while walking, N strides for most of it. 10 with a ramp of 40 s was tried most
  --seconds S   how long
  --seed N      for the noise of the sensors and for grounds that are made up";

/// Which controller, and how much of it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[non_exhaustive]
pub enum Kind {
    /// None.
    #[default]
    Off,
    /// A push at a fixed time in each step, with so many N·m.
    Timed(f64),
    /// Proportional joint moment control, with so many N·m/kg.
    Proportional(f64),
    /// Energy shaping, for this share of the torque of the ankle.
    Shaping(f64),
    /// The one that reacts to the push of the floor, for this share.
    Reactive(f64),
    /// Only with IMUs and the encoder, for this share.
    Rolling(f64),
    /// The same with a distance sensor.
    Seeing(f64),
}

impl Kind {
    /// The same controller with this share of its amount.
    #[must_use]
    pub fn scaled(self, share: f64) -> Self {
        match self {
            Self::Off => Self::Off,
            Self::Timed(a) => Self::Timed(a * share),
            Self::Proportional(a) => Self::Proportional(a * share),
            Self::Shaping(a) => Self::Shaping(a * share),
            Self::Reactive(a) => Self::Reactive(a * share),
            Self::Rolling(a) => Self::Rolling(a * share),
            Self::Seeing(a) => Self::Seeing(a * share),
        }
    }
}

/// A kind of ground and how hard it is.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[non_exhaustive]
pub enum Place {
    /// Level ground.
    #[default]
    Level,
    /// A slope of so many rad. Uphill is positive.
    Slope(f64),
    /// Eight stairs that are so high, in m. Upstairs is positive.
    Stairs(f64),
    /// A single step that is so high, in m.
    Step(f64),
    /// Low steps of up to so many m, at places that a number makes up.
    Uneven(f64, u64),
    /// Logs, at places that a number makes up.
    Logs(u64),
}

impl Place {
    /// The same ground with this share of its height. Logs stay as they are.
    #[must_use]
    pub fn scaled(self, share: f64) -> Self {
        match self {
            Self::Slope(angle) => Self::Slope(angle * share),
            Self::Stairs(rise) => Self::Stairs(rise * share),
            Self::Step(height) => Self::Step(height * share),
            Self::Uneven(most, seed) => Self::Uneven(most * share, seed),
            other => other,
        }
    }

    /// Whether it is level.
    pub fn is_level(self) -> bool {
        self == Self::Level
    }

    /// Makes it.
    pub fn ground(self) -> Result<Ground, Error> {
        match self {
            Self::Slope(angle) if angle != 0.0 => Ground::slope(angle),
            Self::Stairs(rise) if rise != 0.0 => {
                Ground::stairs(rise > 0.0, rise.abs(), Ground::TREAD, 8)
            }
            Self::Step(height) if height != 0.0 => Ground::single_step(height),
            Self::Uneven(most, seed) if most != 0.0 => Ground::uneven(seed, most),
            Self::Logs(seed) => Ok(Ground::logs(seed)),
            _ => Ok(Ground::level()),
        }
    }

    fn read(text: &str, seed: u64) -> Result<Self, Error> {
        let (kind, amount) = text.split_once(':').unwrap_or((text, ""));
        let size = |usual: f64| {
            if amount.is_empty() {
                Ok(usual)
            } else {
                number("--ground", amount)
            }
        };
        Ok(match kind {
            "level" => Self::Level,
            "uphill" => Self::Slope(size(6.0)?.to_radians()),
            "downhill" => Self::Slope(-size(6.0)?.to_radians()),
            "stairs-up" => Self::Stairs(size(Ground::RISE)?),
            "stairs-down" => Self::Stairs(-size(Ground::RISE)?),
            "step" => Self::Step(size(0.05)?),
            "uneven" => Self::Uneven(size(0.02)?, seed),
            "logs" => Self::Logs(seed),
            _ => return Err(Error::Input(format!("there is no ground {text:?}"))),
        })
    }
}

/// Who walks where, with what.
#[derive(Clone, Debug)]
pub struct Setup {
    /// The ground.
    pub place: Place,
    /// How long the level ground before it is, in m.
    pub run_up: f64,
    /// What the muscles are made of.
    pub muscles: Muscles,
    /// Device, cuff, tilt and noise.
    pub settings: Settings,
    /// The controller.
    pub kind: Kind,
    /// The motors start so many s after the person.
    pub after: f64,
    /// So many s the motors take until they do all that the controller wants. They grow evenly.
    pub ramp: f64,
    /// The motors stop at once so many s after the start of the walk, as if the battery was empty. Infinite if they never do.
    pub until: f64,
    /// How the person gets used to the motors while walking, if at all.
    pub learn: Option<Rates>,
    /// How long, in s.
    pub seconds: f64,
    /// What was given without a name, such as files.
    pub files: Vec<PathBuf>,
}

impl Default for Setup {
    fn default() -> Self {
        Self {
            place: Place::Level,
            run_up: Ground::RUN_UP,
            muscles: Muscles::default(),
            settings: Settings::default(),
            kind: Kind::Off,
            after: 0.0,
            ramp: 0.0,
            until: f64::INFINITY,
            learn: None,
            seconds: 20.0,
            files: Vec::new(),
        }
    }
}

fn number<T: FromStr>(name: &str, value: &str) -> Result<T, Error> {
    value
        .parse()
        .map_err(|_| Error::Input(format!("{name} {value:?} is not a number that fits")))
}

impl Setup {
    /// Reads options, as in [`OPTIONS`]. `other` gets those that are not among them, and says whether it knows them.
    pub fn read(
        words: impl IntoIterator<Item = String>,
        mut other: impl FnMut(&str, &str) -> Result<bool, Error>,
    ) -> Result<Self, Error> {
        let mut setup = Self::default();
        let mut ground = "level".to_owned();
        let mut words = words.into_iter();
        while let Some(word) = words.next() {
            let Some(name) = word.strip_prefix("--") else {
                setup.files.push(word.into());
                continue;
            };
            if name == "help" {
                return Err(Error::Input("Here is what it understands.".to_owned()));
            }
            let value = words
                .next()
                .ok_or_else(|| Error::Input(format!("--{name} needs a value")))?;
            let (kind, amount) = value.split_once(':').unwrap_or((&value, ""));
            let unknown = || Error::Input(format!("--{name} cannot be {value:?}"));
            match name {
                "ground" => ground.clone_from(&value),
                "run-up" => setup.run_up = number(name, &value)?,
                "tilt" => setup.settings.slope = number::<f64>(name, &value)?.to_radians(),
                "muscles" => {
                    setup.muscles = match kind {
                        "stiff" => Muscles::MuJoCo,
                        "elastic" if amount.is_empty() => Muscles::Elastic { achilles: 0.10 },
                        "elastic" => Muscles::Elastic {
                            achilles: number(name, amount)?,
                        },
                        _ => return Err(unknown()),
                    }
                }
                "cuff" => setup.settings.cuff = (value == "yes").then(Cuff::default),
                "balance" => setup.settings.balance = f64::from(u8::from(value == "yes")),
                "device" => {
                    setup.settings.device = match value.as_str() {
                        "ours" => Device::default(),
                        "tutorial" => Device::TUTORIAL,
                        _ => return Err(unknown()),
                    }
                }
                "exo" => {
                    let amount = if kind == "off" {
                        0.0
                    } else {
                        number(name, amount)?
                    };
                    setup.kind = match kind {
                        "off" => Kind::Off,
                        "timed" => Kind::Timed(amount),
                        "pjmc" => Kind::Proportional(amount),
                        "shaping" => Kind::Shaping(amount),
                        "reactive" => Kind::Reactive(amount),
                        "rolling" => Kind::Rolling(amount),
                        "seeing" => Kind::Seeing(amount),
                        _ => return Err(unknown()),
                    }
                }
                "after" => setup.after = number(name, &value)?,
                "ramp" => setup.ramp = number(name, &value)?,
                "until" => setup.until = number(name, &value)?,
                "learn" => {
                    setup.learn = Some(Rates {
                        strides: number(name, &value)?,
                        ..Rates::REFLEXES
                    });
                }
                "seconds" => setup.seconds = number(name, &value)?,
                "seed" => setup.settings.seed = number(name, &value)?,
                _ if other(name, &value)? => {}
                _ => return Err(Error::Input(format!("there is no option --{name}"))),
            }
        }
        setup.place = Place::read(&ground, setup.settings.seed)?;
        Ok(setup)
    }

    /// The body and the ground, from which walkers can be made.
    pub fn person(&self) -> Result<Person, Error> {
        Person::new(self.ground()?, self.muscles)
    }

    fn ground(&self) -> Result<Ground, Error> {
        self.place.ground()?.with_run_up(self.run_up)
    }

    /// Whether the person gets over all of the ground: does not fall, and at the end is at least 2 m behind the last edge.
    pub fn manages(&self, walk: &Walk, walker: &Walker) -> bool {
        walk.fell.is_none() && walker.senses().pelvis > self.last_edge() + 2.0
    }

    /// Where the last edge is, in m, or where the ground would begin to change if there is none.
    pub fn last_edge(&self) -> f64 {
        let Ok(ground) = self.ground() else {
            return self.run_up;
        };
        let mut last = self.run_up;
        while let Some(edge) = ground.next_edge(last) {
            last = edge.far;
        }
        last
    }

    /// The same with `count` other run-ups, evenly from 4.5 m to 5.5 m, which is more than a step. Somebody who manages all of them did not
    /// just have luck with the foot that came first.
    pub fn with_run_ups(&self, count: usize) -> Vec<Self> {
        (0..count)
            .map(|i| {
                let mut setup = self.clone();
                setup.run_up = 4.5 + (i as f64 + 0.5) / count as f64;
                setup
            })
            .collect()
    }

    /// Lets this person walk without help on level ground for 20 s, to find out how the sensors sit.
    pub fn fit(&self, numbers: &Numbers) -> Result<Fit, Error> {
        let person = Person::new(Ground::level(), self.muscles)?;
        let mut recorder = Recorder::default();
        let settings = Settings {
            slope: 0.0,
            ..self.settings
        };
        Walker::new(&person, numbers, &settings)?.walk(&mut recorder, 20.0)?;
        Fit::from_readings(&recorder.seen)
    }

    /// Walks with these numbers. Without a `fit`, it finds one first if the controller needs it.
    pub fn walk(
        &self,
        person: &Person,
        numbers: &Numbers,
        fit: Option<&Fit>,
    ) -> Result<(Walk, Walker), Error> {
        let mut walker = Walker::new(person, numbers, &self.settings)?;
        if let Some(rates) = self.learn {
            walker.learn_at(rates);
        }
        let mut exo: Box<dyn Exo> = if self.kind == Kind::Off {
            Box::new(Off)
        } else {
            let found;
            let fit = if let Some(fit) = fit {
                fit
            } else {
                found = self.fit(numbers)?;
                &found
            };
            self.controller(fit, &walker)?
        };
        let walk = walker.walk(
            &mut Later {
                exo: exo.as_mut(),
                after: self.after,
                ramp: self.ramp,
                until: self.until,
                time: 0.0,
            },
            self.seconds,
        )?;
        Ok((walk, walker))
    }

    fn controller(&self, fit: &Fit, walker: &Walker) -> Result<Box<dyn Exo>, Error> {
        let wearer = Wearer::new(&walker.world().blueprint(), walker.sensors())?;
        Ok(match self.kind {
            Kind::Off => Box::new(Off),
            Kind::Timed(torque) => Box::new(Assisted::timed(fit, torque)),
            Kind::Proportional(amount) => Box::new(Proportional::new(fit, amount)),
            Kind::Shaping(share) => Box::new(Assisted::shaping(fit, share)),
            Kind::Reactive(share) => Box::new(Reactive::new(fit, &wearer, share)),
            Kind::Rolling(share) => Box::new(Rolling::new(fit, &wearer, share)),
            Kind::Seeing(share) => Box::new(Rolling::seeing(fit, &wearer, share)),
        })
    }
}

/// Notes what the sensors read, and does nothing.
#[derive(Debug, Default)]
struct Recorder {
    now: PerSide<Option<Readings>>,
    seen: Vec<PerSide<Readings>>,
}

impl Exo for Recorder {
    fn torque(&mut self, side: Side, readings: &Readings) -> f64 {
        self.now[side] = Some(*readings);
        if side == Side::Left
            && let (Some(right), Some(left)) = (self.now.right, self.now.left)
        {
            self.seen.push(PerSide { right, left });
        }
        0.0
    }
}

/// A controller that only gets its way for some time. Before and after, it feels and thinks, and the motors do nothing.
struct Later<'a> {
    exo: &'a mut dyn Exo,
    after: f64,
    ramp: f64,
    until: f64,
    time: f64,
}

impl Later<'_> {
    /// How much of what the controller wants the motors do now, from 0 to 1.
    fn share(&self) -> f64 {
        if self.time < self.after || self.time >= self.until {
            0.0
        } else if self.time < self.after + self.ramp {
            (self.time - self.after) / self.ramp
        } else {
            1.0
        }
    }
}

impl Exo for Later<'_> {
    fn torque(&mut self, side: Side, readings: &Readings) -> f64 {
        if side == Side::Right {
            self.time += readings.seconds;
        }
        let torque = self.exo.torque(side, readings);
        let share = self.share();
        if share > 0.0 { share * torque } else { 0.0 }
    }

    fn feels(&self) -> bool {
        self.exo.feels()
    }
}
