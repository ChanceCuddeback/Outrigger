//! What the programs `walk` and `tune` can be told: who walks where, with what.

use std::path::PathBuf;
use std::str::FromStr;

use crate::adapt::Rates;
use crate::cuff::{Cuff, Strap};
use crate::exo::{
    Assisted, Exo, Fit, Off, Proportional, Reactive, Readings, Rolling, Seeing, Smooth, Wearer,
};
use crate::ground::Ground;
use crate::muscle::{Speeds, Traits};
use crate::nerves::Nerves;
use crate::sensors::{Lidar, OnBar};
use crate::sheet::usual;
use crate::walker::{Device, Muscles, Numbers, Person, Settings, Walk, Walker};
use crate::world::Error;
use crate::{PerSide, Side};
use outrigger_ankle::{CELLS, ROWS};

/// What the options are, for a program to print.
pub const OPTIONS: &str = "Options:
  --ground G    level, uphill:DEGREES, downhill:DEGREES, stairs-up:RISE, stairs-down:RISE, step:HEIGHT, uneven:MOST, logs (heights in m)
  --tread M     how deep the steps of stairs are. 0.3 at first, as in a house. With 0.7, people take one at a time
  --run-up M    so many m of level ground come first. 5 at first
  --tilt D      tilts gravity by so many degrees instead, uphill is positive, as MyoAssist does
  --muscles M   stiff (those of MuJoCo) or elastic, or elastic:STRAIN of the Achilles tendon
  --like sturdy the body and nerves that walkers/sturdy.txt was tuned with: --muscles elastic --nerves 2:10 --plumb yes.
                Options after it can change that again
  --traits T    how elastic muscles are otherwise: hill, damping:0.1, same-at:0.4, slower:1.5, passive:1 (as in MuJoCo, 0.5 at first), with commas in between
  --cuff yes    puts slack and flesh between the motor and the leg. The simple one, which most results are from
  --strap P     a cuff with a shin and a calf, whose flesh gets firmer and thicker when the muscles work. P is how tight it is: loose, snug, tight,
                or a pressure in mmHg. The IMU of the shank sits on its frame. snug:0.24 has its middle 24 cm above the ankle, and not 30 cm
  --flesh T     changes that of --strap, which has to come before: soft:1 (times as stiff at rest), firmer:1 (so much stiffer in a muscle that
                is fully active), bulge:1 (times as much swelling), frame:0 (the IMU of the
                shank sits on the bone), with commas in between. firmer:0,bulge:0 is flesh that knows no muscles
  --balance yes the nerves feel how fast the trunk leans over. Only for walkers that were tuned with it
  --nerves T    the reflexes answer every 2, 4, 10 or 20 ms. 20 at first. T:LATE makes all senses so many ms late, 2:12 is close to 20. And
                T:LATE:SHARE adds this share of the delays of people, such as 2:0:1
  --plumb yes   with --tilt, the nerves feel the lean of the trunk against true upright, and not against the floor
  --device D    ours or tutorial
  --exo E       off, timed:N·m, pjmc:N·m/kg, shaping:SHARE, reactive:SHARE, rolling:SHARE, seeing:SHARE, smooth:SHARE, or lidar:SHARE, which is the controller of the
                ankle device. With it, the IMUs sit where they do on that device
  --warm A:W:H  how warm the air is, and winding and housing of the motors at the start, in °C. 25:25:25 at first
  --drop SHARE  the right leg has drop foot from 5 s on: the muscle on its shin only gets this share of what the nerves send, such as 0.1
  --known yes   the device knows about the drop foot from the start
  --insole yes  an insole with force sensors lies on the plate, for --exo lidar. It finds its scales in the first 10 to 20 s of walking.
                -0.04:0.04:0.12:0.18 has its four rows there, in m in front of the ankle
  --fit FILE    another walker of the same body, who finds out on level ground how the sensors sit. For walkers who only walk elsewhere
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
    /// The one without states, which needs the distance sensor, for this share.
    Smooth(f64),
    /// The controller of the ankle device, with a lidar and no sensor below the foot, for this share of the torque.
    Lidar(f64),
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
            Self::Smooth(a) => Self::Smooth(a * share),
            Self::Lidar(a) => Self::Lidar(a * share),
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

/// This share of a height, but not less than `least` if there is any.
fn lower(height: f64, share: f64, least: f64) -> f64 {
    if height == 0.0 || share == 0.0 {
        return 0.0;
    }
    (height * share).abs().max(least).copysign(height)
}

impl Place {
    /// The same ground with this share of its height. Logs stay as they are. What would be lower than [`Ground`] can make is as low as that.
    #[must_use]
    pub fn scaled(self, share: f64) -> Self {
        match self {
            Self::Slope(angle) => Self::Slope(angle * share),
            Self::Stairs(rise) => Self::Stairs(lower(rise, share, 0.01)),
            Self::Step(height) => Self::Step(lower(height, share, 0.001)),
            Self::Uneven(most, seed) => Self::Uneven(lower(most, share, 0.001), seed),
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
                finite("ground", amount)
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
    /// How deep the steps of stairs are, in m.
    pub tread: f64,
    /// What the muscles are made of.
    pub muscles: Muscles,
    /// What elastic muscles are like apart from their tendons. Those of MuJoCo stay as they are.
    pub traits: Traits,
    /// Device, cuff, tilt and noise.
    pub settings: Settings,
    /// The controller.
    pub kind: Kind,
    /// Whether the ankle device knows from the start that the right leg has drop foot.
    pub known: bool,
    /// Where the rows of the insole between foot and plate of the ankle device are, in m in front of the ankle, if there is one.
    pub insole: Option<[f64; ROWS]>,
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
    /// Who finds out how the sensors sit, if not the walker.
    pub fitter: Option<PathBuf>,
    /// What was given without a name, such as files.
    pub files: Vec<PathBuf>,
}

impl Default for Setup {
    fn default() -> Self {
        Self {
            place: Place::Level,
            run_up: Ground::RUN_UP,
            tread: Ground::TREAD,
            muscles: Muscles::default(),
            traits: Traits::default(),
            settings: Settings::default(),
            kind: Kind::Off,
            known: false,
            insole: None,
            after: 0.0,
            ramp: 0.0,
            until: f64::INFINITY,
            learn: None,
            seconds: 20.0,
            fitter: None,
            files: Vec::new(),
        }
    }
}

/// A number that is not negative, and not infinite unless `endless`.
fn amount(name: &str, value: &str, endless: bool) -> Result<f64, Error> {
    let found: f64 = number(name, value)?;
    if found >= 0.0 && (endless || found.is_finite()) {
        Ok(found)
    } else {
        Err(Error::Input(format!("--{name} cannot be {value}")))
    }
}

/// A number that may be negative, but not infinite.
fn finite(name: &str, value: &str) -> Result<f64, Error> {
    let found: f64 = number(name, value)?;
    if found.is_finite() {
        Ok(found)
    } else {
        Err(Error::Input(format!("--{name} cannot be {value}")))
    }
}

/// What `yes` and `no` mean.
pub fn yes(name: &str, value: &str) -> Result<bool, Error> {
    match value {
        "yes" => Ok(true),
        "no" => Ok(false),
        _ => Err(Error::Input(format!(
            "--{name} is yes or no, and not {value:?}"
        ))),
    }
}

fn number<T: FromStr>(name: &str, value: &str) -> Result<T, Error> {
    value
        .parse()
        .map_err(|_| Error::Input(format!("--{name} {value:?} is not a number that fits")))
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
            let (kind, size) = value.split_once(':').unwrap_or((&value, ""));
            let unknown = || Error::Input(format!("--{name} cannot be {value:?}"));
            match name {
                "ground" => ground.clone_from(&value),
                "tread" => setup.tread = amount(name, &value, false)?,
                "run-up" => setup.run_up = amount(name, &value, false)?,
                "tilt" => setup.settings.slope = finite(name, &value)?.to_radians(),
                "muscles" => {
                    setup.muscles = match kind {
                        "stiff" => Muscles::MuJoCo,
                        "elastic" if size.is_empty() => Muscles::ELASTIC,
                        "elastic" => Muscles::Elastic {
                            achilles: amount(name, size, false)?,
                            others: 0.049,
                        },
                        _ => return Err(unknown()),
                    }
                }
                "like" => {
                    if value != "sturdy" {
                        return Err(unknown());
                    }
                    setup.muscles = Muscles::ELASTIC;
                    setup.traits = Traits::default();
                    setup.settings.nerves = Nerves::STURDY;
                    setup.settings.plumb = true;
                }
                "traits" => {
                    for part in value.split(',') {
                        let (kind, size) = part.split_once(':').unwrap_or((part, ""));
                        let traits = &mut setup.traits;
                        match kind {
                            "hill" if size.is_empty() => traits.speeds = Speeds::Hill,
                            "damping" => traits.damping = amount(name, size, false)?,
                            "same-at" => traits.same_at = amount(name, size, false)?,
                            "slower" => traits.slower = amount(name, size, false)?,
                            "passive" => traits.passive = amount(name, size, false)?,
                            _ => return Err(unknown()),
                        }
                    }
                }
                "cuff" => setup.settings.cuff = yes(name, &value)?.then(Cuff::default),
                "strap" => {
                    let pressure = match kind {
                        "loose" => 0.0,
                        "snug" => 30.0,
                        "tight" => 80.0,
                        _ => amount(name, kind, false)?,
                    };
                    let height = if size.is_empty() {
                        Strap::default().height
                    } else {
                        amount(name, size, false)?
                    };
                    if pressure > 200.0 || !(0.1..=0.5).contains(&height) {
                        return Err(unknown());
                    }
                    setup.settings.cuff = Some(Cuff::strapped(Strap {
                        pressure,
                        height,
                        ..Strap::default()
                    }));
                }
                "flesh" => {
                    let Some(cuff) = &mut setup.settings.cuff else {
                        return Err(Error::Input("--flesh needs --strap before it".to_owned()));
                    };
                    for part in value.split(',') {
                        let (kind, size) = part.split_once(':').unwrap_or((part, ""));
                        let size = amount(name, size, false)?;
                        match kind {
                            "soft" => cuff.stiffness *= size,
                            "firmer" => (cuff.front.firmer, cuff.back.firmer) = (size, size),
                            "frame" => cuff.carries_imu = size > 0.0,
                            "bulge" => {
                                cuff.front.bulge *= size;
                                cuff.back.bulge *= size;
                            }
                            _ => return Err(unknown()),
                        }
                    }
                }
                "balance" => setup.settings.balance = f64::from(u8::from(yes(name, &value)?)),
                "nerves" => {
                    let (late, people) = size.split_once(':').unwrap_or((size, "0"));
                    setup.settings.nerves = Nerves {
                        every: match kind {
                            "2" => 1,
                            "4" => 2,
                            "10" => 5,
                            "20" => 10,
                            _ => return Err(unknown()),
                        },
                        late: if late.is_empty() {
                            0.0
                        } else {
                            amount(name, late, false)? / 1000.0
                        },
                        people: amount(name, people, false)?,
                    }
                }
                "plumb" => setup.settings.plumb = yes(name, &value)?,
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
                        amount(name, size, false)?
                    };
                    setup.kind = match kind {
                        "off" => Kind::Off,
                        "timed" => Kind::Timed(amount),
                        "pjmc" => Kind::Proportional(amount),
                        "shaping" => Kind::Shaping(amount),
                        "reactive" => Kind::Reactive(amount),
                        "rolling" => Kind::Rolling(amount),
                        "seeing" => Kind::Seeing(amount),
                        "smooth" => Kind::Smooth(amount),
                        "lidar" => Kind::Lidar(amount),
                        _ => return Err(unknown()),
                    }
                }
                "drop" => setup.settings.drop_foot = Some(amount(name, &value, false)?),
                "warm" => {
                    let parts: Vec<_> = value.split(':').collect();
                    let [air, winding, housing] = parts[..] else {
                        return Err(unknown());
                    };
                    setup.settings.warm = Some([
                        finite(name, air)?,
                        finite(name, winding)?,
                        finite(name, housing)?,
                    ]);
                }
                "known" => setup.known = yes(name, &value)?,
                "insole" => {
                    setup.insole = if value.contains(':') {
                        let rows: Vec<f64> = value
                            .split(':')
                            .map(|row| finite(name, row))
                            .collect::<Result<_, _>>()?;
                        let rows = <[f64; ROWS]>::try_from(rows).map_err(|_| unknown())?;
                        if rows.windows(2).any(|pair| pair[0] >= pair[1]) {
                            return Err(unknown());
                        }
                        Some(rows)
                    } else {
                        yes(name, &value)?.then(usual)
                    };
                }
                "after" => setup.after = amount(name, &value, false)?,
                "ramp" => setup.ramp = amount(name, &value, false)?,
                "until" => setup.until = amount(name, &value, true)?,
                "fit" => setup.fitter = Some(value.into()),
                "learn" => {
                    if amount(name, &value, false)? <= 0.0 {
                        return Err(unknown());
                    }
                    setup.learn = Some(Rates {
                        strides: number(name, &value)?,
                        ..Rates::REFLEXES
                    });
                }
                "seconds" => setup.seconds = amount(name, &value, false)?,
                "seed" => setup.settings.seed = number(name, &value)?,
                _ if other(name, &value)? => {}
                _ => return Err(Error::Input(format!("there is no option --{name}"))),
            }
        }
        if setup.traits != Traits::default() {
            setup.muscles = setup.muscles.with(setup.traits);
        }
        setup.place = Place::read(&ground, setup.settings.seed)?;
        Ok(setup)
    }

    /// The body and the ground, from which walkers can be made.
    pub fn person(&self) -> Result<Person, Error> {
        Person::new(self.ground()?, self.muscles)
    }

    fn ground(&self) -> Result<Ground, Error> {
        let ground = match self.place {
            Place::Stairs(rise) if rise != 0.0 => {
                Ground::stairs(rise > 0.0, rise.abs(), self.tread, 8)?
            }
            place => place.ground()?,
        };
        ground.with_run_up(self.run_up)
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

    /// Lets this person walk without help for 20 s, to find out how the sensors sit. The ground is level, and gravity as it is for the walk.
    ///
    /// Somebody who falls there gives an error, because the readings of a fall would give a wrong fit. Then name another one with `--fit`.
    pub fn fit(&self, numbers: &Numbers) -> Result<Fit, Error> {
        let person = Person::new(Ground::level(), self.muscles)?;
        let mut recorder = Recorder::default();
        let other = self.fitter.as_ref().map(Numbers::read).transpose()?;
        let numbers = other.as_ref().unwrap_or(numbers);
        let walk = Walker::new(&person, numbers, &self.settings)?.walk(&mut recorder, 20.0)?;
        if let Some(time) = walk.fell {
            return Err(Error::Input(format!(
                "to find out how the sensors sit, somebody has to walk on level ground for 20 s, and this walker fell after {time:.1} s. Name another one with --fit"
            )));
        }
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
        if matches!(self.kind, Kind::Lidar(_)) {
            walker.sit_on_device(Lidar::default());
            if let Some(rows) = self.insole {
                walker.lie_on_plate(self.settings.seed, rows);
            }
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
            Kind::Smooth(share) => Box::new(Smooth::new(fit, &wearer, share)),
            Kind::Lidar(share) => {
                let drop_foot = PerSide {
                    right: self.known,
                    left: false,
                };
                let seeing = Seeing::new(&wearer, share, drop_foot)?;
                Box::new(match self.insole {
                    Some(rows) => seeing.on_rows(rows, wearer.kg),
                    None => seeing,
                })
            }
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

    fn see(&mut self, side: Side, points: &[[f32; 2]], old: usize) {
        self.exo.see(side, points, old);
    }

    fn warm(&mut self, side: Side, celsius: f64) {
        self.exo.warm(side, celsius);
    }

    fn press(&mut self, side: Side, cells: &[f64; CELLS]) {
        self.exo.press(side, cells);
    }

    fn touch(&mut self, side: Side, on_bar: &OnBar) {
        self.exo.touch(side, on_bar);
    }

    fn feels(&self) -> bool {
        self.exo.feels()
    }
}
