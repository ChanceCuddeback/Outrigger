//! Grounds to walk on: level, slopes, stairs, a curb, uneven ground and logs.
//!
//! x points forward in m, and the person starts at x = 0. Each ground begins with a few meters of level ground, the *run-up*, because the
//! first steps of a walk are not steady yet. It ends with 120 m of level ground, so a walk of a minute does not fall off its end.
//!
//! ```
//! use outrigger_sim::{ground::Ground, world::Blueprint};
//!
//! let ground = Ground::stairs(true, Ground::RISE, Ground::TREAD, 8)?;
//! let edge = ground.next_edge(0.0).unwrap();
//! assert_eq!((edge.x, edge.lift, edge.change), (5.0, 0.15, 0.15));
//!
//! let path = concat!(env!("CARGO_MANIFEST_DIR"), "/models/walker/walker.xml");
//! let blueprint = Blueprint::from_file_with(path, |xml| ground.put_into(&xml))?;
//! # Ok::<(), outrigger_sim::world::Error>(())
//! ```
//!
//! # How MuJoCo sees it
//!
//! The lowest level stays the endless plane that the model came with, and everything else are boxes and capsules on it that belong to the floor.
//! They touch exactly what the plane touched. Two level pieces of the same height never lie side by side, because a foot that slides over such
//! a seam can trip over nothing.
//!
//! # What does not work
//!
//! - The ground is rigid, and all of it has the same friction. Logs do not roll.
//! - It is the same from left to right, and ends 2 m beside the middle, except where it is lowest.
//! - Where a slope bends down, two boxes meet. A foot that slides over that line, instead of stepping over it, gets caught for 2 or 3 ms.
//! - It ends 10 m behind the start. [`Ground::height`] does not know that.

use std::fmt::Write;

use crate::world::Error;

/// How far the ground goes on behind the start, in m.
const BEHIND: f64 = 10.0;
/// How long the last level piece is, in m.
const AHEAD: f64 = 120.0;
/// How far it goes to each side, in m.
const WIDE: f64 = 2.0;
/// How far a ramp goes on under the level piece that it rises from, in m. Otherwise a foot could get caught at its lower end.
const TUCKED: f64 = 0.5;

/// One piece of a [`Ground`]. All lengths are in m.
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub enum Patch {
    /// Level ground. Stairs are made of these.
    Flat {
        /// Where it begins.
        from: f64,
        /// Where it ends.
        to: f64,
        /// How high it is.
        top: f64,
    },
    /// A ramp.
    Ramp {
        /// Where it begins.
        from: f64,
        /// Where it ends.
        to: f64,
        /// How high it is where it begins.
        start: f64,
        /// How steep it is, in rad. Uphill is positive.
        angle: f64,
    },
    /// A round log that lies across the way, on top of the ground.
    Log {
        /// Where its middle is.
        middle: f64,
        /// How thick it is.
        thick: f64,
        /// How high the ground under it is.
        base: f64,
    },
}

/// Something that a foot has to be lifted over, or put down behind.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Edge {
    /// Where it begins, in m.
    pub x: f64,
    /// How far its highest point is above the ground in front of it, in m. A foot has to be lifted higher than that. 0 for a step down.
    pub lift: f64,
    /// From where on a foot can be put down again, in m. For a step, that is `x`. For a log, it is its far side.
    pub far: f64,
    /// How much higher the ground is there than in front, in m. Negative for a step down, 0 for a log.
    pub change: f64,
}

/// A ground to walk on.
#[derive(Clone, Debug, PartialEq)]
pub struct Ground {
    name: &'static str,
    /// Flats and ramps, from back to front and without gaps. The first and the last are flat.
    floor: Vec<Patch>,
    /// Logs, from back to front.
    logs: Vec<Patch>,
}

/// Collects pieces of floor one after another.
struct Builder {
    floor: Vec<Patch>,
    x: f64,
    z: f64,
}

impl Builder {
    fn new() -> Self {
        Self {
            floor: vec![Patch::Flat {
                from: -BEHIND,
                to: Ground::RUN_UP,
                top: 0.0,
            }],
            x: Ground::RUN_UP,
            z: 0.0,
        }
    }

    fn flat(&mut self, length: f64, top: f64) {
        let from = self.x;
        self.x += length;
        self.z = top;
        // One long piece instead of two with a seam.
        if let Some(Patch::Flat { to, top: last, .. }) = self.floor.last_mut()
            && (*last - top).abs() < 1e-9
        {
            *to = self.x;
            return;
        }
        self.floor.push(Patch::Flat {
            from,
            to: self.x,
            top,
        });
    }

    fn ramp(&mut self, length: f64, angle: f64) {
        self.floor.push(Patch::Ramp {
            from: self.x,
            to: self.x + length,
            start: self.z,
            angle,
        });
        self.x += length;
        self.z += angle.tan() * length;
    }

    fn end(mut self, name: &'static str) -> Ground {
        self.flat(AHEAD, self.z);
        Ground {
            name,
            floor: self.floor,
            logs: Vec::new(),
        }
    }
}

/// `SplitMix64` by Sebastiano Vigna, which is in the public domain. The same seed always gives the same ground.
struct Random(u64);

impl Random {
    fn between(&mut self, low: f64, high: f64) -> f64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^= z >> 31;
        low + (high - low) * ((z >> 11) as f64 / (1_u64 << 53) as f64)
    }
}

/// Says so if a number is not between two limits. NaN never is.
fn check(what: &str, value: f64, low: f64, high: f64) -> Result<(), Error> {
    if (low..=high).contains(&value) {
        Ok(())
    } else {
        Err(Error::Input(format!(
            "{what} has to be between {low} and {high}, and not {value}"
        )))
    }
}

impl Ground {
    /// How long the level ground before the first challenge is, in m. See [`with_run_up`](Self::with_run_up).
    pub const RUN_UP: f64 = 5.0;
    /// How high a step of usual stairs is, in m.
    pub const RISE: f64 = 0.15;
    /// How deep a step of usual stairs is, in m.
    pub const TREAD: f64 = 0.30;
    /// How long a [`slope`](Self::slope) is, in m, as seen from above.
    pub const RAMP: f64 = 10.0;

    /// Level ground without an end.
    pub fn level() -> Self {
        Builder::new().end("level")
    }

    /// Level, then a ramp of 10 m, then level again. The angle is in rad, uphill is positive, and it may be up to 0.6 (34°).
    pub fn slope(angle: f64) -> Result<Self, Error> {
        Self::slope_of(angle, Self::RAMP)
    }

    /// Like [`slope`](Self::slope), with a ramp that is so many m long, as seen from above. 0.5 m to 1000 m.
    pub fn slope_of(angle: f64, length: f64) -> Result<Self, Error> {
        check("the angle of a slope in rad", angle, -0.6, 0.6)?;
        check("the length of a slope in m", length, 0.5, 1000.0)?;
        if angle.abs() < 1e-9 {
            return Ok(Self::level());
        }
        let mut ground = Builder::new();
        ground.ramp(length, angle);
        Ok(ground.end(if angle > 0.0 { "uphill" } else { "downhill" }))
    }

    /// Stairs with `count` steps, up or down. A step is `rise` m high (0.01 to 0.5) and `tread` m deep (0.1 to 5). Usual ones are
    /// [`RISE`](Self::RISE) and [`TREAD`](Self::TREAD), and 8 steps. The last one is the level ground behind the stairs.
    pub fn stairs(up: bool, rise: f64, tread: f64, count: usize) -> Result<Self, Error> {
        check("the height of a step in m", rise, 0.01, 0.5)?;
        check("the depth of a step in m", tread, 0.1, 5.0)?;
        check("the number of steps", count as f64, 1.0, 200.0)?;
        let rise = if up { rise } else { -rise };
        let mut ground = Builder::new();
        for i in 1..=count {
            ground.flat(tread, rise * i as f64);
        }
        Ok(ground.end(if up { "stairs up" } else { "stairs down" }))
    }

    /// A single curb, the simplest test for stairs. `height` is in m, negative goes down, and it may be up to 0.5.
    pub fn single_step(height: f64) -> Result<Self, Error> {
        check("the height of a step in m", height.abs(), 0.001, 0.5)?;
        let mut ground = Builder::new();
        ground.z = height;
        Ok(ground.end(if height > 0.0 { "step up" } else { "step down" }))
    }

    /// Four logs on level ground, 10 to 20 cm thick, and 1.2 to 3 m apart. Each seed gives other ones.
    pub fn logs(seed: u64) -> Self {
        let mut random = Random(seed);
        let mut ground = Self::level();
        ground.name = "logs";
        let mut x = Self::RUN_UP;
        for _ in 0..4 {
            let thick = random.between(0.10, 0.20);
            ground.logs.push(Patch::Log {
                middle: x + thick / 2.0,
                thick,
                base: 0.0,
            });
            x += thick + random.between(1.2, 3.0);
        }
        ground
    }

    /// 20 low steps up and down, 0.4 to 1 m deep. The ground stays between 0 and `most` m, which may be 0.001 to 0.1, and so no step is higher
    /// than that. Harder than level ground, and easier than stairs. Each seed gives other ones.
    pub fn uneven(seed: u64, most: f64) -> Result<Self, Error> {
        check("the height of uneven ground in m", most, 0.001, 0.1)?;
        let mut random = Random(seed);
        let mut ground = Builder::new();
        for _ in 0..20 {
            let length = random.between(0.4, 1.0);
            ground.flat(length, random.between(0.0, most));
        }
        ground.z = 0.0;
        Ok(ground.end("uneven"))
    }

    /// The same ground with so many m of level ground before the first challenge, counted from x = 0. 0 to 100 m.
    pub fn with_run_up(mut self, run_up: f64) -> Result<Self, Error> {
        check("the run-up in m", run_up, 0.0, 100.0)?;
        let shift = run_up - Self::RUN_UP;
        for (i, patch) in self.floor.iter_mut().chain(&mut self.logs).enumerate() {
            match patch {
                Patch::Flat { from, to, .. } | Patch::Ramp { from, to, .. } => {
                    if i > 0 {
                        *from += shift;
                    }
                    *to += shift;
                }
                Patch::Log { middle, .. } => *middle += shift,
            }
        }
        Ok(self)
    }

    /// What it is called, for tables.
    pub const fn name(&self) -> &'static str {
        self.name
    }

    /// Its pieces: first the floor from back to front, then the logs on it.
    pub fn patches(&self) -> impl Iterator<Item = &Patch> {
        self.floor.iter().chain(&self.logs)
    }

    /// The piece of floor at `x`. In front of its ends, the first and the last piece go on. NaN counts as the start.
    fn floor(&self, x: f64) -> &Patch {
        self.floor
            .iter()
            .rev()
            .find(|patch| x >= patch.from())
            .unwrap_or(&self.floor[0])
    }

    /// How high the ground is at `x`, in m, with the logs on it. An edge belongs to what comes behind it. NaN counts as the start.
    pub fn height(&self, x: f64) -> f64 {
        let floor = self.floor(x).height(x);
        self.logs
            .iter()
            .filter(|log| x >= log.from() && x <= log.to())
            .map(|log| log.height(x))
            .fold(floor, f64::max)
    }

    /// How steep the ground is at `x`, in rad. Uphill is positive. 0 on stairs, and logs do not count.
    pub fn angle(&self, x: f64) -> f64 {
        match self.floor(x) {
            Patch::Ramp { angle, .. } => *angle,
            _ => 0.0,
        }
    }

    /// The next step or log. One that begins at `x` or before it is behind, but a log only once `x` has reached its far side.
    /// The way onto a ramp and off it is no edge. `None` if nothing comes any more, and for NaN.
    ///
    /// To know how much room there is to land, look for the next edge from [`Edge::far`] on.
    pub fn next_edge(&self, x: f64) -> Option<Edge> {
        let steps = self.floor.windows(2).filter_map(|pair| {
            let x = pair[1].from();
            let change = pair[1].height(x) - pair[0].height(x);
            (change.abs() > 1e-9).then_some(Edge {
                x,
                lift: change.max(0.0),
                far: x,
                change,
            })
        });
        let logs = self.logs.iter().map(|log| Edge {
            x: log.from(),
            lift: log.height(f64::midpoint(log.from(), log.to()))
                - self.floor(log.from()).height(log.from()),
            far: log.to(),
            change: 0.0,
        });
        steps
            .chain(logs)
            .filter(|edge| edge.far > x)
            .min_by(|a, b| a.x.total_cmp(&b.x))
    }

    /// Puts this ground into MuJoCo's XML, instead of the plane with the name `terrain`.
    ///
    /// The pieces are called `terrain0`, `terrain1` and so on, and `terrain0` is the plane at the lowest level. Everything else that is written
    /// in the plane, such as friction, material and what it touches, goes for all of them. Level ground changes nothing, not even the name.
    ///
    /// It is an error if there is no such plane, if it is not level at height 0, or if anything else in the XML mentions `terrain`, because that
    /// would then point to nothing.
    pub fn put_into(&self, xml: &str) -> Result<String, Error> {
        let tag = Tag::find(xml)?;
        if self.floor.len() == 1 && self.logs.is_empty() {
            return Ok(xml.into());
        }
        let (before, after) = (&xml[..tag.begin], &xml[tag.end..]);
        if mentions_terrain(before) || mentions_terrain(after) {
            return Err(Error::Input(
                "something else in the model mentions `terrain`, which would be gone".into(),
            ));
        }

        // The highest and lowest points are at the ends of the pieces.
        let lowest = self
            .floor
            .iter()
            .flat_map(|patch| [patch.height(patch.from()), patch.height(patch.to())])
            .fold(f64::INFINITY, f64::min);
        let mut shapes = vec![format!(
            r#"type="plane" size="0 0 0.05" pos="0 0 {lowest}""#
        )];
        shapes.extend(self.patches().filter_map(|patch| patch.shape(lowest)));

        let mut text = String::with_capacity(xml.len() + 200 * shapes.len());
        text.push_str(before);
        for (i, shape) in shapes.iter().enumerate() {
            // Writing into a string cannot fail.
            let _ = write!(text, "<geom name=\"terrain{i}\" {shape}{}/>", tag.others);
        }
        text.push_str(after);
        Ok(text)
    }
}

impl Patch {
    /// Where it begins, in m.
    pub fn from(&self) -> f64 {
        match *self {
            Self::Flat { from, .. } | Self::Ramp { from, .. } => from,
            Self::Log { middle, thick, .. } => middle - thick / 2.0,
        }
    }

    /// Where it ends, in m.
    pub fn to(&self) -> f64 {
        match *self {
            Self::Flat { to, .. } | Self::Ramp { to, .. } => to,
            Self::Log { middle, thick, .. } => middle + thick / 2.0,
        }
    }

    /// How high its top is at `x`, in m, where `x` is on it.
    fn height(&self, x: f64) -> f64 {
        match *self {
            Self::Flat { top, .. } => top,
            Self::Ramp {
                from, start, angle, ..
            } => start + angle.tan() * (x - from),
            Self::Log {
                middle,
                thick,
                base,
            } => {
                let radius = thick / 2.0;
                base + radius + (radius.powi(2) - (x - middle).powi(2)).max(0.0).sqrt()
            }
        }
    }

    /// Its type, size and place for MuJoCo, or nothing if the plane at the height `lowest` already does it.
    fn shape(&self, lowest: f64) -> Option<String> {
        match *self {
            Self::Flat { from, to, top } => {
                if top - lowest < 1e-9 {
                    return None;
                }
                let deep = f64::midpoint(top - lowest, 1.0);
                Some(format!(
                    r#"type="box" size="{} {WIDE} {deep}" pos="{} 0 {}""#,
                    (to - from) / 2.0,
                    f64::midpoint(from, to),
                    top - deep,
                ))
            }
            Self::Ramp {
                from, to, angle, ..
            } => {
                let (sin, cos) = angle.sin_cos();
                // At its lower end, it goes on under the level ground.
                let (from, to) = if angle > 0.0 {
                    (from - TUCKED, to)
                } else {
                    (from, to + TUCKED)
                };
                let middle = f64::midpoint(from, to);
                let deep = 0.5;
                Some(format!(
                    r#"type="box" size="{} {WIDE} {deep}" pos="{} 0 {}" xyaxes="{cos} 0 {sin} 0 1 0""#,
                    (to - from) / 2.0 / cos,
                    middle + deep * sin,
                    self.height(middle) - deep * cos,
                ))
            }
            Self::Log {
                middle,
                thick,
                base,
            } => Some(format!(
                r#"type="capsule" size="{} {WIDE}" pos="{middle} 0 {}" zaxis="0 1 0""#,
                thick / 2.0,
                base + thick / 2.0,
            )),
        }
    }
}

/// The plane `terrain` in MuJoCo's XML.
struct Tag {
    begin: usize,
    end: usize,
    /// What is written in it, without its name, shape and place. Begins with a space, if there is anything.
    others: String,
}

impl Tag {
    fn find(xml: &str) -> Result<Self, Error> {
        let mut begin = 0;
        while let Some(next) = xml[begin..].find('<') {
            begin += next;
            let rest = &xml[begin..];
            if rest.starts_with("<!--") {
                begin += rest.find("-->").unwrap_or(rest.len());
                continue;
            }
            if let Some(inside) = rest.strip_prefix("<geom")
                && inside.starts_with(char::is_whitespace)
                && let Some((attributes, left)) = attributes(inside)
                && attributes.contains(&("name", "terrain"))
            {
                return Self::new(&attributes, begin, xml.len() - left.len());
            }
            begin += 1;
        }
        Err(Error::Unknown {
            kind: "geom",
            name: "terrain".into(),
        })
    }

    fn new(attributes: &[(&str, &str)], begin: usize, end: usize) -> Result<Self, Error> {
        let mut others = String::new();
        let mut plane = false;
        for (name, value) in attributes {
            match *name {
                "name" | "size" => {}
                "type" => plane = *value == "plane",
                "pos" | "quat" | "axisangle" | "xyaxes" | "zaxis" | "euler" | "fromto" => {
                    return Err(Error::Input(format!(
                        "`terrain` has to be level at height 0, without `{name}`"
                    )));
                }
                _ => {
                    let quote = if value.contains('"') { '\'' } else { '"' };
                    let _ = write!(others, " {name}={quote}{value}{quote}");
                }
            }
        }
        if plane {
            Ok(Self { begin, end, others })
        } else {
            Err(Error::Input("`terrain` has to be a plane".into()))
        }
    }
}

/// Whether the name `terrain` stands anywhere outside of comments.
fn mentions_terrain(xml: &str) -> bool {
    xml.split("<!--").enumerate().any(|(i, text)| {
        let text = match text.split_once("-->") {
            Some((_, after)) if i > 0 => after,
            None if i > 0 => "",
            _ => text,
        };
        text.contains("\"terrain\"") || text.contains("'terrain'")
    })
}

/// The names and values in a tag up to its `/>`, and the text after it. Nothing if it ends in another way.
fn attributes(mut text: &str) -> Option<(Vec<(&str, &str)>, &str)> {
    let mut found = Vec::new();
    loop {
        text = text.trim_start();
        if let Some(left) = text.strip_prefix("/>") {
            return Some((found, left));
        }
        let (name, left) = text.split_once('=')?;
        let left = left.trim_start();
        let quote = left.chars().next().filter(|c| matches!(c, '"' | '\''))?;
        let (value, left) = left[1..].split_once(quote)?;
        found.push((name.trim_end(), value));
        text = left;
    }
}
