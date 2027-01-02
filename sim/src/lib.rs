#![doc = include_str!("../README.md")]

pub mod adapt;
pub mod cuff;
pub mod exo;
pub mod ground;
pub mod look;
pub mod muscle;
pub mod nerves;
pub mod reflex;
pub mod sensors;
pub mod setup;
pub mod sheet;
mod side;
pub mod stride;
pub mod trial;
pub mod tune;
pub mod walker;
pub mod world;

pub use side::{PerSide, Side};

/// What pulls everything down, in m/s².
pub const GRAVITY: f64 = 9.81;
