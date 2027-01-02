#![doc = include_str!("../README.md")]
#![no_std]

mod brain;
mod check;
mod device;
mod event;
mod word;

pub use brain::{Brain, Out, Stage, Status};
pub use check::{Check, Missing, STILL};
pub use device::{Device, Inputs, Lost, Outputs, SILENCE};
pub use event::{Event, MOST, Motion, Picture};
pub use word::{BYTES, Garbled, Word, crc};
