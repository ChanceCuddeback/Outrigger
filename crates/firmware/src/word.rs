//! What both devices tell each other.
//!
//! # Format 1
//!
//! 22 bytes. All numbers are little-endian, and those with a point are `f32`.
//!
//! | Byte | What |
//! | --- | --- |
//! | 0 | The number of the format, 1 |
//! | 1 | Flags. 1: from the left leg, 2: knows `hold`, 4: knows `force`, 8: has stopped |
//! | 2, 3 | Counts up with each word, and starts over after 65535 |
//! | 4 to 7 | `hold`, or 0 |
//! | 8 to 11 | `rise`, in m |
//! | 12 to 15 | `needed` |
//! | 16 to 19 | `force`, or 0 |
//! | 20, 21 | [`crc`] of all bytes before |

use core::fmt;

use outrigger_ankle::Side;

/// The number of the format. Change it with every change of the bytes.
const FORMAT: u8 = 1;
/// How many bytes a word has. It fits into one frame of CAN FD with 24 bytes.
pub const BYTES: usize = 22;

const LEFT: u8 = 1;
const HOLD: u8 = 2;
const FORCE: u8 = 4;
const HALTED: u8 = 8;

/// What one device tells the other one.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Word {
    /// Who says it.
    pub side: Side,
    /// Counts up with each word, so that a link that repeats an old one gets noticed.
    pub number: u16,
    /// How firmly its foot is on the floor, from 0 to 1, see [`outrigger::smooth::Answer::hold`]. `None` if it does not know.
    pub hold: Option<f32>,
    /// The highest step up that its lidar has seen lately, in m.
    pub rise: f32,
    /// How much its leg needs the lift, from 0 to 1.
    pub needed: f32,
    /// How much of the weight its insole feels, where 1 is all of it. `None` if it does not know.
    pub force: Option<f32>,
    /// It has stopped for good, so this one has to stop, too.
    pub halted: bool,
}

/// Why some bytes are no [`Word`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Garbled {
    /// Something changed on the way.
    Checksum,
    /// The other device has other firmware. This is the number of its format.
    Format(u8),
    /// It has a flag that this format does not know, or a number that makes no sense, such as NaN.
    Nonsense,
}

impl fmt::Display for Garbled {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Checksum => f.write_str("the bytes changed on the way"),
            Self::Format(format) => write!(f, "this is format {format}, and not {FORMAT}"),
            Self::Nonsense => f.write_str("the numbers make no sense"),
        }
    }
}

impl core::error::Error for Garbled {}

/// CRC-16/CCITT-FALSE, which finds every change of up to 16 bits in a row.
#[must_use]
pub fn crc(bytes: &[u8]) -> u16 {
    bytes.iter().fold(0xffff, |crc, byte| {
        (0..8).fold(crc ^ (u16::from(*byte) << 8), |crc, _| {
            let shifted = crc << 1;
            if crc & 0x8000 == 0 {
                shifted
            } else {
                shifted ^ 0x1021
            }
        })
    })
}

impl Word {
    /// The bytes to send.
    #[must_use]
    pub fn encode(&self) -> [u8; BYTES] {
        let flag = |set: bool, flag: u8| if set { flag } else { 0 };
        let mut bytes = [0; BYTES];
        bytes[0] = FORMAT;
        bytes[1] = flag(self.side == Side::Left, LEFT)
            | flag(self.hold.is_some(), HOLD)
            | flag(self.force.is_some(), FORCE)
            | flag(self.halted, HALTED);
        bytes[2..4].copy_from_slice(&self.number.to_le_bytes());
        let numbers = [
            self.hold.unwrap_or(0.0),
            self.rise,
            self.needed,
            self.force.unwrap_or(0.0),
        ];
        for (at, number) in [4, 8, 12, 16].into_iter().zip(numbers) {
            bytes[at..at + 4].copy_from_slice(&number.to_le_bytes());
        }
        let sum = crc(&bytes[..20]);
        bytes[20..].copy_from_slice(&sum.to_le_bytes());
        bytes
    }

    /// Reads what has arrived.
    ///
    /// # Errors
    ///
    /// [`Garbled`] if that is no word of this format.
    pub fn decode(bytes: &[u8; BYTES]) -> Result<Self, Garbled> {
        if crc(&bytes[..20]) != u16::from_le_bytes([bytes[20], bytes[21]]) {
            return Err(Garbled::Checksum);
        }
        if bytes[0] != FORMAT {
            return Err(Garbled::Format(bytes[0]));
        }
        let flags = bytes[1];
        let number = |at: usize| {
            f32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]])
        };
        let numbers = [4, 8, 12, 16].map(number);
        if flags & !(LEFT | HOLD | FORCE | HALTED) != 0 || !numbers.iter().all(|x| x.is_finite()) {
            return Err(Garbled::Nonsense);
        }
        let [hold, rise, needed, force] = numbers;
        Ok(Self {
            side: if flags & LEFT == 0 {
                Side::Right
            } else {
                Side::Left
            },
            number: u16::from_le_bytes([bytes[2], bytes[3]]),
            hold: (flags & HOLD != 0).then_some(hold),
            rise,
            needed,
            force: (flags & FORCE != 0).then_some(force),
            halted: flags & HALTED != 0,
        })
    }
}
