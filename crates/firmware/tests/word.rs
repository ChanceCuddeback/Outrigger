//! The bytes on the way between both devices.

use outrigger_ankle::Side;
use outrigger_firmware::{BYTES, Garbled, Word, crc};

const WORD: Word = Word {
    side: Side::Left,
    number: 0x0102,
    hold: Some(1.0),
    rise: 0.5,
    needed: 0.25,
    force: None,
    halted: true,
};

/// The same bytes with a checksum that fits.
fn signed(mut bytes: [u8; BYTES]) -> [u8; BYTES] {
    let sum = crc(&bytes[..20]);
    bytes[20..].copy_from_slice(&sum.to_le_bytes());
    bytes
}

#[test]
fn the_checksum_is_the_one_that_everybody_knows() {
    // The check value of CRC-16/CCITT-FALSE in all catalogs.
    assert_eq!(crc(b"123456789"), 0x29b1);
}

#[test]
fn the_format_does_not_change_by_accident() {
    let bytes = WORD.encode();
    let known = [
        1, 0b1011, 0x02, 0x01, // format, flags and number
        0, 0, 0x80, 0x3f, // 1.0
        0, 0, 0, 0x3f, // 0.5
        0, 0, 0x80, 0x3e, // 0.25
        0, 0, 0, 0,
    ];
    assert_eq!(bytes[..20], known);
    assert_eq!(bytes, signed(bytes));
}

#[test]
fn what_arrives_is_what_was_said() {
    let other = Word {
        side: Side::Right,
        number: u16::MAX,
        hold: None,
        rise: 0.18,
        needed: 1.0,
        force: Some(0.7),
        halted: false,
    };
    for word in [WORD, other] {
        assert_eq!(Word::decode(&word.encode()), Ok(word));
    }
}

#[test]
fn every_wrong_bit_gets_noticed() {
    for bit in 0..BYTES * 8 {
        let mut bytes = WORD.encode();
        bytes[bit / 8] ^= 1 << (bit % 8);
        assert_eq!(Word::decode(&bytes), Err(Garbled::Checksum), "bit {bit}");
    }
}

#[test]
fn other_firmware_and_nonsense_are_refused() {
    let with = |at: usize, new: &[u8]| {
        let mut bytes = WORD.encode();
        bytes[at..at + new.len()].copy_from_slice(new);
        Word::decode(&signed(bytes))
    };
    assert_eq!(with(0, &[2]), Err(Garbled::Format(2)));
    assert_eq!(with(1, &[16]), Err(Garbled::Nonsense));
    assert_eq!(with(8, &f32::NAN.to_le_bytes()), Err(Garbled::Nonsense));
    // A wire that is always low or always high.
    assert!(Word::decode(&[0; BYTES]).is_err() && Word::decode(&[0xff; BYTES]).is_err());
}
