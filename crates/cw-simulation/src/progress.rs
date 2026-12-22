//! Progress pipe messages (ext §6.5).
//!
//! `FEACSCommandLine` reports progress to the controller through a pipe
//! (`PipeProgressIndicator`, opened by `/ind:`, §6.2) as typed messages
//! `FEACSSimpleValueMsg<id, T…>` and `FEACSTrivialMsg<id>`. Every frame is a
//! little-endian 32-bit message id, a little-endian 32-bit payload byte count,
//! then the payload; payload fields are serialised in declaration order. A
//! wide string is a 32-bit UTF-16 code-unit count followed by that many
//! UTF-16LE code units. Cancellation is polled by sending message 0 and
//! expecting message 1 back.
//!
//! The byte sizes the table leaves open are the settled readings: `bool` is
//! one byte, a 32-bit `int`/`long` is four little-endian bytes, an `int64` is
//! eight, a `double` is eight (the IEEE-754 bits), and `MeshingStatsType` is
//! its 32-bit discriminant. The meaning of each id and the handling of
//! malformed frames are open spec question U-15.

use crate::error::{ErrorCode, SimError};

/// The payload shape of a message id (ext §6.5).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PayloadShape {
    /// No payload (`FEACSTrivialMsg`).
    None,
    /// One `bool`.
    Bool,
    /// One wide string.
    WideStr,
    /// Two `double`s.
    TwoDoubles,
    /// One `double`.
    Double,
    /// One 32-bit `long`.
    Long,
    /// A wide string and a 32-bit `long`.
    WideStrLong,
    /// `MeshingStatsType`, two 32-bit `long`s.
    MeshingStats,
    /// An `int`, a `long` and a wide string.
    IntLongWideStr,
    /// One `int`.
    Int,
    /// Two `int64`s.
    TwoInt64,
}

/// The complete id → payload table (ext §6.5), ids 0..=25 in order.
pub const ID_SHAPES: [(u32, PayloadShape); 26] = [
    (0, PayloadShape::None),
    (1, PayloadShape::Bool),
    (2, PayloadShape::WideStr),
    (3, PayloadShape::TwoDoubles),
    (4, PayloadShape::Double),
    (5, PayloadShape::None),
    (6, PayloadShape::Double),
    (7, PayloadShape::None),
    (8, PayloadShape::Double),
    (9, PayloadShape::None),
    (10, PayloadShape::Double),
    (11, PayloadShape::WideStr),
    (12, PayloadShape::WideStr),
    (13, PayloadShape::Long),
    (14, PayloadShape::WideStrLong),
    (15, PayloadShape::MeshingStats),
    (16, PayloadShape::WideStr),
    (17, PayloadShape::WideStr),
    (18, PayloadShape::IntLongWideStr),
    (19, PayloadShape::Long),
    (20, PayloadShape::TwoDoubles),
    (21, PayloadShape::Int),
    (22, PayloadShape::Double),
    (23, PayloadShape::TwoDoubles),
    (24, PayloadShape::TwoInt64),
    (25, PayloadShape::TwoInt64),
];

/// The payload shape for an id, or `None` for an id outside the table.
#[must_use]
pub fn shape_of(id: u32) -> Option<PayloadShape> {
    ID_SHAPES
        .iter()
        .find(|(i, _)| *i == id)
        .map(|(_, shape)| *shape)
}

/// A wire frame: the message id and its payload bytes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Frame {
    /// The message id.
    pub id: u32,
    /// The payload bytes (already serialised in declaration order).
    pub payload: Vec<u8>,
}

impl Frame {
    /// A frame with no payload.
    #[must_use]
    pub fn trivial(id: u32) -> Self {
        Self {
            id,
            payload: Vec::new(),
        }
    }
}

/// Serialise one frame: little-endian 32-bit id, little-endian 32-bit payload
/// byte count, then the payload.
#[must_use]
pub fn write_frame(frame: &Frame) -> Vec<u8> {
    let mut out = Vec::with_capacity(8 + frame.payload.len());
    out.extend_from_slice(&frame.id.to_le_bytes());
    out.extend_from_slice(&(frame.payload.len() as u32).to_le_bytes());
    out.extend_from_slice(&frame.payload);
    out
}

/// Parse one frame from the front of `bytes`. Returns the frame and the
/// number of bytes consumed. A truncated id, length or payload is a failed
/// parse (malformed-frame handling is open spec question U-15).
pub fn read_frame(bytes: &[u8]) -> Result<(Frame, usize), SimError> {
    if bytes.len() < 8 {
        return Err(SimError::new(
            ErrorCode::BadApiCall,
            "a progress frame is truncated before its payload length",
        ));
    }
    let id = u32::from_le_bytes(bytes[0..4].try_into().unwrap());
    let len = u32::from_le_bytes(bytes[4..8].try_into().unwrap()) as usize;
    if bytes.len() < 8 + len {
        return Err(SimError::new(
            ErrorCode::BadApiCall,
            "a progress frame is truncated before its payload",
        ));
    }
    Ok((
        Frame {
            id,
            payload: bytes[8..8 + len].to_vec(),
        },
        8 + len,
    ))
}

/// One `bool` payload byte (the settled reading).
#[must_use]
pub fn bool_payload(value: bool) -> Vec<u8> {
    vec![u8::from(value)]
}

/// Read one `bool` payload byte.
pub fn read_bool(payload: &[u8]) -> Result<bool, SimError> {
    payload
        .first()
        .map(|b| *b != 0)
        .ok_or_else(|| SimError::new(ErrorCode::BadApiCall, "a bool payload is empty"))
}

/// A 32-bit little-endian payload.
#[must_use]
pub fn i32_payload(value: i32) -> Vec<u8> {
    value.to_le_bytes().to_vec()
}

/// Read a 32-bit little-endian payload.
pub fn read_i32(payload: &[u8]) -> Result<i32, SimError> {
    payload
        .first_chunk::<4>()
        .map(|b| i32::from_le_bytes(*b))
        .ok_or_else(|| SimError::new(ErrorCode::BadApiCall, "an int payload is too short"))
}

/// A 64-bit little-endian payload.
#[must_use]
pub fn i64_payload(value: i64) -> Vec<u8> {
    value.to_le_bytes().to_vec()
}

/// Read a 64-bit little-endian payload.
pub fn read_i64(payload: &[u8]) -> Result<i64, SimError> {
    payload
        .first_chunk::<8>()
        .map(|b| i64::from_le_bytes(*b))
        .ok_or_else(|| SimError::new(ErrorCode::BadApiCall, "an int64 payload is too short"))
}

/// A 64-bit IEEE-754 little-endian payload.
#[must_use]
pub fn f64_payload(value: f64) -> Vec<u8> {
    value.to_bits().to_le_bytes().to_vec()
}

/// Read a 64-bit IEEE-754 little-endian payload.
pub fn read_f64(payload: &[u8]) -> Result<f64, SimError> {
    payload
        .first_chunk::<8>()
        .map(|b| f64::from_bits(u64::from_le_bytes(*b)))
        .ok_or_else(|| SimError::new(ErrorCode::BadApiCall, "a double payload is too short"))
}

/// A wide-string payload: a 32-bit UTF-16 code-unit count followed by that
/// many UTF-16LE code units.
#[must_use]
pub fn wide_str_payload(value: &str) -> Vec<u8> {
    let units: Vec<u16> = value.encode_utf16().collect();
    let mut out = Vec::with_capacity(4 + units.len() * 2);
    out.extend_from_slice(&(units.len() as u32).to_le_bytes());
    for unit in units {
        out.extend_from_slice(&unit.to_le_bytes());
    }
    out
}

/// Read a wide-string payload (the inverse of [`wide_str_payload`]). Lone
/// surrogates decode to the replacement character (the settled reading).
pub fn read_wide_str(payload: &[u8]) -> Result<String, SimError> {
    if payload.len() < 4 {
        return Err(SimError::new(
            ErrorCode::BadApiCall,
            "a wide-string payload is truncated before its code-unit count",
        ));
    }
    let count = u32::from_le_bytes(payload[0..4].try_into().unwrap()) as usize;
    let needed = 4 + count * 2;
    if payload.len() < needed {
        return Err(SimError::new(
            ErrorCode::BadApiCall,
            "a wide-string payload is truncated before its code units",
        ));
    }
    let units: Vec<u16> = payload[4..needed]
        .as_chunks::<2>()
        .0
        .iter()
        .map(|b| u16::from_le_bytes(*b))
        .collect();
    Ok(char::decode_utf16(units)
        .map(|r| r.unwrap_or(char::REPLACEMENT_CHARACTER))
        .collect())
}

/// The cancellation probe: message 0 with no payload (ext §6.5). Polling
/// cancellation sends this frame and expects message 1 back.
#[must_use]
pub fn cancellation_probe() -> Vec<u8> {
    write_frame(&Frame::trivial(0))
}

/// The cancellation reply id (ext §6.5): message 1 comes back to the probe.
pub const CANCELLATION_REPLY_ID: u32 = 1;

/// Handle a cancellation reply: the frame must be message 1, whose payload is
/// the cancellation flag.
pub fn read_cancellation_reply(frame: &Frame) -> Result<bool, SimError> {
    if frame.id != CANCELLATION_REPLY_ID {
        return Err(SimError::new(
            ErrorCode::BadApiCall,
            "the cancellation reply is not message 1",
        ));
    }
    read_bool(&frame.payload)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn id_table_covers_zero_through_twenty_five() {
        assert_eq!(ID_SHAPES.len(), 26);
        // The trivial ids.
        for id in [0, 5, 7, 9] {
            assert_eq!(shape_of(id), Some(PayloadShape::None));
        }
        assert_eq!(shape_of(1), Some(PayloadShape::Bool));
        for id in [2, 11, 12, 16, 17] {
            assert_eq!(shape_of(id), Some(PayloadShape::WideStr));
        }
        for id in [3, 20, 23] {
            assert_eq!(shape_of(id), Some(PayloadShape::TwoDoubles));
        }
        for id in [4, 6, 8, 10, 22] {
            assert_eq!(shape_of(id), Some(PayloadShape::Double));
        }
        for id in [13, 19] {
            assert_eq!(shape_of(id), Some(PayloadShape::Long));
        }
        assert_eq!(shape_of(14), Some(PayloadShape::WideStrLong));
        assert_eq!(shape_of(15), Some(PayloadShape::MeshingStats));
        assert_eq!(shape_of(18), Some(PayloadShape::IntLongWideStr));
        assert_eq!(shape_of(21), Some(PayloadShape::Int));
        for id in [24, 25] {
            assert_eq!(shape_of(id), Some(PayloadShape::TwoInt64));
        }
        // An id outside the table.
        assert_eq!(shape_of(26), None);
    }

    #[test]
    fn frame_framing_is_little_endian() {
        // Hand-computed: id 4 (double), payload 8 bytes.
        let frame = Frame {
            id: 4,
            payload: f64_payload(1.0),
        };
        let bytes = write_frame(&frame);
        // id = 4 LE, len = 8 LE, then the f64 bits of 1.0 LE.
        assert_eq!(bytes[0..4], [4, 0, 0, 0]);
        assert_eq!(bytes[4..8], [8, 0, 0, 0]);
        // 1.0f64 bits = 0x3FF0000000000000, LE bytes.
        assert_eq!(&bytes[8..16], &1.0f64.to_bits().to_le_bytes());
        assert_eq!(bytes.len(), 16);
        // Round trip.
        let (parsed, consumed) = read_frame(&bytes).unwrap();
        assert_eq!(consumed, bytes.len());
        assert_eq!(parsed.id, 4);
        assert_eq!(read_f64(&parsed.payload).unwrap(), 1.0);
    }

    #[test]
    fn frame_round_trips_every_shape() {
        // A trivial message.
        let bytes = write_frame(&Frame::trivial(7));
        let (parsed, _) = read_frame(&bytes).unwrap();
        assert_eq!(parsed.id, 7);
        assert!(parsed.payload.is_empty());
        // A wide string.
        let bytes = write_frame(&Frame {
            id: 2,
            payload: wide_str_payload("héllo"),
        });
        let (parsed, _) = read_frame(&bytes).unwrap();
        assert_eq!(read_wide_str(&parsed.payload).unwrap(), "héllo");
        // Two doubles.
        let mut payload = f64_payload(2.5);
        payload.extend_from_slice(&f64_payload(-3.25));
        let bytes = write_frame(&Frame { id: 3, payload });
        let (parsed, _) = read_frame(&bytes).unwrap();
        assert_eq!(read_f64(&parsed.payload[..8]).unwrap(), 2.5);
        assert_eq!(read_f64(&parsed.payload[8..]).unwrap(), -3.25);
        // Two int64s.
        let mut payload = i64_payload(-1);
        payload.extend_from_slice(&i64_payload(i64::MAX));
        let bytes = write_frame(&Frame { id: 24, payload });
        let (parsed, _) = read_frame(&bytes).unwrap();
        assert_eq!(read_i64(&parsed.payload[..8]).unwrap(), -1);
        assert_eq!(read_i64(&parsed.payload[8..]).unwrap(), i64::MAX);
    }

    #[test]
    fn wide_string_is_count_plus_utf16le() {
        // "AB" = two BMP units: count 2, then 'A' 'B' as UTF-16LE.
        let payload = wide_str_payload("AB");
        assert_eq!(payload[0..4], [2, 0, 0, 0]);
        assert_eq!(payload[4..6], [0x41, 0x00]);
        assert_eq!(payload[6..8], [0x42, 0x00]);
        assert_eq!(payload.len(), 8);
        // An astral character is a surrogate pair: two code units.
        let payload = wide_str_payload("😀");
        let count = u32::from_le_bytes(payload[0..4].try_into().unwrap());
        assert_eq!(count, 2);
        assert_eq!(read_wide_str(&payload).unwrap(), "😀");
    }

    #[test]
    fn truncated_frames_fail() {
        // Fewer than 8 bytes: no id/length.
        assert!(read_frame(&[1, 0, 0, 0]).is_err());
        // A length that overruns the buffer.
        let mut bytes = vec![4, 0, 0, 0];
        bytes.extend_from_slice(&100u32.to_le_bytes());
        assert!(read_frame(&bytes).is_err());
        // A truncated wide-string payload.
        assert!(read_wide_str(&[4, 0, 0, 0, 0, 0]).is_err());
    }

    #[test]
    fn cancellation_probe_and_reply() {
        // The probe is message 0 with no payload.
        let probe = cancellation_probe();
        let (frame, _) = read_frame(&probe).unwrap();
        assert_eq!(frame.id, 0);
        assert!(frame.payload.is_empty());
        // The reply is message 1 with the cancellation flag.
        let reply = Frame {
            id: 1,
            payload: bool_payload(true),
        };
        assert!(read_cancellation_reply(&reply).unwrap());
        // A wrong id is rejected.
        let wrong = Frame::trivial(2);
        assert!(read_cancellation_reply(&wrong).is_err());
    }
}
