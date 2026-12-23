//! Progress pipe messages (ext §6.5).
//!
//! The solver reports progress to the controller through a pipe (opened by `/ind:`,
//! §6.2) as typed messages. Every frame is a little-endian 32-bit message id, a
//! little-endian 32-bit payload byte count, then the payload; payload fields are
//! serialised in declaration order. A `bool` is one byte, a 32-bit `int`/`long` four
//! little-endian bytes, an `int64` eight, a `double` the eight IEEE-754 bytes, the
//! meshing-statistics kind its 32-bit discriminant, and a wide string a 32-bit UTF-16
//! code-unit count followed by that many UTF-16LE code units.
//!
//! [`Message::decode`] gives each id its meaning; [`Receiver`] applies the controller's
//! receiving rules: a frame whose payload is shorter than its decoder needs is dropped
//! (extra trailing bytes are ignored), unknown ids are discarded after their payload is
//! read, and there is no resynchronisation. The in-app receiver knows ids 0 to 23; the
//! package runner also knows 24 and 25.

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

/// A decoded progress message.
#[derive(Debug, Clone, PartialEq)]
pub enum Message {
    /// 0: the solver polls for cancellation (at most every half second).
    CancelPoll,
    /// 1: the controller's reply to the poll; `true` asks the solver to cancel.
    CancelReply(bool),
    /// 2: free status text (forwarded by the package runner, ignored in-app).
    Status(String),
    /// 3: the progress sub-range `(low, high)`.
    Range(f64, f64),
    /// 4: the percentage reached within the current sub-range.
    Percent(f64),
    /// 5: request for the overall progress.
    OverallRequest,
    /// 6: reply with the overall progress.
    Overall(f64),
    /// 7: request for the range low.
    RangeLowRequest,
    /// 8: reply with the range low.
    RangeLow(f64),
    /// 9: request for the range high.
    RangeHighRequest,
    /// 10: reply with the range high.
    RangeHigh(f64),
    /// 11: free status text (ignored by both receivers).
    StatusQuiet(String),
    /// 12: an error, as an XML fragment with `code` and `type` (or raw text).
    ErrorXml(String),
    /// 13: a warning code.
    WarningCode(i32),
    /// 14: a log text with a code.
    Log(String, i32),
    /// 15: mesh statistics: kind, node count, element count.
    MeshStats(i32, i32, i32),
    /// 16: a warning, as an XML fragment.
    WarningXml(String),
    /// 17: an informational XML fragment (ignored in-app).
    InfoXml(String),
    /// 18: the handshake (int, long, text).
    Handshake(i32, i32, String),
    /// 19: the handshake reply status; non-zero is a failure.
    HandshakeReply(i32),
    /// 20: the estimated solve time in seconds and the initial stability limit.
    Estimate(f64, f64),
    /// 21: intermediate results are ready, with their index.
    IntermediateResults(i32),
    /// 22: the minimum achievable mass (ignored in-app).
    MinimumMass(f64),
    /// 23: the required and minimum mass targets.
    MassTargets(f64, f64),
    /// 24: total bodies and mid-surfaced bodies.
    BodyCounts(i64, i64),
    /// 25: shell and solid element counts.
    ElementCounts(i64, i64),
}

/// A little-endian reader over a payload that fails when it runs short.
struct Fields<'a>(&'a [u8]);

impl Fields<'_> {
    fn take(&mut self, n: usize) -> Option<&[u8]> {
        if self.0.len() < n {
            return None;
        }
        let (head, tail) = self.0.split_at(n);
        self.0 = tail;
        Some(head)
    }
    fn bool(&mut self) -> Option<bool> {
        self.take(1).map(|b| b[0] != 0)
    }
    fn i32(&mut self) -> Option<i32> {
        self.take(4)
            .map(|b| i32::from_le_bytes(b.try_into().unwrap()))
    }
    fn i64(&mut self) -> Option<i64> {
        self.take(8)
            .map(|b| i64::from_le_bytes(b.try_into().unwrap()))
    }
    fn f64(&mut self) -> Option<f64> {
        self.take(8)
            .map(|b| f64::from_le_bytes(b.try_into().unwrap()))
    }
    fn wide(&mut self) -> Option<String> {
        let count = u32::from_le_bytes(self.0.get(..4)?.try_into().unwrap()) as usize;
        let needed = 4usize.checked_add(count.checked_mul(2)?)?;
        let bytes = self.take(needed)?;
        read_wide_str(bytes).ok()
    }
}

impl Message {
    /// Decodes a frame; `None` for an unknown id or a payload shorter than the id's
    /// fields (extra trailing bytes are ignored).
    #[must_use]
    pub fn decode(frame: &Frame) -> Option<Self> {
        let mut f = Fields(&frame.payload);
        Some(match frame.id {
            0 => Self::CancelPoll,
            1 => Self::CancelReply(f.bool()?),
            2 => Self::Status(f.wide()?),
            3 => Self::Range(f.f64()?, f.f64()?),
            4 => Self::Percent(f.f64()?),
            5 => Self::OverallRequest,
            6 => Self::Overall(f.f64()?),
            7 => Self::RangeLowRequest,
            8 => Self::RangeLow(f.f64()?),
            9 => Self::RangeHighRequest,
            10 => Self::RangeHigh(f.f64()?),
            11 => Self::StatusQuiet(f.wide()?),
            12 => Self::ErrorXml(f.wide()?),
            13 => Self::WarningCode(f.i32()?),
            14 => Self::Log(f.wide()?, f.i32()?),
            15 => Self::MeshStats(f.i32()?, f.i32()?, f.i32()?),
            16 => Self::WarningXml(f.wide()?),
            17 => Self::InfoXml(f.wide()?),
            18 => Self::Handshake(f.i32()?, f.i32()?, f.wide()?),
            19 => Self::HandshakeReply(f.i32()?),
            20 => Self::Estimate(f.f64()?, f.f64()?),
            21 => Self::IntermediateResults(f.i32()?),
            22 => Self::MinimumMass(f.f64()?),
            23 => Self::MassTargets(f.f64()?, f.f64()?),
            24 => Self::BodyCounts(f.i64()?, f.i64()?),
            25 => Self::ElementCounts(f.i64()?, f.i64()?),
            _ => return None,
        })
    }
}

/// Which receiver applies the rules: the in-app controller knows ids 0 to 23, the
/// package runner ids 0 to 25.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReceiverKind {
    /// The in-app controller.
    InApp,
    /// The simulation package runner.
    PackageRunner,
}

/// An event the receiver records for the solve details.
#[derive(Debug, Clone, PartialEq)]
pub enum Event {
    /// An error with its solver code (`None` for raw, non-XML error text).
    Error(Option<i32>, String),
    /// A warning with its solver code.
    Warning(Option<i32>, String),
    /// A log line.
    Log(String),
}

/// The controller side of the pipe: progress range and percentage, cancellation
/// latch, mesh statistics and the recorded events.
#[derive(Debug, Clone, PartialEq)]
pub struct Receiver {
    kind: ReceiverKind,
    low: f64,
    high: f64,
    percent: f64,
    cancel: bool,
    voxel_mesh: bool,
    mesh_stats: Option<(i32, i32, i32)>,
    estimate: Option<(f64, f64)>,
    events: Vec<Event>,
}

/// The value of a `code` attribute in an XML fragment, if any.
fn xml_code(text: &str) -> Option<i32> {
    let start = text.find("code=\"")? + "code=\"".len();
    let end = text[start..].find('"')? + start;
    text[start..end].trim().parse().ok()
}

impl Receiver {
    /// A receiver with the range 0 to 100 and nothing recorded.
    #[must_use]
    pub fn new(kind: ReceiverKind) -> Self {
        Self {
            kind,
            low: 0.0,
            high: 100.0,
            percent: 0.0,
            cancel: false,
            voxel_mesh: false,
            mesh_stats: None,
            estimate: None,
            events: Vec::new(),
        }
    }

    /// Requests cancellation; the next poll is answered with `true` and the request
    /// latches.
    pub fn request_cancel(&mut self) {
        self.cancel = true;
    }

    /// The overall progress: `low + (high - low) * percent / 100`, shown truncated.
    #[must_use]
    pub fn overall(&self) -> i32 {
        (self.low + (self.high - self.low) * self.percent / 100.0) as i32
    }

    /// Whether an error with code 2504 marked the run as using the voxel mesh.
    #[must_use]
    pub const fn voxel_mesh(&self) -> bool {
        self.voxel_mesh
    }

    /// The last mesh statistics.
    #[must_use]
    pub const fn mesh_stats(&self) -> Option<(i32, i32, i32)> {
        self.mesh_stats
    }

    /// The last solve-time estimate and stability limit.
    #[must_use]
    pub const fn estimate(&self) -> Option<(f64, f64)> {
        self.estimate
    }

    /// The recorded events in arrival order.
    #[must_use]
    pub fn events(&self) -> &[Event] {
        &self.events
    }

    /// Applies one frame and returns the reply frame to send back, if any.
    pub fn receive(&mut self, frame: &Frame) -> Option<Frame> {
        if self.kind == ReceiverKind::InApp && frame.id > 23 {
            return None;
        }
        let message = Message::decode(frame)?;
        let reply_f64 = |id: u32, v: f64| Frame {
            id,
            payload: f64_payload(v),
        };
        match message {
            Message::CancelPoll => {
                return Some(Frame {
                    id: CANCELLATION_REPLY_ID,
                    payload: bool_payload(self.cancel),
                });
            }
            Message::Range(low, high) => {
                self.low = low;
                self.high = high;
            }
            Message::Percent(p) => self.percent = p,
            Message::OverallRequest => {
                let v = self.low + (self.high - self.low) * self.percent / 100.0;
                return Some(reply_f64(6, v));
            }
            Message::RangeLowRequest => return Some(reply_f64(8, self.low)),
            Message::RangeHighRequest => return Some(reply_f64(10, self.high)),
            Message::ErrorXml(text) => {
                let code = xml_code(&text).filter(|_| text.trim_start().starts_with('<'));
                if code == Some(2504) {
                    self.voxel_mesh = true;
                }
                let description = match code {
                    Some(c) => crate::errfile::build_description(-1, c, None),
                    None => text,
                };
                self.events.push(Event::Error(code, description));
            }
            Message::WarningCode(code) => self.events.push(Event::Warning(
                Some(code),
                crate::errfile::build_description(-1, code, None),
            )),
            Message::WarningXml(text) => {
                let code = xml_code(&text);
                let description = match code {
                    Some(c) => crate::errfile::build_description(-1, c, None),
                    None => text,
                };
                self.events.push(Event::Warning(code, description));
            }
            Message::Log(text, _) => self.events.push(Event::Log(text)),
            Message::Status(text) if self.kind == ReceiverKind::PackageRunner => {
                self.events.push(Event::Log(text));
            }
            Message::InfoXml(text) if self.kind == ReceiverKind::PackageRunner => {
                self.events.push(Event::Log(text));
            }
            Message::MeshStats(kind, nodes, elements) => {
                self.mesh_stats = Some((kind, nodes, elements));
            }
            Message::HandshakeReply(status) if status != 0 => self.events.push(Event::Log(
                format!("the solver handshake failed with status {status}"),
            )),
            Message::Estimate(seconds, limit) => self.estimate = Some((seconds, limit)),
            Message::MassTargets(required, minimum) => self.events.push(Event::Error(
                Some(6021),
                format!(
                    "the mass target of {}% cannot be reached; the minimum is {}%",
                    crate::errfile::format_g7(required * 100.0),
                    crate::errfile::format_g7(minimum * 100.0)
                ),
            )),
            _ => {}
        }
        None
    }

    /// Reads every frame of a byte stream in order, applying the receiving rules;
    /// a truncated trailing frame ends the stream.
    pub fn receive_stream(&mut self, mut bytes: &[u8]) {
        while let Ok((frame, used)) = read_frame(bytes) {
            self.receive(&frame);
            bytes = &bytes[used..];
        }
    }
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

    #[test]
    fn receiver_rules() {
        let mut r = Receiver::new(ReceiverKind::InApp);
        let mut stream = Vec::new();
        let mut range = f64_payload(20.0);
        range.extend(f64_payload(60.0));
        stream.extend(write_frame(&Frame {
            id: 3,
            payload: range,
        }));
        stream.extend(write_frame(&Frame {
            id: 4,
            payload: f64_payload(50.0),
        }));
        // A short payload is dropped, an unknown id discarded, 24 ignored in-app.
        stream.extend(write_frame(&Frame {
            id: 4,
            payload: vec![1, 2],
        }));
        stream.extend(write_frame(&Frame {
            id: 99,
            payload: vec![7; 5],
        }));
        stream.extend(write_frame(&Frame {
            id: 24,
            payload: vec![0; 16],
        }));
        stream.extend(write_frame(&Frame {
            id: 12,
            payload: wide_str_payload("<error code=\"5034\" type=\"error\"/>"),
        }));
        stream.extend(write_frame(&Frame {
            id: 12,
            payload: wide_str_payload("raw text"),
        }));
        let mut log = wide_str_payload("meshing");
        log.extend(i32_payload(3));
        stream.extend(write_frame(&Frame {
            id: 14,
            payload: log,
        }));
        stream.extend(write_frame(&Frame {
            id: 2,
            payload: wide_str_payload("quiet"),
        }));
        r.receive_stream(&stream);
        assert_eq!(r.overall(), 40);
        assert_eq!(
            r.events(),
            [
                Event::Error(Some(5034), "solver error".into()),
                Event::Error(None, "raw text".into()),
                Event::Log("meshing".into()),
            ]
        );
        assert_eq!(
            r.receive(&Frame::trivial(0)).unwrap().payload,
            bool_payload(false)
        );
        r.request_cancel();
        assert_eq!(
            r.receive(&Frame::trivial(0)).unwrap().payload,
            bool_payload(true)
        );
        let mut runner = Receiver::new(ReceiverKind::PackageRunner);
        let mut counts = i64_payload(3);
        counts.extend(i64_payload(1));
        assert_eq!(
            Message::decode(&Frame {
                id: 24,
                payload: counts.clone()
            }),
            Some(Message::BodyCounts(3, 1))
        );
        runner.receive(&Frame {
            id: 2,
            payload: wide_str_payload("status"),
        });
        assert_eq!(runner.events(), [Event::Log("status".into())]);
    }
}
