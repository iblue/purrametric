//! The binary envelope of a reply: a JSON header and the buffers it refers to.
//!
//! Layout, all integers little endian:
//!
//! ```text
//! u32      length of the header in bytes
//! bytes    header, UTF-8 JSON
//! padding  zero bytes up to a multiple of BUFFER_ALIGNMENT
//! buffers  back to back, each starting at a multiple of BUFFER_ALIGNMENT, offsets relative to the first buffer
//! ```
//!
//! A buffer appears in the header as an [`F32Buffer`], an [`F64Buffer`], a [`U32Buffer`] or a [`U8Buffer`]: its element
//! type, its offset in bytes and its length in elements. The UI turns each of them into a typed array view on the
//! received bytes, without copying.
//! Requests are plain JSON; they carry no buffers.

use serde::{Deserialize, Serialize};
use ts_rs::TS;

/// Alignment of every buffer in bytes: the size of the largest element type a buffer may hold (`f64`), so that every
/// typed array view on the received bytes is aligned.
pub const BUFFER_ALIGNMENT: usize = 8;

/// Size in bytes of the length that precedes the header.
const HEADER_LENGTH_SIZE: usize = 4;

/// Marks a buffer of `f32` in the header.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[ts(export)]
pub enum F32Tag {
    /// The only value.
    #[serde(rename = "f32")]
    F32,
}

/// Marks a buffer of `f64` in the header.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[ts(export)]
pub enum F64Tag {
    /// The only value.
    #[serde(rename = "f64")]
    F64,
}

/// Marks a buffer of `u32` in the header.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[ts(export)]
pub enum U32Tag {
    /// The only value.
    #[serde(rename = "u32")]
    U32,
}

/// Marks a buffer of bytes in the header.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[ts(export)]
pub enum U8Tag {
    /// The only value.
    #[serde(rename = "u8")]
    U8,
}

/// A buffer of `f32` values in the envelope.
///
/// Invariant: `offset` is a multiple of [`BUFFER_ALIGNMENT`] and the buffer lies within the envelope. Established by
/// [`EnvelopeWriter::push_f32`], the only way to create one.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[ts(export)]
pub struct F32Buffer {
    #[serde(rename = "$buffer")]
    kind: F32Tag,
    offset: u32,
    len: u32,
}

/// A buffer of `f64` values in the envelope, for numbers the user reads or copies in full precision. Invariant as for
/// [`F32Buffer`], established by [`EnvelopeWriter::push_f64`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[ts(export)]
pub struct F64Buffer {
    #[serde(rename = "$buffer")]
    kind: F64Tag,
    offset: u32,
    len: u32,
}

/// A buffer of `u32` values in the envelope. Invariant as for [`F32Buffer`], established by
/// [`EnvelopeWriter::push_u32`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[ts(export)]
pub struct U32Buffer {
    #[serde(rename = "$buffer")]
    kind: U32Tag,
    offset: u32,
    len: u32,
}

/// A buffer of bytes in the envelope, e.g. a file the UI saves as it is. Invariant as for [`F32Buffer`], established by
/// [`EnvelopeWriter::push_u8`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[ts(export)]
pub struct U8Buffer {
    #[serde(rename = "$buffer")]
    kind: U8Tag,
    offset: u32,
    len: u32,
}

/// Collects the buffers of one reply and writes the envelope.
///
/// The code building a reply pushes each array and puts the returned buffer reference into the header, then calls
/// [`EnvelopeWriter::finish`] with the header.
#[derive(Default)]
pub struct EnvelopeWriter {
    buffers: Vec<u8>,
}

impl EnvelopeWriter {
    /// An empty writer.
    pub fn new() -> Self {
        Self::default()
    }

    /// Appends `values` as a buffer and returns its reference for the header.
    ///
    /// # Cost
    /// O(n) copy into the envelope, one growth of the buffer at most.
    pub fn push_f32(&mut self, values: &[f32]) -> F32Buffer {
        let (offset, len) = self.push(values.iter().map(|v| v.to_le_bytes()));
        F32Buffer {
            kind: F32Tag::F32,
            offset,
            len,
        }
    }

    /// Appends `values` as a buffer and returns its reference for the header. Cost as for [`Self::push_f32`].
    ///
    /// # Examples
    /// ```
    /// use pm_protocol::{EnvelopeWriter, split_envelope};
    ///
    /// let mut writer = EnvelopeWriter::new();
    /// let buffer = writer.push_f64(&[0.1]);
    /// let envelope = writer.finish(&buffer);
    /// let parts = split_envelope(&envelope).expect("an envelope");
    /// assert_eq!(parts.buffers, 0.1f64.to_le_bytes());
    /// ```
    pub fn push_f64(&mut self, values: &[f64]) -> F64Buffer {
        let (offset, len) = self.push(values.iter().map(|v| v.to_le_bytes()));
        F64Buffer {
            kind: F64Tag::F64,
            offset,
            len,
        }
    }

    /// Appends `values` as a buffer and returns its reference for the header. Cost as for [`Self::push_f32`].
    pub fn push_u32(&mut self, values: &[u32]) -> U32Buffer {
        let (offset, len) = self.push(values.iter().map(|v| v.to_le_bytes()));
        U32Buffer {
            kind: U32Tag::U32,
            offset,
            len,
        }
    }

    /// Appends `bytes` as a buffer and returns its reference for the header. Cost as for [`Self::push_f32`]; the next
    /// buffer starts at the next multiple of [`BUFFER_ALIGNMENT`] after it.
    pub fn push_u8(&mut self, bytes: &[u8]) -> U8Buffer {
        let offset = self.start_buffer();
        self.buffers.extend_from_slice(bytes);
        U8Buffer {
            kind: U8Tag::U8,
            offset,
            len: length(bytes.len()),
        }
    }

    /// Appends a buffer of elements of `SIZE` bytes each, given little endian, at the next aligned offset. Returns its
    /// offset in bytes and its length in elements.
    fn push<const SIZE: usize>(&mut self, elements: impl ExactSizeIterator<Item = [u8; SIZE]>) -> (u32, u32) {
        let offset = self.start_buffer();
        let len = length(elements.len());
        for bytes in elements {
            self.buffers.extend_from_slice(&bytes);
        }
        (offset, len)
    }

    /// Writes the envelope: the header serialized as JSON, then the buffers.
    pub fn finish<H: Serialize>(self, header: &H) -> Vec<u8> {
        let json = serde_json::to_vec(header).expect("protocol types serialize to JSON without failure");
        let start = padded(HEADER_LENGTH_SIZE + json.len());
        let mut out = Vec::with_capacity(start + self.buffers.len());
        out.extend_from_slice(&length(json.len()).to_le_bytes());
        out.extend_from_slice(&json);
        out.resize(start, 0);
        out.extend_from_slice(&self.buffers);
        out
    }

    /// Pads the buffers to the alignment and returns the offset at which the next buffer starts.
    fn start_buffer(&mut self) -> u32 {
        self.buffers.resize(padded(self.buffers.len()), 0);
        length(self.buffers.len())
    }
}

/// An envelope split into its parts: the reverse of [`EnvelopeWriter::finish`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EnvelopeParts<'a> {
    /// The header, UTF-8 JSON.
    pub header: &'a [u8],
    /// The buffers, back to back; the offsets of the header count from the first byte of this slice.
    pub buffers: &'a [u8],
}

/// The parts of `envelope`: its header and its buffers. For a reader of replies in Rust, e.g. the tests of a transport;
/// the UI reads envelopes with its own reader.
///
/// # Errors
/// None if the envelope is shorter than the length it starts with or than the header that length announces.
///
/// # Cost
/// O(1), no copy.
pub fn split_envelope(envelope: &[u8]) -> Option<EnvelopeParts<'_>> {
    let length: [u8; HEADER_LENGTH_SIZE] = envelope.get(..HEADER_LENGTH_SIZE)?.try_into().ok()?;
    let end = HEADER_LENGTH_SIZE.checked_add(usize::try_from(u32::from_le_bytes(length)).ok()?)?;
    let header = envelope.get(HEADER_LENGTH_SIZE..end)?;
    let buffers = envelope.get(padded(end).min(envelope.len())..)?;
    Some(EnvelopeParts { header, buffers })
}

/// `n` rounded up to a multiple of [`BUFFER_ALIGNMENT`].
fn padded(n: usize) -> usize {
    n.div_ceil(BUFFER_ALIGNMENT) * BUFFER_ALIGNMENT
}

/// A length or offset as it is stored in the envelope.
///
/// # Preconditions
/// `n` fits into `u32`: an envelope is far smaller than 4 GiB, the limit of a WebAssembly memory.
fn length(n: usize) -> u32 {
    u32::try_from(n).expect("an envelope is smaller than 4 GiB")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Serialize)]
    struct Header {
        a: F32Buffer,
        b: U32Buffer,
    }

    fn header_of(envelope: &[u8]) -> (serde_json::Value, &[u8]) {
        let parts = split_envelope(envelope).expect("an envelope");
        (serde_json::from_slice(parts.header).expect("JSON"), parts.buffers)
    }

    #[test]
    fn buffers_are_aligned_and_referenced_from_the_header() {
        let mut writer = EnvelopeWriter::new();
        let a = writer.push_f32(&[1.0, 2.0, 3.0]);
        let b = writer.push_u32(&[7, 8]);
        let envelope = writer.finish(&Header { a, b });
        let (header, buffers) = header_of(&envelope);

        assert_eq!((envelope.len() - buffers.len()) % BUFFER_ALIGNMENT, 0);
        assert_eq!(header["a"]["$buffer"], "f32");
        assert_eq!(header["a"]["offset"], 0);
        assert_eq!(header["a"]["len"], 3);
        let b_offset = header["b"]["offset"].as_u64().unwrap() as usize;
        assert_eq!(b_offset % BUFFER_ALIGNMENT, 0);
        assert_eq!(header["b"]["$buffer"], "u32");
        let element = |at: usize| -> [u8; 4] { buffers[at..at + 4].try_into().unwrap() };
        assert_eq!(u32::from_le_bytes(element(b_offset)), 7);
        assert_eq!(u32::from_le_bytes(element(b_offset + 4)), 8);
        assert_eq!(f32::from_le_bytes(element(0)), 1.0);
    }

    #[derive(Serialize)]
    struct WithBytes {
        a: U8Buffer,
        b: U32Buffer,
    }

    #[test]
    fn bytes_are_a_buffer_of_their_own_and_the_buffer_after_them_is_aligned() {
        let mut writer = EnvelopeWriter::new();
        let a = writer.push_u8(&[1, 2, 3, 4, 5]);
        let b = writer.push_u32(&[9]);
        let envelope = writer.finish(&WithBytes { a, b });
        let (header, buffers) = header_of(&envelope);
        assert_eq!(header["a"]["$buffer"], "u8");
        assert_eq!(
            (header["a"]["offset"].as_u64(), header["a"]["len"].as_u64()),
            (Some(0), Some(5))
        );
        assert_eq!(&buffers[..5], &[1, 2, 3, 4, 5]);
        let b_offset = header["b"]["offset"].as_u64().expect("an offset") as usize;
        assert_eq!(b_offset, BUFFER_ALIGNMENT, "five bytes padded to the alignment");
        assert_eq!(&buffers[5..b_offset], &[0, 0, 0]);
        assert_eq!(&buffers[b_offset..b_offset + 4], &9u32.to_le_bytes());
    }

    #[derive(Serialize)]
    struct WithDoubles {
        a: U32Buffer,
        b: F64Buffer,
    }

    #[test]
    fn doubles_keep_every_bit_and_start_aligned() {
        let mut writer = EnvelopeWriter::new();
        let a = writer.push_u32(&[1]);
        let values = [0.1, -1.0 / 3.0];
        let b = writer.push_f64(&values);
        let envelope = writer.finish(&WithDoubles { a, b });
        let (header, buffers) = header_of(&envelope);
        assert_eq!(header["b"]["$buffer"], "f64");
        assert_eq!(header["b"]["len"], 2);
        let offset = header["b"]["offset"].as_u64().expect("an offset") as usize;
        assert_eq!(offset, BUFFER_ALIGNMENT, "four bytes padded to the alignment");
        for (i, value) in values.iter().enumerate() {
            let at = offset + i * size_of::<f64>();
            assert_eq!(&buffers[at..at + size_of::<f64>()], &value.to_le_bytes());
        }
    }

    #[test]
    fn empty_buffers_are_valid() {
        let mut writer = EnvelopeWriter::new();
        let a = writer.push_f32(&[]);
        let b = writer.push_u32(&[]);
        let envelope = writer.finish(&Header { a, b });
        let (header, buffers) = header_of(&envelope);
        assert_eq!(header["a"]["len"], 0);
        assert_eq!(header["b"]["len"], 0);
        assert!(buffers.is_empty());
    }

    #[test]
    fn an_envelope_shorter_than_it_announces_does_not_split() {
        let envelope = EnvelopeWriter::new().finish(&"header");
        let header_end = HEADER_LENGTH_SIZE + "\"header\"".len();
        assert_eq!(split_envelope(&envelope).map(|p| p.header), Some(&b"\"header\""[..]));
        assert_eq!(
            split_envelope(&envelope[..header_end]).map(|p| p.buffers.len()),
            Some(0)
        );
        assert_eq!(split_envelope(&envelope[..header_end - 1]), None);
        assert_eq!(split_envelope(&envelope[..HEADER_LENGTH_SIZE - 1]), None);
        assert_eq!(split_envelope(&[]), None);
    }
}
