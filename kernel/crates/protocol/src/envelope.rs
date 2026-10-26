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
//! A buffer appears in the header as an [`F32Buffer`] or [`U32Buffer`]: its element type, its offset in bytes and its
//! length in elements. The UI turns each of them into a typed array view on the received bytes, without copying.
//! Requests are plain JSON; they carry no buffers.

use serde::{Deserialize, Serialize};
use ts_rs::TS;

/// Alignment of every buffer in bytes: the size of the largest element type a buffer may hold (`f64` in later
/// versions), so that every typed array view on the received bytes is aligned.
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

/// Marks a buffer of `u32` in the header.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[ts(export)]
pub enum U32Tag {
    /// The only value.
    #[serde(rename = "u32")]
    U32,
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
    pub fn push_u32(&mut self, values: &[u32]) -> U32Buffer {
        let (offset, len) = self.push(values.iter().map(|v| v.to_le_bytes()));
        U32Buffer {
            kind: U32Tag::U32,
            offset,
            len,
        }
    }

    /// Appends a buffer of elements of four bytes each, given little endian, at the next aligned offset. Returns its
    /// offset in bytes and its length in elements.
    fn push(&mut self, elements: impl ExactSizeIterator<Item = [u8; 4]>) -> (u32, u32) {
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

    fn header_of(envelope: &[u8]) -> (serde_json::Value, usize) {
        let n = u32::from_le_bytes(envelope[..HEADER_LENGTH_SIZE].try_into().unwrap()) as usize;
        let json = serde_json::from_slice(&envelope[HEADER_LENGTH_SIZE..HEADER_LENGTH_SIZE + n]).unwrap();
        (json, padded(HEADER_LENGTH_SIZE + n))
    }

    #[test]
    fn buffers_are_aligned_and_referenced_from_the_header() {
        let mut writer = EnvelopeWriter::new();
        let a = writer.push_f32(&[1.0, 2.0, 3.0]);
        let b = writer.push_u32(&[7, 8]);
        let envelope = writer.finish(&Header { a, b });
        let (header, base) = header_of(&envelope);

        assert_eq!(base % BUFFER_ALIGNMENT, 0);
        assert_eq!(header["a"]["$buffer"], "f32");
        assert_eq!(header["a"]["offset"], 0);
        assert_eq!(header["a"]["len"], 3);
        let b_offset = header["b"]["offset"].as_u64().unwrap() as usize;
        assert_eq!(b_offset % BUFFER_ALIGNMENT, 0);
        assert_eq!(header["b"]["$buffer"], "u32");
        let at = base + b_offset;
        assert_eq!(u32::from_le_bytes(envelope[at..at + 4].try_into().unwrap()), 7);
        assert_eq!(u32::from_le_bytes(envelope[at + 4..at + 8].try_into().unwrap()), 8);
        let first = f32::from_le_bytes(envelope[base..base + 4].try_into().unwrap());
        assert_eq!(first, 1.0);
    }

    #[test]
    fn empty_buffers_are_valid() {
        let mut writer = EnvelopeWriter::new();
        let a = writer.push_f32(&[]);
        let b = writer.push_u32(&[]);
        let envelope = writer.finish(&Header { a, b });
        let (header, base) = header_of(&envelope);
        assert_eq!(header["a"]["len"], 0);
        assert_eq!(header["b"]["len"], 0);
        assert_eq!(envelope.len(), base);
    }
}
