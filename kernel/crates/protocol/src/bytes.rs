//! Bytes in the JSON of a request: a string in Base64 (RFC 4648, section 4), a third larger than the bytes, where an
//! array of numbers would take about four times their size.

use serde::de::Error;
use serde::{Deserialize, Deserializer, Serialize, Serializer};
use ts_rs::TS;

/// Bytes, as a string in Base64 on the wire.
///
/// # Cost
/// The bytes; a string of four characters per three bytes is read and written with them.
///
/// # Examples
/// ```
/// use pm_protocol::Bytes;
///
/// let bytes: Bytes = serde_json::from_str("\"aGVsbG8=\"")?;
/// assert_eq!(bytes.0, b"hello");
/// assert_eq!(serde_json::to_string(&bytes)?, "\"aGVsbG8=\"");
/// # Ok::<(), serde_json::Error>(())
/// ```
#[derive(Clone, Debug, PartialEq, Eq, TS)]
#[ts(type = "string")]
pub struct Bytes(pub Vec<u8>);

/// The characters of the values 0 to 63.
const ALPHABET: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

/// The character that fills the last group of a string whose bytes end within it.
const PAD: u8 = b'=';

/// The bytes a group of characters stands for.
const GROUP_BYTES: usize = 3;

/// The characters of a group.
const GROUP_CHARACTERS: usize = 4;

/// The bits a character stands for.
const CHARACTER_BITS: u32 = 6;

/// The bits of a byte.
const BYTE_BITS: u32 = u8::BITS;

/// The bytes of a string in Base64; none if it is none: a length that is no multiple of a group, another character, or
/// padding that is not at the end, not needed, or has bits under it.
fn decode(text: &str) -> Option<Vec<u8>> {
    let text = text.as_bytes();
    if !text.len().is_multiple_of(GROUP_CHARACTERS) {
        return None;
    }
    let mut values = [None; 1 << BYTE_BITS];
    for (value, &c) in (0u32..).zip(ALPHABET) {
        values[usize::from(c)] = Some(value);
    }
    let padding = text.iter().rev().take_while(|&&c| c == PAD).count();
    if padding >= GROUP_BYTES {
        return None;
    }
    let mut bytes = Vec::with_capacity(text.len() / GROUP_CHARACTERS * GROUP_BYTES);
    let (mut bits, mut held) = (0u32, 0u32);
    for &c in &text[..text.len() - padding] {
        bits = (bits << CHARACTER_BITS) | values[usize::from(c)]?;
        held += CHARACTER_BITS;
        if held >= BYTE_BITS {
            held -= BYTE_BITS;
            bytes.push((bits >> held).to_le_bytes()[0]);
            bits &= (1 << held) - 1;
        }
    }
    (bits == 0).then_some(bytes)
}

/// The string of bytes in Base64.
fn encode(bytes: &[u8]) -> String {
    let mut text = String::with_capacity(bytes.len().div_ceil(GROUP_BYTES) * GROUP_CHARACTERS);
    for group in bytes.chunks(GROUP_BYTES) {
        let byte = |i: usize| u32::from(group.get(i).copied().unwrap_or(0));
        let bits = (0..GROUP_BYTES).fold(0, |bits, i| (bits << BYTE_BITS) | byte(i));
        for i in 0..GROUP_CHARACTERS {
            // A character holds bits of the bytes of the group, or is padding beyond them.
            let shift = CHARACTER_BITS * (GROUP_CHARACTERS - 1 - i) as u32;
            let index = (bits >> shift) as usize % ALPHABET.len();
            text.push(char::from(if i <= group.len() { ALPHABET[index] } else { PAD }));
        }
    }
    text
}

impl Serialize for Bytes {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_str(&encode(&self.0))
    }
}

impl<'de> Deserialize<'de> for Bytes {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Bytes, D::Error> {
        let text = String::deserialize(deserializer)?;
        decode(&text).map(Bytes).ok_or_else(|| D::Error::custom("no Base64"))
    }
}

#[cfg(test)]
mod tests {
    use super::{decode, encode};

    #[test]
    fn bytes_are_written_as_the_standard_gives_them_and_read_back() {
        // The test vectors of RFC 4648.
        for (bytes, text) in [
            ("", ""),
            ("f", "Zg=="),
            ("fo", "Zm8="),
            ("foo", "Zm9v"),
            ("foob", "Zm9vYg=="),
            ("fooba", "Zm9vYmE="),
            ("foobar", "Zm9vYmFy"),
        ] {
            assert_eq!(encode(bytes.as_bytes()), text);
            assert_eq!(decode(text).as_deref(), Some(bytes.as_bytes()));
        }
        let all: Vec<u8> = (0..=u8::MAX).collect();
        for length in 0..all.len() {
            assert_eq!(decode(&encode(&all[..length])).as_deref(), Some(&all[..length]));
        }
    }

    #[test]
    fn a_string_that_is_no_base64_is_refused() {
        for text in [
            "Z", "Zg", "Zg=", "Zm9v=", "Zg==Zg==", "Z===", "====", "Zm 9", "Zm9-", "Zh==", "Zm9=", "é===",
        ] {
            assert_eq!(decode(text), None, "{text}");
        }
    }
}
