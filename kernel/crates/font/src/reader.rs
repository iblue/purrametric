//! Big-endian numbers at offsets of a byte slice, every read checked against its end, as the tables of a font file
//! store them.

use crate::error::FontError;

/// Bytes of a 16-bit number of a font file.
pub(crate) const U16_SIZE: usize = size_of::<u16>();

/// Bytes of a 32-bit number of a font file.
pub(crate) const U32_SIZE: usize = size_of::<u32>();

/// A table of a font file: its bytes and the name of the table for errors.
///
/// Invariant: none beyond the slice; every read checks its bounds.
#[derive(Clone, Copy)]
pub(crate) struct Table<'a> {
    /// The bytes of the table.
    pub(crate) bytes: &'a [u8],
    /// What a read beyond the end reports.
    pub(crate) what: &'static str,
}

impl<'a> Table<'a> {
    /// The table `bytes`, whose reads beyond the end are `FontError::Malformed(what)`.
    pub(crate) fn new(bytes: &'a [u8], what: &'static str) -> Table<'a> {
        Table { bytes, what }
    }

    /// The bytes from `offset` to the end.
    ///
    /// # Errors
    /// `Malformed` if `offset` lies beyond the end.
    pub(crate) fn from(self, offset: usize) -> Result<Table<'a>, FontError> {
        self.bytes
            .get(offset..)
            .map(|bytes| Table { bytes, what: self.what })
            .ok_or(FontError::Malformed(self.what))
    }

    /// The `n` bytes at `offset`.
    ///
    /// # Errors
    /// `Malformed` if they reach beyond the end.
    pub(crate) fn slice(self, offset: usize, n: usize) -> Result<&'a [u8], FontError> {
        offset
            .checked_add(n)
            .and_then(|end| self.bytes.get(offset..end))
            .ok_or(FontError::Malformed(self.what))
    }

    /// The byte at `offset`.
    ///
    /// # Errors
    /// `Malformed` beyond the end.
    pub(crate) fn u8(self, offset: usize) -> Result<u8, FontError> {
        self.bytes.get(offset).copied().ok_or(FontError::Malformed(self.what))
    }

    /// The signed byte at `offset`.
    ///
    /// # Errors
    /// `Malformed` beyond the end.
    pub(crate) fn i8(self, offset: usize) -> Result<i8, FontError> {
        self.u8(offset).map(|b| i8::from_be_bytes([b]))
    }

    /// The unsigned 16-bit number at `offset`.
    ///
    /// # Errors
    /// `Malformed` beyond the end.
    pub(crate) fn u16(self, offset: usize) -> Result<u16, FontError> {
        let b = self.slice(offset, U16_SIZE)?;
        Ok(u16::from_be_bytes([b[0], b[1]]))
    }

    /// The signed 16-bit number at `offset`.
    ///
    /// # Errors
    /// `Malformed` beyond the end.
    pub(crate) fn i16(self, offset: usize) -> Result<i16, FontError> {
        let b = self.slice(offset, U16_SIZE)?;
        Ok(i16::from_be_bytes([b[0], b[1]]))
    }

    /// The unsigned 32-bit number at `offset`.
    ///
    /// # Errors
    /// `Malformed` beyond the end.
    pub(crate) fn u32(self, offset: usize) -> Result<u32, FontError> {
        let b = self.slice(offset, U32_SIZE)?;
        Ok(u32::from_be_bytes([b[0], b[1], b[2], b[3]]))
    }

    /// The 2.14 fixed-point number at `offset` (a signed 16-bit number over 2¹⁴), the entries of the matrix of a
    /// component of a composite glyph.
    ///
    /// # Errors
    /// `Malformed` beyond the end.
    pub(crate) fn f2dot14(self, offset: usize) -> Result<f64, FontError> {
        self.i16(offset).map(|v| f64::from(v) / F2DOT14_ONE)
    }
}

/// Reads the numbers of a table one after the other from a position, as a glyph stores its fields.
///
/// Invariant: none beyond those of [`Table`]; a read that fails leaves the position where it was.
pub(crate) struct Cursor<'a> {
    table: Table<'a>,
    /// The offset of the next read.
    pub(crate) at: usize,
}

impl<'a> Cursor<'a> {
    /// Reads `table` from the offset `at` on.
    pub(crate) fn new(table: Table<'a>, at: usize) -> Cursor<'a> {
        Cursor { table, at }
    }

    /// Reads with `read` at the position and moves past `size` bytes.
    fn next<T>(
        &mut self,
        size: usize,
        read: impl FnOnce(Table<'a>, usize) -> Result<T, FontError>,
    ) -> Result<T, FontError> {
        let value = read(self.table, self.at)?;
        self.at += size;
        Ok(value)
    }

    /// The next byte.
    ///
    /// # Errors
    /// `Malformed` beyond the end.
    pub(crate) fn u8(&mut self) -> Result<u8, FontError> {
        self.next(size_of::<u8>(), Table::u8)
    }

    /// The next signed byte.
    ///
    /// # Errors
    /// `Malformed` beyond the end.
    pub(crate) fn i8(&mut self) -> Result<i8, FontError> {
        self.next(size_of::<i8>(), Table::i8)
    }

    /// The next unsigned 16-bit number.
    ///
    /// # Errors
    /// `Malformed` beyond the end.
    pub(crate) fn u16(&mut self) -> Result<u16, FontError> {
        self.next(U16_SIZE, Table::u16)
    }

    /// The next signed 16-bit number.
    ///
    /// # Errors
    /// `Malformed` beyond the end.
    pub(crate) fn i16(&mut self) -> Result<i16, FontError> {
        self.next(U16_SIZE, Table::i16)
    }

    /// The next 2.14 fixed-point number.
    ///
    /// # Errors
    /// `Malformed` beyond the end.
    pub(crate) fn f2dot14(&mut self) -> Result<f64, FontError> {
        self.next(U16_SIZE, Table::f2dot14)
    }
}

/// The value of 1 in the 2.14 fixed-point format: 2¹⁴, the 14 bits of the fraction.
const F2DOT14_ONE: f64 = 16384.0;

/// A byte offset of a file as an index, for offsets read as u32.
pub(crate) fn index(offset: u32) -> usize {
    usize::try_from(offset).expect("a 32-bit offset fits the index of every platform the kernel runs on")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers_are_big_endian_and_bounded() {
        let t = Table::new(&[0x12, 0x34, 0xff, 0xfe, 0x40, 0x00], "test");
        assert_eq!(t.u16(0), Ok(0x1234));
        assert_eq!(t.i16(2), Ok(-2));
        assert_eq!(t.u32(0), Ok(0x1234_fffe));
        assert_eq!(t.i8(2), Ok(-1));
        assert_eq!(t.f2dot14(4), Ok(1.0));
        assert_eq!(t.u16(5), Err(FontError::Malformed("test")));
        assert_eq!(t.from(7).err(), Some(FontError::Malformed("test")));
        assert_eq!(t.from(2).and_then(|r| r.u16(0)), Ok(0xfffe));
        assert_eq!(t.slice(usize::MAX, 2), Err(FontError::Malformed("test")));
    }

    #[test]
    fn a_cursor_reads_one_number_after_the_other() {
        let t = Table::new(&[0x12, 0x34, 0xff, 0x40, 0x00], "test");
        let mut c = Cursor::new(t, 0);
        assert_eq!(c.u16(), Ok(0x1234));
        assert_eq!(c.i8(), Ok(-1));
        assert_eq!(c.f2dot14(), Ok(1.0));
        assert_eq!(c.at, 5);
        assert_eq!(c.u8(), Err(FontError::Malformed("test")));
        assert_eq!(c.at, 5, "a failed read stays where it was");
    }
}
