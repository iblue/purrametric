// Which variables of the stopped kernel the debug tools can show as text: sequences of bytes, e.g. the body of a
// request as a `Vec<u8>` or a `&[u8]`, which the debugger otherwise lists byte by byte. gdb reads them with
// `TEXT_COMMAND`.

/** The types, as gdb names them, of sequences of bytes: arrays, slices, `Vec`, `VecDeque` and boxed slices of `u8`. */
const SEQUENCES = [
  String.raw`\[u8(?:; \d+)?\]`,
  String.raw`alloc::vec::Vec<u8, .+>`,
  String.raw`alloc::collections::vec_deque::VecDeque<u8, .+>`,
  String.raw`alloc::boxed::Box<\[u8\], .+>`,
];

/** A sequence of bytes, also behind references and raw pointers (gdb's type of a `&mut` argument). */
const BYTES = new RegExp(String.raw`^(?:&(?:mut )?|\*(?:const|mut) )*(?:${SEQUENCES.join('|')})$`);

/**
 * Whether a variable of this type holds bytes the debug tools can show as text.
 *
 * # Preconditions
 * None.
 */
export function holdsBytes(type: string): boolean {
  return BYTES.test(type);
}
