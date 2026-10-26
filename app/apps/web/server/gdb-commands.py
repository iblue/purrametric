# gdb commands for the debug tools, for what gdb's Debug Adapter Protocol does not report: where a variable is declared,
# and a sequence of bytes as text. The debug bridge loads this file into gdb; a page runs a command as an `evaluate` in
# the `repl` context, in the frame it shows, and reads the one line of JSON the command prints. The names of the
# commands are DECLARATION_COMMAND and TEXT_COMMAND of the bridge's protocol.
import json

import gdb

# The most bytes `pm-text` reads: gdb hands them over one value at a time, so a few kilobytes keep the answer within a
# fraction of a second, and more text than that is not read in a tooltip or a panel anyway.
TEXT_LIMIT = 4096


class Declaration(gdb.Command):
    """pm-declaration NAME

    Prints where the variable NAME is declared as the selected frame sees it (an argument, a local, or a static of its
    scope), as `{"path": <the file, absolute>, "line": <the line, from 1>}`, or `null` if there is no such variable or
    the debug information gives no line.
    """

    def __init__(self):
        super().__init__("pm-declaration", gdb.COMMAND_DATA)

    def invoke(self, argument, from_tty):
        try:
            symbol, _ = gdb.lookup_symbol(argument.strip(), gdb.selected_frame().block())
        except (gdb.error, RuntimeError):
            # No frame is selected (the program runs), or the frame has no block (code without debug information).
            symbol = None
        found = None
        # gdb gives line 0 to a symbol whose debug information names no line.
        if (
            symbol is not None
            and (symbol.is_variable or symbol.is_argument)
            and symbol.symtab is not None
            and symbol.line > 0
        ):
            found = {"path": symbol.symtab.fullname(), "line": symbol.line}
        gdb.write(json.dumps(found) + "\n")


def _elements(value):
    """The elements of a sequence: as its pretty printer lists them (a `Vec`, a slice), or the elements of an array,
    through references and pointers. Raises gdb.GdbError for a value that is no sequence."""
    printer = gdb.default_visualizer(value)
    if printer is not None and hasattr(printer, "children"):
        return (element for _, element in printer.children())
    kind = value.type.strip_typedefs()
    if kind.code == gdb.TYPE_CODE_ARRAY:
        first, last = kind.range()
        return (value[i] for i in range(first, last + 1))
    if kind.code in (gdb.TYPE_CODE_PTR, gdb.TYPE_CODE_REF):
        return _elements(value.dereference())
    raise gdb.GdbError(f"{value.type} is no sequence")


class Text(gdb.Command):
    """pm-text EXPRESSION

    Prints the bytes of a sequence of `u8` (a `Vec<u8>`, a slice, an array, or a reference to one) in the selected
    frame as text, as `{"text": <the bytes as UTF-8, invalid ones as \\xNN>, "truncated": <whether there were more
    than TEXT_LIMIT bytes>}`.
    """

    def __init__(self):
        super().__init__("pm-text", gdb.COMMAND_DATA)

    def invoke(self, argument, from_tty):
        elements = _elements(gdb.parse_and_eval(argument))
        data = bytearray()
        truncated = False
        for element in elements:
            if len(data) == TEXT_LIMIT:
                truncated = True
                break
            try:
                data.append(int(element))
            except ValueError:
                raise gdb.GdbError(f"{argument} holds values beyond a byte") from None
        text = data.decode("utf-8", errors="backslashreplace")
        gdb.write(json.dumps({"text": text, "truncated": truncated}) + "\n")


Declaration()
Text()
