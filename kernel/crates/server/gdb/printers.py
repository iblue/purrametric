# gdb pretty printers for the kernel's common types, embedded into the debug server's binary (see the
# `debugger_visualizer` attribute of the crate), so that gdb shows them as a developer reads them instead of their
# layout: a name as its text, an arena as its objects by ID, a persistent map as its entries, an ID as `FaceId(3)` and
# a vector as its coordinates.
#
# The printers read the layout of the types as the kernel defines it (the tree of an arena, the trie of a map); a
# change of that layout changes them, as the standard library's printers follow its own types. What the kernel
# computes, the text of a name, they take from the kernel itself (`pm_debug_name_text` of the debug server), so that
# there is one formatting of names. The widths of the trees are read from the types of their nodes, not repeated here.
#
# gdb resolves a Rust enum to its active variant: the fields of such a value are the discriminant (without a name)
# and the variant that is set, so `_variant` finds the variant without knowing its layout.
import re

import gdb

# The function of the debug server that formats a name, and the one that gives the length of the text.
NAME_TEXT_FUNCTION = "pm_server::debug::pm_debug_name_text"
TEXT_LENGTH_FUNCTION = "pm_server::debug::pm_debug_text_len"

# The type of a name, of an arena, of a persistent map, and of the kernel's vectors.
NAME_TYPE = "pm_naming::name::Name"
ARENA_TYPE = re.compile(r"^pm_arena::arena::Arena<.*>$")
MAP_TYPE = re.compile(r"^pm_arena::map::PersistentMap<.*>$")
VECTOR_TYPE = re.compile(r"^pm_numerics::vector::Vec[23]$")

# An ID as `pm_arena::define_id` writes it: a type named `…Id`, a tuple struct of one `NonZeroU32` that holds the
# index plus 1.
ID_NAME = re.compile(r"^[A-Za-z0-9_:]*Id$")
ID_FIELD = "__0"
NONZERO_U32 = "core::num::nonzero::NonZero<u32>"


def _short(type_name):
    """The last segment of a path, e.g. `LaneId` of `pm_topology::ids::LaneId`."""
    return type_name.rsplit("::", 1)[-1]


def _variant(value):
    """The active variant of an enum value, as (its name, its value)."""
    fields = [f for f in value.type.strip_typedefs().fields() if f.name is not None]
    if len(fields) != 1:
        raise gdb.GdbError(f"{value.type} is no enum with one active variant")
    return fields[0].name, value[fields[0]]


def _some(option):
    """The value in an `Option`, or None."""
    name, variant = _variant(option)
    return variant[ID_FIELD] if name == "Some" else None


def _arc_data(arc):
    """The value an `Arc` points to."""
    return arc["ptr"]["pointer"].dereference()["data"]


def _array(value):
    """The elements of a fixed-size array."""
    first, last = value.type.strip_typedefs().range()
    return [value[i] for i in range(first, last + 1)]


def _bits(width):
    """The bits of an index that select one of `width` slots, `width` a power of 2."""
    return width.bit_length() - 1


def _scalar(value):
    """The number inside wrappers of one field each, e.g. the `u32` in a `NonZero<u32>`."""
    while not value.type.strip_typedefs().is_scalar:
        value = value[value.type.strip_typedefs().fields()[0]]
    return value


def _vec_elements(vec):
    """The elements of a `Vec`, as the standard library's printer lists them."""
    printer = gdb.default_visualizer(vec)
    if printer is None or not hasattr(printer, "children"):
        raise gdb.GdbError("the printers of the standard library are not loaded")
    return [element for _, element in printer.children()]


class NamePrinter:
    """A name as its text, from the kernel; what it consists of (the body of its node) as the child. The caches of
    the node are left out: an empty cache holds memory not yet written, which the printer would read as names."""

    def __init__(self, value):
        self._value = value

    def to_string(self):
        address = self._value.address
        if address is None:
            return "a name not in memory"
        try:
            text = gdb.parse_and_eval(f"{NAME_TEXT_FUNCTION}({int(address)} as *const {NAME_TYPE})")
            length = int(gdb.parse_and_eval(f"{TEXT_LENGTH_FUNCTION}()"))
            data = gdb.selected_inferior().read_memory(int(text), length).tobytes()
        except gdb.error as error:
            return f"not formatted: {error}"
        return data.decode("utf-8", errors="backslashreplace")

    def children(self):
        yield "body", _arc_data(self._value[ID_FIELD])["body"]


class ArenaPrinter:
    """An arena as the number of its objects and the objects by ID, in ascending order."""

    def __init__(self, value):
        self._value = value
        self._id = _short(value.type.strip_typedefs().template_argument(0).name)

    def to_string(self):
        return f"{int(self._value['live'])} live"

    def children(self):
        root = _some(self._value["root"])
        if root is None:
            return
        kind, node = _variant(root)
        if kind == "Leaf":
            yield from self._leaf(_arc_data(node[ID_FIELD]), 0)
        else:
            yield from self._branch(_arc_data(node[ID_FIELD]), 0, int(self._value["shift"]))

    def _leaf(self, leaf, base):
        """The occupied slots of a leaf whose first slot has the index `base`."""
        for k, slot in enumerate(_array(leaf)):
            item = _some(slot)
            if item is not None:
                yield f"{self._id}({base + k})", item

    def _branch(self, branch, base, shift):
        """The occupied slots below an inner node whose first slot has the index `base`, its children `shift` bits
        apart: `Bottom` above the leaves, `Inner` above other inner nodes."""
        kind, children = _variant(branch)
        children = _array(children[ID_FIELD])
        for k, child in enumerate(children):
            node = _some(child)
            if node is None:
                continue
            first = base + (k << shift)
            if kind == "Bottom":
                yield from self._leaf(_arc_data(node), first)
            else:
                yield from self._branch(_arc_data(node), first, shift - _bits(len(children)))


class MapPrinter:
    """A persistent map as the number of its entries and the entries, in the order of their hashes."""

    def __init__(self, value):
        self._value = value

    def to_string(self):
        return f"{int(self._value['len'])} entries"

    def display_hint(self):
        return "map"

    def children(self):
        root = _some(self._value["root"])
        if root is None:
            return
        for i, (key, value) in enumerate(self._entries(_arc_data(root))):
            yield f"[{i}].key", key
            yield f"[{i}].value", value

    def _entries(self, node):
        """The entries below a node of the trie."""
        for child in _vec_elements(node["children"]):
            kind, inner = _variant(child)
            data = _arc_data(inner[ID_FIELD])
            if kind == "Node":
                yield from self._entries(data)
            else:
                yield data["key"], data["value"]
                for pair in _vec_elements(data["more"]):
                    yield pair["__0"], pair["__1"]


class IdPrinter:
    """An ID as its type and index, e.g. `FaceId(3)`, as its `Debug` writes it."""

    def __init__(self, value):
        self._value = value

    def to_string(self):
        index = int(_scalar(self._value[ID_FIELD])) - 1
        return f"{_short(self._value.type.strip_typedefs().name)}({index})"


class VectorPrinter:
    """A vector as its coordinates, e.g. `(0, 0, -1)`."""

    def __init__(self, value):
        self._value = value

    def to_string(self):
        coordinates = [float(self._value[f.name]) for f in self._value.type.strip_typedefs().fields()]
        return "(" + ", ".join(f"{c:g}" for c in coordinates) + ")"


def _is_id(kind):
    """Whether a type is an ID of `pm_arena::define_id`."""
    if kind.code != gdb.TYPE_CODE_STRUCT or kind.name is None or not ID_NAME.match(kind.name):
        return False
    fields = kind.fields()
    return len(fields) == 1 and fields[0].name == ID_FIELD and fields[0].type.strip_typedefs().name == NONZERO_U32


def lookup(value):
    """The printer of a value of one of the kernel's types, or None for every other type."""
    kind = value.type.strip_typedefs()
    name = kind.name
    if name is None:
        return None
    if name == NAME_TYPE:
        return NamePrinter(value)
    if ARENA_TYPE.match(name):
        return ArenaPrinter(value)
    if MAP_TYPE.match(name):
        return MapPrinter(value)
    if VECTOR_TYPE.match(name):
        return VectorPrinter(value)
    if _is_id(kind):
        return IdPrinter(value)
    return None


# For the binary that embeds the script while gdb loads it; for every program when the script is sourced by hand.
(gdb.current_objfile() or gdb).pretty_printers.append(lookup)
