"""Reads Rust source without a parser: where a comment or a literal ends, and the text that remains of a file without
its comments, which is what decides what the file compiles to.
"""

import re

RAW_STRING = re.compile(r'r(#*)"')
CHARACTER = re.compile(r"'(\\.[^']*|[^\\'])'")
LONGEST_RAW_START = 8
LONGEST_CHARACTER = 12
NEXT_TOKEN = re.compile(r'''//|/\*|"|'|\br#*"''')


def comment_end(s, i):
    """The index behind the comment at `i`, before the newline of a line comment; None if there is no comment."""
    if s.startswith('//', i):
        j = s.find('\n', i)
        return len(s) if j < 0 else j
    if s.startswith('/*', i):
        return s.find('*/', i) + 2
    return None


def literal_end(s, i):
    """The index behind the string or character literal at `i`; None if there is none, as at a lifetime."""
    c = s[i]
    if c == '"':
        j = i + 1
        while s[j] != '"':
            j += 2 if s[j] == '\\' else 1
        return j + 1
    if c == 'r' and (i == 0 or not s[i - 1].isalnum() and s[i - 1] != '_'):
        m = RAW_STRING.match(s[i : i + LONGEST_RAW_START])
        if m:
            return s.find('"' + m.group(1), i + m.end()) + 1 + len(m.group(1))
    if c == "'":
        m = CHARACTER.match(s[i : i + LONGEST_CHARACTER])
        if m:
            return i + m.end()
    return None


def code_text(s):
    """The source without comments, indentation and blank lines: the same for two files that differ only in those.

    Literals stay as they are, so a `//` in a string is not taken for a comment.
    """
    kept, i = [], 0
    while True:
        m = NEXT_TOKEN.search(s, i)
        if not m:
            kept.append(s[i:])
            break
        kept.append(s[i : m.start()])
        i = m.start()
        comment = comment_end(s, i)
        if comment is not None:
            i = comment
            continue
        literal = literal_end(s, i)
        end = i + 1 if literal is None else literal
        kept.append(s[i:end])
        i = end
    lines = (line.strip() for line in ''.join(kept).split('\n'))
    return '\n'.join(line for line in lines if line)
