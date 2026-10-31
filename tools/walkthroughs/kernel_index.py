#!/usr/bin/env python3
"""Reads the kernel: every function from the source, every reference from the semantic index of rust-analyzer.

kernel_index.py <kernel directory> <file of the semantic index> <output file>
"""

import json, pathlib, re, sys, collections

KEYWORD_FN = re.compile(r'\bfn\s+(\w+)\s*[<(]')
TRAIT = re.compile(r'\btrait\s+(\w+)')
MOD = re.compile(r'\bmod\s+(\w+)')
IMPL = re.compile(r'\bimpl\b(?:\s*<[^{]*?>)?\s*(.*)$', re.S)


def clean_type(t):
    t = re.sub(r'<.*', '', t.strip())
    return t.split('::')[-1].strip().lstrip('&').strip()


def parse_impl(header):
    m = IMPL.search(header)
    if not m:
        return None
    body = re.sub(r'\bwhere\b.*$', '', m.group(1), flags=re.S).strip()
    if ' for ' in body:
        trait, target = body.split(' for ', 1)
        return {'trait': clean_type(trait), 'type': clean_type(target)}
    return {'trait': None, 'type': clean_type(body)}


def scan(path, rel):
    """One pass with the scopes of the braces; comments, strings and characters are skipped."""
    s = path.read_text()
    fns, stack = [], []
    i, n, line, header_start = 0, len(s), 0, 0
    header = []
    paren = bracket = 0

    def text():
        return ''.join(header)

    def add(name, h, body_line, bodied):
        at = h.rfind('fn ' + name)
        sig = re.sub(r'#\[[^\]]*\]\s*', '', h).strip()
        attrs = ' '.join(re.findall(r'#\[[^\n]*\]', h[: h.rfind('fn ' + name)]))
        owner = next((x for x in reversed(stack) if x['k'] in ('impl', 'trait')), None)
        test = 'cfg(test)' in attrs or '#[test]' in attrs or any(x.get('test') for x in stack)
        nested = any(x['k'] == 'fn' for x in stack)
        rec = {
            'name': name,
            'sig': sig,
            'file': rel,
            'test': test,
            'nested': nested,
            'owner': owner and (owner.get('type') or owner.get('name')),
            'trait': owner and owner.get('trait'),
            'owner_kind': owner and owner['k'],
            'bodied': bodied,
            'start': body_line,
        }
        fns.append(rec)
        return rec

    while i < n:
        c = s[i]
        if c == '\n':
            line += 1
            header.append(c)
            i += 1
        elif s.startswith('//', i):
            j = s.find('\n', i)
            i = n if j < 0 else j
        elif s.startswith('/*', i):
            j = s.find('*/', i)
            line += s.count('\n', i, j)
            i = j + 2
        elif c == '"' or (
            c == 'r' and re.match(r'r#*"', s[i : i + 8]) and (i == 0 or not s[i - 1].isalnum() and s[i - 1] != '_')
        ):
            if c == 'r':
                hashes = re.match(r'r(#*)"', s[i : i + 8]).group(1)
                j = s.find('"' + hashes, i + 2 + len(hashes)) + 1 + len(hashes)
            else:
                j = i + 1
                while s[j] != '"':
                    j += 2 if s[j] == '\\' else 1
                j += 1
            line += s.count('\n', i, j)
            header.append('""')
            i = j
        elif c == "'":
            m = re.match(r"'(\\.[^']*|[^\\'])'", s[i : i + 12])
            if m:
                header.append("' '")
                i += m.end()
            else:
                header.append(c)
                i += 1
        elif c in '([':
            paren += c == '('
            bracket += c == '['
            header.append(c)
            i += 1
        elif c in ')]':
            paren -= c == ')'
            bracket -= c == ']'
            header.append(c)
            i += 1
        elif c == ';' and paren == 0 and bracket == 0:
            h = text()
            m = KEYWORD_FN.search(h)
            if m and stack and stack[-1]['k'] == 'trait':
                add(m.group(1), h, line, False)['end'] = line
            header = []
            i += 1
        elif c == '{':
            h = text()
            m = KEYWORD_FN.search(h)
            scope = {'k': 'block', 'line': line}
            if m:
                rec = add(m.group(1), h, line, True)
                scope = {'k': 'fn', 'rec': rec, 'line': line, 'test': rec['test']}
            elif re.search(r'\bimpl\b', h):
                scope = {'k': 'impl', **(parse_impl(h) or {}), 'line': line}
            elif TRAIT.search(h):
                scope = {'k': 'trait', 'name': TRAIT.search(h).group(1), 'line': line}
            elif re.search(r'\bmod\s+\w+\s*$', h.strip()):
                scope = {'k': 'mod', 'name': MOD.search(h).group(1), 'line': line, 'test': 'cfg(test)' in h}
            scope.setdefault('test', bool(stack) and stack[-1].get('test'))
            stack.append(scope)
            header = []
            i += 1
        elif c == '}':
            top = stack.pop() if stack else None
            if top and top['k'] == 'fn':
                top['rec']['end'] = line
            header = []
            i += 1
        else:
            header.append(c)
            i += 1
    return fns


def locate(fn, lines):
    """The line and column of the name of a function, and its doc comment above it."""
    pat = re.compile(r'\bfn\s+(' + re.escape(fn['name']) + r')\b')
    at = fn['start']
    while at >= 0:
        m = pat.search(lines[at])
        if m:
            break
        at -= 1
    fn['line'] = at
    fn['col'] = len(lines[at][: m.start(1)].encode('utf-16-le')) // 2
    doc, up = [], at - 1
    while up >= 0:
        t = lines[up].strip()
        if t.startswith('///'):
            doc.append(t[4:] if t.startswith('/// ') else t[3:])
        elif t.startswith('#[') or t.startswith('#!') or t.endswith(')]') or t == ')]':
            pass
        else:
            break
        up -= 1
    fn['doc'] = list(reversed(doc))


def read_lsif(path, root):
    ranges, doc_of, uri = {}, {}, {}
    next_of, refs_of, items = {}, {}, collections.defaultdict(lambda: ([], []))
    with open(path) as f:
        for l in f:
            o = json.loads(l)
            label = o['label']
            if label == 'range':
                ranges[o['id']] = (o['start']['line'], o['start']['character'], o['end']['line'], o['end']['character'])
            elif label == 'document':
                uri[o['id']] = o['uri']
            elif label == 'contains':
                for r in o['inVs']:
                    doc_of[r] = o['outV']
            elif label == 'next':
                next_of[o['outV']] = o['inV']
            elif label == 'textDocument/references':
                refs_of[o['outV']] = o['inV']
            elif label == 'item' and 'property' in o:
                bucket = items[o['outV']]
                (bucket[0] if o['property'] == 'definitions' else bucket[1]).extend(o['inVs'])
    prefix = 'file://' + str(root) + '/'

    def where(r):
        u = uri.get(doc_of.get(r), '')
        if not u.startswith(prefix):
            return None
        return (u[len(prefix) :], *ranges[r])

    out = []
    for result, (defs, refs) in items.items():
        d = [where(r) for r in defs]
        rr = [where(r) for r in refs]
        out.append(([x for x in d if x], [x for x in rr if x]))
    return out


def main(kernel, lsif, out):
    kernel = pathlib.Path(kernel)
    root = kernel / 'crates'
    fns, sources = [], {}
    for p in sorted(root.rglob('*.rs')):
        rel = str(p.relative_to(root))
        lines = p.read_text().split('\n')
        sources[rel] = lines
        for f in scan(p, rel):
            locate(f, lines)
            f.pop('start')
            f.setdefault('end', f['line'])
            if (
                rel.endswith('_tests.rs')
                or rel.endswith('/tests.rs')
                or '/tests/' in rel
                or rel.startswith('testing/')
                or rel.startswith('lints')
            ):
                f['test'] = True
            fns.append(f)
    for i, f in enumerate(fns):
        f['id'] = i
    at = {(f['file'], f['line'], f['col']): f['id'] for f in fns}
    spans = collections.defaultdict(list)
    for f in fns:
        spans[f['file']].append((f['line'], f['end'], f['id']))
    refs = []
    missed = 0
    for defs, rr in read_lsif(lsif, kernel.resolve()):
        targets = [
            at[(d[0][len('crates/') :], d[1], d[2])]
            for d in defs
            if d[0].startswith('crates/') and (d[0][len('crates/') :], d[1], d[2]) in at
        ]
        if not targets:
            continue
        declared = [x for x in targets if fns[x]['owner_kind'] == 'trait']
        t = (declared or targets)[0]
        for r in rr:
            if not r[0].startswith('crates/'):
                continue
            file = r[0][len('crates/') :]
            line = r[1]
            if (file, line, r[2]) in at:
                continue
            caller = None
            for a, b, i in spans[file]:
                if a <= line <= b and (caller is None or fns[i]['line'] >= fns[caller]['line']):
                    caller = i
            refs.append({'t': t, 'file': file, 'line': line, 'col': r[2], 'end': r[4], 'by': caller})
    # A call on a concrete type resolves to the method of the impl; the documentation lives on the trait.
    declared = {(f['owner'], f['name']): f['id'] for f in fns if f['owner_kind'] == 'trait'}
    for f in fns:
        f['decl'] = declared.get((f['trait'], f['name'])) if f['owner_kind'] == 'impl' and f['trait'] else None
    for r in refs:
        r['t'] = fns[r['t']]['decl'] if fns[r['t']]['decl'] is not None else r['t']
    json.dump({'fns': fns, 'refs': refs}, open(out, 'w'))
    prod = [f for f in fns if not f['test']]
    print(len(fns), 'functions,', len(prod), 'outside tests,', len(refs), 'references')


main(*sys.argv[1:])
