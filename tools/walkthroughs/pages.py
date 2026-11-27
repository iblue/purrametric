#!/usr/bin/env python3
"""Writes the pages: one per function, one per source file, and the index, from the source and the semantic index.

pages.py <kernel directory> <file of the functions> <file of the bundle> <output directory>
"""

import collections, html, json, pathlib, re, sys, tomllib

ROOT, INDEX, BUNDLE_FILE, OUT = (pathlib.Path(x) for x in sys.argv[1:5])
KERNEL = json.loads(INDEX.read_text())
FNS, REFS = KERNEL['fns'], KERNEL['refs']
CRATES = ROOT / 'crates'
SOURCES = {}
BUNDLE = json.loads(BUNDLE_FILE.read_text())
STEP_DOC = {k: v[0] for k, v in BUNDLE['steps'].items()}
PAGES_OF = tomllib.loads((ROOT / 'walkthroughs/pages.toml').read_text())['page']

WALKS = {p['function']: {k: v for k, v in p.items() if k not in ('function', 'tier')} for p in PAGES_OF}
TIERS = {p['function']: p['tier'] for p in PAGES_OF}
IGNORED_TRAITS = {
    'TraceValue',
    'Display',
    'Debug',
    'Default',
    'From',
    'Sampled',
    'Clone',
    'PartialEq',
    'Drop',
    'Iterator',
}


def lines_of(file):
    if file not in SOURCES:
        SOURCES[file] = (CRATES / file).read_text().split('\n')
    return SOURCES[file]


def title(f):
    return f"{f['owner']}::{f['name']}" if f['owner'] else f['name']


def body_of(f):
    return ' '.join(x.strip() for x in lines_of(f['file'])[f['line'] : f['end'] + 1])


def is_accessor(f):
    """A getter or setter: one field, nothing else. They keep their signature in the source and need no page."""
    params = [p for p in sig_params(f) if p[0] != 'self']
    m = re.search(r'\{(.*)\}\s*$', body_of(f))
    inner = m.group(1).strip() if m else ''
    if not params and re.fullmatch(r'&?\*?(mut )?self\.\w+(\.\d+)?(\.clone\(\)|\.as_ref\(\)|\.as_deref\(\))?', inner):
        return True
    return len(params) == 1 and bool(re.fullmatch(r'self\.\w+ = \w+;?', inner))


def sig_params(f):
    m = re.search(r'\bfn\s+\w+\s*(<.*?>)?\s*\(', f['sig'], re.S)
    if not m:
        return []
    i, depth, cur, out = m.end(), 1, '', []
    sig = f['sig']
    angle = 0
    while i < len(sig) and depth:
        c = sig[i]
        if c in '([{':
            depth += 1
        elif c in ')]}':
            depth -= 1
        elif c == '<':
            angle += 1
        elif c == '>' and sig[i - 1] != '-':
            angle -= 1
        if depth == 0:
            break
        if c == ',' and depth == 1 and angle == 0:
            out.append(cur)
            cur = ''
        else:
            cur += c
        i += 1
    if cur.strip():
        out.append(cur)
    res = []
    for p in (' '.join(x.split()) for x in out):
        if re.fullmatch(r'(&\s*)?(\'\w+\s+)?(mut\s+)?self', p):
            res.append(('self', ''))
            continue
        name, _, ty = p.partition(':')
        res.extend(bound_names(name.strip(), ty.strip()))
    return res


def split_top(text):
    """`text` split at its commas outside brackets; the arrow of a function type opens nothing."""
    parts, depth, cur = [], 0, ''
    for i, c in enumerate(text):
        depth += c in '([{<'
        depth -= c in ')]}' or (c == '>' and text[i - 1 : i] != '-')
        if c == ',' and depth == 0:
            parts.append(cur.strip())
            cur = ''
        else:
            cur += c
    if cur.strip():
        parts.append(cur.strip())
    return parts


def bound_names(pattern, ty):
    """The names a parameter binds with their types: one for a name, each name of a tuple pattern with the type of its
    element, e.g. `(from, to): (f64, f64)` binds `from` and `to`, both `f64`."""
    if pattern.startswith('(') and pattern.endswith(')') and ty.startswith('(') and ty.endswith(')'):
        names, types = split_top(pattern[1:-1]), split_top(ty[1:-1])
        if len(names) == len(types):
            return [b for n, t in zip(names, types) for b in bound_names(n, t)]
    return [(re.sub(r'^mut\s+', '', pattern), ty)]


def sections(doc):
    out, name, fence = collections.OrderedDict({'': []}), '', False
    for l in doc:
        if l.strip().startswith('```'):
            fence = not fence
        m = re.fullmatch(r'# (\w[\w ]*)', l.strip()) if not fence else None
        if m:
            name = m.group(1)
            out[name] = []
        else:
            out[name].append(l)
    return out


PAGES = {}
for f in FNS:
    f['title'] = title(f)
chosen = []
for f in FNS:
    if f['test'] or f['nested'] or f.get('decl') is not None:
        continue
    keep = 'test' not in f['file']
    if keep:
        keep = (
            f.get('trait') not in IGNORED_TRAITS
            and not re.match(r'(trace_|step_|uv_segments|side_field|shown)', f['name'])
            and not is_accessor(f)
        )
    if keep:
        chosen.append(f)
seen = collections.Counter()
for f in chosen:
    slug = re.sub(r'[^a-z0-9]+', '-', f"{f['file'].split('/')[0]} {f['owner'] or ''} {f['name']}".lower()).strip('-')
    seen[slug] += 1
    if seen[slug] > 1:
        slug = f'{slug}-{seen[slug]}'
    f['slug'] = slug
    PAGES[f['id']] = f
missing = [t for t in WALKS if not any(f['title'] == t for f in chosen)]
assert not missing, missing
BY_TITLE = {}
for f in chosen:
    BY_TITLE.setdefault(f['title'], f)
NAMES = collections.Counter(f['name'] for f in chosen)
for f in chosen:
    if NAMES[f['name']] == 1:
        BY_TITLE.setdefault(f['name'], f)

# ---- calls
impls = collections.defaultdict(list)
for f in FNS:
    if f.get('decl') is not None:
        impls[f['decl']].append(f)


def page_of(fid):
    f = FNS[fid]
    if fid in PAGES:
        return f
    if f.get('decl') in PAGES:
        return FNS[f['decl']]
    return None


incoming, outgoing, by_line = (
    collections.defaultdict(list),
    collections.defaultdict(list),
    collections.defaultdict(list),
)
for r in REFS:
    text = lines_of(r['file'])[r['line']] if r['line'] < len(lines_of(r['file'])) else ''
    if text.lstrip().startswith('//'):
        continue
    by_line[(r['file'], r['line'])].append(r)
    if r['by'] is None:
        continue
    incoming[r['t']].append(r)
    outgoing[r['by']].append(r)
FILES = set()
for f in chosen:
    FILES.add(f['file'])
    for i in impls[f['id']]:
        FILES.add(i['file'])
    for r in incoming[f['id']]:
        if not FNS[r['by']]['test']:
            FILES.add(r['file'])


def flat(file):
    return file.replace('/', '__') + '.html'


def src_href(file, line, base='../'):
    return f"{base}src/{flat(file)}#L{line + 1}" if file in FILES else None


def fn_href(f, base='../'):
    return f"{base}fn/{f['slug']}.html"


def target_href(fid, base='../'):
    p = page_of(fid)
    if p:
        return fn_href(p, base)
    f = FNS[fid]
    return src_href(f['file'], f['line'], base)


KW = re.compile(
    r'\b(let|mut|fn|if|else|match|for|in|while|loop|return|continue|break|impl|pub|const|struct|enum|trait|use|self|'
    r'Self|Some|None|Ok|Err|where|as|move|ref|mod|crate|super|type|dyn|true|false)\b'
)


def hl(part):
    out, last = [], 0
    for m in re.finditer(r'"(?:[^"\\]|\\.)*"|//.*$', part):
        out.append(KW.sub(r'<span class="kw">\1</span>', html.escape(part[last : m.start()], quote=False)))
        cls = 'com' if m.group(0).startswith('//') else 'str'
        out.append(f'<span class="{cls}">{html.escape(m.group(0), quote=False)}</span>')
        last = m.end()
    out.append(KW.sub(r'<span class="kw">\1</span>', html.escape(part[last:], quote=False)))
    return ''.join(out)


DEFS = collections.defaultdict(list)
for f in FNS:
    DEFS[(f['file'], f['line'])].append(f)


def render_line(file, line, base='../', mark=None):
    """A line of source with every call and every definition of a documented function as a link."""
    text = lines_of(file)[line]
    spans = []
    if not text.lstrip().startswith('//'):
        for r in by_line.get((file, line), []):
            href = target_href(r['t'], base)
            if href:
                spans.append((r['col'], r['end'], href))
        for f in DEFS.get((file, line), []):
            p = page_of(f['id'])
            if p:
                spans.append((f['col'], f['col'] + len(f['name']), fn_href(p, base)))
    out, at = [], 0
    for a, b, href in sorted(set(spans)):
        if a < at:
            continue
        out.append(hl(text[at:a]))
        out.append(f'<a class="c" href="{href}">{html.escape(text[a:b], quote=False)}</a>')
        at = b
    out.append(hl(text[at:]))
    return ''.join(out)


def md_inline(t, base='../'):
    def link(m):
        name = m.group(1)
        short = name.split('::', 1)[1] if name.startswith('crate::') else name
        tail = short.split('::')
        target = BY_TITLE.get(short) or (BY_TITLE.get('::'.join(tail[-2:])) if len(tail) > 1 else None)
        code = f'<code>{html.escape(short, quote=False)}</code>'
        return f'<a href="{fn_href(target, base)}">{code}</a>' if target else code

    t = html.escape(t, quote=False)
    t = re.sub(r'\[`([^`]+)`\](?:\([^)]*\))?', link, t)
    t = re.sub(r'`([^`]+)`', r'<code>\1</code>', t)
    t = re.sub(r'\*\*([^*]+)\*\*', r'<b>\1</b>', t)
    return t


def md(lines):
    blocks, cur, kind = [], [], None

    def flush():
        nonlocal cur, kind
        if not cur:
            return
        if kind in ('ul', 'ol'):
            items = ''.join(f'<li>{md_inline(" ".join(i))}</li>' for i in cur)
            blocks.append(f'<{kind}>{items}</{kind}>')
        else:
            blocks.append(f'<p>{md_inline(" ".join(cur))}</p>')
        cur, kind = [], None

    for l in lines:
        s = l.strip()
        if not s:
            flush()
        elif s.startswith('```') or s.startswith('<pm-'):
            continue
        elif re.match(r'^(- |\d+\. )', s):
            k = 'ul' if s.startswith('- ') else 'ol'
            if kind != k:
                flush()
                kind = k
            cur.append([re.sub(r'^(- |\d+\. )', '', s)])
        elif kind in ('ul', 'ol'):
            cur[-1].append(s)
        else:
            kind = 'p'
            cur.append(s)
    flush()
    return ''.join(blocks)


def parameters(f, sec):
    """The parameters of the signature with their meaning. A list that disagrees with the signature stops the build."""
    params = [p for p in sig_params(f) if p[0] != 'self']
    written = {}
    if 'Parameters' in sec:
        name = None
        for l in sec['Parameters']:
            m = re.match(r'\s*- `(\w+)`: (.*)', l)
            if m:
                name = m.group(1)
                written[name] = m.group(2)
            elif name and l.strip():
                written[name] += ' ' + l.strip()
        names = [p[0] for p in params]
        assert sorted(written) == sorted(names), (f['title'], sorted(written), names)
    prose = ' '.join(' '.join(v) for k, v in sec.items() if k in ('', 'Preconditions'))
    sentences = re.split(r'(?<=[.;:])\s+', prose)
    rows, done = [], 0
    for name, ty in params:
        if name in written:
            meaning, cls = written[name], ''
            done += 1
        else:
            found = [s for s in sentences if f'`{name}`' in s][:2]
            meaning, cls = (' '.join(found), 'from-text') if found else ('', 'missing')
            done += bool(found)
        rows.append((name, ty, meaning, cls))
    return rows, done


def example_html(sec, f):
    code = '\n'.join(sec['Examples'])
    m = re.search(r'```[a-z]*\n(.*?)\n\s*```', code, re.S)
    lines = m.group(1).split('\n')
    shown = [l for l in lines if not (l.strip() == '#' or l.strip().startswith('# '))]
    body = '\n'.join(hl(l) for l in shown).replace(f"{f['name']}(", f'<b>{f["name"]}</b>(', 1)
    return f'<pre class="block mono">{body}</pre>'


def real_call(f):
    """The first call in production code, with its statement: how the function is really used."""
    calls = [r for r in incoming[f['id']] if not FNS[r['by']]['test']]
    if not calls:
        calls = incoming[f['id']]
    if not calls:
        return ''
    r = sorted(calls, key=lambda x: (x['file'], x['line']))[0]
    lines = lines_of(r['file'])
    end = r['line']
    depth = 0
    while end < len(lines) - 1 and end - r['line'] < 12:
        t = lines[end]
        depth += t.count('(') + t.count('{') - t.count(')') - t.count('}')
        if depth <= 0 and (t.rstrip().endswith((';', '{', ',')) or depth < 0):
            break
        end += 1
    rows = ''.join(
        f'<div{" class=hit" if i == r["line"] else ""}><span class="ln">{i + 1}</span><span>'
        f'{render_line(r["file"], i)}</span></div>'
        for i in range(r['line'], end + 1)
    )
    where = FNS[r['by']]
    return f'<p class="path">From {link_fn(where)}</p><pre class="code">{rows}</pre>'


def link_fn(f, base='../'):
    p = page_of(f['id'])
    href = fn_href(p, base) if p else src_href(f['file'], f['line'], base)
    name = html.escape(f['title'], quote=False)
    return f'<a href="{href}"><code>{name}</code></a>' if href else f'<code>{name}</code>'


def call_rows(refs, limit):
    rows = []
    grouped = collections.OrderedDict()
    for r in sorted(refs, key=lambda x: (x['file'], x['line'], x['col'])):
        grouped.setdefault(r['by'], []).append(r)
    for by, rs in list(grouped.items()):
        who = FNS[by]
        sites = []
        for r in rs:
            href = src_href(r['file'], r['line'])
            label = f"{r['file']}:{r['line'] + 1}"
            code = render_line(r['file'], r['line']).strip()
            ref = f'<a href="{href}">{label}</a>' if href else label
            sites.append(f'<span class="path">{ref}</span><code class="site">{code}</code>')
        rows.append(
            f'<div class="call"><div class="who">{link_fn(who)}<small>{who["file"].split("/")[0]}</small></div>'
            f'<div>{"".join(sites)}</div></div>'
        )
    return rows


def called_by(f):
    refs = incoming[f['id']]
    prod = [r for r in refs if not FNS[r['by']]['test']]
    test = [r for r in refs if FNS[r['by']]['test']]
    out = ['<section id="called-by"><h2>Called by</h2>']
    callers = len({r['by'] for r in prod})
    out.append(
        f'<p class="muted">{len(prod)} calls in {callers} functions, and {len(test)} in tests. Resolved by the '
        f'compiler front end, so a method of the same name on another type is not listed.</p>'
    )
    rows = call_rows(prod, 0)
    if rows:
        out.append(f'<div class="calls">{"".join(rows)}</div>')
    if test:
        rows = call_rows(test, 0)
        out.append(
            f'<details><summary>{len(test)} calls in tests</summary><div class="calls">{"".join(rows[:40])}</div>'
            f'</details>'
        )
    out.append('</section>')
    return ''.join(out)


def calls_of(f):
    own = [f['id']] + [i['id'] for i in impls[f['id']]]
    targets = collections.OrderedDict()
    for fid in own:
        for r in sorted(outgoing[fid], key=lambda x: x['line']):
            t = FNS[r['t']]
            if (
                t['test']
                or t['id'] in own
                or is_accessor(t)
                or t['owner'] == 'Trace'
                or re.match(r'(trace_|step_)', t['name'])
            ):
                continue
            targets.setdefault(r['t'], []).append(r)
    if not targets:
        return ''
    rows = []
    for t, rs in targets.items():
        r = rs[0]
        href = src_href(r['file'], r['line'])
        where = f'<a href="{href}">line {r["line"] + 1}</a>' if href else f'line {r["line"] + 1}'
        more = f' and {len(rs) - 1} more' if len(rs) > 1 else ''
        rows.append(f'<li>{link_fn(FNS[t])} <span class="path">{where}{more}</span></li>')
    return f'<section id="calls"><h2>Calls</h2><ul>{"".join(rows)}</ul></section>'


def steps_of(f):
    keys = []
    for ff in [f] + impls[f['id']]:
        for l in lines_of(ff['file'])[ff['line'] : ff['end'] + 1]:
            for k in re.findall(r'"((?:ssi|blend|num)\.[\w-]+)"', l):
                if k not in keys:
                    keys.append(k)
    return keys


def step_link(k, base='../'):
    owner = (
        BY_TITLE['OperationsWorld::blend']
        if k.startswith('blend')
        else BY_TITLE['GeometricAlgorithmsSurface::intersect']
    )
    return f"{fn_href(owner, base)}#{k.replace('.', '-', 1)}"


def source_of(f):
    pieces = []
    for ff in impls[f['id']] or [f]:
        rows = ''.join(
            f'<div><span class="ln">{i + 1}</span><span>{render_line(ff["file"], i)}</span></div>'
            for i in range(ff['line'], min(ff['end'] + 1, ff['line'] + 400))
        )
        href = src_href(ff['file'], ff['line'])
        cap = f"{ff['file']}:{ff['line'] + 1}"
        link = f'<a href="{href}">{cap}</a>' if href else cap
        extra = '' if ff['end'] - ff['line'] < 400 else ' (first 400 lines)'
        pieces.append(f'<details><summary>Source, {link}{extra}</summary><pre class="code">{rows}</pre></details>')
    return ''.join(pieces[:3])


def head(name, base):
    return f'''<title>{html.escape(name)}</title>
<link rel="stylesheet" href="{base}site.css">'''


def document(name, body, base='../'):
    return f'''<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
{head(name, base)}
</head>
<body>
{body}
</body>
</html>
'''


def fn_page(f):
    t = f['title']
    sec = sections(f['doc'])
    rows, done = parameters(f, sec)
    f['params'] = (done, len(rows))
    f['full'] = 'Parameters' in sec or not rows
    f['example'] = 'Examples' in sec
    crate, module = f['file'].split('/')[0], f['file'].split('/src/')[-1].removesuffix('.rs')
    href = src_href(f['file'], f['line'])
    tier = TIERS.get(t, 'Function')
    badges = [f'<span class="tag">{tier}</span>']
    badges.append(
        '<span class="tag have">example runs in cargo test --doc</span>'
        if f['example']
        else '<span class="tag">example taken from a real call</span>'
    )
    w = WALKS.get(t)
    if w:
        badges.append('<span class="tag new">interactive walkthrough</span>')
    p = [
        f'<main><nav class="top"><a href="../index.html">Kernel Walkthroughs</a><span class="crumbs">pm-{crate} › '
        f'{module}</span></nav>'
    ]
    p.append('<section class="fn-head">')
    p.append(f'<h1>{html.escape(t)}</h1><div class="badges">{"".join(badges)}</div>')
    sig = hl(' '.join(f['sig'].split()) if len(f['sig']) < 100 else f['sig'])
    p.append(f'<pre class="sig mono">{sig}</pre>')
    src = f'<a href="{href}">{f["file"]}:{f["line"] + 1}</a>' if href else f"{f['file']}:{f['line'] + 1}"
    p.append(f'<p class="path">{src}</p>')
    p.append(f'<div class="prose">{md(sec[""]) or "<p class=missing>No description yet.</p>"}</div></section>')
    if rows:
        tr = ''
        for name, ty, meaning, cls in rows:
            cell = md_inline(meaning) if meaning else 'Not documented yet.'
            if cls == 'from-text':
                cell = f'<span class="from-text">From the description:</span> {cell}'
            state = 'missing' if cls == 'missing' else ''
            tr += f'<tr><td>{html.escape(name)}</td><td>{html.escape(ty)}</td><td class="{state}">{cell}</td></tr>'
        p.append(
            f'<section id="parameters"><h2>Parameters</h2><div class="scroll"><table class="params"><thead><tr><th>'
            f'Name</th><th>Type</th><th>Meaning</th></tr></thead><tbody>{tr}</tbody></table></div></section>'
        )
    if 'Returns' in sec:
        p.append(f'<section class="prose"><h2>Returns</h2>{md(sec["Returns"])}</section>')
    else:
        m = re.search(r'->\s*(.+?)\s*$', ' '.join(f['sig'].split()))
        if m:
            p.append(f'<section class="prose"><h2>Returns</h2><p><code>{html.escape(m.group(1))}</code></p></section>')
    for name in ('Preconditions', 'Errors', 'Cost'):
        if name in sec:
            p.append(f'<section class="prose"><h2>{name}</h2>{md(sec[name])}</section>')
    p.append('<section id="example"><h2>How to call it</h2>')
    if f['example']:
        p.append(
            '<p class="muted">This example is compiled and run by <code>cargo test --doc</code>, so it cannot go '
            'stale. Setup that distracts from the call is hidden, as in rustdoc.</p>'
        )
        p.append(example_html(sec, f))
    else:
        call = real_call(f)
        p.append(
            '<p class="muted">Taken from the source: the first call of this function. It changes when the code '
            'changes.</p>' + call
            if call
            else '<p class="muted">Nothing calls this function outside its own module.</p>'
        )
    p.append('</section>')
    config = {}
    if w and 'kind' in w:
        config['walk'] = {'only': None, **w}
        p.append(
            f'<section id="walk-section"><h2>Walkthrough</h2><p class="muted">Pick a case and a stop, then step '
            f'through what the kernel did. Each step shows when it was recorded and how long after the step before '
            f'it: the median of several runs in release at trace level Steps, which records keys and times '
            f'only.</p><div id="walk" class="walk"></div></section>'
        )
        if w.get('coverage'):
            p.append(
                '<section><h2>Every error</h2><p class="muted">Texts come from the doc comments of the '
                'variants.</p><div id="coverage"></div></section>'
            )
    if w and w.get('sample'):
        config['sample'] = True
        p.append('<section><h2>Try it</h2><div class="inst" id="sample"></div><div id="sample-code"></div></section>')
    keys = steps_of(f)
    if keys:
        items = ''.join(
            f'<li><a href="{step_link(k)}"><code>{k}</code></a> {html.escape(STEP_DOC.get(k, ""))}</li>' for k in keys
        )
        p.append(f'<section class="prose" id="steps"><h2>Steps recorded here</h2><ul>{items}</ul></section>')
    p.append(called_by(f))
    p.append(calls_of(f))
    p.append(f'<section id="source"><h2>Source</h2>{source_of(f)}</section>')
    p.append('</main>')
    if config:
        p.append(f'<script type="application/json" id="page-config">{json.dumps(config)}</script>')
        p.append('<script src="../bundle.js"></script>')
        p.append('<script src="../three.js"></script>')
        p.append('<script src="../site.js"></script>')
    return document(t, ''.join(p))


# The crates top to bottom, in the order of kernel/layers.toml, the one place of that order; a crate is named by its
# words, the two whose name is an abbreviation by their spelling.
LABELS = {'api': 'API', 'wasm': 'WebAssembly'}
LAYERS = [
    (crate, LABELS.get(crate, crate.replace('-', ' ').capitalize()))
    for crate in tomllib.loads((ROOT / 'layers.toml').read_text())['crates']
]


def index_row(f):
    """A row of the index of the functions."""
    params = f"{f['done']} of {f['of']}" if f['of'] else 'none'
    example = '<span class="tag have">doctest</span>' if f['example'] else '<span class="tag">real call</span>'
    walk = '<span class="tag new">walkthrough</span>' if f['walk'] else ''
    first = re.sub(r'\[`([^`]+)`\](\([^)]*\))?', r'<code>\1</code>', html.escape(f['first'], quote=False))
    first = re.sub(r'`([^`]+)`', r'<code>\1</code>', first)
    name = html.escape(f['title'], quote=False)
    return (
        f'<tr data-name="{name.lower()}"><td><a href="fn/{f["slug"]}.html">{name}</a></td><td>{first}</td>'
        f'<td class="num">{params}</td><td class="num">{f["calls"]}</td><td>{example} {walk}</td></tr>'
    )


FILTER_SCRIPT = """(function () {
  var input = document.getElementById('fn-filter');
  var rows = document.querySelectorAll('#fn-table tbody tr[data-name]');
  input.addEventListener('input', function () {
    var q = input.value.trim().toLowerCase();
    rows.forEach(function (r) { r.hidden = q !== '' && r.dataset.name.indexOf(q) < 0; });
    document.querySelectorAll('#fn-table tr.layer').forEach(function (l) { l.hidden = q !== ''; });
  });
})();"""


def write_index(fns):
    """The start page: the finished pages and the index of all functions, top layer first."""
    finished = [f for f in fns if f['hand']]
    done, total = sum(f['done'] for f in fns), sum(f['of'] for f in fns)
    order = [c for c, _ in LAYERS]
    finished.sort(key=lambda f: order.index(f['crate']))
    start = ''.join(
        f'<li><a href="fn/{f["slug"]}.html"><code>{html.escape(f["title"], quote=False)}</code></a></li>'
        for f in finished
    )
    body = []
    for crate, label in LAYERS:
        rows = sorted((f for f in fns if f['crate'] == crate), key=lambda f: (not f['hand'], f['title']))
        if rows:
            body.append(
                f'<tr class="layer"><th colspan="5">{label} · pm-{crate}</th></tr>'
                + ''.join(index_row(f) for f in rows)
            )
    page = f'''<main>
<section class="prose">
  <h1>Kernel Walkthroughs</h1>
  <p class="lead">One page per function: what it does, what each parameter means, how to call it, who calls it, and
  what the kernel does inside it, drawn by the kernel itself from the simplest case to every error it can report.</p>
  <p class="muted">{len(fns):,} functions have a page. Getters and setters do not. Everything here is built from the
  code on this disk, and nothing is loaded from elsewhere.</p>
</section>
<section class="prose">
  <h2>Start here</h2>
  <p>These {len(finished)} pages are finished: every parameter is described, and the example is compiled and run as a
  doctest. The others are generated from what the code holds today. They have the signature, the doc comment, every
  caller and a real call. Where a parameter has no sentence of its own, the page says so.</p>
  <ul>{start}</ul>
</section>
<section id="functions">
  <h2>All functions</h2>
  <p class="muted">{done:,} of {total:,} parameters have a meaning so far.</p>
  <input id="fn-filter" class="fn-filter" type="search" placeholder="Filter by name, e.g. seed"
    aria-label="Filter functions by name">
  <div class="scroll"><table class="fn-table" id="fn-table"><thead><tr><th>Function</th><th>What it does</th>
  <th class="num">Parameters</th><th class="num">Calls</th><th>Example</th></tr></thead>
  <tbody>{"".join(body)}</tbody></table></div>
</section>
</main>
<script>{FILTER_SCRIPT}</script>'''
    (OUT / 'index.html').write_text(document('Kernel Walkthroughs', page, ''))


(OUT / 'fn').mkdir(parents=True, exist_ok=True)
(OUT / 'src').mkdir(parents=True, exist_ok=True)
written = set()
for f in chosen:
    written.add(OUT / 'fn' / f"{f['slug']}.html")
    (OUT / 'fn' / f"{f['slug']}.html").write_text(fn_page(f))

for file in sorted(FILES):
    rows = ''.join(
        f'<div id="L{i + 1}"><a class="ln" href="#L{i + 1}">{i + 1}</a><span>{render_line(file, i)}</span></div>'
        for i in range(len(lines_of(file)))
    )
    body = (
        f'<main><nav class="top"><a href="../index.html">Kernel Walkthroughs</a>'
        f'<span class="crumbs">{file}</span></nav>'
        f'<pre class="src-page">{rows}</pre></main>'
    )
    written.add(OUT / 'src' / flat(file))
    (OUT / 'src' / flat(file)).write_text(document(file.split('/')[-1], body))

# A page of a function that is gone would stay with links into a source that has moved on. It goes only now, after the
# new pages are there, so that the documentation stays readable while it is built.
for page in [*(OUT / 'fn').iterdir(), *(OUT / 'src').iterdir()]:
    if page not in written:
        page.unlink()

# ---- what the instruments need, with links
for key, s in BUNDLE['snippets'].items():
    lines = lines_of(s['file'])
    s['html'] = [render_line(s['file'], s['first'] - 1 + i) for i in range(len(s['code'].split('\n')))]
    at = s['first'] - 1 + s['hit']
    inside = [f for f in FNS if f['file'] == s['file'] and f['line'] <= at <= f['end'] and not f['nested']]
    label = f"{s['file']}:{s['line']}"
    href = src_href(s['file'], at)
    where = f'<a href="{href}">{label}</a>' if href else label
    if inside:
        where = f'{link_fn(inside[-1])} · {where}'
    s['where'] = where
BUNDLE['snippets'] = {
    k: {x: v[x] for x in ('first', 'hit', 'code', 'html', 'where')} for k, v in BUNDLE['snippets'].items()
}
(OUT / 'bundle.js').write_text(
    'window.PM_BUNDLE=' + json.dumps(BUNDLE, separators=(',', ':')).replace('</', '<\\/') + ';\n'
)

summary = []
for f in chosen:
    sec = sections(f['doc'])
    first = next(iter(re.split(r'(?<=\.)\s', ' '.join(x for x in sec[''][:3]).strip())), '') if sec[''] else ''
    prod = [r for r in incoming[f['id']] if not FNS[r['by']]['test']]
    summary.append(
        {
            'title': f['title'],
            'slug': f['slug'],
            'crate': f['file'].split('/')[0],
            'first': first,
            'done': f['params'][0],
            'of': f['params'][1],
            'full': f['full'] and bool(f['doc']),
            'example': f['example'],
            'calls': len(prod),
            'walk': f['title'] in WALKS,
            'hand': f['example'] and f['params'][0] == f['params'][1] and 'Parameters' in sections(f['doc']),
        }
    )
write_index(summary)
print(len(chosen), 'function pages,', len(FILES), 'source pages')
