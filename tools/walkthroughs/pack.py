#!/usr/bin/env python3
"""Packs the recorded cases: one gzipped, base64 blob per case, loaded when the case is opened. A case whose recording
and packer are unchanged keeps its blob, which saves parsing and compressing it.

pack.py <kernel directory> <directory of the recording> <output directory> <file of the bundle>
"""

import base64, gzip, hashlib, json, pathlib, re, sys, tomllib

KERNEL, DATA, OUT, BUNDLE = (pathlib.Path(x) for x in sys.argv[1:5])
KEPT = BUNDLE.parent / 'packed'
REPO = KERNEL / 'crates'
STEPS = tomllib.loads((KERNEL / 'walkthroughs/steps.toml').read_text())['step']


def snippet(step):
    """The code of a step: the lines around its anchor."""
    lines = (REPO / step['file']).read_text().split('\n')
    at = next(i for i, l in enumerate(lines) if step['anchor'] in l)
    lo, hi = max(0, at - step['before']), min(len(lines), at + step['after'] + 1)
    block = lines[lo:hi]
    indent = min(len(l) - len(l.lstrip()) for l in block if l.strip())
    return {
        'file': step['file'],
        'line': at + 1,
        'first': lo + 1,
        'hit': at - lo,
        'code': '\n'.join(l[indent:] for l in block),
    }


def variant_docs(path, enum):
    """The first paragraph of the doc comment of every variant of an enum: the explanation comes from the code."""
    text = (REPO / path).read_text()
    start = text.index(f'pub enum {enum}')
    body = text[start : text.index('\n}\n', start)]
    docs, pending = {}, []
    for line in body.split('\n')[1:]:
        s = line.strip()
        if s.startswith('///'):
            pending.append(s[3:].strip())
        elif re.match(r'^[A-Z]\w*', s) and line.startswith('    ') and not line.startswith('     '):
            name = re.match(r'^([A-Z]\w*)', s).group(1)
            paragraph = ' '.join(pending).split('  ')[0]
            cut = pending.index('') if '' in pending else len(pending)
            docs[name] = ' '.join(pending[:cut])
            pending = []
        elif not s.startswith('#'):
            pending = [] if s else pending
    return docs


class Table:
    """Unique shapes of a case: a mesh that stays the same between steps and stops is stored once."""

    def __init__(self):
        self.index, self.shapes = {}, []

    def add(self, shape):
        k = json.dumps(shape, sort_keys=True)
        if k not in self.index:
            self.index[k] = len(self.shapes)
            self.shapes.append(shape)
        return self.index[k]


FACES_ONLY = {'strip', 'lost', 'rerouted', 'failed.face'}


def value(v, table):
    if v['role'] in FACES_ONLY:
        return {'role': v['role'], 'faces': sorted({s['o'] for s in v['shapes'] if s.get('k') == 'tri'})}
    shapes = [
        table.add({k: x for k, x in s.items() if not (k == 'o' and x is None)})
        for s in v['shapes']
        if s.get('k') != 'none'
    ]
    return {'role': v['role'], 'shapes': shapes}


def side_field(v):
    """The samples of the side of the other surface as a grid of small integers: only the sign and the size matter."""
    m = re.match(r'(\d+) x (\d+) by (\w+) over (\S+) (\S+) (\S+) (\S+)', v['text'])
    nu, nv, by = int(m.group(1)), int(m.group(2)), m.group(3)
    grid = [None] * (nu * nv)
    xyz = v['shapes'][0]['xyz'] if v['shapes'] else []
    for k in range(0, len(xyz), 3):
        q = round(xyz[k + 2] * 99)
        grid[int(xyz[k + 1]) * nu + int(xyz[k])] = q if q else (1 if xyz[k + 2] > 0 else -1)
    return {
        'role': 'uv.field',
        'field': {'values': grid, 'size': [nu, nv], 'range': [float(m.group(i)) for i in (4, 5, 6, 7)], 'by': by},
    }


def step(e, table):
    key = 'blend.sheet' if e['step'] == 'blend.B6' else e['step']
    values = [side_field(v) if v['role'] == 'uv.field' else value(v, table) for v in e['values']]
    return {'key': key, 'text': e['text'], 'values': values, 'kids': [], 'ms': e.get('ms', 0), 'd': e.get('d', 0)}


RIM_KIDS = ('num.isolate', 'num.places', 'num.find-in', 'ssi.touch', 'ssi.joined', 'ssi.rim-done')
RIM_ORDER = {k: i for i, k in enumerate(RIM_KIDS)}
RIM_TOTAL = 8


def rim_score(r):
    """Which rims a reader wants to see first: a touch, then the isolation with zeros, then a closed form with zeros."""
    keys = [k['key'] for k in r['kids']]
    has_zero = 'plot.root' in [v['role'] for v in r['values']] or any(k['key'] == 'num.find-in' for k in r['kids'])
    if 'ssi.touch' in keys:
        return 0
    if 'num.isolate' in keys and has_zero:
        return 1
    if has_zero:
        return 2
    if 'num.isolate' in keys:
        return 3
    return 4


def group_rims(items):
    out, group, current = [], None, None
    for s in items:
        if s['key'] in ('ssi.rim', 'ssi.rim-general'):
            if group is None:
                group = {'key': 'ssi.rims', 'text': '', 'values': [], 'kids': [], 'ms': s['ms'], 'd': 0}
                out.append(group)
            group['kids'].append(s)
            group['ms'], group['d'] = s['ms'], group['d'] + max(s['d'], 0)
            current = s
        elif s['key'] in RIM_KIDS and current is not None:
            current['kids'].append(s)
            current['ms'], current['d'] = s['ms'], current['d'] + max(s['d'], 0)
            group['ms'], group['d'] = s['ms'], group['d'] + max(s['d'], 0)
        elif s['key'] in RIM_KIDS:
            continue
        else:
            if s['key'] == 'ssi.roots':
                current, group = None, None
            out.append(s)
    for g in out:
        if g['key'] != 'ssi.rims':
            continue
        rims = g['kids']
        for r in rims:
            r['kids'].sort(key=lambda k: RIM_ORDER[k['key']])
            finds = [k for k in r['kids'] if k['key'] == 'num.find-in']
            if len(finds) > 2:
                r['kids'] = [k for k in r['kids'] if k['key'] != 'num.find-in' or k in finds[:2]]
        ranked = sorted(range(len(rims)), key=lambda i: (rim_score(rims[i]), i))
        quota = {0: 2, 1: 3, 2: 2, 3: 1, 4: 1}
        kept = []
        for i in ranked:
            s = rim_score(rims[i])
            if quota[s] > 0 and len(kept) < RIM_TOTAL:
                quota[s] -= 1
                kept.append(i)
        kept.sort()
        g['kids'] = [rims[i] for i in kept]
        g['text'] = f"{len(rims)} rims, {len(kept)} shown"
    return out


def attach_newton(items):
    out, pending = [], []
    for s in items:
        if s['key'] == 'num.newton':
            pending.append(s)
            continue
        if s['key'] == 'ssi.seed':
            s['kids'] = pending[-1:]
            s['d'] += sum(max(p['d'], 0) for p in pending)
            pending = []
        elif s['key'].startswith('num.'):
            continue
        out.append(s)
    return out


def merge_skips(items):
    out = []
    for s in items:
        if s['key'] == 'ssi.skip' and out and out[-1]['key'] == 'ssi.skip':
            out[-1]['values'] += s['values']
            out[-1]['n'] += 1
            out[-1]['ms'], out[-1]['d'] = s['ms'], out[-1]['d'] + max(s['d'], 0)
            out[-1]['text'] = f"{out[-1]['n']} start points already lie on a traced branch"
        else:
            if s['key'] == 'ssi.skip':
                s['n'] = 1
                s['text'] = '1 start point already lies on a traced branch'
            out.append(s)
    return out


def thin_seeds(items):
    """Of many seeds that start no branch only the first few stay."""
    out, seen, dropped = [], 0, 0
    for i, s in enumerate(items):
        if s['key'] == 'ssi.seed':
            starts_branch = i + 1 < len(items) and items[i + 1]['key'] in ('ssi.guide', 'ssi.branch')
            seen += 1
            if seen > 4 and not starts_branch:
                dropped += 1
                continue
        out.append(s)
    if dropped:
        for s in reversed(out):
            if s['key'] == 'ssi.seed':
                s['text'] += f"; {dropped} further seeds that start no branch are not shown"
                break
    return out


def group_levels(items):
    out = []
    for s in items:
        if s['key'] == 'ssi.subdivide':
            if not (out and out[-1]['key'] == 'ssi.subdivide'):
                out.append({'key': 'ssi.subdivide', 'text': '', 'values': [], 'kids': [], 'ms': s['ms'], 'd': 0})
            out[-1]['kids'].append(s)
            out[-1]['ms'], out[-1]['d'] = s['ms'], out[-1]['d'] + max(s['d'], 0)
        else:
            out.append(s)
    for s in out:
        if s['key'] == 'ssi.subdivide':
            s['text'] = f"{len(s['kids'])} levels"
            if len(s['kids']) > 14:
                kids = s['kids']
                s['kids'] = kids[:11] + kids[-3:]
                s['text'] = f"{len(kids)} levels, {len(s['kids'])} shown"
    return out


def tidy_ssi(items):
    return group_levels(merge_skips(thin_seeds(attach_newton(group_rims(items)))))


NESTED_KEYS = {
    'ssi.no-closed-form',
    'ssi.closed-form',
    'ssi.region',
    'ssi.subdivide',
    'ssi.roots',
    'ssi.branch',
    'ssi.classify',
    'ssi.assemble',
    'ssi.failed',
}


def group_calls(items):
    """Every intersection inside a blend becomes one step with its own steps as children, without the solver detail,
    and so does every call of Surface::blend."""
    out, call = [], None
    for s in items:
        if s['key'].startswith(SURFACE_BLEND):
            if not out or out[-1]['key'] != 'blend.surface':
                out.append({'key': 'blend.surface', 'text': s['text'], 'values': [], 'kids': [], 'ms': s['ms'], 'd': 0})
            group = out[-1]
            group['ms'], group['d'] = s['ms'], group['d'] + max(s['d'], 0)
            group['kids'].append(s)
        elif s['key'].startswith('ssi.') or s['key'].startswith('num.'):
            if s['key'] in ('ssi.closed-form', 'ssi.no-closed-form'):
                call = {'key': 'ssi.call', 'text': s['text'], 'values': [], 'kids': [], 'ms': s['ms'], 'd': 0}
                out.append(call)
            if call is not None:
                call['ms'], call['d'] = s['ms'], call['d'] + max(s['d'], 0)
            if call is not None and s['key'] in NESTED_KEYS:
                call['kids'].append(s)
            if s['key'] in ('ssi.assemble', 'ssi.failed') and call is not None:
                call['values'] = s['values']
                call = None
        else:
            out.append(s)
    for s in out:
        if s['key'] == 'ssi.call':
            s['kids'] = group_levels(s['kids'])
    return out


def spans(entries):
    tree, stack = [], []
    for e in entries or []:
        if e['t'] == 'begin':
            node = {'span': e['span'], 'depth': len(stack), 'ms': 0, 'counters': []}
            tree.append(node)
            stack.append(node)
        elif e['t'] == 'end' and stack:
            node = stack.pop()
            node['ms'], node['counters'] = e['ms'], e['counters']
    return tree


def is_failure(actual):
    return actual != 'Built' and 'branches' not in actual


HOMES = {}
SURFACE_BLEND = ('fold.', 'procedural.')


def pack_case(kind, case):
    """The blob of a case and, per step key, the case and stop that show it."""
    homes = {}
    table = Table()
    runs = []
    for k, stop in enumerate(case['runs']):
        path = DATA / kind / f"{case['id']}-{k}.json"
        if not path.exists():
            continue
        d = json.loads(path.read_text())
        recorded = [e for e in (d.get('entries') or []) if e['t'] == 'step']
        for before, e in zip([None] + recorded, recorded):
            e['d'] = round(e['ms'] - (before['ms'] if before else 0), 3)
        raw = [step(e, table) for e in recorded]
        steps = group_calls(raw) if kind == 'blend' else tidy_ssi(raw)
        run = {
            'param': d.get('param'),
            'expect': d.get('expect'),
            'actual': d['actual'],
            'ok': d['ok'],
            'detail': d.get('detail', ''),
            'counters': d.get('counters') or [],
            'steps': steps,
            'total': recorded[-1]['ms'] if recorded else 0,
        }
        if kind == 'blend':
            run['spans'] = spans(d.get('entries'))
        if d.get('surfaces'):
            run['surfaces'] = [value(v, table) for v in d['surfaces']]
        failed_step = any(s['key'] in ('blend.failed', 'ssi.failed') for s in steps) or any(
            c['key'] == 'ssi.call' and any(x['key'] == 'ssi.failed' for x in c['kids']) and False for c in steps
        )
        if is_failure(d['actual']) and not failed_step:
            run['steps'].append(
                {
                    'ms': run['total'],
                    'd': 0,
                    'key': 'run.failed',
                    'text': d.get('detail', '')[:400],
                    'kids': [],
                    'values': [value(d['base'], table)] if d.get('base') else [],
                }
            )
        if not steps and d.get('base') and not is_failure(d['actual']):
            run['steps'].append(
                {
                    'ms': run['total'],
                    'd': 0,
                    'key': 'run.failed',
                    'text': 'no recording',
                    'kids': [],
                    'values': [value(d['base'], table)],
                }
            )
        runs.append(run)

        def visit(items):
            for s in items:
                homes.setdefault(s['key'], [case['id'], len(runs) - 1])
                visit(s['kids'])

        visit(steps)
    blob = json.dumps({'runs': runs, 'shapes': table.shapes}, separators=(',', ':')).encode()
    return base64.b64encode(gzip.compress(blob, 9)).decode(), homes


def case_key(kind, case):
    """What decides the blob of a case: this packer and the recording of its stops."""
    h = hashlib.sha256(pathlib.Path(__file__).read_bytes())
    for k in range(len(case['runs'])):
        path = DATA / kind / f"{case['id']}-{k}.json"
        h.update(path.read_bytes() if path.exists() else b'no recording')
    return h.hexdigest()


def kept_case(kind, case):
    """Writes the blob of a case unless it is kept from an earlier build; gives its homes and its size."""
    target = OUT / 'data' / f"{kind}-{case['id']}.js"
    record = KEPT / f"{kind}-{case['id']}.json"
    key = case_key(kind, case)
    kept = json.loads(record.read_text()) if record.exists() else None
    if kept and kept['key'] == key and target.exists():
        return kept['homes'], target.stat().st_size
    b64, homes = pack_case(kind, case)
    target.write_text(f'PM_CASE("{kind}/{case["id"]}","{b64}");\n')
    record.write_text(json.dumps({'key': key, 'homes': homes}))
    return homes, len(b64)


blocks, index, total = [], {}, 0
for kind in ('blend', 'surface_intersect'):
    meta = json.loads((DATA / f'{kind}.index.json').read_text())
    cases = []
    (OUT / 'data').mkdir(parents=True, exist_ok=True)
    KEPT.mkdir(parents=True, exist_ok=True)
    for case in meta['cases']:
        homes, size = kept_case(kind, case)
        total += size
        for key, home in homes.items():
            HOMES.setdefault(kind, {}).setdefault(key, home)
        cases.append(
            {k: case[k] for k in ('id', 'title', 'group', 'why', 'part', 'model', 'test')}
            | {'stops': [{'param': r['param'], 'actual': r['actual']} for r in case['runs']]}
        )
    index[kind] = {'function': meta['function'], 'cases': cases}

coverage = json.loads((DATA / 'coverage.json').read_text())
docs = {}
docs.update({f'Operation.Blend.{k}': v for k, v in variant_docs('operations/src/blend.rs', 'BlendError').items()})
docs.update(
    {
        f'Operation.Blend.Unsupported.{k}': v
        for k, v in variant_docs('operations/src/blend.rs', 'BlendUnsupported').items()
    }
)
docs.update(variant_docs('geometric-algorithms/src/result.rs', 'IntersectionError'))

bundle = {
    'index': index,
    'coverage': coverage,
    'errorDocs': docs,
    'homes': HOMES,
    'snippets': {s['key']: snippet(s) for s in STEPS if 'anchor' in s},
    'steps': {s['key']: [s['title'], s['text']] for s in STEPS if s['text']},
    'sample': json.loads((DATA / 'sample.json').read_text()),
}
BUNDLE.write_text(json.dumps(bundle, separators=(',', ':')))
print('cases', total // 1024, 'KB')
