#!/usr/bin/env python3
"""Stops the build if an internal link of the documentation has no target.

check.py <directory of the pages>
"""

import pathlib, re, sys

OUT = pathlib.Path(sys.argv[1]).resolve()
pages = {p: p.read_text() for p in sorted(OUT.rglob('*.html'))}
ids = {p: set(re.findall(r'\bid="([^"]+)"', text)) for p, text in pages.items()}
resolved = {}
broken, links = [], 0
for p, text in pages.items():
    for href in re.findall(r'href="([^"]+)"', text):
        links += 1
        path, _, fragment = href.partition('#')
        target = p
        if path:
            where = (p.parent, path)
            if where not in resolved:
                resolved[where] = (p.parent / path).resolve()
            target = resolved[where]
        missing_line = re.fullmatch(r'L\d+', fragment) and target in ids and fragment not in ids[target]
        if not (target in ids or target.exists()) or missing_line:
            broken.append(f'{p.name}: {href}')
print(len(pages), 'pages,', links, 'internal links,', len(broken), 'broken')
if broken:
    sys.exit('\n'.join(broken[:20]))
