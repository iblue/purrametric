#!/usr/bin/env python3
"""Stops the build if an internal link of the documentation has no target.

check.py <directory of the pages>
"""

import pathlib, re, sys

OUT = pathlib.Path(sys.argv[1])
pages = sorted(OUT.rglob('*.html'))
ids = {p: set(re.findall(r'\bid="([^"]+)"', p.read_text())) for p in pages}
broken, links = [], 0
for p in pages:
    for href in re.findall(r'href="([^"]+)"', p.read_text()):
        links += 1
        path, _, fragment = href.partition('#')
        target = (p.parent / path).resolve() if path else p
        missing_line = re.fullmatch(r'L\d+', fragment) and target.exists() and fragment not in ids[target]
        if not target.exists() or missing_line:
            broken.append(f'{p.name}: {href}')
print(len(pages), 'pages,', links, 'internal links,', len(broken), 'broken')
if broken:
    sys.exit('\n'.join(broken[:20]))
