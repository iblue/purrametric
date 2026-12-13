#!/usr/bin/env bash
# Generates the icons of the desktop app from the UI's logo (`app/packages/ui/src/assets/cat.svg`): the logo centred on
# a square of the UI's background colour with rounded corners, rendered at 1024 pixels, then every size and format the
# shell's bundler needs (`cargo tauri icon`). The generated files are committed; run this again when the logo changes.
#
#     desktop/icons/generate.sh
#
# Needs rsvg-convert (librsvg) and the Tauri CLI (`cargo install tauri-cli --locked`).
set -euo pipefail

icons=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
logo=$icons/../../app/packages/ui/src/assets/cat.svg

# The side of the rendered square, in pixels: the largest size the bundler derives the others from.
SIZE=1024
# The background: the UI's colour of the window (`theme-color` of the page).
BACKGROUND='#0a1017'
# The radius of the corners, as a share of the side: the rounding of the icons of macOS and of current Linux desktops.
CORNER=0.18
# The height of the logo, as a share of the side: the logo is taller than wide, and keeps a margin above and below.
LOGO_HEIGHT=0.78

work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

python3 -I - "$logo" "$work/icon.svg" "$SIZE" "$BACKGROUND" "$CORNER" "$LOGO_HEIGHT" <<'PYTHON'
import re
import sys

logo, out, size, background, corner, logo_height = sys.argv[1:]
size, corner, logo_height = int(size), float(corner), float(logo_height)
source = open(logo, encoding='utf-8').read()
view_box = re.search(r'viewBox="([^"]+)"', source).group(1)
_, _, width, height = (float(value) for value in view_box.split())
inner = source[source.index('>', source.index('<svg')) + 1 : source.rindex('</svg>')]
logo_h = size * logo_height
logo_w = logo_h * width / height
x, y = (size - logo_w) / 2, (size - logo_h) / 2
open(out, 'w', encoding='utf-8').write(
    f'<svg xmlns="http://www.w3.org/2000/svg" width="{size}" height="{size}" viewBox="0 0 {size} {size}">'
    f'<rect width="{size}" height="{size}" rx="{size * corner}" fill="{background}"/>'
    f'<svg x="{x}" y="{y}" width="{logo_w}" height="{logo_h}" viewBox="{view_box}">{inner}</svg></svg>'
)
PYTHON

rsvg-convert -w "$SIZE" -h "$SIZE" "$work/icon.svg" -o "$work/icon.png"
cd "$icons/.."
cargo tauri icon "$work/icon.png" --output "$icons"
# Only the icons of the desktop systems: not those of mobile systems and of the store of Windows apps.
rm -rf "$icons/android" "$icons/ios" "$icons"/Square*Logo.png "$icons/StoreLogo.png"
