#!/usr/bin/env python3
"""Rendert die Markdown-Doku als HTML mit Live-Reload.

Aufruf: python3 tools/serve.py  ->  http://127.0.0.1:7080/
"""

import html
import http.server
import pathlib
import re

import markdown
from markdown.extensions.toc import TocExtension, slugify

ROOT = pathlib.Path(__file__).resolve().parent.parent
# The port of the documentation: away from the kernel's debug server (7001), the end-to-end tests (7101, 5273) and
# Vite (5173), so that the documentation runs beside the development servers.
HOST, PORT = "127.0.0.1", 7080

# The documentation: the Markdown files at the root (README.md, AGENTS.md) and everything under doc/. Nothing else is
# watched or served, so that the build output and the npm packages (kernel/target, app/node_modules) stay out.
DOC_DIR = ROOT / "doc"

PAGE = """<!doctype html>
<html lang="de">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>{title}</title>
<style>
  :root {{ --bg: #fff; --fg: #1f2328; --muted: #656d76; --border: #d0d7de; --code: #f6f8fa; --link: #0969da;
           --hl-kw: #cf222e; --hl-type: #953800; --hl-prim: #0550ae; --hl-fn: #8250df; --hl-com: #6e7781; --hl-num: #0550ae; --hl-str: #0a3069; }}
  @media (prefers-color-scheme: dark) {{
    :root {{ --bg: #0d1117; --fg: #e6edf3; --muted: #8d96a0; --border: #30363d; --code: #161b22; --link: #4493f8;
             --hl-kw: #ff7b72; --hl-type: #ffa657; --hl-prim: #79c0ff; --hl-fn: #d2a8ff; --hl-com: #8b949e; --hl-num: #79c0ff; --hl-str: #a5d6ff; }}
  }}
  body {{ background: var(--bg); color: var(--fg); font: 16px/1.6 system-ui, sans-serif; margin: 0; }}
  main {{ max-width: 860px; margin: 0 auto; padding: 24px 16px 64px; }}
  nav {{ font-size: 14px; color: var(--muted); border-bottom: 1px solid var(--border); padding-bottom: 8px; }}
  a {{ color: var(--link); text-decoration: none; }}
  a:hover {{ text-decoration: underline; }}
  h1, h2 {{ border-bottom: 1px solid var(--border); padding-bottom: .3em; }}
  code {{ background: var(--code); padding: .1em .35em; border-radius: 4px; font-size: 90%; }}
  pre {{ background: var(--code); padding: 12px 16px; border-radius: 6px; overflow-x: auto; }}
  pre code {{ background: none; padding: 0; }}
  table {{ border-collapse: collapse; display: block; overflow-x: auto; }}
  th, td {{ border: 1px solid var(--border); padding: 6px 12px; text-align: left; vertical-align: top; }}
  th {{ background: var(--code); }}
  .kw {{ color: var(--hl-kw); }}
  .ty {{ color: var(--hl-type); }}
  .pr {{ color: var(--hl-prim); }}
  .fn {{ color: var(--hl-fn); }}
  .co {{ color: var(--hl-com); font-style: italic; }}
  .nu {{ color: var(--hl-num); }}
  .st {{ color: var(--hl-str); }}
  #live {{ position: fixed; right: 12px; bottom: 12px; font-size: 12px; color: var(--muted); }}
  #live.ok {{ color: #1a7f37; }}
  #live.err {{ color: #cf222e; }}
</style>
</head>
<body>
<main>
<nav><a href="/README.md">README</a> · {path}</nav>
{body}
</main>
<div id="live" title="Live-Reload">● live</div>
<script>
  const live = document.getElementById("live");
  let stamp = null;
  async function poll() {{
    try {{
      const res = await fetch("/__stamp?t=" + Date.now(), {{ cache: "no-store" }});
      const s = await res.text();
      live.className = "ok";
      if (stamp !== null && s !== stamp) {{ location.reload(); return; }}
      stamp = s;
    }} catch (e) {{
      live.className = "err";
      console.error("Live-Reload:", e);
    }}
    setTimeout(poll, 500);
  }}
  poll();
</script>
</body>
</html>
"""


# Hervorhebung für den Pseudocode aus AGENTS.md
TOKEN = re.compile(
    r"(?P<co>#[^\n]*)"
    r'|(?P<st>"[^"\n]*")'
    r"|(?P<kw>\bvalue(?=\s+class\b)|\b(?:class|enum|trait|extension|implements|match|def|end|if|elsif|else|unless|while|for|in|do|return|and|or|not|true|false|self|nil)\b)"
    r"|(?P<pr>\b(?:bool|u8|u16|u32|u64|usize|i8|i16|i32|i64|isize|f32|f64|char|str)\b)"
    r"|(?P<fn>(?<=def )[a-z_][A-Za-z0-9_]*[?!]?)"
    r"|(?P<ty>\b[A-Z][A-Za-z0-9_]*)"
    r"|(?P<nu>\b\d+(?:\.\d+)?\b)"
)
CODE = re.compile(r'<pre><code(?: class="language-([\w-]+)")?>(.*?)</code></pre>', re.S)
PSEUDO_START = re.compile(r"\s*(value\s+class|class|enum|trait|extension|def)\b")


def slug(value, separator):
    # Wie der Standard (Umlaute ohne Punkte, z. B. "Flächen" -> "flachen"), aber "ß" wird zu "ss" statt zu entfallen
    return slugify(value.replace("ß", "ss"), separator)


def highlight(text):
    out, pos = [], 0
    for m in TOKEN.finditer(text):
        out.append(html.escape(text[pos:m.start()], quote=False))
        out.append(f'<span class="{m.lastgroup}">{html.escape(m.group(), quote=False)}</span>')
        pos = m.end()
    out.append(html.escape(text[pos:], quote=False))
    return "".join(out)


def highlight_blocks(body):
    # Hervorgehoben werden Blöcke mit Sprache "pseudo" und Blöcke ohne Sprache, die mit value class, class, enum, trait, extension oder def beginnen
    def repl(m):
        lang, code = m.group(1), html.unescape(m.group(2))
        if lang == "pseudo" or (lang is None and PSEUDO_START.match(code)):
            return f'<pre><code class="language-pseudo">{highlight(code)}</code></pre>'
        return m.group(0)
    return CODE.sub(repl, body)


def doc_files():
    # The Markdown files of the documentation, sorted
    return sorted([*ROOT.glob("*.md"), *DOC_DIR.rglob("*.md")])


def stamp():
    # Changes as soon as a file of the documentation is changed, created or deleted
    return str(hash(tuple((str(p), p.stat().st_mtime_ns) for p in doc_files())))


class Handler(http.server.BaseHTTPRequestHandler):
    def do_GET(self):
        path = self.path.split("?")[0].split("#")[0]
        if path == "/__stamp":
            return self.send(200, "text/plain", stamp())
        if path == "/":
            path = "/README.md"
        file = (ROOT / path.lstrip("/")).resolve()
        if file not in doc_files():
            return self.send(404, "text/plain", "Nicht gefunden")
        md = markdown.Markdown(extensions=["tables", "fenced_code", TocExtension(slugify=slug), "sane_lists"])
        body = highlight_blocks(md.convert(file.read_text(encoding="utf-8")))
        rel = file.relative_to(ROOT).as_posix()
        self.send(200, "text/html", PAGE.format(title=html.escape(rel), path=html.escape(rel), body=body))

    def send(self, code, ctype, text):
        data = text.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", f"{ctype}; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, *args):
        pass


if __name__ == "__main__":
    print(f"Doku: http://{HOST}:{PORT}/")
    http.server.ThreadingHTTPServer((HOST, PORT), Handler).serve_forever()
