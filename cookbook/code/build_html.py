"""One HTML file with the whole cookbook (needs `pip install markdown`; formulas are drawn by KaTeX from a CDN).

    python code/build_html.py OUT.html"""
import base64
import html
import re
import sys
from pathlib import Path

import markdown

BOOK = Path(__file__).resolve().parents[1]
FILES = ["README.md"] + [p.name for p in sorted(BOOK.glob("[0-9][0-9]-*.md"))] + ["MIRROR.md", "READING.md"]


def page(name):
    s, keep = (BOOK / name).read_text(), []

    def stash(m):
        keep.append(m.group(0))
        return f"MATHx{len(keep) - 1}x"
    s = re.sub(r"```.*?```|`[^`\n]+`", stash, s, flags=re.S)  # code first: a $ inside it is no formula
    code = len(keep)
    s = re.sub(r"\$\$.*?\$\$|\$[^$\n]+\$", stash, s, flags=re.S)
    s = re.sub(r"MATHx(\d+)x", lambda m: keep[int(m[1])] if int(m[1]) < code else m[0], s)
    h = markdown.markdown(s, extensions=["tables", "fenced_code", "sane_lists"])
    h = re.sub(r"MATHx(\d+)x", lambda m: html.escape(keep[int(m[1])], quote=False), h)
    h = re.sub(r'href="([\w.-]+\.md)(#[^"]*)?"', lambda m: f'href="#{m[1]}"' if m[1] in FILES else m[0], h)

    def img(m):
        f = BOOK / m[1]
        return f'src="data:image/png;base64,{base64.b64encode(f.read_bytes()).decode()}"' if f.exists() else m[0]
    return f'<section id="{name}">{re.sub(chr(115) + "rc=\"([^\"]+)\"", img, h)}</section>'


HEAD = """<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>The SLAM cookbook</title>
<link rel="stylesheet" href="https://cdn.jsdelivr.net/npm/katex@0.16.11/dist/katex.min.css">
<script defer src="https://cdn.jsdelivr.net/npm/katex@0.16.11/dist/katex.min.js"></script>
<script defer src="https://cdn.jsdelivr.net/npm/katex@0.16.11/dist/contrib/auto-render.min.js"
 onload="renderMathInElement(document.body,{delimiters:[{left:'$$',right:'$$',display:true},{left:'$',right:'$',display:false}],throwOnError:false});document.body.dataset.done=1"></script>
<style>:root{--b:#fff;--t:#1c2024;--m:#5b6570;--l:#e3e6ea;--c:#f5f6f8;--a:#1a5fb4}
@media(prefers-color-scheme:dark){:root{--b:#15181c;--t:#e3e6ea;--m:#9aa4af;--l:#30363d;--c:#1e2329;--a:#7ab7ff}}
body{margin:0 auto;max-width:50rem;padding:1rem;background:var(--b);color:var(--t);font:17px/1.6 system-ui,sans-serif}
a{color:var(--a)}section{border-top:1px solid var(--l);padding:2rem 0}h1{line-height:1.2}h2{margin-top:2rem}
table{border-collapse:collapse;display:block;overflow-x:auto;font-size:.92em}td,th{border-bottom:1px solid var(--l);padding:.35rem .7rem;text-align:left;vertical-align:top}
pre{background:var(--c);padding:.8rem;overflow-x:auto;font-size:.85em}code{background:var(--c);padding:.1em .3em;border-radius:3px}pre code{padding:0}
img{max-width:100%;background:#fff}.katex-display{overflow-x:auto;overflow-y:hidden;padding:.3rem 0}em{color:var(--m)}strong em,em strong{color:inherit}</style></head><body>"""

if __name__ == "__main__":
    out = Path(sys.argv[1] if len(sys.argv) > 1 else "slam_cookbook.html")
    out.write_text(HEAD + "\n".join(page(f) for f in FILES) + "</body></html>")
    print(out, f"{out.stat().st_size / 1e6:.1f} MB")
