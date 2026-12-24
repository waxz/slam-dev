"""The cookbook as web pages: one .html beside each .md, for GitHub Pages (https://waxz.github.io/slam-dev/cookbook/).

    pip install markdown-it-py
    python docs/cookbook/code/build_html.py            # write the pages; commit them with the text
    python docs/cookbook/code/build_html.py --check    # are they up to date?

The .md files are the source; the pages are never edited. Formulas are drawn by KaTeX in the browser."""
import html
import re
import sys
from pathlib import Path

from markdown_it import MarkdownIt

BOOK = Path(__file__).resolve().parents[1]
ROOT = BOOK.parents[1]
REPO = "https://github.com/waxz/slam-dev"
CHAPTERS = [p.name for p in sorted(BOOK.glob("[0-9][0-9]-*.md"))]
FILES = ["README.md", *CHAPTERS, "MIRROR.md", "READING.md"]


def target(name):
    return "index.html" if name == "README.md" else name[:-3] + ".html"


def slug(text):  # as GitHub makes them
    return re.sub(r"[^\w\- ]", "", html.unescape(re.sub(r"<[^>]+>", "", text)).lower()).strip().replace(" ", "-")


def link(m):
    url = m[1]
    if re.match(r"[a-z]+:|#", url):
        return m[0]
    path, _, part = url.partition("#")
    part = "#" + part if part else ""
    if path in FILES:
        return f'href="{target(path)}{part}"'
    f = (BOOK / path).resolve()
    if f.suffix in (".png", ".jpg", ".svg", ".html"):
        return m[0]
    return f'href="{REPO}/{"tree" if f.is_dir() else "blob"}/main/{f.relative_to(ROOT)}{part}"'  # shown by GitHub


def body(name):
    """The text as HTML, its title, and its sections [(id, title)]."""
    s, keep = (BOOK / name).read_text(), []

    def stash(m):
        keep.append(m[0])
        return f"XMATH{len(keep) - 1}X"
    parts = re.split(r"(```.*?```|`[^`\n]+`)", s, flags=re.S)  # a $ in code is no formula
    s = "".join(p if i % 2 else re.sub(r"\$\$.*?\$\$|\$[^$\n]+\$", stash, p, flags=re.S) for i, p in enumerate(parts))
    h = MarkdownIt("commonmark").enable(["table", "strikethrough"]).render(s)
    sections, seen = [], {}

    def head(m):
        text = re.sub(r"XMATH(\d+)X", lambda q: keep[int(q[1])], m[2])
        i = slug(text)
        seen[i] = seen.get(i, -1) + 1
        i += f"-{seen[i]}" if seen[i] else ""
        if m[1] == "2":
            sections.append((i, m[2]))
        return f'<h{m[1]} id="{i}">{m[2]}</h{m[1]}>'
    h = re.sub(r"<h([1-4])>(.*?)</h\1>", head, h, flags=re.S)
    h = re.sub(r'href="([^"]+)"', link, h)
    h = h.replace("<table>", '<div class="table"><table>').replace("</table>", "</table></div>").replace("<img ", '<img loading="lazy" ')
    h = re.sub(r"<thead>\s*<tr>\s*(<th[^>]*></th>\s*)+</tr>\s*</thead>", "", h)  # tables without a heading row

    def math(text):
        return re.sub(r"XMATH(\d+)X", lambda m: '<span class="math">' + html.escape(keep[int(m[1])], quote=False) + "</span>", text)
    title = re.search(r"^# (.+)$", (BOOK / name).read_text(), re.M)[1]
    return math(h), re.sub(r"[*`$]", "", title), [(i, math(t)) for i, t in sections]


def contents(titles, here):
    """The list of chapters, in the parts of README.md."""
    out = [f'<a href="index.html"{" class=here" if here == "README.md" else ""}>Contents</a>']
    for row in (BOOK / "README.md").read_text().splitlines():
        if m := re.match(r"\| \*\*(\w+)\*\* \| \*\*(.+?)\*\*", row):
            out.append(f"<b>{m[1]} · {m[2]}</b>")
        elif m := re.match(r"\| (\d+) \| \[(.+?)\]\(([\w.-]+)\)", row):
            out.append(f'<a href="{target(m[3])}"{" class=here" if here == m[3] else ""}><i>{m[1]}</i>{html.escape(m[2])}</a>')
    out.append("<b>More</b>")
    for f in ("MIRROR.md", "READING.md"):
        out.append(f'<a href="{target(f)}"{" class=here" if here == f else ""}>{html.escape(titles[f])}</a>')
    return "\n".join(out)


HEAD = """<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>{title}</title>
<!-- made by code/build_html.py from {name}: edit that -->
<link rel="stylesheet" href="book.css">
<link rel="stylesheet" href="https://cdn.jsdelivr.net/npm/katex@0.16.11/dist/katex.min.css">
<script defer src="https://cdn.jsdelivr.net/npm/katex@0.16.11/dist/katex.min.js"></script>
<script defer src="book.js"></script>
</head><body>
<details class="menu"><summary>The SLAM cookbook</summary></details>
<nav class="book" aria-label="Chapters"><p><a href="../index.html">slam-dev</a></p>
{nav}
</nav>
<main>
"""


def page(name, all_pages):
    h, title, sections = all_pages[name]
    titles = {n: p[1] for n, p in all_pages.items()}
    i = FILES.index(name)
    turn = "".join(f'<a class="{c}" href="{target(FILES[j])}"><small>{w}</small>{html.escape(titles[FILES[j]])}</a>'
                   for j, c, w in ((i - 1, "prev", "Previous"), (i + 1, "next", "Next")) if 0 <= j < len(FILES))
    if name in CHAPTERS and len(sections) > 3:
        toc = '<details class="toc"><summary>On this page</summary><ul>' + "".join(f'<li><a href="#{a}">{t}</a></li>' for a, t in sections) + "</ul></details>"
        h = h.replace("</h1>", "</h1>\n" + toc, 1)
    full = title if name == "README.md" else f"{title} · The SLAM cookbook"
    return (HEAD.replace("{title}", html.escape(full)).replace("{name}", name).replace("{nav}", contents(titles, name)) + h
            + f'<nav class="turn" aria-label="Previous and next">{turn}</nav>\n<footer><a href="{REPO}/blob/main/docs/cookbook/{name}">This page on GitHub</a> · text and code: MIT</footer>\n</main></body></html>\n')


def build():
    all_pages = {f: body(f) for f in FILES}
    return {target(f): page(f, all_pages) for f in FILES}


if __name__ == "__main__":
    pages = build()
    if "--check" in sys.argv:
        old = [f for f, s in pages.items() if not (BOOK / f).exists() or (BOOK / f).read_text() != s]
        print("not up to date: " + ", ".join(old) if old else "pages are up to date")
        sys.exit(bool(old))
    for f, s in pages.items():
        (BOOK / f).write_text(s)
    print(f"{len(pages)} pages in {BOOK}")
