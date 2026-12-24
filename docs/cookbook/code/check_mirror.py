"""Is the cookbook still in step with the project? Dead links, missing Mirror sections, project files that are gone."""
import re
import sys
from pathlib import Path

BOOK = Path(__file__).resolve().parents[1]
ROOT = BOOK.parents[1]


def check():
    bad = []
    for f in sorted(BOOK.glob("*.md")):
        s = f.read_text()
        if re.match(r"\d\d-", f.name) and "## Mirror" not in s:
            bad.append(f"{f.name}: no Mirror section")
        prose = re.sub(r"```.*?```", "", s, flags=re.S)
        for link in re.findall(r"\]\(([^)#\s]+)[^)]*\)", prose):
            if not link.startswith("http") and not (f.parent / link).exists():
                bad.append(f"{f.name}: dead link {link}")
        for p in re.findall(r"`((?:lidar3d_slam|lio|vslam|docs|scripts|cpp_frontend|code)/[\w./-]*\w)`", prose):
            if not (ROOT / p).exists() and not (BOOK / p).exists():
                bad.append(f"{f.name}: no such file {p}")
        if s.count("```") % 2 or prose.count("$$") % 2:
            bad.append(f"{f.name}: unbalanced code fence or $$")
        if "@@" in s:
            bad.append(f"{f.name}: unfinished placeholder")
    return bad


if __name__ == "__main__":
    b = check()
    print("\n".join(b) or "cookbook and project are in step")
    sys.exit(bool(b))
