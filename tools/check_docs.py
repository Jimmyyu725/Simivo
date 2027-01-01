#!/usr/bin/env python3
"""Check the README language switchers and local documentation links offline."""

from pathlib import Path
import re
from urllib.parse import unquote, urlsplit

ROOT = Path(__file__).resolve().parents[1]
LOCALES = "zh-Hans zh-Hant ja ko fr de es pt-BR it ru ar".split()
PAGES = {ROOT / "README.md", *(ROOT / f"docs/i18n/README.{lang}.md" for lang in LOCALES)}


def local_links(page):
    text = page.read_text(encoding="utf-8")
    if page in PAGES and "# Simivo Engine" not in text.splitlines():
        raise SystemExit(f"Missing title: {page}")
    for href in re.findall(r"\]\(([^)\s]+)\)", text):
        url = urlsplit(href)
        if url.scheme or url.netloc:
            continue
        target = (page.parent / unquote(url.path)).resolve() if url.path else page
        if not target.is_relative_to(ROOT) or not target.exists():
            raise SystemExit(f"Broken link: {page.relative_to(ROOT)} -> {href}")
        if url.fragment and target.suffix == ".md":
            headings = re.findall(r"^#{1,6} (.*)$", target.read_text(encoding="utf-8"), re.MULTILINE)
            anchors = {re.sub(r"[^\w -]", "", h.lower()).replace(" ", "-") for h in headings}
            if unquote(url.fragment) not in anchors:
                raise SystemExit(f"Broken heading: {page.relative_to(ROOT)} -> {href}")
        yield target


def snippets(page):
    # Rustdoc exercises the English snippet; keep every translation in sync.
    return re.findall(r"```(?:rust|sh)\n(.*?)\n```", page.read_text(encoding="utf-8"), re.DOTALL)


def main():
    examples = snippets(ROOT / "README.md")
    for page in sorted(PAGES):
        if not page.is_file():
            raise SystemExit(f"Missing README: {page.relative_to(ROOT)}")
        if not examples or snippets(page) != examples:
            raise SystemExit(f"Check the examples in {page.name} against the English README")
        missing = PAGES - {page} - set(local_links(page))
        if missing:
            raise SystemExit(f"{page.name}: missing {sorted(p.name for p in missing)}")
    for guide in [ROOT / "BEVY.md", *ROOT.glob("docs/*.md")]:
        list(local_links(guide))
    print(f"Verified {len(PAGES)} READMEs, language switchers and local links")


if __name__ == "__main__":
    main()
