#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Build the documentation site from the Markdown files and the scoreboard.

usage: python site/build.py OUTPUT_DIR
"""
import html
import json
import os
from pathlib import Path
import re
import shutil
import sys
from urllib.parse import urlsplit

from markdown_it import MarkdownIt

ROOT = Path(__file__).resolve().parents[1]
SITE = ROOT / "site"
REPO = "https://github.com/asmit203/WEAVE"
BASE = "https://asmit203.github.io/WEAVE/"
VIEWER = ("https://gds-viewer.tinytapeout.com/?pdk=ihp-sg13cmos5l&model="
          "https%3A%2F%2Fasmit203.github.io%2FWEAVE%2Ftinytapeout.oas")
# output, source, navigation label, description
PAGES = [
    ("guide", "docs/info.md", "Guide", "How WEAVE works, how to add a protocol and how to bring up a board."),
    ("faults", "docs/fault_injection.md", "Fault injection", "The fault types, how to trigger them and how campaigns are checked."),
    ("recipes", "docs/factory.md", "Write a recipe", "Add a protocol to WEAVE with one YAML file."),
    ("uart", "docs/uart.md", "UART", "Formats, FIFO words and checks for the UART recipes."),
    ("architecture", "docs/architecture.md", "Architecture", "Design decisions, block areas and layout results."),
    ("verification", "docs/verification.md", "Verification", "What was checked, what failed and how to reproduce it."),
    ("gates", "docs/gl_scenarios.md", "Gate-level results", "Every gate-level scenario on the submitted netlist."),
    ("catalogue", "PROTOCOLS.md", "Protocol catalogue", "The counting rule and the status of every catalogue entry."),
    ("ai", "docs/ai_usage.md", "AI usage", "What the author decided, what AI agents did and how it was checked."),
]
MENU = [("index", "Overview"), ("protocols", "Protocols"), *((out, label) for out, _, label, _ in PAGES)]
BY_SOURCE = {source: out for out, source, _, _ in PAGES} | {"README.md": "index", "docs/scoreboard.md": "protocols"}


def slug(text):
    text = re.sub(r"[^\w\- ]", "", html.unescape(re.sub(r"<[^>]+>", "", text)).strip().lower())
    return text.replace(" ", "-")


def link(source, href):
    parts = urlsplit(href)
    if parts.scheme or href.startswith("#"):
        return href
    target = (ROOT / source).parent.joinpath(parts.path).resolve()
    if not target.exists():
        raise SystemExit(f"{source}: broken link {href}")
    path = target.relative_to(ROOT).as_posix()
    fragment = f"#{parts.fragment}" if parts.fragment else ""
    if path in BY_SOURCE:
        return f"{BY_SOURCE[path]}.html{fragment}"
    return f"{REPO}/{'tree' if target.is_dir() else 'blob'}/main/{path}{fragment}"


def render(source):
    body = MarkdownIt("commonmark").enable("table").render((ROOT / source).read_text(encoding="utf-8"))
    body = re.sub(r"<!--.*?-->", "", body, flags=re.S)
    body = re.sub(r'href="([^"]*)"', lambda m: f'href="{html.escape(link(source, html.unescape(m[1])))}"', body)
    seen, sections = {}, []

    def heading(match):
        level, text = match[1], match[2]
        name = slug(text)
        count = seen[name] = seen.get(name, -1) + 1
        name += f"-{count}" if count else ""
        if level == "2":
            sections.append((name, re.sub(r"<[^>]+>", "", text)))
        return f'<h{level} id="{name}">{text}</h{level}>'

    body = re.sub(r"<h([1-6])>(.*?)</h\1>", heading, body)
    body = body.replace("<table>", '<div class="scroll" tabindex="0"><table>').replace("</table>", "</table></div>")
    if len(sections) > 2:
        links = "".join(f'<li><a href="#{name}">{text}</a></li>' for name, text in sections)
        body = body.replace("</h1>", f'</h1><nav class="toc" aria-label="On this page"><ul>{links}</ul></nav>', 1)
    return body


def page(out, title, description, body, script=""):
    menu = "".join(f'<li><a href="{name}.html"{" aria-current=page" if name == out else ""}>{label}</a></li>'
                   for name, label in MENU)
    url = BASE + ("" if out == "index" else f"{out}.html")
    return f"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>{html.escape(title)}</title>
<meta name="theme-color" content="#f7f9f8">
<meta name="description" content="{html.escape(description)}">
<link rel="canonical" href="{url}">
<meta property="og:title" content="{html.escape(title)}">
<meta property="og:description" content="{html.escape(description)}">
<meta property="og:type" content="website">
<meta property="og:url" content="{url}">
<meta property="og:image" content="{BASE}media/share.jpg">
<meta name="twitter:card" content="summary_large_image">
<link rel="preconnect" href="https://fonts.gstatic.com" crossorigin>
<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=Host+Grotesk:wght@400..700&display=swap">
<link rel="stylesheet" href="style.css">
</head>
<body class="{'home' if out == 'index' else 'inner'}">
<a class="skip" href="#main">Skip to content</a>
<header class="top"><p class="crumb"><a href="https://asmit.pro/">Asmit Ganguly</a><span aria-hidden="true">/</span><a class="logo" href="index.html">WEAVE</a></p>
<div class="out"><a href="{VIEWER}">3D layout</a><a href="{REPO}">GitHub</a></div></header>
<nav class="menu" aria-label="Documentation"><ul>{menu}</ul></nav>
<main id="main" tabindex="-1">{body}</main>
<footer><p>WEAVE by <a href="https://asmit.pro/">Asmit Ganguly</a>. Apache-2.0. Designed for the Jane Street ASIC competition and laid out for Tiny Tapeout. The chip has not been manufactured.</p></footer>
<script>{{const m=document.querySelector('.menu'),a=m.querySelector('[aria-current]');m.scrollLeft=a.offsetLeft-m.clientWidth/2+a.offsetWidth/2}}</script>
{script}</body>
</html>
"""


def protocols(board):
    rows = []
    for entry in board["protocols"]:
        for item in entry["profiles"]:
            levels = "".join(
                f'<td class="{ {"PASS": "ok", "FAIL": "bad"}.get(status, "none") }">{ {"PASS": "Pass", "FAIL": "Fail"}.get(status, "–") }</td>'
                for status in (item["evidence"][level]["status"] for level in ("L1", "L2", "L3", "L4")))
            name, family = html.escape(entry["name"]), html.escape(entry["family"])
            speeds = html.escape(", ".join(item["speeds"] or []))
            roles = html.escape(", ".join(item["roles"] or []))
            rows.append(f'<tr data-family="{family}"><th scope="row">{name}<a href="{REPO}/blob/main/protocols/{item["yaml"]}.yaml">'
                        f'{item["yaml"]}.yaml</a></th><td>{roles}</td><td>{speeds}</td>{levels}</tr>')
    options = "".join(f"<option>{html.escape(name)}</option>" for name, count in board["families"].items() if count)
    body = f"""<h1>Protocols</h1>
<p class="lead">WEAVE counts {board['counted_total']} standards against a target of {board['target']}. The table lists every recipe, so roles and variants of one standard get their own row.</p>
<p>L1 is the Python model of the chip, L2 the Verilog, L3 the routed gates with unknown power-up values, and L4 the fault profiles. A failed L3 is an unknown value at a pin, <a href="verification.html#routed-gate-simulation">explained here</a>. The <a href="catalogue.html#counting-rule-we-publish-this-in-the-write-up-so-the-count-can-be-trusted">counting rule</a> decides what counts.</p>
<form class="filter" onsubmit="return false"><label for="q">Search</label><input id="q" type="search" placeholder="CAN, 1-Wire, sensor…" autocomplete="off">
<label for="f">Family</label><select id="f"><option value="">All families</option>{options}</select><output id="n" for="q f">{len(rows)} recipes</output></form>
<div class="scroll" tabindex="0"><table class="board"><thead><tr><th>Protocol</th><th>Roles</th><th>Speeds tested</th><th>L1</th><th>L2</th><th>L3</th><th>L4</th></tr></thead><tbody>{''.join(rows)}</tbody></table></div>"""
    script = """<script>{
const q=document.getElementById('q'),f=document.getElementById('f'),n=document.getElementById('n'),rows=[...document.querySelectorAll('.board tbody tr')];
const go=()=>{const s=q.value.trim().toLowerCase();let c=0;for(const r of rows){const ok=(!f.value||r.dataset.family===f.value)&&r.textContent.toLowerCase().includes(s);r.hidden=!ok;c+=ok}n.textContent=c===1?'1 recipe':c+' recipes'};
q.addEventListener('input',go);f.addEventListener('change',go);go();
}</script>
"""
    return body, script


def main():
    out = Path(sys.argv[1]).resolve()
    out.mkdir(parents=True, exist_ok=True)
    board = json.loads((ROOT / "docs/scoreboard.json").read_text(encoding="utf-8"))
    report = (ROOT / "docs/gl_scenarios.md").read_text(encoding="utf-8")
    total, passed, failed, pending = re.search(
        r"Raw gate: (\d+) scenarios, (\d+) passed, (\d+) failed, 0 skipped, (\d+) without XML", report).groups()
    cards = "".join(f'<li><a href="{name}.html">{label}</a><p>{text}</p></li>' for name, _, label, text in PAGES)
    home = (SITE / "home.html").read_text(encoding="utf-8")
    values = {"counted": board["counted_total"], "target": board["target"], "total": total, "passed": passed, "failed": failed,
              "pending": f" {pending} long scenarios are still running." if pending != "0" else "",
              "cards": cards, "viewer": VIEWER, "repo": REPO}
    home = re.sub(r"\{\{(\w+)\}\}", lambda m: str(values[m[1]]), home)
    pages = {"index": page("index", "WEAVE, the chip that attacks the bus",
                           "A reprogrammable protocol emulator and hardware fault injector on a Tiny Tapeout ASIC. "
                           f"{board['counted_total']} protocols, each loaded from one YAML file.", home)}
    pages["protocols"] = page("protocols", "WEAVE protocols", "Search every protocol recipe and its test results.", *protocols(board))
    for name, source, label, text in PAGES:
        pages[name] = page(name, f"{label} | WEAVE", text, f"<article>{render(source)}</article>")
    for name, text in pages.items():
        (out / f"{name}.html").write_text(text, encoding="utf-8", newline="\n")
    shutil.copy2(SITE / "style.css", out)
    shutil.copytree(SITE / "media", out / "media", dirs_exist_ok=True)
    ids = {name: set(re.findall(r'\bid="([^"]+)"', text)) for name, text in pages.items()}
    broken = []
    for name, text in pages.items():
        for href in re.findall(r'(?:href|src|srcset)="([^"]+)"', text):
            parts = urlsplit(html.unescape(href))
            if parts.scheme:
                continue
            target = Path(parts.path).stem if parts.path.endswith(".html") else name
            if (parts.path and not (out / parts.path).exists()) or (parts.fragment and parts.fragment not in ids.get(target, ())):
                broken.append(f"{name}: {href}")
    if broken:
        raise SystemExit("Broken links:\n" + "\n".join(broken))
    print(f"{len(pages)} pages in {os.path.relpath(out)}")


if __name__ == "__main__":
    main()
