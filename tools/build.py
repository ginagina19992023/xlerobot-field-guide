#!/usr/bin/env python3
"""Build SCRIPTS.md and docs/index.html from README.md and scripts/catalog.json.

    python tools/build.py

Standard library only, so anyone can rebuild after editing the guide or the catalog.
README.md and scripts/catalog.json are the sources; never edit the two outputs by hand.
"""
from __future__ import annotations

import html
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPO_URL = "https://github.com/ginagina19992023/xlerobot-field-guide"
BLOB = f"{REPO_URL}/blob/main"


# --------------------------------------------------------------------------- markdown


def slug(text: str) -> str:
    """GitHub's heading anchor rule, close enough for this document."""
    s = re.sub(r"<[^>]+>", "", text).strip().lower()
    s = re.sub(r"[^\w\- ]", "", s)
    return s.replace(" ", "-")


SCRIPT_NAMES: set[str] = set()


def _link_target(url: str) -> str:
    if url.startswith("#"):
        return "#/guide/" + url[1:]
    if re.match(r"^[a-z]+:", url):
        return url
    if url.startswith("SCRIPTS.md"):
        return "#/scripts"
    return f"{BLOB}/{url}"


def inline(text: str) -> str:
    codes: list[str] = []

    def keep_code(m: re.Match) -> str:
        raw = m.group(1)
        first = raw.split()[0] if raw.split() else raw
        body = f"<code translate=\"no\">{html.escape(raw)}</code>"
        if first in SCRIPT_NAMES:
            body = f'<a class="scriptref" href="#/scripts/{first}">{body}</a>'
        codes.append(body)
        return f"\x00{len(codes) - 1}\x00"

    text = re.sub(r"`([^`]+)`", keep_code, text)
    text = html.escape(text, quote=False)

    def link(m: re.Match) -> str:
        label, url = m.group(1), html.unescape(m.group(2))
        target = _link_target(url)
        ext = ' target="_blank" rel="noopener"' if target.startswith("http") else ""
        return f'<a href="{html.escape(target)}"{ext}>{label}</a>'

    text = re.sub(r"\[([^\]]+)\]\(([^)\s]+)\)", link, text)
    text = re.sub(r"(?<![\w\x00])<(https?://[^>\s]+)>", lambda m: f'<a href="{m.group(1)}" target="_blank" rel="noopener">{m.group(1)}</a>', text)
    text = re.sub(r"\*\*(.+?)\*\*", r"<strong>\1</strong>", text)
    text = re.sub(r"(?<![\w*])\*(?!\s)(.+?)(?<!\s)\*(?![\w*])", r"<em>\1</em>", text)
    return re.sub(r"\x00(\d+)\x00", lambda m: codes[int(m.group(1))], text)


LIST_RE = re.compile(r"^(\s*)([-*]|\d+\.)\s+(.*)$")


def render(md: str) -> str:
    lines = md.split("\n")
    out: list[str] = []
    i = 0
    while i < len(lines):
        line = lines[i]
        s = line.strip()
        if not s:
            i += 1
            continue
        if s.startswith("```"):
            lang = s[3:].strip()
            indent = len(line) - len(line.lstrip())
            body = []
            i += 1
            while i < len(lines) and not lines[i].strip().startswith("```"):
                body.append(lines[i][indent:] if lines[i][:indent].strip() == "" else lines[i])
                i += 1
            i += 1
            out.append(f'<pre class="code" translate="no" data-lang="{html.escape(lang)}"><code>{html.escape(chr(10).join(body))}</code></pre>')
            continue
        m = re.match(r"^(#{1,6})\s+(.*)$", s)
        if m:
            level, title = len(m.group(1)), m.group(2)
            out.append(f'<h{level} id="{slug(title)}">{inline(title)}</h{level}>')
            i += 1
            continue
        if s == "---":
            out.append("<hr>")
            i += 1
            continue
        if s.startswith("|"):
            rows = []
            while i < len(lines) and lines[i].strip().startswith("|"):
                rows.append(lines[i].strip())
                i += 1
            cells = [[c.strip() for c in r.strip("|").split("|")] for r in rows]
            head, body = cells[0], [r for r in cells[1:] if not all(re.fullmatch(r":?-+:?", c) for c in r)]
            t = ["<div class=\"tablewrap\"><table><thead><tr>"]
            t += [f"<th>{inline(c)}</th>" for c in head]
            t.append("</tr></thead><tbody>")
            for r in body:
                t.append("<tr>" + "".join(f"<td>{inline(c)}</td>" for c in r) + "</tr>")
            t.append("</tbody></table></div>")
            out.append("".join(t))
            continue
        if s.startswith(">"):
            quote = []
            while i < len(lines) and lines[i].strip().startswith(">"):
                quote.append(re.sub(r"^\s*>\s?", "", lines[i]))
                i += 1
            out.append(f"<blockquote>{render(chr(10).join(quote))}</blockquote>")
            continue
        lm = LIST_RE.match(line)
        if lm:
            base = len(lm.group(1))
            ordered = lm.group(2)[0].isdigit()
            items: list[list[str]] = []
            while i < len(lines):
                cur = lines[i]
                cm = LIST_RE.match(cur)
                if cm and len(cm.group(1)) == base:
                    items.append([cm.group(3)])
                    i += 1
                    continue
                if not cur.strip():
                    nxt = next((l for l in lines[i + 1:] if l.strip()), "")
                    if len(nxt) - len(nxt.lstrip()) > base:
                        items[-1].append("")
                        i += 1
                        continue
                    break
                if len(cur) - len(cur.lstrip()) > base:
                    items[-1].append(cur)
                    i += 1
                    continue
                break
            tag = "ol" if ordered else "ul"
            parts = [f"<{tag}>"]
            for it in items:
                first, rest = it[0], it[1:]
                check = re.match(r"^\[( |x)\]\s+(.*)$", first)
                if check:
                    first = check.group(2)
                ind = min((len(l) - len(l.lstrip()) for l in rest if l.strip()), default=0)
                rest_md = "\n".join(l[ind:] for l in rest)
                # continuation lines that belong to the first paragraph
                para = [first]
                rest_lines = rest_md.split("\n")
                while rest_lines and rest_lines[0].strip() and not LIST_RE.match(rest_lines[0]) and not rest_lines[0].strip().startswith("```"):
                    para.append(rest_lines.pop(0).strip())
                inner = inline(" ".join(para))
                if check:
                    inner = f'<span class="box">☐</span> {inner}'
                tail = render("\n".join(rest_lines)) if any(l.strip() for l in rest_lines) else ""
                parts.append(f"<li>{inner}{tail}</li>")
            parts.append(f"</{tag}>")
            out.append("".join(parts))
            continue
        para = []
        while i < len(lines) and lines[i].strip() and not re.match(r"^\s*(#{1,6}\s|```|\||>|---$)", lines[i]) and not LIST_RE.match(lines[i]):
            para.append(lines[i].strip())
            i += 1
        out.append(f"<p>{inline(' '.join(para))}</p>")
    return "\n".join(out)


# --------------------------------------------------------------------------- data


def section_of(heading: str) -> str:
    m = re.match(r"^(\d+(?:\.\d+)?)\.?\s", heading)
    return m.group(1) if m else ""


def parse_readme(md: str) -> dict:
    lines = md.split("\n")
    headings = []
    for l in lines:
        m = re.match(r"^(##|###)\s+(.*)$", l)
        if m:
            headings.append({"level": len(m.group(1)), "title": m.group(2), "id": slug(m.group(2)), "num": section_of(m.group(2))})
    top = {h["num"]: h["title"] for h in headings if h["level"] == 2 and h["num"]}

    # symptom table: | symptom | cause | [§x](#anchor) |
    symptoms = []
    for l in lines:
        m = re.match(r"^\|\s*(.+?)\s*\|\s*(.+?)\s*\|\s*\[§([\d.]+)\]\(#([^)]+)\)\s*\|$", l)
        if m:
            num = m.group(3)
            area = top.get(num.split(".")[0], "")
            symptoms.append({
                "symptom": m.group(1), "cause": m.group(2), "section": num, "anchor": m.group(4),
                "area": re.sub(r"^\d+\.\s*", "", area),
            })

    # the twelve rules: numbered list in section 1
    rules = []
    in_rules = False
    for l in lines:
        if l.startswith("## ") and "twelve rules" in l.lower():
            in_rules = True
            continue
        if in_rules and (l.startswith("## ") or l.startswith("# ")):
            break
        if in_rules:
            m = re.match(r"^\d+\.\s+(.*)$", l)
            if m:
                rules.append(m.group(1))
            elif rules and l.startswith("   ") and l.strip():
                rules[-1] += " " + l.strip()
    rules = [inline(r) for r in rules]

    # checklists: bold title followed by "- [ ]" items, in section 16
    checklists = []
    in_sec = False
    for l in lines:
        if l.startswith("## ") and "checklists" in l.lower():
            in_sec = True
            continue
        if in_sec and (l.startswith("## ") or l.startswith("# ")):
            break
        if not in_sec:
            continue
        m = re.match(r"^\*\*(.+)\*\*$", l.strip())
        if m:
            checklists.append({"title": m.group(1), "items": []})
            continue
        m = re.match(r"^- \[ \]\s+(.*)$", l)
        if m and checklists:
            checklists[-1]["items"].append(inline(m.group(1)))

    # plain-text index of each section, for search
    sections = []
    cur = None
    for l in lines:
        m = re.match(r"^(##|###)\s+(.*)$", l)
        if m:
            cur = {"title": m.group(2), "id": slug(m.group(2)), "text": ""}
            sections.append(cur)
        elif cur is not None:
            cur["text"] += " " + re.sub(r"[`*|#>\[\]]|\(#[^)]*\)", " ", l)
    for s in sections:
        s["text"] = re.sub(r"\s+", " ", s["text"]).strip()

    return {"headings": headings, "symptoms": symptoms, "rules": rules, "checklists": checklists,
            "sections": sections, "stages": parse_stages(lines, symptoms)}


def _para_after(block: list[str], label: str) -> str:
    """The paragraph that starts with a bold label such as **Goal.**, label removed."""
    for i, l in enumerate(block):
        if l.startswith(label):
            para = [l[len(label):].strip()]
            for nxt in block[i + 1:]:
                if not nxt.strip() or LIST_RE.match(nxt) or nxt.startswith("#"):
                    break
                para.append(nxt.strip())
            return inline(" ".join(para))
    return ""


def parse_stages(lines: list[str], symptoms: list[dict]) -> list[dict]:
    """Part II of the guide: one entry per '## N. Stage K — Title' section."""
    stages = []
    starts = [i for i, l in enumerate(lines) if re.match(r"^## \d+\.\s+Stage \d+ — ", l)]
    for i in starts:
        title = lines[i][3:]
        m = re.match(r"^(\d+)\.\s+Stage (\d+) — (.+)$", title)
        end = next((j for j in range(i + 1, len(lines)) if re.match(r"^#{1,2} ", lines[j])), len(lines))
        block = lines[i + 1:end]
        steps, in_steps = [], False
        for l in block:
            if l.startswith("**Steps.**"):
                in_steps = True
                continue
            if not in_steps:
                continue
            sm = re.match(r"^\d+\.\s+(.*)$", l)
            if sm:
                steps.append(sm.group(1))
            elif steps and l.startswith("   ") and l.strip():
                steps[-1] += " " + l.strip()
            elif steps and l.strip() and not l.startswith(" "):
                break
        sec = m.group(1)
        stages.append({
            "section": sec, "stage": m.group(2), "title": m.group(3), "id": slug(title),
            "goal": _para_after(block, "**Goal.**"),
            "dashboard": _para_after(block, "**On the dashboard:**"),
            "done": _para_after(block, "**Done when.**"),
            "steps": [inline(x) for x in steps],
            "problems": [{"title": re.sub(r"^\d+\.\d+\s+", "", l[4:]), "num": section_of(l[4:]), "id": slug(l[4:])}
                         for l in block if l.startswith("### ")],
            "symptoms": sum(1 for x in symptoms if x["section"].split(".")[0] == sec),
            "area": re.sub(r"^\d+\.\s*", "", title),
        })
    return stages


def check_links(md: str, ids: set[str]) -> None:
    bad = sorted({a for a in re.findall(r"\]\(#([^)]+)\)", md) if a not in ids})
    if bad:
        raise SystemExit("README.md links to anchors that do not exist: " + ", ".join(bad))


# --------------------------------------------------------------------------- SCRIPTS.md


TOUCH_LABEL = {"offline": "No hardware", "reads": "Reads only", "moves": "Moves the robot", "eeprom": "Writes EEPROM", "root": "Needs sudo"}


def scripts_md(cat: dict, guide_ids: dict) -> str:
    out = [
        "# Scripts",
        "",
        "> Tools from a real XLeRobot build, copied as they ran on that rig. They are short and",
        "> commented, but **they are not a package**: paths, servo IDs and dataset names are ours.",
        "> Each entry lists what to change under *Adapt before use*. Read a script before you run it.",
        ">",
        "> This page is generated from [`scripts/catalog.json`](scripts/catalog.json) by",
        "> `python tools/build.py`. Edit the JSON, not this file.",
        "",
        "## What \"touches\" means",
        "",
        "| Level | Meaning |",
        "|---|---|",
    ]
    for k, v in cat["touch_levels"].items():
        out.append(f"| **{TOUCH_LABEL[k]}** | {v} |")
    out += ["", "## Setup", "", "Most scripts expect the environment described in the guide's",
            "[Stage 1 — Set up the Jetson software](README.md#5-stage-1--set-up-the-jetson-software) section:",
            "a conda env with LeRobot installed with the `feetech` and `dataset` extras, the XLeRobot",
            "source tree at `~/XLeRobot`, and calibration files in the Hugging Face cache. Run them from",
            "the `scripts/` folder so they can import each other.", "", "## Index", ""]
    for c in cat["categories"]:
        out.append(f"**{c['title']}**  ")
        rows = [s for s in cat["scripts"] if s["category"] == c["id"]]
        out.append(" · ".join(f"[`{s['file']}`](#{slug(s['file'])})" for s in rows))
        out.append("")
    for c in cat["categories"]:
        out += ["---", "", f"## {c['title']}", "", c["blurb"], ""]
        for s in [s for s in cat["scripts"] if s["category"] == c["id"]]:
            out += [f"### {s['file']}", ""]
            out.append(f"**Touches:** {TOUCH_LABEL[s['touch']]} · **Source:** [`scripts/{s['file']}`](scripts/{s['file']})")
            out += ["", s["purpose"], "", f"**Why it exists.** {s['why']}", "", "```bash" if not s["usage"][0].startswith(("from ", "import ", "guard")) else "```python"]
            out += s["usage"]
            out += ["```", ""]
            if s.get("exit"):
                out += [f"**Exit code.** {s['exit']}", ""]
            if s.get("safety"):
                out += [f"**Safety.** {s['safety']}", ""]
            if s.get("depends"):
                out += ["**Needs:** " + ", ".join(f"[`{d}`](#{slug(d)})" for d in s["depends"]), ""]
            if s.get("adapt"):
                out += ["**Adapt before use:**", ""] + [f"- {a}" for a in s["adapt"]] + [""]
            if s.get("guide"):
                links = [f"[§{g}](README.md#{guide_ids[g]})" for g in s["guide"] if g in guide_ids]
                out += ["**In the guide:** " + " · ".join(links), ""]
    return "\n".join(out).rstrip() + "\n"


# --------------------------------------------------------------------------- main


def main() -> None:
    readme = (ROOT / "README.md").read_text()
    cat = json.loads((ROOT / "scripts" / "catalog.json").read_text())
    SCRIPT_NAMES.update(s["file"] for s in cat["scripts"])

    for s in cat["scripts"]:
        if not (ROOT / "scripts" / s["file"]).exists():
            raise SystemExit(f"catalog lists {s['file']} but scripts/{s['file']} does not exist")

    data = parse_readme(readme)
    all_ids = {slug(re.sub(r"^#+\s+", "", l)) for l in readme.split("\n") if re.match(r"^#{1,6}\s", l)}
    check_links(readme, all_ids)
    guide_ids = {h["num"]: h["id"] for h in data["headings"] if h["num"]}
    for s in cat["scripts"]:
        missing = [g for g in s.get("guide", []) if g not in guide_ids]
        if missing:
            raise SystemExit(f"{s['file']}: guide section(s) {missing} not found in README.md")
        s["guide_links"] = [{"num": g, "id": guide_ids[g]} for g in s.get("guide", [])]
        s["url"] = f"{BLOB}/scripts/{s['file']}"

    (ROOT / "SCRIPTS.md").write_text(scripts_md(cat, guide_ids))

    payload = {
        "repo": REPO_URL,
        "symptoms": [dict(x, symptom_html=inline(x["symptom"]), cause_html=inline(x["cause"])) for x in data["symptoms"]],
        "rules": data["rules"],
        "checklists": data["checklists"],
        "stages": data["stages"],
        "sections": data["sections"],
        "toc": [h for h in data["headings"] if h["level"] == 2],
        "guide_html": render(readme.split("\n", 1)[1]),   # everything below the title
        "categories": cat["categories"],
        "touch_levels": cat["touch_levels"],
        "touch_labels": TOUCH_LABEL,
        "scripts": cat["scripts"],
    }
    # example photos for step cards
    imgs = json.loads((ROOT / "tools" / "step_images.json").read_text())["images"]
    plain = lambda h: re.sub(r"\s+", " ", html.unescape(re.sub(r"<[^>]+>", "", h))).strip()
    for im in imgs:
        if not (ROOT / "docs" / im["src"]).exists():
            raise SystemExit(f"step_images.json: docs/{im['src']} does not exist")
        st = next((x for x in data["stages"] if x["stage"] == im["stage"]), None)
        idx = next((i for i, t in enumerate(st["steps"]) if plain(t).startswith(im["match"])), None) if st else None
        if idx is None:
            raise SystemExit(f"step_images.json: no step in stage {im['stage']} starts with {im['match']!r}")
        st.setdefault("images", {}).setdefault(str(idx), []).append({"src": im["src"], "caption": im["caption"]})
    blob = json.dumps(payload, ensure_ascii=False).replace("</", "<\\/")
    template = (ROOT / "tools" / "dashboard.html").read_text()
    if "/*__DATA__*/null" not in template:
        raise SystemExit("tools/dashboard.html has no /*__DATA__*/null placeholder")
    (ROOT / "docs").mkdir(exist_ok=True)
    (ROOT / "docs" / "index.html").write_text(template.replace("/*__DATA__*/null", blob))
    print(f"SCRIPTS.md: {len(cat['scripts'])} scripts · docs/index.html: "
          f"{len(data['symptoms'])} symptoms, {len(data['rules'])} rules, "
          f"{sum(len(c['items']) for c in data['checklists'])} checklist items, {len(data['stages'])} stages, "
          f"{len(data['sections'])} sections")


if __name__ == "__main__":
    main()
