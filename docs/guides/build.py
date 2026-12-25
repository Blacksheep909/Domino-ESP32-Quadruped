"""Build the Domino build-guide PDFs from the Markdown sources in src/.

  python build.py            # all documents
  python build.py 02         # only DQ-02

Needs the Python packages `markdown` and `pypdfium2`, and Microsoft Edge or Google Chrome (used
headless to print the HTML to PDF). Figures are SVG, made by
figures/draw_figures.py; run that first if they are missing.

Source conventions (see README.md):
  front matter   ---  docno / title / version / file / date / applies  ---
  [[TODO: text]] an open item: printed as a short "TBD n" mark, listed in "Open items"
  {{fig:name}}   the number of figure figures/name.png ("Fig. 2-3")
  ### Step: ...  a numbered assembly step ("Step 3")
  You need: ...  a paragraph starting "You need:" is the parts line under a step
  > **CAUTION** / > **NOTE**   notes
"""
from __future__ import annotations

import html
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time

import markdown

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "src")
OUT = os.path.join(HERE, "pdf")
HTML_DIR = os.path.join(HERE, "html")

BROWSERS = [
    r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
    r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
    r"C:\Program Files\Google\Chrome\Application\chrome.exe",
    "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
    "/Applications/Microsoft Edge.app/Contents/MacOS/Microsoft Edge",
]


def front_matter(text):
    m = re.match(r"---\n(.*?)\n---\n", text, re.S)
    meta = {}
    for line in m.group(1).splitlines():
        k, _, v = line.partition(":")
        meta[k.strip()] = v.strip()
    return meta, text[m.end():]


def build_html(md_path, pages=()):
    meta, body = front_matter(open(md_path, encoding="utf-8").read())
    num = str(int(meta["docno"].split("-")[-1]))

    # figures: number them in order of first image use
    figs = {}
    for stem in re.findall(r"!\[[^\]]*\]\(\.\./figures/([\w\-]+)\.(?:png|svg)\)", body):
        figs.setdefault(stem, len(figs) + 1)
    body = re.sub(r"\{\{fig:([\w\-]+)\}\}", lambda m: f"Fig. {num}-{figs[m.group(1)]}", body)
    # author source lines are not printed
    body = re.sub(r"(?m)^Ref:.*(?:\n(?!\n).*)*", "", body)

    # TODOs
    todos = []

    def todo(m):
        todos.append(m.group(1).strip())
        return f'<span class="tbd">TBD<sup>{len(todos)}</sup></span>'


    def todo_line(m):
        todos.append(m.group(1).strip())
        return (f'<p class="tbdline"><span class="tbd">TBD<sup>{len(todos)}</sup></span> '
                f'{html.escape(m.group(1).strip())}</p>')

    # a TODO on a line of its own prints as a short open-item line
    body = re.sub(r"(?m)^\[\[TODO:\s*(.*?)\]\]\s*$", todo_line, body, flags=re.S)
    body = re.sub(r"\[\[TODO:\s*(.*?)\]\]", todo, body, flags=re.S)

    md = markdown.Markdown(extensions=["tables", "sane_lists", "attr_list", "toc", "fenced_code"])
    content = md.convert(body)

    # figures -> <figure> with captions
    def figure(m):
        alt, src = html.unescape(m.group(1)), m.group(2)
        stem = os.path.splitext(os.path.basename(src))[0]
        return (f'<figure><img src="{src}" alt="{html.escape(alt)}">'
                f'<figcaption><b>Fig. {num}-{figs[stem]}</b>&nbsp;&nbsp;{html.escape(alt)}</figcaption></figure>')

    content = re.sub(r'<p><img alt="([^"]*)" src="([^"]+)"\s*/?></p>', figure, content)
    content = re.sub(r"<h3 id=\"([^\"]+)\">Step:\s*(.*?)</h3>", r'<h3 class="step" id="\1">\2</h3>', content)
    content = re.sub(r"<p>You need:", r'<p class="need"><strong>You need</strong>', content)
    content = re.sub(r"<blockquote>\s*<p><strong>(CAUTION|WARNING|NOTE)</strong>",
                     lambda m: f'<blockquote class="{m.group(1).lower()}"><p><strong>{m.group(1)}</strong>', content)

    # a "Part | Qty" list is narrow, so the number sits next to the name
    content = re.sub(r'<table>(?=\s*<thead>\s*<tr>\s*<th>Part</th>\s*<th[^>]*>Qty</th>\s*</tr>)', '<table class="parts">', content)

    # cost tables are narrow, so the amounts sit next to the names
    content = re.sub(r'<table>(?=\s*<thead>\s*<tr>\s*<th>[^<]*</th>\s*<th[^>]*>USD</th>)', '<table class="cost">', content)

    # the wire schedule has seven columns and runs over pages
    content = re.sub(r"<table>(?=\s*<thead>\s*<tr>\s*<th[^>]*>No\.</th>\s*<th[^>]*>From</th>)", '<table class="sched">', content)

    # screw stock lists
    content = re.sub(r"<table>(?=\s*<thead>\s*<tr>\s*<th[^>]*>Type</th>\s*<th[^>]*>Size</th>)", '<table class="stock">', content)

    # contents list from h2
    heads = re.findall(r'<h2 id="([^"]+)">(.*?)</h2>', content)
    pages = list(pages) + [""] * len(heads)
    toc = "".join(f'<li><a href="#{i}">{t}</a><span class="pg">{p}</span></li>' for (i, t), p in zip(heads, pages))

    open_items = ""
    if todos:
        rows = "".join(f"<tr><td>{i}</td><td>{html.escape(t)}</td><td></td></tr>"
                       for i, t in enumerate(todos, 1))
        open_items = (f'<h2 class="plain" id="open-items">Open items</h2><p>Values marked TBD in the text. '
                      f'Record them here when they are known.</p><table class="todo-table"><thead><tr><th>TBD</th>'
                      f'<th>Item</th><th>Value</th></tr></thead><tbody>{rows}</tbody></table>')
        toc += '<li class="plain"><a href="#open-items">Open items</a></li>'

    css = open(os.path.join(HERE, "style.css"), encoding="utf-8").read()
    page_css = f"""
@page {{
  @bottom-left {{ content: "{meta['docno']}  {meta['title']}  -  {meta['version']}"; }}
  @bottom-right {{ content: counter(page) " / " counter(pages); }}
}}"""
    art = f'<div class="art"><img src="../figures/{meta["cover"]}{".svg" if os.path.exists(os.path.join(HERE, "figures", meta["cover"] + ".svg")) else ".png"}" alt=""></div>' if meta.get("cover") else ""
    cover = f"""
<section class="cover">
  <div class="brand">DOMINO QUADRUPED</div>
  <div class="docno">{meta['docno']}</div>
  <h1 class="title">{meta['title']}</h1>
  <div class="applies">{meta['applies']}</div>
  {art}
  <div class="meta"><span>{meta['docno']}  {meta['version']}</span><span>{meta['date']}</span></div>
</section>
<section class="toc"><h2>Contents</h2><ol>{toc}</ol></section>
"""
    doc = f"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><title>{meta['docno']} {meta['title']}</title>
<style>{css}{page_css}</style></head>
<body>{cover}<main>{content}{open_items}</main></body></html>"""
    os.makedirs(HTML_DIR, exist_ok=True)
    name = meta["file"]
    out = os.path.join(HTML_DIR, name + ".html")
    open(out, "w", encoding="utf-8").write(doc)
    return out, name, len(todos), len(figs)


def heading_pages(pdf_path, md_path):
    """Page of every chapter, read back from the finished PDF, for the contents list."""
    import pypdfium2
    heads = re.findall(r"(?m)^## (.+)$", open(md_path, encoding="utf-8").read())
    doc = pypdfium2.PdfDocument(pdf_path)
    text = [[" ".join(l.split()) for l in p.get_textpage().get_text_range().splitlines()] for p in doc]
    doc.close()
    out = []
    for n, h in enumerate(heads, 1):
        hit = [i + 1 for i, ls in enumerate(text) if i > 1 and f"{n} {h}" in ls]
        if len(hit) != 1:
            sys.exit(f"{os.path.basename(md_path)}: chapter {n} {h} found on pages {hit}")
        out.append(hit[0])
    return out


def to_pdf(html_path, pdf_path):
    browser = next((b for b in BROWSERS if os.path.exists(b)), None) or shutil.which("msedge") or shutil.which("chrome")
    if not browser:
        sys.exit("No Edge or Chrome found to print the PDF.")
    url = "file:///" + html_path.replace("\\", "/")
    profile = os.path.join(tempfile.gettempdir(), f"domino-guides-browser-profile-{os.path.basename(pdf_path)}")
    if os.path.exists(pdf_path):
        os.remove(pdf_path)
    subprocess.run([browser, "--headless", "--disable-gpu", f"--user-data-dir={profile}", "--no-pdf-header-footer", "--print-to-pdf-no-header",
                    "--allow-file-access-from-files", f"--print-to-pdf={pdf_path}", url],
                   check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=180)
    for _ in range(60):  # the browser can return before the file is closed
        if os.path.exists(pdf_path) and os.path.getsize(pdf_path) > 0:
            break
        time.sleep(1)
    else:
        sys.exit(f"PDF not written: {pdf_path}")


def main():
    only = sys.argv[1:]
    os.makedirs(OUT, exist_ok=True)
    for f in sorted(os.listdir(SRC)):
        if not f.endswith(".md") or (only and not any(f.startswith(o) for o in only)):
            continue
        html_path, name, n_todo, n_fig = build_html(os.path.join(SRC, f))
        pdf = os.path.join(OUT, name + ".pdf")
        to_pdf(html_path, pdf)
        build_html(os.path.join(SRC, f), heading_pages(pdf, os.path.join(SRC, f)))   # second pass: page numbers in the contents
        to_pdf(html_path, pdf)
        print(f"{name}.pdf  figures={n_fig}  open items={n_todo}")
    if not only or "03" in only:
        for n, g in (("Domino-Wiring-Drawing-A2-PCB-V1.2B", "system"),):
            p = os.path.join(HTML_DIR, n + ".html")
            open(p, "w", encoding="utf-8").write('<style>@page{size:420mm 594mm;margin:12mm}body{margin:0;text-align:center}img{width:396mm;max-height:568mm}</style><img src="../figures/' + g + '.svg">')
            to_pdf(p, os.path.join(OUT, n + ".pdf")); print(n + ".pdf")


if __name__ == "__main__":
    main()
