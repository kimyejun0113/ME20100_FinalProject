"""Turn REPORT.md into REPORT.pdf.

Markdown -> HTML (python-markdown) -> PDF (headless Chrome or Edge, which are
on most computers). Needs `pip install markdown latex2mathml`; it is a documentation tool,
not part of the program, so it is not in requirements.txt.

    python scripts/make_report_pdf.py
"""

from __future__ import annotations

import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import re

import markdown
from latex2mathml.converter import convert as latex_to_mathml

ROOT = Path(__file__).resolve().parents[1]

CSS = """
@page { size: A4; margin: 20mm 20mm 18mm 20mm; }
body { font-family: Arial, "Malgun Gothic", "Apple SD Gothic Neo", "Noto Sans KR", sans-serif;
       font-size: 10pt; line-height: 1.62; color: #111; text-align: justify; word-break: keep-all; }
p.title { text-align: center; font-size: 15pt; margin: 0 0 4pt 0; }
p.subtitle { text-align: center; font-size: 11pt; margin: 0 0 2pt 0; line-height: 1.45; }
p.subtitle span { font-size: 9.5pt; color: #444; }
p.author { text-align: right; font-size: 10pt; margin: 8pt 0 14pt 0; }
p.links { text-align: right; text-indent: 0; font-size: 8pt; color: #555; margin: 0 0 12pt 0; }
h2 { font-size: 11.5pt; font-weight: 600; margin: 18pt 0 6pt 0; }
h2, h3 { page-break-after: avoid; }
h3 { font-size: 10pt; font-weight: 600; margin: 11pt 0 4pt 0; }
p { margin: 4pt 0; text-indent: 0.6em; }
p.eq { text-align: center; text-indent: 0; margin: 6pt 0; }
p.cap { text-align: center; text-indent: 0; font-size: 9pt; margin: 3pt 0 12pt 0; }
p.fig { text-align: center; text-indent: 0; margin: 8pt 0 0 0; }
p.fig img { display: inline-block; }
p.foot { text-indent: 0; font-size: 8.6pt; color: #444; margin-top: 14pt; border-top: 1px solid #bbb; padding-top: 5pt; }
table { border-collapse: collapse; margin: 6pt auto 0 auto; width: 100%; font-size: 8.8pt; line-height: 1.42;
        text-align: center; page-break-inside: avoid; }
th, td { border: 1px solid #000; padding: 3.5pt 5pt; vertical-align: middle; }
th { background: #e8e8e8; font-weight: 500; }
code { font-family: Consolas, monospace; font-size: 8.6pt; }
math { font-family: "Cambria Math", "STIX Two Math", math; font-size: 1.08em; }
div.eqn { text-align: center; margin: 7pt 0; page-break-inside: avoid; }
div.eqn math { font-size: 1.12em; }
img { max-width: 100%; }
.flow { border: 1px solid #000; padding: 7pt 6pt 5pt 6pt; margin: 8pt 0 0 0; font-size: 8.3pt; line-height: 1.3; page-break-inside: avoid; }
.flow .row { display: flex; align-items: center; margin: 3pt 0 7pt 0; }
.flow .tag { width: 62pt; flex: none; font-weight: 600; text-align: left; }
.flow .box { border: 1px solid #555; border-radius: 3pt; padding: 3pt 4pt; text-align: center; flex: 1; background: #fafafa; }
.flow .box.hl { background: #e6f0fc; border-color: #257de0; }
.flow .box small { color: #555; font-size: 7.6pt; }
.flow .arr { flex: none; padding: 0 3pt; font-size: 11pt; }
.flow .note { text-align: center; font-size: 8pt; color: #333; }
.pair { display: flex; align-items: center; gap: 10pt; margin-top: 6pt; page-break-inside: avoid; }
.pair > img { width: 26%; flex: none; }
.pair > div { flex: 1; }
.pair table { margin: 0; }
.pair td:last-child { text-align: left; }
"""

BROWSERS = [
    r"C:\Program Files\Google\Chrome\Application\chrome.exe",
    r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
    "google-chrome", "chromium", "chromium-browser", "msedge",
]


def find_browser() -> str:
    for candidate in BROWSERS:
        if Path(candidate).exists() or shutil.which(candidate):
            return candidate
    sys.exit("no Chrome or Edge found; open REPORT.md in any Markdown viewer and print it instead")


def take_out_math(text: str) -> tuple[str, list[tuple[str, bool]]]:
    """Replace $$...$$ (display) and $...$ (inline) LaTeX by placeholders that
    Markdown leaves alone, so that _, * and \\ inside formulas survive."""
    formulas: list[tuple[str, bool]] = []

    def keep(match: re.Match, display: bool) -> str:
        formulas.append((match.group(1).strip(), display))
        return f"MATHPLACEHOLDER{len(formulas) - 1}X"

    text = re.sub(r"\$\$(.+?)\$\$", lambda m: keep(m, True), text, flags=re.S)
    text = re.sub(r"(?<![\\$])\$([^$\n]+?)\$", lambda m: keep(m, False), text)
    return text, formulas


def put_back_math(html: str, formulas: list[tuple[str, bool]]) -> str:
    """Typeset the formulas as MathML (rendered by the browser, like an equation editor)."""
    def mathml(index: int) -> str:
        latex, display = formulas[index]
        # the converter sets \mathrm letters in italics; \text keeps them upright
        latex = re.sub(r"\\mathrm\{([^{}]*)\}",
                       lambda m: "\\text{" + m.group(1).replace("\\,", " ") + "}", latex)
        return latex_to_mathml(latex, display="block" if display else "inline")

    html = re.sub(r"<p>MATHPLACEHOLDER(\d+)X</p>",
                  lambda m: f'<div class="eqn">{mathml(int(m.group(1)))}</div>', html)
    return re.sub(r"MATHPLACEHOLDER(\d+)X", lambda m: mathml(int(m.group(1))), html)


def main() -> None:
    source = (ROOT / "REPORT.md").read_text(encoding="utf-8")
    source, formulas = take_out_math(source)
    body = markdown.markdown(source, extensions=["tables", "md_in_html"])
    body = put_back_math(body, formulas)
    html = (f'<!DOCTYPE html><html><head><meta charset="utf-8">'
            f'<base href="{ROOT.as_uri()}/"><style>{CSS}</style></head><body>{body}</body></html>')
    target = ROOT / "REPORT.pdf"
    with tempfile.TemporaryDirectory() as folder:
        page = Path(folder) / "report.html"
        page.write_text(html, encoding="utf-8")
        subprocess.run([find_browser(), "--headless", "--disable-gpu", "--no-pdf-header-footer",
                        f"--print-to-pdf={target}", page.as_uri()],
                       check=True, capture_output=True, timeout=120)
    print(f"written {target}")


if __name__ == "__main__":
    main()
