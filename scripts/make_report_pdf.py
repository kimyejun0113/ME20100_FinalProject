"""Turn REPORT.md into REPORT.pdf.

Markdown -> HTML (python-markdown) -> PDF (headless Chrome or Edge, which are
on most computers). Needs `pip install markdown`; it is a documentation tool,
not part of the program, so it is not in requirements.txt.

    python scripts/make_report_pdf.py
"""

from __future__ import annotations

import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import markdown

ROOT = Path(__file__).resolve().parents[1]

CSS = """
@page { size: A4; margin: 16mm 15mm; }
body { font-family: "Segoe UI", Arial, sans-serif; font-size: 9.6pt; line-height: 1.38; color: #1b1b1b; }
h1 { font-size: 17pt; margin: 0 0 2pt 0; }
h2 { font-size: 12pt; margin: 12pt 0 4pt 0; border-bottom: 1px solid #ccc; padding-bottom: 2pt; }
p, li { margin: 3pt 0; }
table { border-collapse: collapse; margin: 5pt 0; width: 100%; font-size: 8.6pt; }
th, td { border: 1px solid #c8c8c8; padding: 2.5pt 5pt; vertical-align: top; text-align: left; }
th { background: #f0f0f0; }
code { font-family: Consolas, monospace; font-size: 8.6pt; background: #f4f4f4; padding: 0 2pt; }
img { max-width: 100%; display: block; margin: 4pt auto; }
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


def main() -> None:
    source = (ROOT / "REPORT.md").read_text(encoding="utf-8")
    body = markdown.markdown(source, extensions=["tables"])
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
