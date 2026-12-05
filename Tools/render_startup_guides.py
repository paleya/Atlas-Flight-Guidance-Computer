"""Render the repository's Markdown startup and update guides to printable PDFs.

Run with a Python environment containing reportlab. Firmware tools need no PDF libraries.
"""
from html import escape
from pathlib import Path
import argparse
import re
import textwrap

from reportlab.lib import colors
from reportlab.lib.pagesizes import letter
from reportlab.lib.styles import ParagraphStyle
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (SimpleDocTemplate, Paragraph, Spacer, PageBreak,
                                Preformatted, LongTable, TableStyle)

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "output/pdf"
OUT.mkdir(parents=True, exist_ok=True)
FONT_DIR = Path("C:/Windows/Fonts")
if (FONT_DIR / "segoeui.ttf").exists():
    for name, filename in (("Atlas", "segoeui.ttf"), ("AtlasBold", "segoeuib.ttf"), ("AtlasMono", "consola.ttf")):
        pdfmetrics.registerFont(TTFont(name, str(FONT_DIR / filename)))
    pdfmetrics.registerFontFamily("Atlas", normal="Atlas", bold="AtlasBold", italic="Atlas", boldItalic="AtlasBold")
else:
    pdfmetrics.registerFontFamily("Helvetica", normal="Helvetica", bold="Helvetica-Bold", italic="Helvetica-Oblique")

SANS = "Atlas" if "Atlas" in pdfmetrics.getRegisteredFontNames() else "Helvetica"
BOLD = "AtlasBold" if SANS == "Atlas" else "Helvetica-Bold"
MONO = "AtlasMono" if SANS == "Atlas" else "Courier"
INK, TEAL, GREY = colors.HexColor("#132D3C"), colors.HexColor("#007B83"), colors.HexColor("#526571")
styles = {
    "body": ParagraphStyle("body", fontName=SANS, fontSize=9.2, leading=12.6, textColor=INK, spaceAfter=5),
    "h1": ParagraphStyle("h1", fontName=BOLD, fontSize=26, leading=30, textColor=INK, spaceAfter=14, keepWithNext=True),
    "h2": ParagraphStyle("h2", fontName=BOLD, fontSize=15, leading=18, textColor=TEAL, spaceBefore=8, spaceAfter=8, keepWithNext=True),
    "h3": ParagraphStyle("h3", fontName=BOLD, fontSize=11, leading=14, textColor=INK, spaceBefore=7, spaceAfter=6, keepWithNext=True),
    "cell": ParagraphStyle("cell", fontName=SANS, fontSize=8.4, leading=11.3, textColor=INK),
    "th": ParagraphStyle("th", fontName=BOLD, fontSize=8.4, leading=11.3, textColor=colors.white),
    "code": ParagraphStyle("code", fontName=MONO, fontSize=7.5, leading=10, textColor=INK, leftIndent=8,
                           spaceBefore=4, spaceAfter=9, backColor=colors.HexColor("#EDF3F6")),
}


def inline(s, code_size):
    chunks = []
    def save(markup):
        chunks.append(markup)
        return f"ZZTOKEN{len(chunks)-1}ZZ"
    s = re.sub(r"`([^`]+)`", lambda m: save(f'<font name="{MONO}" size="{code_size}">{escape(m[1])}</font>'), s)
    s = re.sub(r"\[([^\]]+)\]\(([^)]+)\)",
               lambda m: save(f'<link href="{escape(m[2], quote=True)}" color="#007B83">{escape(m[1])}</link>'), s)
    s = escape(s)
    s = re.sub(r"\*\*([^*]+)\*\*", r"<b>\1</b>", s)
    for i, value in enumerate(chunks):
        s = s.replace(f"ZZTOKEN{i}ZZ", value)
    return s


def parse(markdown, sheet, code_size):
    lines, result, i = markdown.splitlines(), [], 0
    while i < len(lines):
        line = lines[i].strip()
        i += 1
        if not line:
            continue
        if line == "<!-- pagebreak -->":
            result.append(PageBreak())
        elif line.startswith("```"):
            code = []
            while i < len(lines) and not lines[i].startswith("```"):
                code.extend(textwrap.wrap(lines[i], width=112, replace_whitespace=False,
                                          drop_whitespace=False, break_long_words=False, break_on_hyphens=False) or [""])
                i += 1
            i += 1
            result.append(Preformatted("\n".join(code), sheet["code"]))
        elif line.startswith("|"):
            rows = [line]
            while i < len(lines) and lines[i].lstrip().startswith("|"):
                rows.append(lines[i].strip()); i += 1
            rows = [r for r in rows if not re.match(r"^\|[\s:|\-]+$", r)]
            cells = [[c.strip() for c in r.strip("|").split("|")] for r in rows]
            n = len(cells[0])
            widths = [158, 358] if n == 2 else [118, 240, 158]
            if n != len(widths):
                widths = [516/n]*n
            table = LongTable([[Paragraph(inline(c, code_size), sheet["th" if r == 0 else "cell"]) for c in row]
                               for r, row in enumerate(cells)], colWidths=widths, repeatRows=1, hAlign="LEFT")
            table.setStyle(TableStyle([
                ("BACKGROUND", (0,0), (-1,0), INK),
                ("ROWBACKGROUNDS", (0,1), (-1,-1), [colors.HexColor("#F0F5F6"), colors.white]),
                ("VALIGN", (0,0), (-1,-1), "TOP"),
                ("LEFTPADDING", (0,0), (-1,-1), 7), ("RIGHTPADDING", (0,0), (-1,-1), 7),
                ("TOPPADDING", (0,0), (-1,-1), 4), ("BOTTOMPADDING", (0,0), (-1,-1), 4),
                ("LINEBELOW", (0,0), (-1,-1), .35, colors.HexColor("#CBDADD"))]))
            result.extend([table, Spacer(1,9)])
        elif line.startswith("#"):
            m = re.match(r"(#{1,3}) (.*)", line)
            result.append(Paragraph(inline(m[2], code_size), sheet[f"h{len(m[1])}"]))
        else:
            # Repository guide paragraphs are unwrapped; preserve explicit ordered steps.
            result.append(Paragraph(inline(line, code_size), sheet["body"]))
    return result


def render(stem, label, *, title=None, subject="Installation, calibration and operation",
           footer="22 NOV 2026  |  REV 0.1 HARDWARE  |  COMMISSIONING GUIDE"):
    source = ROOT / "Docs" / f"{stem}.md"
    dest = OUT / f"{stem}.pdf"
    def chrome(canvas, doc):
        canvas.saveState()
        canvas.setFillColor(TEAL); canvas.rect(0, 772, 612, 20, fill=1, stroke=0)
        canvas.setFont(BOLD, 8); canvas.setFillColor(INK)
        canvas.drawString(48, 750, "MARC / ATLAS")
        canvas.setFont(SANS, 8); canvas.setFillColor(GREY)
        canvas.drawRightString(564, 750, label.upper())
        canvas.setStrokeColor(colors.HexColor("#CBDADD")); canvas.line(48, 42, 564, 42)
        canvas.setFont(SANS, 7.5)
        canvas.drawString(48, 29, footer)
        canvas.drawRightString(564, 29, str(doc.page))
        canvas.restoreState()
    doc = SimpleDocTemplate(str(dest), pagesize=letter, leftMargin=48, rightMargin=48,
                           topMargin=61, bottomMargin=54, title=title or f"Atlas {label} Startup",
                           author="MARC / Atlas", subject=subject)
    sheet = styles.copy()
    inline_size = 8
    if stem == "Firmware-Updates":
        inline_size = 9.2
        for key, size, leading in (("body", 10.5, 14.4), ("cell", 9.4, 12.7),
                                   ("th", 9.4, 12.7), ("code", 9, 12.5)):
            sheet[key] = styles[key].clone(key, fontSize=size, leading=leading)
    doc.build(parse(source.read_text(encoding="utf-8"), sheet, inline_size), onFirstPage=chrome, onLaterPages=chrome)
    print(dest)


if __name__ == "__main__":
    guides = {
        "Flight-Computer-Startup": {"label": "flight computer"},
        "Ground-Station-Startup": {"label": "ground station"},
        "Firmware-Updates": {"label": "firmware maintenance", "title": "Atlas firmware updates",
                             "subject": "Board updates, package identity and verification",
                             "footer": "ATLAS   /   FIRMWARE MAINTENANCE"},
    }
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("guide", choices=guides, nargs="?", help="Render one guide (default: all)")
    selection = parser.parse_args().guide
    for stem, options in guides.items():
        if selection is None or selection == stem:
            render(stem, **options)
