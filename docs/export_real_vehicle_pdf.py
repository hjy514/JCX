#!/usr/bin/env python3
"""Render the accompanying Chinese field guide as an A4 PDF (ReportLab)."""
from pathlib import Path
import re
from xml.sax.saxutils import escape

from reportlab.lib import colors
from reportlab.lib.enums import TA_CENTER
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle, getSampleStyleSheet
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (
    SimpleDocTemplate, Paragraph, Spacer, Table, TableStyle, Preformatted, KeepTogether,
)


ROOT = Path(__file__).resolve().parent
SOURCE = ROOT / "双雷达实车测试完整流程.md"
OUTPUT = ROOT / "双雷达实车测试完整流程.pdf"
FONT = "/usr/share/fonts/truetype/arphic/uming.ttc"


def markup(text):
    return re.sub(r"`([^`]+)`", r'<font color="#174b70">\1</font>', escape(text))


def main():
    pdfmetrics.registerFont(TTFont("Guide", FONT))
    styles = getSampleStyleSheet()
    body = ParagraphStyle("GuideBody", fontName="Guide", fontSize=10.2,
                          leading=16, spaceAfter=7, wordWrap="CJK")
    title = ParagraphStyle("GuideTitle", parent=body, fontSize=23, leading=32,
                           textColor=colors.HexColor("#123b56"), spaceAfter=18)
    h2 = ParagraphStyle("GuideH2", parent=body, fontSize=15, leading=23,
                       textColor=colors.HexColor("#123b56"), spaceBefore=15,
                       spaceAfter=9, keepWithNext=True)
    h3 = ParagraphStyle("GuideH3", parent=h2, fontSize=12, leading=19, spaceBefore=9)
    code = ParagraphStyle("GuideCode", fontName="Guide", fontSize=8.2, leading=12,
                         backColor=colors.HexColor("#f1f4f7"), borderPadding=8,
                         spaceBefore=4, spaceAfter=10)
    cell = ParagraphStyle("GuideCell", parent=body, fontSize=8.8, leading=13,
                          spaceAfter=0)
    footer = ParagraphStyle("GuideFooter", parent=body, fontSize=8, alignment=TA_CENTER)
    width, height = A4
    margin = 44
    usable = width - 2 * margin
    story = []
    lines = SOURCE.read_text(encoding="utf-8").splitlines()
    i = 0
    while i < len(lines):
        line = lines[i].strip()
        if not line:
            i += 1
            continue
        if line.startswith("```"):
            block = []
            i += 1
            while i < len(lines) and not lines[i].strip().startswith("```"):
                block.append(lines[i])
                i += 1
            longest = max((pdfmetrics.stringWidth(x, "Guide", 8.2) for x in block), default=1)
            size = min(8.2, 8.2 * (usable - 20) / max(longest, 1))
            local = ParagraphStyle("LocalCode", parent=code, fontSize=size,
                                   leading=max(10, size * 1.45))
            item = Preformatted("\n".join(block), local)
            story.append(KeepTogether([item]) if len(block) < 18 else item)
        elif line.startswith("|"):
            rows = []
            while i < len(lines) and lines[i].strip().startswith("|"):
                parts = [p.strip() for p in lines[i].strip().strip("|").split("|")]
                if not all(re.fullmatch(r":?-+:?", p.replace(" ", "")) for p in parts):
                    rows.append([Paragraph(markup(p), cell) for p in parts])
                i += 1
            n = len(rows[0])
            ratios = [0.30, 0.70] if n == 2 else [0.23, 0.385, 0.385]
            table = Table(rows, colWidths=[usable * r for r in ratios], repeatRows=1,
                          hAlign="LEFT")
            table.setStyle(TableStyle([
                ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#dfeaf1")),
                ("ROWBACKGROUNDS", (0, 1), (-1, -1), [colors.white, colors.HexColor("#f7f9fb")]),
                ("GRID", (0, 0), (-1, -1), 0.35, colors.HexColor("#cad4dc")),
                ("VALIGN", (0, 0), (-1, -1), "TOP"),
                ("LEFTPADDING", (0, 0), (-1, -1), 7),
                ("RIGHTPADDING", (0, 0), (-1, -1), 7),
                ("TOPPADDING", (0, 0), (-1, -1), 6),
                ("BOTTOMPADDING", (0, 0), (-1, -1), 6),
            ]))
            story.extend([table, Spacer(1, 10)])
            continue
        elif line.startswith("# "):
            story.append(Paragraph(markup(line[2:]), title))
        elif line.startswith("### "):
            story.append(Paragraph(markup(line[4:]), h3))
        elif line.startswith("## "):
            story.append(Paragraph(markup(line[3:]), h2))
        elif line.startswith("- "):
            story.append(Paragraph("• " + markup(line[2:]), body))
        else:
            story.append(Paragraph(markup(line), body))
        i += 1

    def decorate(canvas, doc):
        canvas.saveState()
        canvas.setStrokeColor(colors.HexColor("#cad4dc"))
        canvas.line(margin, height - 31, width - margin, height - 31)
        canvas.setFont("Guide", 8)
        canvas.setFillColor(colors.HexColor("#556572"))
        canvas.drawString(margin, height - 24, "双雷达实车测试｜现场操作手册｜2026-10-27")
        canvas.drawRightString(width - margin, 24, "第 %d 页" % doc.page)
        canvas.drawString(margin, 24, "只读采集与建图定位验证 · 不发送实车驾驶指令")
        canvas.restoreState()

    doc = SimpleDocTemplate(str(OUTPUT), pagesize=A4, rightMargin=margin,
                            leftMargin=margin, topMargin=47, bottomMargin=44,
                            title="双雷达实车测试完整流程", author="项目现场测试文档")
    doc.build(story, onFirstPage=decorate, onLaterPages=decorate)
    print(OUTPUT)


if __name__ == "__main__":
    main()
