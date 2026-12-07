#!/usr/bin/env python3
"""Build the Chinese field-operation manual PDF from its TXT source."""

import re
from pathlib import Path
from xml.sax.saxutils import escape

from reportlab.lib import colors
from reportlab.lib.enums import TA_CENTER
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle, getSampleStyleSheet
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.cidfonts import UnicodeCIDFont
from reportlab.platypus import PageBreak, Paragraph, SimpleDocTemplate, Spacer


PACKAGE = Path(__file__).resolve().parents[1]
SOURCE = PACKAGE / "行走控制虚拟测试与实车发送说明.txt"
OUTPUT = SOURCE.with_suffix(".pdf")

pdfmetrics.registerFont(UnicodeCIDFont("STSong-Light"))

base_styles = getSampleStyleSheet()
title_style = ParagraphStyle(
    "ChineseTitle",
    parent=base_styles["Title"],
    fontName="STSong-Light",
    fontSize=19,
    leading=27,
    alignment=TA_CENTER,
    textColor=colors.HexColor("#17365D"),
    spaceAfter=9 * mm,
    wordWrap="CJK",
)
heading_style = ParagraphStyle(
    "ChineseHeading",
    parent=base_styles["Heading2"],
    fontName="STSong-Light",
    fontSize=14,
    leading=20,
    textColor=colors.HexColor("#1F4E79"),
    spaceBefore=4 * mm,
    spaceAfter=3 * mm,
    keepWithNext=True,
    wordWrap="CJK",
)
step_style = ParagraphStyle(
    "ChineseStep",
    parent=base_styles["Heading3"],
    fontName="STSong-Light",
    fontSize=11.5,
    leading=17,
    textColor=colors.HexColor("#344054"),
    spaceBefore=3.5 * mm,
    spaceAfter=2 * mm,
    keepWithNext=True,
    wordWrap="CJK",
)
body_style = ParagraphStyle(
    "ChineseBody",
    parent=base_styles["BodyText"],
    fontName="STSong-Light",
    fontSize=10.2,
    leading=16.5,
    textColor=colors.HexColor("#202020"),
    spaceAfter=1.5 * mm,
    wordWrap="CJK",
)
bullet_style = ParagraphStyle(
    "ChineseBullet",
    parent=body_style,
    leftIndent=6 * mm,
    firstLineIndent=-3.5 * mm,
)
code_style = ParagraphStyle(
    "ChineseCode",
    parent=body_style,
    fontName="STSong-Light",
    fontSize=8.9,
    leading=13.5,
    leftIndent=3 * mm,
    rightIndent=3 * mm,
    borderPadding=(1.8 * mm, 2.5 * mm, 1.8 * mm, 2.5 * mm),
    backColor=colors.HexColor("#F2F4F7"),
    borderColor=colors.HexColor("#D8DEE8"),
    borderWidth=0.45,
    borderRadius=2,
    spaceBefore=0.5 * mm,
    spaceAfter=1.5 * mm,
    wordWrap="CJK",
)

main_heading_re = re.compile(r"^[一二三四五六七八九十]+、")
step_heading_re = re.compile(
    r"^(步骤\s+[ABC]\d+|现象\s*\d+|命令\s*\d+|司机的操作顺序|电脑操作员的操作顺序|安全员的操作顺序)："
)
command_re = re.compile(
    r"^(cd |catkin_make|source |roslaunch |rosservice |rostopic |rqt |"
    r"ip |sudo |candump )"
)
field_re = re.compile(
    r"^(Topic|Type|Freq|enable|gear|steering_percent|throttle_percent|"
    r"brake_percent|engine_start_switch|engine_stop_switch|"
    r"manual_auto_switch|power_on_f3_switch|gear_up_request|"
    r"gear_down_request|parking_brake_request|emergency_stop|success|message|"
    r"front_light_switch|rear_light_switch|high_low_beam_switch|"
    r"left_turn_light_request|right_turn_light_request|"
    r"reverse_light_request|horn_request|"
    r"dry_run|armed|command_fresh|failsafe_active|last_error|"
    r"switch_feedback_valid|steering_feedback_valid|pedal_feedback_valid|"
    r"all_valid|speed_valid|direction_valid|signed_speed_valid|speed_kph|"
    r"travel_direction|current_gear|key_position|key_position_valid|"
    r"vehicle_tilt_x_deg|vehicle_tilt_y_deg|tilt_valid|"
    r"steering_encoder_angle_deg|steering_encoder_angle_valid|bitrate|state)\s*:"
)
frame_re = re.compile(r"^1E[567]#[0-9A-FX]+$")


def draw_page(canvas, document):
    canvas.saveState()
    canvas.setStrokeColor(colors.HexColor("#D8DEE8"))
    canvas.line(18 * mm, 16 * mm, A4[0] - 18 * mm, 16 * mm)
    canvas.setFont("STSong-Light", 8)
    canvas.setFillColor(colors.HexColor("#667085"))
    canvas.drawString(18 * mm, 10.5 * mm, "vehicle_can 行走控制完整操作手册")
    canvas.drawRightString(
        A4[0] - 18 * mm, 10.5 * mm, "第 {} 页".format(document.page)
    )
    canvas.restoreState()


lines = SOURCE.read_text(encoding="utf-8").splitlines()
story = [Paragraph(escape(lines[0]), title_style)]
main_heading_count = 0

for raw_line in lines[1:]:
    line = raw_line.rstrip()
    stripped = line.strip()
    if not stripped or set(stripped) == {"="}:
        story.append(Spacer(1, 1.1 * mm))
        continue
    safe = escape(stripped)
    if main_heading_re.match(stripped):
        main_heading_count += 1
        if main_heading_count > 1:
            story.append(PageBreak())
        story.append(Paragraph(safe, heading_style))
    elif step_heading_re.match(stripped):
        story.append(Paragraph(safe, step_style))
    elif stripped.startswith("- "):
        story.append(Paragraph("• " + escape(stripped[2:]), bullet_style))
    elif (
        command_re.match(stripped)
        or field_re.match(stripped)
        or frame_re.match(stripped)
        or stripped.startswith("Drive control ready")
    ):
        story.append(Paragraph(safe, code_style))
    else:
        story.append(Paragraph(safe, body_style))

document = SimpleDocTemplate(
    str(OUTPUT),
    pagesize=A4,
    rightMargin=18 * mm,
    leftMargin=18 * mm,
    topMargin=17 * mm,
    bottomMargin=22 * mm,
    title="3 立方电动铲运机行走控制完整操作手册",
    author="vehicle_can",
)
document.build(story, onFirstPage=draw_page, onLaterPages=draw_page)
print(OUTPUT)
