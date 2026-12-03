#!/usr/bin/env python3
"""Minimal stdlib XLSX exporter for Auto_debug tables.

Usage: python3 export_xlsx.py <package_dir>
Reads tables/*.csv and writes tables/all_experiments.xlsx with one sheet per table.
No third-party packages are required.
"""
import csv
import math
import os
import re
import sys
import zipfile
from xml.sax.saxutils import escape

PACKAGE = sys.argv[1] if len(sys.argv) > 1 else "."
TABLES = os.path.join(PACKAGE, "tables")

SHEETS = [
    ("All_Experiments", "all_experiments.csv"),
    ("Capture_Parameters", "capture_parameters.csv"),
    ("Recognition_Parameters", "recognition_parameters.csv"),
    ("Image_Stats", "image_stats.csv"),
    ("Frame_Metrics", "frame_metrics.csv"),
    ("Detections", "detections.csv"),
]

NUMBER_RE = re.compile(r"^-?(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?$")


def read_csv(path):
    if not os.path.isfile(path):
        return []
    with open(path, newline="", encoding="utf-8", errors="replace") as handle:
        rows = list(csv.reader(handle))
    return rows


def column_name(index):
    name = ""
    index += 1
    while index:
        index, rem = divmod(index - 1, 26)
        name = chr(65 + rem) + name
    return name


def cell_xml(ref, value):
    if value is None or value == "":
        return ""
    text = str(value)
    if NUMBER_RE.match(text) and (not text.startswith("0") or text.startswith("0.")):
        try:
            number = float(text)
            if math.isfinite(number):
                return f'<c r="{ref}"><v>{text}</v></c>'
        except ValueError:
            pass
    return f'<c r="{ref}" t="inlineStr"><is><t xml:space="preserve">{escape(text)}</t></is></c>'


def sheet_xml(rows):
    if not rows:
        rows = [["(empty)"]]
    max_cols = max(len(row) for row in rows)
    widths = []
    for col in range(max_cols):
        longest = 8
        for row in rows[:400]:
            if col < len(row):
                longest = max(longest, min(48, len(str(row[col])) + 2))
        widths.append(longest)

    xml = ['<?xml version="1.0" encoding="UTF-8" standalone="yes"?>',
           '<worksheet xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main">',
           '<sheetViews><sheetView workbookViewId="0">',
           '<pane ySplit="1" topLeftCell="A2" activePane="bottomLeft" state="frozen"/>',
           '</sheetView></sheetViews>',
           '<cols>']
    for index, width in enumerate(widths, start=1):
        xml.append(f'<col min="{index}" max="{index}" width="{width}" customWidth="1"/>')
    xml.append('</cols><sheetData>')
    for row_index, row in enumerate(rows, start=1):
        cells = []
        for col_index, value in enumerate(row):
            ref = f'{column_name(col_index)}{row_index}'
            cells.append(cell_xml(ref, value))
        xml.append(f'<row r="{row_index}">{"".join(cells)}</row>')
    xml.append('</sheetData>')
    xml.append(f'<autoFilter ref="A1:{column_name(max_cols - 1)}{len(rows)}"/>')
    xml.append('</worksheet>')
    return "".join(xml)


def main():
    selected = []
    for name, filename in SHEETS:
        rows = read_csv(os.path.join(TABLES, filename))
        if rows:
            selected.append((name, rows))
    if not selected:
        raise SystemExit("no CSV tables found")

    # Keep sheet names unique and <= 31 chars.
    seen = set()
    unique = []
    for name, rows in selected:
        base = name[:31] or "Sheet"
        candidate = base
        suffix = 2
        while candidate in seen:
            candidate = (base[:28] + f"_{suffix}")[:31]
            suffix += 1
        seen.add(candidate)
        unique.append((candidate, rows))

    sheet_overrides = "\n".join(
        f'<Override PartName="/xl/worksheets/sheet{i}.xml" '
        'ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml"/>'
        for i in range(1, len(unique) + 1)
    )
    content_types = (
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
        '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
        '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
        '<Default Extension="xml" ContentType="application/xml"/>'
        '<Override PartName="/xl/workbook.xml" '
        'ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.sheet.main+xml"/>'
        '<Override PartName="/xl/styles.xml" '
        'ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.styles+xml"/>'
        f'{sheet_overrides}</Types>'
    )
    rels = (
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
        '<Relationship Id="rId1" '
        'Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/officeDocument" '
        'Target="xl/workbook.xml"/></Relationships>'
    )
    workbook_sheets = "".join(
        f'<sheet name="{escape(name)}" sheetId="{i}" r:id="rId{i}"/>'
        for i, (name, _) in enumerate(unique, start=1)
    )
    workbook = (
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
        '<workbook xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main" '
        'xmlns:r="http://schemas.openxmlformats.org/officeDocument/2006/relationships">'
        f'<sheets>{workbook_sheets}</sheets></workbook>'
    )
    workbook_rels = ['<?xml version="1.0" encoding="UTF-8" standalone="yes"?>',
                     '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">']
    for i in range(1, len(unique) + 1):
        workbook_rels.append(
            f'<Relationship Id="rId{i}" '
            'Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/worksheet" '
            f'Target="worksheets/sheet{i}.xml"/>')
    workbook_rels.append(
        f'<Relationship Id="rId{len(unique) + 1}" '
        'Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/styles" '
        'Target="styles.xml"/>')
    workbook_rels.append('</Relationships>')
    styles = (
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
        '<styleSheet xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main">'
        '<fonts count="1"><font><sz val="11"/><name val="Calibri"/></font></fonts>'
        '<fills count="1"><fill><patternFill patternType="none"/></fill></fills>'
        '<borders count="1"><border/></borders>'
        '<cellStyleXfs count="1"><xf/></cellStyleXfs>'
        '<cellXfs count="1"><xf xfId="0"/></cellXfs>'
        '</styleSheet>'
    )

    output = os.path.join(TABLES, "all_experiments.xlsx")
    with zipfile.ZipFile(output, "w", zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("[Content_Types].xml", content_types)
        zf.writestr("_rels/.rels", rels)
        zf.writestr("xl/workbook.xml", workbook)
        zf.writestr("xl/_rels/workbook.xml.rels", "".join(workbook_rels))
        zf.writestr("xl/styles.xml", styles)
        for i, (_, rows) in enumerate(unique, start=1):
            zf.writestr(f"xl/worksheets/sheet{i}.xml", sheet_xml(rows))
    print(f"wrote {output} ({len(unique)} sheets)")


if __name__ == "__main__":
    main()
