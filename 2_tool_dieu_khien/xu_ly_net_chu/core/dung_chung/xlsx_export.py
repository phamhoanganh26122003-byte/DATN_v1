"""Stdlib OOXML (.xlsx) trajectory exporter, chart builder, and fast reader.

Emits valid multi-sheet Excel workbooks without importing openpyxl/pandas.
Supports exact PTS preservation, blank-cell gaps, scatter charts with dispBlanksAs=gap,
and automatic sheet splitting with manifest on row overflow.
"""
from __future__ import annotations

import json
import math
import re
import zipfile
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple
from xml.sax.saxutils import escape

MAX_EXCEL_ROWS_PER_SHEET = 1_048_500
EXCEL_SAFE_INT_MAX = 9_007_199_254_740_991  # 2**53 - 1
VALID_POSE_STATUSES = {"DIRECT_MULTI_MARKER", "DIRECT_SINGLE_MARKER", "OPTICAL_FLOW_PNP"}

XLSX_COLUMNS: List[str] = [
    "frame_id",
    "pts",
    "time_base",
    "timestamp_s",
    "delta_t_s",
    "X_mm",
    "Y_mm",
    "Z_mm",
    "Roll_deg",
    "Pitch_deg",
    "Yaw_deg",
    "qx",
    "qy",
    "qz",
    "qw",
    "TCP_X_mm",
    "TCP_Y_mm",
    "TCP_Z_mm",
    "Nominal_Tip_X_mm",
    "Nominal_Tip_Y_mm",
    "Nominal_Tip_Z_mm",
    "Cam_X_mm",
    "Cam_Y_mm",
    "Cam_Z_mm",
    "Cam_Roll_deg",
    "Cam_Pitch_deg",
    "Cam_Yaw_deg",
    "Cam_qx",
    "Cam_qy",
    "Cam_qz",
    "Cam_qw",
    "coordinate_frame",
    "reference_frame_id",
    "pose_status",
    "measurement_source",
    "trust_tier",
    "review_reason",
    "reprojection_error_px",
    "calibration_status",
    "geometry_version",
    "processing_mode",
    "optimization_stage",
]

POSE_NUMERIC_COLUMNS = {
    "X_mm", "Y_mm", "Z_mm", "Roll_deg", "Pitch_deg", "Yaw_deg",
    "qx", "qy", "qz", "qw",
    "TCP_X_mm", "TCP_Y_mm", "TCP_Z_mm",
    "Nominal_Tip_X_mm", "Nominal_Tip_Y_mm", "Nominal_Tip_Z_mm",
    "Cam_X_mm", "Cam_Y_mm", "Cam_Z_mm", "Cam_Roll_deg", "Cam_Pitch_deg", "Cam_Yaw_deg",
    "Cam_qx", "Cam_qy", "Cam_qz", "Cam_qw",
}

_NS_MAIN = "http://schemas.openxmlformats.org/spreadsheetml/2006/main"
_NS_REL = "http://schemas.openxmlformats.org/officeDocument/2006/relationships"
_NS_PKG_REL = "http://schemas.openxmlformats.org/package/2006/relationships"
_NS_DRAWING = "http://schemas.openxmlformats.org/drawingml/2006/spreadsheetDrawing"
_NS_A = "http://schemas.openxmlformats.org/drawingml/2006/main"
_NS_C = "http://schemas.openxmlformats.org/drawingml/2006/chart"


def _col_letter(idx_1based: int) -> str:
    s = ""
    n = idx_1based
    while n > 0:
        n, rem = divmod(n - 1, 26)
        s = chr(65 + rem) + s
    return s


def _xml_text_safe(val: Any) -> str:
    return re.sub(r"[\x00-\x08\x0B\x0C\x0E-\x1F]", "", str(val))


def _finite_float(v: Any) -> Optional[float]:
    if v is None or v == "" or str(v).strip().lower() in ("none", "null", "nan"):
        return None
    try:
        fv = float(v)
    except (TypeError, ValueError):
        return None
    return fv if math.isfinite(fv) else None


def _exact_pts_value(v: Any) -> Any:
    if v is None or str(v).strip() in ("", "None", "null"):
        return None
    s = str(v).strip()
    if re.fullmatch(r"-?\d+", s):
        iv = int(s)
        if abs(iv) <= EXCEL_SAFE_INT_MAX:
            return iv
        # Preserve exact precision beyond IEEE-754 float64 53-bit integer limit as text
        return s
    try:
        fv = float(s)
        if math.isfinite(fv) and fv.is_integer():
            iv = int(fv)
            return iv if abs(iv) <= EXCEL_SAFE_INT_MAX else str(iv)
    except ValueError:
        pass
    return s


def _build_cell_xml(ref: str, value: Any, style_id: int) -> Tuple[str, int]:
    if value is None:
        return f'<c r="{ref}" s="{style_id}"/>', 4
    if isinstance(value, bool):
        b_num = "1" if value else "0"
        return f'<c r="{ref}" s="{style_id}" t="b"><v>{b_num}</v></c>', 5
    if isinstance(value, int):
        if abs(value) <= EXCEL_SAFE_INT_MAX:
            txt = str(value)
            return f'<c r="{ref}" s="{style_id}"><v>{txt}</v></c>', len(txt)
        txt = str(value)
        return f'<c r="{ref}" s="{style_id}" t="inlineStr"><is><t xml:space="preserve">{escape(txt)}</t></is></c>', len(txt)
    if isinstance(value, float):
        if not math.isfinite(value):
            return f'<c r="{ref}" s="{style_id}"/>', 4
        txt = repr(value)
        return f'<c r="{ref}" s="{style_id}"><v>{txt}</v></c>', len(txt)
    txt = _xml_text_safe(value)
    return f'<c r="{ref}" s="{style_id}" t="inlineStr"><is><t xml:space="preserve">{escape(txt)}</t></is></c>', len(txt)


def _styles_xml() -> str:
    return (
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>\n'
        f'<styleSheet xmlns="{_NS_MAIN}">'
        '<fonts count="2">'
        '<font><sz val="10"/><name val="Calibri"/><color rgb="FF111827"/></font>'
        '<font><b/><sz val="10"/><name val="Calibri"/><color rgb="FFFFFFFF"/></font>'
        '</fonts>'
        '<fills count="3">'
        '<fill><patternFill patternType="none"/></fill>'
        '<fill><patternFill patternType="gray125"/></fill>'
        '<fill><patternFill patternType="solid"><fgColor rgb="FF1E3A5F"/></patternFill></fill>'
        '</fills>'
        '<borders count="2">'
        '<border><left/><right/><top/><bottom/><diagonal/></border>'
        '<border><left style="thin"><color rgb="FFD1D5DB"/></left><right style="thin"><color rgb="FFD1D5DB"/></right>'
        '<top style="thin"><color rgb="FFD1D5DB"/></top><bottom style="thin"><color rgb="FFD1D5DB"/></bottom></border>'
        '</borders>'
        '<cellStyleXfs count="1"><xf numFmtId="0" fontId="0" fillId="0" borderId="0"/></cellStyleXfs>'
        '<cellXfs count="2">'
        '<xf numFmtId="0" fontId="0" fillId="0" borderId="1" xfId="0"/>'
        '<xf numFmtId="0" fontId="1" fillId="2" borderId="1" xfId="0" applyFont="1" applyFill="1" applyBorder="1"/>'
        '</cellXfs>'
        '<cellStyles count="1"><cellStyle name="Normal" xfId="0" builtinId="0"/></cellStyles>'
        '</styleSheet>'
    )


def _sheet_xml(headers: Sequence[str], rows: Sequence[Sequence[Any]], drawing_rid: Optional[str] = None) -> str:
    col_widths = [max(len(str(h)) + 3, 10) for h in headers]
    out_rows: List[str] = []
    hdr_cells = []
    for ci, h in enumerate(headers, start=1):
        ref = f"{_col_letter(ci)}1"
        c_xml, w = _build_cell_xml(ref, str(h), style_id=1)
        hdr_cells.append(c_xml)
        col_widths[ci - 1] = min(48, max(col_widths[ci - 1], w + 3))
    out_rows.append(f'<row r="1" ht="20" customHeight="1">{"".join(hdr_cells)}</row>')

    for r_idx, row in enumerate(rows, start=2):
        cells = []
        for ci, val in enumerate(row, start=1):
            ref = f"{_col_letter(ci)}{r_idx}"
            c_xml, w = _build_cell_xml(ref, val, style_id=0)
            cells.append(c_xml)
            if ci - 1 < len(col_widths) and r_idx <= 120:
                col_widths[ci - 1] = min(48, max(col_widths[ci - 1], w + 2))
        out_rows.append(f'<row r="{r_idx}">{"".join(cells)}</row>')

    cols_xml = "".join(f'<col min="{i}" max="{i}" width="{w:.1f}" customWidth="1"/>' for i, w in enumerate(col_widths, start=1))
    last_ref = f"{_col_letter(max(1, len(headers)))}{max(1, len(rows) + 1)}"
    draw_tag = f'<drawing r:id="{drawing_rid}"/>' if drawing_rid else ""
    return (
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>\n'
        f'<worksheet xmlns="{_NS_MAIN}" xmlns:r="{_NS_REL}">'
        f'<dimension ref="A1:{last_ref}"/>'
        '<sheetViews><sheetView workbookViewId="0"><pane ySplit="1" topLeftCell="A2" activePane="bottomLeft" state="frozen"/></sheetView></sheetViews>'
        '<sheetFormatPr defaultRowHeight="15"/>'
        f'<cols>{cols_xml}</cols>'
        f'<sheetData>{"".join(out_rows)}</sheetData>'
        f'{draw_tag}'
        '</worksheet>'
    )


def _scatter_chart_xml(
    title: str,
    sheet_name: str,
    y_title: str,
    series_specs: Sequence[Tuple[str, str, str]],  # (label_cell, y_col_letter, rgb_hex)
    n_rows: int,
) -> str:
    last_row = max(2, n_rows + 1)
    s_xml: List[str] = []
    for idx, (lbl_cell, col_ltr, color_hex) in enumerate(series_specs):
        s_xml.append(
            f'<c:ser><c:idx val="{idx}"/><c:order val="{idx}"/>'
            f'<c:tx><c:strRef><c:f>\'{escape(sheet_name)}\'!{lbl_cell}</c:f></c:strRef></c:tx>'
            f'<c:spPr><a:ln w="19050"><a:solidFill><a:srgbClr val="{color_hex}"/></a:solidFill></a:ln></c:spPr>'
            '<c:marker><c:symbol val="none"/></c:marker>'
            f'<c:xVal><c:numRef><c:f>\'{escape(sheet_name)}\'!$A$2:$A${last_row}</c:f></c:numRef></c:xVal>'
            f'<c:yVal><c:numRef><c:f>\'{escape(sheet_name)}\'!${col_ltr}$2:${col_ltr}${last_row}</c:f></c:numRef></c:yVal>'
            '<c:smooth val="0"/></c:ser>'
        )
    return (
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>\n'
        f'<c:chartSpace xmlns:c="{_NS_C}" xmlns:a="{_NS_A}" xmlns:r="{_NS_REL}">'
        '<c:lang val="en-US"/>'
        '<c:chart>'
        f'<c:title><c:tx><c:rich><a:bodyPr/><a:lstStyle/><a:p><a:r><a:rPr sz="1100" b="1"/><a:t>{escape(title)}</a:t></a:r></a:p></c:rich></c:tx><c:overlay val="0"/></c:title>'
        '<c:plotArea><c:layout/>'
        '<c:scatterChart><c:scatterStyle val="lineMarker"/><c:varyColors val="0"/>'
        f'{"".join(s_xml)}'
        '<c:axId val="1001"/><c:axId val="1002"/>'
        '</c:scatterChart>'
        '<c:valAx><c:axId val="1001"/><c:scaling><c:orientation val="minMax"/></c:scaling><c:delete val="0"/>'
        '<c:axPos val="b"/>'
        '<c:title><c:tx><c:rich><a:bodyPr/><a:lstStyle/><a:p><a:r><a:rPr sz="900"/><a:t>timestamp_s (s)</a:t></a:r></a:p></c:rich></c:tx><c:overlay val="0"/></c:title>'
        '<c:crossAx val="1002"/></c:valAx>'
        '<c:valAx><c:axId val="1002"/><c:scaling><c:orientation val="minMax"/></c:scaling><c:delete val="0"/>'
        '<c:axPos val="l"/>'
        f'<c:title><c:tx><c:rich><a:bodyPr/><a:lstStyle/><a:p><a:r><a:rPr sz="900"/><a:t>{escape(y_title)}</a:t></a:r></a:p></c:rich></c:tx><c:overlay val="0"/></c:title>'
        '<c:crossAx val="1001"/></c:valAx>'
        '</c:plotArea>'
        '<c:legend><c:legendPos val="t"/><c:overlay val="0"/></c:legend>'
        '<c:plotVisOnly val="1"/><c:dispBlanksAs val="gap"/>'
        '</c:chart></c:chartSpace>'
    )


def _drawing_xml() -> str:
    return (
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>\n'
        f'<xdr:wsDr xmlns:xdr="{_NS_DRAWING}" xmlns:a="{_NS_A}">'
        '<xdr:twoCellAnchor>'
        '<xdr:from><xdr:col>8</xdr:col><xdr:colOff>0</xdr:colOff><xdr:row>1</xdr:row><xdr:rowOff>0</xdr:rowOff></xdr:from>'
        '<xdr:to><xdr:col>19</xdr:col><xdr:colOff>0</xdr:colOff><xdr:row>18</xdr:row><xdr:rowOff>0</xdr:rowOff></xdr:to>'
        '<xdr:graphicFrame macro="">'
        '<xdr:nvGraphicFramePr><xdr:cNvPr id="2" name="XYZ_Chart"/><xdr:cNvGraphicFramePr/></xdr:nvGraphicFramePr>'
        '<xdr:xfrm><a:off x="0" y="0"/><a:ext cx="0" cy="0"/></xdr:xfrm>'
        f'<a:graphic><a:graphicData uri="{_NS_C}"><c:chart xmlns:c="{_NS_C}" xmlns:r="{_NS_REL}" r:id="rId1"/></a:graphicData></a:graphic>'
        '</xdr:graphicFrame><xdr:clientData/>'
        '</xdr:twoCellAnchor>'
        '<xdr:twoCellAnchor>'
        '<xdr:from><xdr:col>8</xdr:col><xdr:colOff>0</xdr:colOff><xdr:row>20</xdr:row><xdr:rowOff>0</xdr:rowOff></xdr:from>'
        '<xdr:to><xdr:col>19</xdr:col><xdr:colOff>0</xdr:colOff><xdr:row>37</xdr:row><xdr:rowOff>0</xdr:rowOff></xdr:to>'
        '<xdr:graphicFrame macro="">'
        '<xdr:nvGraphicFramePr><xdr:cNvPr id="3" name="RPY_Chart"/><xdr:cNvGraphicFramePr/></xdr:nvGraphicFramePr>'
        '<xdr:xfrm><a:off x="0" y="0"/><a:ext cx="0" cy="0"/></xdr:xfrm>'
        f'<a:graphic><a:graphicData uri="{_NS_C}"><c:chart xmlns:c="{_NS_C}" xmlns:r="{_NS_REL}" r:id="rId2"/></a:graphicData></a:graphic>'
        '</xdr:graphicFrame><xdr:clientData/>'
        '</xdr:twoCellAnchor>'
        '</xdr:wsDr>'
    )


def _normalize_row(
    r: Dict[str, Any],
    prev_ts: Optional[float],
    manifest: Dict[str, Any],
    mask_unaccepted: bool,
) -> Tuple[List[Any], Optional[float]]:
    fid = int(r["frame_id"]) if str(r.get("frame_id", "")).strip() not in ("", "None") else None
    pts = _exact_pts_value(r.get("pts"))
    tb = str(r.get("time_base") or "")
    ts = _finite_float(r.get("timestamp_s"))
    dt_s = (ts - prev_ts) if (ts is not None and prev_ts is not None and math.isfinite(ts - prev_ts)) else None
    next_ts = ts if ts is not None else prev_ts

    st = str(r.get("pose_status", "TRACKING_LOST"))
    acc_raw = r.get("accepted_intrinsic", False)
    acc = acc_raw in (True, "True", "true", "1", 1)
    has_rel = _finite_float(r.get("x_rel_mm")) is not None and _finite_float(r.get("qw_rel")) is not None
    ref_id_val = r.get("reference_frame_id", manifest.get("reference_frame_id"))
    ref_str = "" if ref_id_val in (None, "", "None", "NONE") else str(ref_id_val)
    use_b0 = has_rel or ("B0" in str(r.get("coordinate_frame", "")) and _finite_float(r.get("x_B0_mm")) is not None)
    coord = f"B0_FIXED_REF_f{ref_str or '?'}" if use_b0 else "CAMERA_FRAME"

    is_missing_row = st == "NOT_PROCESSED" or st not in VALID_POSE_STATUSES
    blank_pose = is_missing_row or (mask_unaccepted and not acc)

    if blank_pose:
        vals: Dict[str, Any] = {k: None for k in POSE_NUMERIC_COLUMNS}
    else:
        if has_rel:
            px, py, pz = "x_rel_mm", "y_rel_mm", "z_rel_mm"
            rr, rp, ry = "roll_rel_deg", "pitch_rel_deg", "yaw_rel_deg"
            qxk, qyk, qzk, qwk = "qx_rel", "qy_rel", "qz_rel", "qw_rel"
            txk, tyk, tzk = "tcp_x_rel_mm", "tcp_y_rel_mm", "tcp_z_rel_mm"
            nxk, nyk, nzk = "tip_x_rel_mm", "tip_y_rel_mm", "tip_z_rel_mm"
        elif _finite_float(r.get("x_B0_mm")) is not None:
            px, py, pz = "x_B0_mm", "y_B0_mm", "z_B0_mm"
            rr, rp, ry = "roll_B0_deg", "pitch_B0_deg", "yaw_B0_deg"
            qxk, qyk, qzk, qwk = "qx_rel", "qy_rel", "qz_rel", "qw_rel"
            txk, tyk, tzk = "tcp_x_rel_mm", "tcp_y_rel_mm", "tcp_z_rel_mm"
            nxk, nyk, nzk = "nominal_tip_x_B0_mm", "nominal_tip_y_B0_mm", "nominal_tip_z_B0_mm"
        else:
            px, py, pz = "x_mm", "y_mm", "z_mm"
            rr, rp, ry = "roll_deg", "pitch_deg", "yaw_deg"
            qxk, qyk, qzk, qwk = "qx", "qy", "qz", "qw"
            txk, tyk, tzk = "tcp_x_cam_mm", "tcp_y_cam_mm", "tcp_z_cam_mm"
            nxk, nyk, nzk = "tip_x_cam_mm", "tip_y_cam_mm", "tip_z_cam_mm"

        vals = {
            "X_mm": _finite_float(r.get(px)),
            "Y_mm": _finite_float(r.get(py)),
            "Z_mm": _finite_float(r.get(pz)),
            "Roll_deg": _finite_float(r.get(rr)),
            "Pitch_deg": _finite_float(r.get(rp)),
            "Yaw_deg": _finite_float(r.get(ry)),
            "qx": _finite_float(r.get(qxk)),
            "qy": _finite_float(r.get(qyk)),
            "qz": _finite_float(r.get(qzk)),
            "qw": _finite_float(r.get(qwk)),
            "TCP_X_mm": _finite_float(r.get(txk)),
            "TCP_Y_mm": _finite_float(r.get(tyk)),
            "TCP_Z_mm": _finite_float(r.get(tzk)),
            "Nominal_Tip_X_mm": _finite_float(r.get(nxk)),
            "Nominal_Tip_Y_mm": _finite_float(r.get(nyk)),
            "Nominal_Tip_Z_mm": _finite_float(r.get(nzk)),
            "Cam_X_mm": _finite_float(r.get("x_mm")),
            "Cam_Y_mm": _finite_float(r.get("y_mm")),
            "Cam_Z_mm": _finite_float(r.get("z_mm")),
            "Cam_Roll_deg": _finite_float(r.get("roll_deg")),
            "Cam_Pitch_deg": _finite_float(r.get("pitch_deg")),
            "Cam_Yaw_deg": _finite_float(r.get("yaw_deg")),
            "Cam_qx": _finite_float(r.get("qx")),
            "Cam_qy": _finite_float(r.get("qy")),
            "Cam_qz": _finite_float(r.get("qz")),
            "Cam_qw": _finite_float(r.get("qw")),
        }

    trust_tier = str(r.get("trust_tier") or ("LOST_OR_NOT_PROCESSED" if st not in VALID_POSE_STATUSES else ("ACCEPTED_INTRINSIC" if acc else "REVIEW_REQUIRED_OR_AMBIGUOUS")))
    reason = str(r.get("review_reason") or r.get("trust_reason") or "")
    if mask_unaccepted and not acc and reason:
        reason = f"MASKED_NOT_ACCEPTED ({reason})"
    elif not mask_unaccepted and not acc and st in VALID_POSE_STATUSES:
        reason = f"WARNING_DIAGNOSTIC_ONLY ({reason or trust_tier})"

    reproj = None if st == "NOT_PROCESSED" else _finite_float(r.get("reprojection_error_px"))
    proc_mode = str(manifest.get("mode", r.get("mode", "")))
    if proc_mode == "accuracy":
        proc_mode_lbl = "offline_accuracy"
    elif proc_mode == "causal":
        proc_mode_lbl = "causal"
    elif proc_mode == "realtime":
        proc_mode_lbl = "causal_realtime"
    else:
        proc_mode_lbl = proc_mode

    opt_stage = str(r.get("optimization_stage") or manifest.get("optimization_stage") or "")
    geom_ver = str(r.get("geometry_version") or manifest.get("geometry_version") or "")
    cal_st = str(r.get("calibration_status") or manifest.get("calibration_status") or "PROVISIONAL_CALIBRATION")

    row_map = {
        "frame_id": fid,
        "pts": pts,
        "time_base": tb,
        "timestamp_s": ts,
        "delta_t_s": dt_s,
        **vals,
        "coordinate_frame": coord,
        "reference_frame_id": ref_str,
        "pose_status": st,
        "measurement_source": str(r.get("measurement_source") or "NONE"),
        "trust_tier": trust_tier,
        "review_reason": reason,
        "reprojection_error_px": reproj,
        "calibration_status": cal_st,
        "geometry_version": geom_ver,
        "processing_mode": proc_mode_lbl,
        "optimization_stage": opt_stage,
    }
    return [row_map[c] for c in XLSX_COLUMNS], next_ts


def _write_workbook(
    out_path: Path,
    sheets: Sequence[Tuple[str, Sequence[str], Sequence[Sequence[Any]]]],
    chart_sheet_idx: Optional[int],
    chart_row_count: int,
) -> Path:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    ct_parts = [
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>\n'
        f'<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
        '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
        '<Default Extension="xml" ContentType="application/xml"/>'
        '<Override PartName="/xl/workbook.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.sheet.main+xml"/>'
        '<Override PartName="/xl/styles.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.styles+xml"/>'
    ]
    wb_sheets_xml: List[str] = []
    wb_rels_xml: List[str] = [
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>\n'
        f'<Relationships xmlns="{_NS_PKG_REL}">',
        f'<Relationship Id="rIdStyles" Type="{_NS_REL}/styles" Target="styles.xml"/>',
    ]

    with zipfile.ZipFile(str(out_path), "w", compression=zipfile.ZIP_DEFLATED) as zf:
        zf.writestr(
            "_rels/.rels",
            '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>\n'
            f'<Relationships xmlns="{_NS_PKG_REL}">'
            f'<Relationship Id="rId1" Type="{_NS_REL}/officeDocument" Target="xl/workbook.xml"/>'
            '</Relationships>',
        )
        zf.writestr("xl/styles.xml", _styles_xml())

        has_charts = chart_sheet_idx is not None and chart_row_count > 0
        if has_charts:
            chart_sheet_name = sheets[chart_sheet_idx][0]
            c1 = _scatter_chart_xml(
                "XYZ_mm theo thoi gian (TRAJECTORY_ACCEPTED, ngat tai khoang mat)",
                chart_sheet_name,
                "mm",
                [("$B$1", "B", "1D4ED8"), ("$C$1", "C", "15803D"), ("$D$1", "D", "DC2626")],
                chart_row_count,
            )
            c2 = _scatter_chart_xml(
                "Roll / Pitch / Yaw (deg) theo thoi gian (TRAJECTORY_ACCEPTED)",
                chart_sheet_name,
                "deg",
                [("$E$1", "E", "7C3AED"), ("$F$1", "F", "D97706"), ("$G$1", "G", "0D9488")],
                chart_row_count,
            )
            zf.writestr("xl/charts/chart1.xml", c1)
            zf.writestr("xl/charts/chart2.xml", c2)
            zf.writestr("xl/drawings/drawing1.xml", _drawing_xml())
            zf.writestr(
                "xl/drawings/_rels/drawing1.xml.rels",
                '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>\n'
                f'<Relationships xmlns="{_NS_PKG_REL}">'
                f'<Relationship Id="rId1" Type="{_NS_REL}/chart" Target="../charts/chart1.xml"/>'
                f'<Relationship Id="rId2" Type="{_NS_REL}/chart" Target="../charts/chart2.xml"/>'
                '</Relationships>',
            )
            ct_parts.extend([
                '<Override PartName="/xl/drawings/drawing1.xml" ContentType="application/vnd.openxmlformats-officedocument.drawing+xml"/>',
                '<Override PartName="/xl/charts/chart1.xml" ContentType="application/vnd.openxmlformats-officedocument.chart+xml"/>',
                '<Override PartName="/xl/charts/chart2.xml" ContentType="application/vnd.openxmlformats-officedocument.chart+xml"/>',
            ])

        for s_i, (s_name, hdrs, s_rows) in enumerate(sheets, start=1):
            part = f"xl/worksheets/sheet{s_i}.xml"
            is_chart_sh = has_charts and (s_i - 1 == chart_sheet_idx)
            zf.writestr(part, _sheet_xml(hdrs, s_rows, drawing_rid=("rIdDrawing1" if is_chart_sh else None)))
            if is_chart_sh:
                zf.writestr(
                    f"xl/worksheets/_rels/sheet{s_i}.xml.rels",
                    '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>\n'
                    f'<Relationships xmlns="{_NS_PKG_REL}">'
                    f'<Relationship Id="rIdDrawing1" Type="{_NS_REL}/drawing" Target="../drawings/drawing1.xml"/>'
                    '</Relationships>',
                )
            ct_parts.append(
                f'<Override PartName="/{part}" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml"/>'
            )
            wb_sheets_xml.append(f'<sheet name="{escape(s_name)}" sheetId="{s_i}" r:id="rId{s_i}"/>')
            wb_rels_xml.append(f'<Relationship Id="rId{s_i}" Type="{_NS_REL}/worksheet" Target="worksheets/sheet{s_i}.xml"/>')

        ct_parts.append("</Types>")
        wb_rels_xml.append("</Relationships>")
        wb_xml = (
            '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>\n'
            f'<workbook xmlns="{_NS_MAIN}" xmlns:r="{_NS_REL}">'
            f'<sheets>{"".join(wb_sheets_xml)}</sheets>'
            '</workbook>'
        )
        zf.writestr("[Content_Types].xml", "".join(ct_parts))
        zf.writestr("xl/workbook.xml", wb_xml)
        zf.writestr("xl/_rels/workbook.xml.rels", "".join(wb_rels_xml))
    return out_path


def _split_chunks(rows: Sequence[Sequence[Any]], max_rows: int) -> List[Sequence[Sequence[Any]]]:
    if not rows:
        return [[]]
    return [rows[i : i + max_rows] for i in range(0, len(rows), max_rows)]


def export_trajectory_excel(
    out_xlsx: Path,
    diagnostic_rows: Sequence[Dict[str, Any]],
    manifest: Dict[str, Any],
    max_rows_per_sheet: int = MAX_EXCEL_ROWS_PER_SHEET,
) -> Dict[str, Any]:
    """Build trajectory.xlsx strictly from persisted diagnostic rows + manifest."""
    out_xlsx = Path(out_xlsx)
    rows_sorted = sorted(diagnostic_rows, key=lambda x: int(x["frame_id"]))

    acc_matrix: List[List[Any]] = []
    diag_matrix: List[List[Any]] = []
    prev_ts_a: Optional[float] = None
    prev_ts_d: Optional[float] = None
    for r in rows_sorted:
        ra, prev_ts_a = _normalize_row(r, prev_ts_a, manifest, mask_unaccepted=True)
        rd, prev_ts_d = _normalize_row(r, prev_ts_d, manifest, mask_unaccepted=False)
        acc_matrix.append(ra)
        diag_matrix.append(rd)

    # Compute exact summary metrics from these persisted rows
    total_src = int(manifest.get("source_frames", len(rows_sorted)) or len(rows_sorted))
    n_proc = sum(str(r.get("pose_status", "")) != "NOT_PROCESSED" for r in rows_sorted)
    n_notp = sum(str(r.get("pose_status", "")) == "NOT_PROCESSED" for r in rows_sorted)
    n_acc = sum(bool(r.get("accepted_intrinsic") in (True, "True", "true", "1", 1)) for r in rows_sorted)
    n_num = sum(str(r.get("pose_status", "")) in VALID_POSE_STATUSES and _finite_float(r.get("x_mm")) is not None for r in rows_sorted)
    n_rev = sum(str(r.get("pose_status", "")) in VALID_POSE_STATUSES and not bool(r.get("accepted_intrinsic") in (True, "True", "true", "1", 1)) for r in rows_sorted)
    n_lost = sum(str(r.get("pose_status", "")) not in VALID_POSE_STATUSES and str(r.get("pose_status", "")) != "NOT_PROCESSED" for r in rows_sorted)

    max_gap_frames = 0
    max_gap_s = 0.0
    gap_start_ts: Optional[float] = None
    cur_gap = 0
    for r in rows_sorted:
        st = str(r.get("pose_status", ""))
        ts = _finite_float(r.get("timestamp_s"))
        acc = bool(r.get("accepted_intrinsic") in (True, "True", "true", "1", 1)) and st in VALID_POSE_STATUSES
        if acc:
            if cur_gap > max_gap_frames:
                max_gap_frames = cur_gap
                if gap_start_ts is not None and ts is not None:
                    max_gap_s = max(max_gap_s, ts - gap_start_ts)
            cur_gap = 0
            gap_start_ts = None
        else:
            if cur_gap == 0:
                gap_start_ts = ts
            cur_gap += 1
    if cur_gap > max_gap_frames:
        max_gap_frames = cur_gap
        last_ts = _finite_float(rows_sorted[-1].get("timestamp_s")) if rows_sorted else None
        if gap_start_ts is not None and last_ts is not None:
            max_gap_s = max(max_gap_s, last_ts - gap_start_ts)

    ws = manifest.get("writer_stats", {})
    meta_dict = manifest.get("metadata", {})
    mech = manifest.get("mechanical_dimensions", {})
    ref_id = manifest.get("reference_frame_id")
    coord_primary = f"B0_FIXED_REF_f{ref_id}" if ref_id not in (None, "", "None") else "CAMERA_FRAME"
    run_status = str(manifest.get("status", "UNKNOWN"))

    metadata_rows: List[List[Any]] = [
        ["run_status", run_status, "COMPLETE | CANCELED | INCOMPLETE | FAILED"],
        ["complete_source", bool(manifest.get("complete_source", False)), "False neu video bi dung/huy giua chung hoac co frame NOT_PROCESSED"],
        ["source_video", str(manifest.get("source", "")), "Duong dan video nguon (chi doc)"],
        ["source_sha256_before", str(manifest.get("source_sha256_before", "")), "SHA-256 truoc khi xu ly"],
        ["source_sha256_after", str(manifest.get("source_sha256_after", "")), "SHA-256 sau khi xu ly"],
        ["source_unchanged", str(manifest.get("source_unchanged", "")), "Xac nhan file nguon khong doi"],
        ["video_resolution", f"{meta_dict.get('width', '?')}x{meta_dict.get('height', '?')}", "Pixel"],
        ["video_fps_nominal", meta_dict.get("fps"), "Khong dung lam dong ho; timestamp lay tu PTS/time_base goc"],
        ["processing_mode", str(manifest.get("mode", "")), "accuracy=offline | causal=streaming | realtime=low-latency"],
        ["detector", str(manifest.get("detector", "")), "Profile phat hien marker"],
        ["optimization_stage", str(manifest.get("optimization_stage", "")), "b1=default, b2=EXPERIMENTAL, raw"],
        ["optimization_policy", str(manifest.get("optimization_policy", "")), ""],
        ["optimization_stage_status", str(manifest.get("optimization_stage_status", "")), ""],
        ["coordinate_frame_primary", coord_primary, "B0 co dinh tai tam day khoi marker tai frame tham chieu; fallback CAMERA_FRAME neu mat B0"],
        ["reference_frame_id", str(ref_id if ref_id is not None else ""), "Frame neo tao B0"],
        ["euler_convention", "Intrinsic ZYX (= Extrinsic XYZ): R = Rz(Yaw_deg) * Ry(Pitch_deg) * Rx(Roll_deg)", "Don vi: do (deg). Luu y buoc nhay +-180 deg la boc goc Euler"],
        ["quaternion_convention", "[qx, qy, qz, qw] (Shepperd, lien tuc dau theo tich vo huong)", "Bieu dien chinh de mo phong huong 3D tranh gimbal/wrap"],
        ["transform_direction", "T_B0_B = T_C_B0^{-1} * T_C_B; p_frame = R * p_local + t", "Chuyen diem tu he than but B ve he B0 (hoac Camera trong cot Cam_*)"],
        ["mechanical_marker_origin", "Tam mat day khoi marker [0, 0, 0] mm", "Truc +Z doc than but len tren; -Z ve phia dau long"],
        ["brush_bristle_length_mm", mech.get("brush_bristle_length_mm", 40.0), "Chieu dai long but danh dinh (mm)"],
        ["tcp_rigid_offset_mm", json.dumps(mech.get("tcp_rigid_offset", [0, 0, -50])), "Offset cung danh dinh toi TCP (mm)"],
        ["nominal_tip_offset_mm", json.dumps(mech.get("nominal_tip_offset", [0, 0, -88])), "Dau but danh dinh [0,0,-88]mm; CHUA PHAI diem tiep xuc muc vat ly thuc"],
        ["calibration_status", str(manifest.get("calibration_status", "PROVISIONAL_CALIBRATION")), "CAN DO LAI CHECKERBOARD & CMM DE HIEU CHUAN VAT LY"],
        ["calibration_sha256", str(manifest.get("calibration_sha256", "")), ""],
        ["geometry_version", str(manifest.get("geometry_version", "")), ""],
        ["geometry_sha256", str(manifest.get("geometry_sha256", "")), ""],
        ["missing_cell_policy", "O trong (blank); KHONG dien 0, KHONG lap lai pose cu, NOT_PROCESSED co hang rieng", ""],
        ["pts_precision_policy", "So nguyen neu <= 2^53-1; dang text neu vuot gioi han float64 Excel", ""],
        ["poses_produced", ws.get("poses_produced"), "So ket qua pose duoc tao"],
        ["poses_written", ws.get("poses_written"), "So ket qua ghi thanh cong"],
        ["poses_unwritten", ws.get("poses_unwritten"), "Phai bang 0 de hop le COMPLETE"],
    ]
    for opt_k, opt_note in (
        ("b0_mode", "LOCKED_BASELINE_B0 hoac REESTIMATED_B0"),
        ("b0_reference_version", "Phien ban he tham chieu B0"),
        ("T_B0locked_to_B0reestimated", "Phep bien doi giua B0 khoa baseline va B0 tai uoc luong"),
        ("gate_counts", "ACCEPTED / REVIEW_REQUIRED / REJECTED / LOST"),
        ("window_status_counts", "CONVERGED / IMPROVED_NOT_CONVERGED / REJECTED"),
        ("boundary_overlap_quality", "Chat luong bien cua so & vung overlap"),
    ):
        if opt_k in manifest:
            ov = manifest[opt_k]
            metadata_rows.append([opt_k, json.dumps(ov, ensure_ascii=False) if isinstance(ov, (dict, list)) else str(ov), opt_note])

    summary_rows: List[List[Any]] = [
        ["run_status", run_status],
        ["complete_source", bool(manifest.get("complete_source", False))],
        ["source_frames_total", total_src],
        ["rows_exported", len(rows_sorted)],
        ["processed_frames", n_proc],
        ["not_processed_frames", n_notp],
        ["has_numerical_pose_frames", n_num],
        ["accepted_intrinsic_frames", n_acc],
        ["review_or_ambiguous_frames", n_rev],
        ["lost_processed_frames", n_lost],
        ["accepted_coverage_of_source_pct", round(100.0 * n_acc / max(1, total_src), 2)],
        ["accepted_coverage_of_numerical_pct", round(100.0 * n_acc / max(1, n_num), 2)],
        ["numerical_coverage_of_source_pct", round(100.0 * n_num / max(1, total_src), 2)],
        ["longest_non_accepted_gap_frames", max_gap_frames],
        ["longest_non_accepted_gap_s", round(max_gap_s, 4)],
        ["poses_produced", ws.get("poses_produced", len(rows_sorted))],
        ["poses_written", ws.get("poses_written", len(rows_sorted))],
        ["poses_unwritten", ws.get("poses_unwritten", 0)],
        ["disclaimer", "Dat tieu chi noi tai - CHUA HIEU CHUAN VAT LY (PROVISIONAL_CALIBRATION); mo phong thi giac khong phai dong hoc robot."],
    ]

    # CHARTS sheet data (from TRAJECTORY_ACCEPTED with None gaps preserved)
    idx_ts = XLSX_COLUMNS.index("timestamp_s")
    idx_x = XLSX_COLUMNS.index("X_mm")
    idx_y = XLSX_COLUMNS.index("Y_mm")
    idx_z = XLSX_COLUMNS.index("Z_mm")
    idx_r = XLSX_COLUMNS.index("Roll_deg")
    idx_p = XLSX_COLUMNS.index("Pitch_deg")
    idx_yw = XLSX_COLUMNS.index("Yaw_deg")
    chart_headers = ["timestamp_s", "X_mm", "Y_mm", "Z_mm", "Roll_deg", "Pitch_deg", "Yaw_deg"]
    chart_rows = [[row[idx_ts], row[idx_x], row[idx_y], row[idx_z], row[idx_r], row[idx_p], row[idx_yw]] for row in acc_matrix]

    # Build sheets, splitting cleanly if rows > max_rows_per_sheet
    acc_chunks = _split_chunks(acc_matrix, max_rows_per_sheet)
    diag_chunks = _split_chunks(diag_matrix, max_rows_per_sheet)
    split_manifest: Optional[Dict[str, Any]] = None
    sheets: List[Tuple[str, Sequence[str], Sequence[Sequence[Any]]]] = []

    if len(acc_chunks) == 1:
        sheets.append(("TRAJECTORY_ACCEPTED", XLSX_COLUMNS, acc_chunks[0]))
    else:
        for i, ch in enumerate(acc_chunks, start=1):
            sheets.append((f"TRAJECTORY_ACCEPTED_P{i}", XLSX_COLUMNS, ch))

    if len(diag_chunks) == 1:
        sheets.append(("TRAJECTORY_DIAGNOSTIC", XLSX_COLUMNS, diag_chunks[0]))
    else:
        for i, ch in enumerate(diag_chunks, start=1):
            sheets.append((f"TRAJECTORY_DIAGNOSTIC_P{i}", XLSX_COLUMNS, ch))

    sheets.append(("METADATA", ["key", "value", "note"], metadata_rows))
    sheets.append(("SUMMARY", ["metric", "value"], summary_rows))

    chart_chunks = _split_chunks(chart_rows, max_rows_per_sheet)
    chart_sheet_idx = len(sheets)
    sheets.append(("CHARTS", chart_headers, chart_chunks[0]))

    _write_workbook(out_xlsx, sheets, chart_sheet_idx=chart_sheet_idx, chart_row_count=len(chart_chunks[0]))

    if len(acc_chunks) > 1 or len(diag_chunks) > 1 or len(chart_chunks) > 1:
        split_manifest = {
            "workbook": str(out_xlsx),
            "max_rows_per_sheet": max_rows_per_sheet,
            "total_rows": len(rows_sorted),
            "accepted_sheets": [s[0] for s in sheets if s[0].startswith("TRAJECTORY_ACCEPTED")],
            "diagnostic_sheets": [s[0] for s in sheets if s[0].startswith("TRAJECTORY_DIAGNOSTIC")],
        }
        (out_xlsx.parent / "trajectory_xlsx_manifest.json").write_text(
            json.dumps(split_manifest, ensure_ascii=False, indent=2), encoding="utf-8"
        )

    return {
        "xlsx_path": out_xlsx,
        "rows": len(rows_sorted),
        "accepted_rows": n_acc,
        "status": run_status,
        "split_manifest": split_manifest,
    }


def _parse_sheet_rows(xml_bytes: bytes, shared_strings: List[str]) -> List[List[Any]]:
    root = ET.fromstring(xml_bytes)
    ns = f"{{{_NS_MAIN}}}"
    parsed_rows: List[List[Any]] = []
    for row_el in root.findall(f".//{ns}sheetData/{ns}row"):
        vals_by_col: Dict[int, Any] = {}
        max_col = 0
        for c_el in row_el.findall(f"{ns}c"):
            ref = c_el.attrib.get("r", "")
            m = re.match(r"([A-Z]+)\d+", ref)
            if not m:
                continue
            col_idx = 0
            for ch in m.group(1):
                col_idx = col_idx * 26 + (ord(ch) - 64)
            max_col = max(max_col, col_idx)
            ctype = c_el.attrib.get("t", "")
            v_el = c_el.find(f"{ns}v")
            is_el = c_el.find(f"{ns}is")
            if ctype == "inlineStr" and is_el is not None:
                t_el = is_el.find(f"{ns}t")
                vals_by_col[col_idx] = t_el.text if (t_el is not None and t_el.text is not None) else ""
            elif ctype == "s" and v_el is not None and v_el.text is not None:
                si = int(v_el.text)
                vals_by_col[col_idx] = shared_strings[si] if 0 <= si < len(shared_strings) else ""
            elif ctype == "b" and v_el is not None and v_el.text is not None:
                vals_by_col[col_idx] = v_el.text == "1"
            elif v_el is not None and v_el.text is not None:
                raw = v_el.text
                if re.fullmatch(r"-?\d+", raw):
                    vals_by_col[col_idx] = int(raw)
                else:
                    vals_by_col[col_idx] = float(raw)
            else:
                vals_by_col[col_idx] = None
        parsed_rows.append([vals_by_col.get(i) for i in range(1, max_col + 1)])
    return parsed_rows


def read_trajectory_xlsx(xlsx_path: Path) -> Dict[str, Any]:
    """Fast stdlib OOXML reader for trajectory.xlsx (also handles split sheets)."""
    xlsx_path = Path(xlsx_path)
    with zipfile.ZipFile(str(xlsx_path), "r") as zf:
        shared_strings: List[str] = []
        if "xl/sharedStrings.xml" in zf.namelist():
            ss_root = ET.fromstring(zf.read("xl/sharedStrings.xml"))
            ns = f"{{{_NS_MAIN}}}"
            for si in ss_root.findall(f"{ns}si"):
                shared_strings.append("".join(t.text or "" for t in si.iter(f"{ns}t")))

        wb = ET.fromstring(zf.read("xl/workbook.xml"))
        rels = ET.fromstring(zf.read("xl/_rels/workbook.xml.rels"))
        rel_map = {el.attrib["Id"]: el.attrib["Target"] for el in rels}
        ns = f"{{{_NS_MAIN}}}"
        ns_r = f"{{{_NS_REL}}}"

        sheets_data: Dict[str, List[Dict[str, Any]]] = {}
        raw_tables: Dict[str, List[List[Any]]] = {}
        for sh in wb.findall(f".//{ns}sheet"):
            name = sh.attrib["name"]
            rid = sh.attrib[f"{ns_r}id"]
            tgt = rel_map[rid].lstrip("/")
            if not tgt.startswith("xl/"):
                tgt = f"xl/{tgt}"
            table = _parse_sheet_rows(zf.read(tgt), shared_strings)
            raw_tables[name] = table
            if not table:
                sheets_data[name] = []
                continue
            hdrs = [str(h) if h is not None else f"col_{i}" for i, h in enumerate(table[0])]
            rows_dict = []
            for r in table[1:]:
                padded = list(r) + [None] * max(0, len(hdrs) - len(r))
                rows_dict.append(dict(zip(hdrs, padded[: len(hdrs)])))
            sheets_data[name] = rows_dict

    def _collect(prefix: str) -> List[Dict[str, Any]]:
        if prefix in sheets_data:
            return sheets_data[prefix]
        parts = sorted(k for k in sheets_data if k.startswith(prefix + "_P"))
        out: List[Dict[str, Any]] = []
        for p in parts:
            out.extend(sheets_data[p])
        return out

    meta_map = {str(r.get("key", "")): r.get("value") for r in sheets_data.get("METADATA", []) if r.get("key")}
    summary_map = {str(r.get("metric", "")): r.get("value") for r in sheets_data.get("SUMMARY", []) if r.get("metric")}
    return {
        "accepted": _collect("TRAJECTORY_ACCEPTED"),
        "diagnostic": _collect("TRAJECTORY_DIAGNOSTIC"),
        "metadata": meta_map,
        "summary": summary_map,
        "sheet_names": list(sheets_data.keys()),
        "raw_tables": raw_tables,
    }


def export_run_to_xlsx(run_dir: Path, out_xlsx: Optional[Path] = None, max_rows_per_sheet: int = MAX_EXCEL_ROWS_PER_SHEET) -> Dict[str, Any]:
    """Read persisted CSV/JSONL + manifest from a run directory and build trajectory.xlsx."""
    import csv

    run_dir = Path(run_dir)
    manifest: Dict[str, Any] = {}
    if (run_dir / "manifest.json").exists():
        manifest = json.loads((run_dir / "manifest.json").read_text("utf-8-sig"))
    elif (run_dir / "reference_frame_manifest.json").exists():
        ref_m = json.loads((run_dir / "reference_frame_manifest.json").read_text("utf-8-sig"))
        rf = ref_m.get("reference_frame", {})
        manifest = {
            "status": "COMPLETE",
            "complete_source": True,
            "source": ref_m.get("source_video", ""),
            "source_sha256_before": ref_m.get("source_sha256", ""),
            "reference_frame_id": rf.get("reference_frame_id"),
            "calibration_status": ref_m.get("calibration_and_assumptions", {}).get("calibration_status", "PROVISIONAL_CALIBRATION"),
            "geometry_version": ref_m.get("geometry_version", ""),
            "mode": "accuracy",
            "optimization_stage": "b1" if "B0" in str(run_dir.name) else "legacy",
            "mechanical_dimensions": ref_m.get("mechanical_dimensions_mm", {}),
        }

    rows: List[Dict[str, Any]] = []
    for jname in ("trajectory_diagnostic.jsonl", "realtime_full_ledger.jsonl"):
        jp = run_dir / jname
        if jp.exists():
            with jp.open("r", encoding="utf-8") as f:
                rows = [json.loads(line) for line in f if line.strip()]
            break
    if not rows:
        for cname in ("trajectory_diagnostic.csv", "trajectory_final.csv", "trajectory_optimized_B0.csv", "realtime_full_ledger.csv"):
            cp = run_dir / cname
            if cp.exists():
                with cp.open("r", encoding="utf-8-sig", newline="") as f:
                    rows = list(csv.DictReader(f))
                break
    target = Path(out_xlsx) if out_xlsx is not None else (run_dir / "trajectory.xlsx")
    return export_trajectory_excel(target, rows, manifest, max_rows_per_sheet=max_rows_per_sheet)

