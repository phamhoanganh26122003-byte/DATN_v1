# -*- coding: utf-8 -*-
"""V29 V4 — Chuẩn hóa Unicode tiếng Việt & khung vị trí đặt dấu thanh theo hộp bao chữ gốc.

QUY TẮC BẮT BUỘC: KHÔNG tự vẽ nét dấu thanh tổng hợp. Khung này chỉ tính vị trí neo (x, y)
và cỡ tham chiếu cho video dấu thanh được quay thật trong tương lai (DAU_SAC, DAU_HUYEN,
DAU_HOI, DAU_NGA, DAU_NANG). Nếu chưa có dữ liệu video cho dấu thanh hoặc ký tự → báo thiếu rõ ràng.
"""
from __future__ import annotations

import unicodedata
from typing import Any, Dict, List, Optional, Tuple

# Unicode combining diacritical marks for the 5 Vietnamese tones
TONE_MARKS: Dict[str, Tuple[str, str]] = {
    "\u0301": ("DAU_SAC", "dấu sắc"),
    "\u0300": ("DAU_HUYEN", "dấu huyền"),
    "\u0309": ("DAU_HOI", "dấu hỏi"),
    "\u0303": ("DAU_NGA", "dấu ngã"),
    "\u0323": ("DAU_NANG", "dấu nặng"),
}

# Structural vowel marks that already belong to the 27 recorded base letters (Ă Â Ê Ô Ơ Ư)
STRUCTURAL_MARKS = {"\u0302", "\u0306", "\u031b"}  # circumflex, breve, horn

# Relative anchor specification (in fractions of base letter ink/body box) for recorded tone-mark videos
TONE_ANCHOR_SPEC: Dict[str, Dict[str, Any]] = {
    "DAU_SAC":   dict(zone="ABOVE", x_frac=0.60, y_gap_frac=0.14, height_frac=0.28, max_width_frac=0.72, right_shift_on_hat_frac=0.16),
    "DAU_HUYEN": dict(zone="ABOVE", x_frac=0.40, y_gap_frac=0.14, height_frac=0.24, max_width_frac=0.72, right_shift_on_hat_frac=-0.16),
    "DAU_HOI":   dict(zone="ABOVE", x_frac=0.52, y_gap_frac=0.14, height_frac=0.30, max_width_frac=0.68, right_shift_on_hat_frac=0.14),
    "DAU_NGA":   dict(zone="ABOVE", x_frac=0.50, y_gap_frac=0.14, height_frac=0.22, max_width_frac=0.78, right_shift_on_hat_frac=0.05),
    "DAU_NANG":  dict(zone="BELOW", x_frac=0.50, y_gap_frac=0.14, height_frac=0.18, max_width_frac=0.45, right_shift_on_hat_frac=0.0),
}


def normalize_vietnamese_text(text: str) -> str:
    """Normalize text to NFC and unify line breaks (keeps letters, spaces, newlines intact)."""
    s = text.replace("\r\n", "\n").replace("\r", "\n")
    return unicodedata.normalize("NFC", s)


def decompose_vietnamese_char(ch: str) -> Dict[str, Any]:
    """Decompose a single uppercase NFC Vietnamese character into:
    - `char`: normalized NFC uppercase character
    - `base_letter`: base letter keeping structural marks (Ă, Â, Ê, Ô, Ơ, Ư, Đ) if present
    - `tone_key`: None or one of DAU_SAC / DAU_HUYEN / DAU_HOI / DAU_NGA / DAU_NANG
    - `tone_name_vi`: human-readable tone name in Vietnamese
    - `has_hat_or_horn`: True if base_letter carries Ă/Â/Ê/Ô/Ơ/Ư mark."""
    c_nfc = unicodedata.normalize("NFC", ch).upper()
    if c_nfc in ("Đ", "D\u0300"):
        pass
    nfd = unicodedata.normalize("NFD", c_nfc)
    if not nfd:
        return dict(char=c_nfc, base_letter=c_nfc, tone_key=None, tone_name_vi=None, has_hat_or_horn=False)
    base_chars: List[str] = []
    tone_key: Optional[str] = None
    tone_name_vi: Optional[str] = None
    has_struct = False
    for code in nfd:
        if code in TONE_MARKS:
            tone_key, tone_name_vi = TONE_MARKS[code]
        else:
            if code in STRUCTURAL_MARKS:
                has_struct = True
            base_chars.append(code)
    base_letter = unicodedata.normalize("NFC", "".join(base_chars))
    return dict(
        char=c_nfc,
        base_letter=base_letter,
        tone_key=tone_key,
        tone_name_vi=tone_name_vi,
        has_hat_or_horn=has_struct,
    )


def compute_tone_placement_box(
    base_ink_box: Tuple[float, float, float, float],
    base_body_box: Tuple[float, float, float, float],
    tone_key: str,
    has_hat_or_horn: bool = False,
    y_down: bool = False,
    min_gap_mm: float = 0.0,
    tone_aspect_wh: Optional[float] = None,
) -> Dict[str, Any]:
    """Compute target anchor (cx, cy), target height/width (mm), and vertical clearance for a RECORDED
    tone-mark trajectory relative to the base letter's ink_box and body_box.
    - `y_down=False` (default): +x right, +y up (geometric frame).
    - `y_down=True`: +x right, +y down (reading frame used in `robot_compose.py`, where `iy0` is TOP
      above hats/horns and `iy1` is BOTTOM below body/descender).
    NEVER synthesizes or draws strokes — strictly geometric placement metadata for recorded tone videos."""
    if tone_key not in TONE_ANCHOR_SPEC:
        raise ValueError(f"Mã dấu thanh không hợp lệ: {tone_key}")
    spec = TONE_ANCHOR_SPEC[tone_key]
    ix0, iy0, ix1, iy1 = [float(v) for v in base_ink_box]
    bx0, by0, bx1, by1 = [float(v) for v in base_body_box]
    bw = max(bx1 - bx0, 1.0)
    bh = max(by1 - by0, 1.0)
    target_h = bh * float(spec["height_frac"])
    if tone_aspect_wh is not None and tone_aspect_wh > 1e-6:
        max_w = max(bw, 0.72 * bh) * float(spec.get("max_width_frac", 0.75))
        if target_h * float(tone_aspect_wh) > max_w:
            target_h = max_w / float(tone_aspect_wh)
    gap = max(bh * float(spec["y_gap_frac"]), float(min_gap_mm))
    x_frac = float(spec["x_frac"]) + (float(spec["right_shift_on_hat_frac"]) if has_hat_or_horn else 0.0)
    cx = bx0 + bw * x_frac
    if y_down:
        # Reading frame (+y down): ABOVE is smaller y (above iy0/by0); BELOW is larger y (below iy1/by1)
        if spec["zone"] == "ABOVE":
            cy = min(iy0, by0) - gap - 0.5 * target_h
        else:
            cy = max(iy1, by1) + gap + 0.5 * target_h
    else:
        if spec["zone"] == "ABOVE":
            cy = iy1 + gap + 0.5 * target_h
        else:
            cy = min(iy0, by0) - gap - 0.5 * target_h
    return dict(
        tone_key=tone_key,
        zone=spec["zone"],
        y_down=bool(y_down),
        anchor_xy_mm=[round(cx, 3), round(cy, 3)],
        target_height_mm=round(target_h, 3),
        gap_mm=round(gap, 3),
        synthetic_strokes_allowed=False,
        status="PLACEMENT_FRAME_READY_REQUIRES_RECORDED_TONE_VIDEO",
    )


def describe_missing_char(ch: str, missing_base: bool = False, missing_tone: bool = False) -> str:
    """Clear Vietnamese description explaining why a character is missing from the recorded catalog."""
    d = decompose_vietnamese_char(ch)
    if d["tone_key"]:
        parts = []
        if missing_base:
            parts.append(f"chưa có video chữ gốc '{d['base_letter']}'")
        if missing_tone or not parts:
            parts.append(f"chưa có video {d['tone_name_vi']} [{d['tone_key']}]")
        return f"'{d['char']}' (chữ gốc '{d['base_letter']}' + {d['tone_name_vi']} [{d['tone_key']}] — {', '.join(parts)})"
    if d["char"].isdigit():
        return f"'{d['char']}' (chữ số — chưa có video)"
    return f"'{d['char']}' (chưa có video xử lý)"
