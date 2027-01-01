"""Chiều cao chữ tiếng Việt theo mẫu QĐ 31/2002/QĐ-BGDĐT, lưới ô li 0,5u và co giãn đồng dạng.

Thiết kế:
- `co_chu_mm` là chiều cao `1 u` (nhóm chữ `a, ă, â, c, e, ê, i, m, n, o, ô, ơ, u, ư, v, x`).
- 1 ô li = `0,5 u`; dòng kẻ chân `baseline = 0`; gốc ô mỗi chữ đặt trên lưới ngang `0,25` ô li (`0,125 u`).
- Phép biến đổi trên từng ký tự (và từng dấu) là phép đồng dạng phẳng tuyệt đối trong mặt giấy:
  cùng hệ số `s` cho cả X và Y, KHÔNG co giãn chiều sâu Z, KHÔNG đổi Roll/Pitch/Yaw
  (khi giấy xoay góc `theta`, chỉ cộng `theta` vào Yaw và xoay tọa độ một phép cứng duy nhất),
  giữ 100% thứ tự và chiều nét.
- KHÔNG tự thu nhỏ khi vượt tầm với robot: kiểm tầm với + IK, nếu vượt thì tính sẵn cỡ `u`
  lớn nhất vừa tầm với và gợi ý chia dòng để cảnh báo người dùng.
"""
from __future__ import annotations

import copy
import hashlib
import json
import math
import os
from pathlib import Path
import threading
import time
import unicodedata
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np
from . import do_dam_net, goc_but, vung_viet
from ..dung_chung.he_truc import rpy_deg_sang_R, R_sang_rpy_deg_lien_tuc, giay_sang_base

from ..b_lap_lich.dinh_thoi_v425 import ap_dung_dinh_thoi_quydao, tach_che_do_va_w_ref
from ..dung_chung.quy_dao import QuyDao

TOOL_ROOT = Path(__file__).resolve().parents[2]
REPO_ROOT = TOOL_ROOT.parent
CONFIG_PATH = TOOL_ROOT / "configs" / "ti_le_chu_viet.json"
CACHE_DIR = TOOL_ROOT / ".cache_chu"

ENV_TI_LE_CHU_VIET = "TOOL_TICH_HOP_TI_LE_CHU_VIET"
MAC_DINH_TI_LE_CHU_VIET = True  # Đã qua đủ cổng (204/204, 408/408, 85/85, oracle C 368/368)

KHO_GIAY_VUNG_VIET_MM: Dict[str, Tuple[float, float]] = {
    "A4": (267.0, 180.0),  # A4 ngang 297x210 mm trừ lề 15 mm mỗi cạnh
    "A3": (400.0, 267.0),  # A3 ngang 420x297 mm trừ lề 15 mm mỗi cạnh
}



def _ma_net_tay() -> str:
    """Mã dữ liệu nét theo tay (`net_tay_video.json`): đổi dữ liệu thì cache chữ tự tính lại, không dùng nhầm đường cũ."""
    p = TOOL_ROOT / "xu_ly_net_chu" / "data" / "net_tay_video.json"
    return hashlib.sha256(p.read_bytes()).hexdigest()[:6] if p.is_file() else "KHONG"


_GLYPH_CACHE_VERSION = f"TL31_V5_{_ma_net_tay()}"      # V5 (24/12/2026): góc bút theo khối mã hiệu chuẩn lại
_LOCK = threading.RLock()
_CFG_CACHE: Optional[Dict[str, Any]] = None
_CFG_MTIME_NS: Optional[int] = None
_MEM_GLYPH_CACHE: Dict[Tuple[str, str], Dict[str, Any]] = {}
_MEM_TONE_CACHE: Dict[Tuple[str, str], Dict[str, Any]] = {}

_CHU_CAI_THANH_PHAN_DAU_PHU = {"Ă", "Â", "Ê", "I", "Ô", "Ơ", "Ư"}

_NGUYEN_AM_MAP = {
    "A": "A", "Á": "A", "À": "A", "Ả": "A", "Ã": "A", "Ạ": "A",
    "Ă": "Ă", "Ắ": "Ă", "Ằ": "Ă", "Ẳ": "Ă", "Ẵ": "Ă", "Ặ": "Ă",
    "Â": "Â", "Ấ": "Â", "Ầ": "Â", "Ẩ": "Â", "Ẫ": "Â", "Ậ": "Â",
    "E": "E", "É": "E", "È": "E", "Ẻ": "E", "Ẽ": "E", "Ẹ": "E",
    "Ê": "Ê", "Ế": "Ê", "Ề": "Ê", "Ể": "Ê", "Ễ": "Ê", "Ệ": "Ê",
    "I": "I", "Í": "I", "Ì": "I", "Ỉ": "I", "Ĩ": "I", "Ị": "I",
    "O": "O", "Ó": "O", "Ò": "O", "Ỏ": "O", "Õ": "O", "Ọ": "O",
    "Ô": "Ô", "Ố": "Ô", "Ồ": "Ô", "Ổ": "Ô", "Ỗ": "Ô", "Ộ": "Ô",
    "Ơ": "Ơ", "Ớ": "Ơ", "Ờ": "Ơ", "Ở": "Ơ", "Ỡ": "Ơ", "Ợ": "Ơ",
    "U": "U", "Ú": "U", "Ù": "U", "Ủ": "U", "Ũ": "U", "Ụ": "U",
    "Ư": "Ư", "Ứ": "Ư", "Ừ": "Ư", "Ử": "Ư", "Ữ": "Ư", "Ự": "Ư",
    "Y": "Y", "Ý": "Y", "Ỳ": "Y", "Ỷ": "Y", "Ỹ": "Y", "Ỵ": "Y",
}

_COMB_TONE_MAP = {
    "\u0301": "DAU_SAC",
    "\u0300": "DAU_HUYEN",
    "\u0309": "DAU_HOI",
    "\u0303": "DAU_NGA",
    "\u0323": "DAU_NANG",
}


def lay_che_do_ti_le_chu_viet_mac_dinh(cfg: Optional[Dict[str, Any]] = None) -> bool:
    """Đọc cờ bật/tắt chế độ tỉ lệ chữ tiếng Việt từ `cfg` hoặc biến môi trường."""
    if cfg and "ti_le_chu_viet" in cfg and cfg["ti_le_chu_viet"] is not None:
        return bool(cfg["ti_le_chu_viet"])
    raw = str(os.environ.get(ENV_TI_LE_CHU_VIET, "")).strip().lower()
    if raw in ("1", "true", "yes", "on", "bat"):
        return True
    if raw in ("0", "false", "no", "off", "tat"):
        return False
    return bool(MAC_DINH_TI_LE_CHU_VIET)


def doc_cau_hinh_ti_le_chu_viet() -> Dict[str, Any]:
    """Đọc bảng tỉ lệ và tham số bố cục từ `2_tool_dieu_khien/configs/ti_le_chu_viet.json`."""
    global _CFG_CACHE, _CFG_MTIME_NS
    with _LOCK:
        if not CONFIG_PATH.is_file():
            raise FileNotFoundError(f"Không tìm thấy file cấu hình tỉ lệ chữ: {CONFIG_PATH}")
        st_mtime = CONFIG_PATH.stat().st_mtime_ns
        if _CFG_CACHE is not None and _CFG_MTIME_NS == st_mtime:
            return copy.deepcopy(_CFG_CACHE)
        data = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
        _CFG_CACHE = data
        _CFG_MTIME_NS = st_mtime
        return copy.deepcopy(data)


def lay_he_so_chu_cao_u(cfg_tbl: Optional[Dict[str, Any]] = None) -> float:
    """Đọc `he_so_chu_cao_u` (mặc định 2.5u cho nhóm `b, h, k, l, g, y`) từ JSON cấu hình."""
    tbl = cfg_tbl or doc_cau_hinh_ti_le_chu_viet()
    dv = tbl.get("don_vi_mac_dinh") or {}
    val = float(dv.get("he_so_chu_cao_u", 2.5))
    if val <= 1.0:
        raise ValueError(f"he_so_chu_cao_u phải > 1.0, nhận {val}")
    return val


def phan_tich_ky_tu_viet(ch: str) -> Dict[str, Any]:
    """Tách 1 ký tự tiếng Việt thành `base_tok` (vd `Ê`, `Ă`, `A`, `Y`) và `tone_key` (nếu có)."""
    if not ch or ch in (" ", "\n", "\t", "\r"):
        return {"token": ch, "base_tok": ch, "tone_key": None, "zone": None}
    c_up = unicodedata.normalize("NFC", str(ch).upper())
    if c_up == "Đ":
        return {"token": "Đ", "base_tok": "Đ", "tone_key": None, "zone": None}
    nfd = unicodedata.normalize("NFD", c_up)
    tone_key: Optional[str] = None
    kept: List[str] = []
    for sub in nfd:
        if sub in _COMB_TONE_MAP and tone_key is None:
            tone_key = _COMB_TONE_MAP[sub]
        else:
            kept.append(sub)
    base_tok = unicodedata.normalize("NFC", "".join(kept))
    if not base_tok:
        base_tok = c_up
    zone = None
    if tone_key is not None:
        zone = "BELOW" if tone_key == "DAU_NANG" else "ABOVE"
    return {
        "token": c_up,
        "base_tok": base_tok,
        "tone_key": tone_key,
        "zone": zone,
    }


def _spec_ky_tu(base_tok: str, cfg_tbl: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    tbl = cfg_tbl or doc_cau_hinh_ti_le_chu_viet()
    nhom = tbl.get("nhom_ky_tu") or {}
    key = unicodedata.normalize("NFC", str(base_tok).upper())
    if key in nhom:
        sp = dict(nhom[key])
    else:
        info = phan_tich_ky_tu_viet(key)
        b2 = info["base_tok"]
        sp = dict(nhom[b2]) if b2 in nhom else {"y_bot_u": 0.0, "y_top_u": 1.0, "tong_cao_u": 1.0, "nhom": "1u"}

    he_so_cao = lay_he_so_chu_cao_u(tbl)
    nhom_name = str(sp.get("nhom", ""))
    if nhom_name == "2.5u_len":
        sp["y_bot_u"] = 0.0
        sp["y_top_u"] = float(he_so_cao)
        sp["tong_cao_u"] = float(he_so_cao)
    elif nhom_name == "2.5u_xuong":
        sp["y_top_u"] = 1.0
        sp["y_bot_u"] = float(1.0 - he_so_cao)
        sp["tong_cao_u"] = float(he_so_cao)
    elif nhom_name == "1u_duoi":                 # đáy và chiều cao suy từ số đo lúc xử lý ảnh, không ghi tay
        from . import chuan_xu_ly_anh
        sp.update(chuan_xu_ly_anh.cao_chu_co_duoi(key) or {})
    return sp


def _robot_to_reading_canon(xyz_mm: np.ndarray, center_xy: Sequence[float] = (400.0, 0.0), paper_z: float = 0.0) -> Tuple[np.ndarray, np.ndarray]:
    """Đổi XYZ robot (yaw=0) sang tọa độ đọc trên giấy (+x phải, +y xuống) và độ cao Z robot."""
    arr = np.asarray(xyz_mm, dtype=np.float64)
    xr = -(arr[:, 1] - float(center_xy[1]))
    yr = -(arr[:, 0] - float(center_xy[0]))
    zr = arr[:, 2] - float(paper_z)
    return np.column_stack([xr, yr]), zr


def tach_cac_doan_but_xuong(but_xuong: np.ndarray) -> List[Tuple[int, int]]:
    """Trả danh sách `[start_idx, end_idx)` các nét bút xuống liên tiếp."""
    idx_pd = np.flatnonzero(np.asarray(but_xuong, dtype=bool))
    if len(idx_pd) == 0:
        return []
    cuts = np.flatnonzero(np.diff(idx_pd) > 1) + 1
    runs = np.split(idx_pd, cuts)
    return [(int(r[0]), int(r[-1]) + 1) for r in runs if len(r) > 0]


def tach_than_va_dau_phu(
    xy_read: np.ndarray,
    but_xuong: np.ndarray,
    token: str,
    spec: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Tách nét thân chữ và nét dấu phụ phía trên (`Ă, Â, Ê, I, Ô, Ơ, Ư`).

    Quy tắc hình học: chọn nét dài nhất làm nét chính `main`; mọi nét phụ khác
    nằm cao hẳn phía trên `main` (`y_top < main_y_top - 0,15·H_main` và
    `y_bot <= main_y_top + 0,25·H_main`) được tách thành dấu phụ phía trên.
    Các chữ nhiều nét thân (`Đ, K, M, N, P, Q, T, X`) có nét chồng vùng Y với
    thân chính nên luôn giữ nguyên vào thân.
    """
    xy = np.asarray(xy_read, dtype=np.float64)
    pd = np.asarray(but_xuong, dtype=bool)
    runs = tach_cac_doan_but_xuong(pd)
    if not runs:
        raise ValueError(f"Ký tự {token!r} không có mẫu bút xuống nào")

    run_stats: List[Dict[str, Any]] = []
    for r_idx, (i0, i1) in enumerate(runs):
        pts = xy[i0:i1]
        length = float(np.sum(np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1])))) if len(pts) > 1 else 0.0
        run_stats.append(
            {
                "run_idx": r_idx,
                "i0": i0,
                "i1": i1,
                "length_mm": length,
                "x_min": float(np.min(pts[:, 0])),
                "x_max": float(np.max(pts[:, 0])),
                "y_min": float(np.min(pts[:, 1])),
                "y_max": float(np.max(pts[:, 1])),
            }
        )

    main_st = max(run_stats, key=lambda d: (d["length_mm"], d["y_max"] - d["y_min"]))
    h_main = max(float(main_st["y_max"] - main_st["y_min"]), 1e-6)
    main_y_top = float(main_st["y_min"])

    body_mask = np.zeros(len(xy), dtype=bool)
    diac_mask = np.zeros(len(xy), dtype=bool)
    diac_runs: List[int] = []
    body_runs: List[int] = []

    co_dau_phu_hint = bool((spec or {}).get("co_dau_phu", False)) or (
        unicodedata.normalize("NFC", str(token).upper()) in _CHU_CAI_THANH_PHAN_DAU_PHU
    )
    for st in run_stats:
        is_diac = False
        if len(run_stats) >= 2 and st["run_idx"] != main_st["run_idx"] and co_dau_phu_hint:
            if (
                st["y_min"] < main_y_top - 0.15 * h_main
                and st["y_max"] <= main_y_top + 0.25 * h_main
            ):
                is_diac = True
        if is_diac:
            diac_mask[st["i0"] : st["i1"]] = True
            diac_runs.append(st["run_idx"])
        else:
            body_mask[st["i0"] : st["i1"]] = True
            body_runs.append(st["run_idx"])

    if not np.any(body_mask):
        body_mask[pd] = True
        diac_mask[:] = False
        body_runs = [s["run_idx"] for s in run_stats]
        diac_runs = []

    body_pts = xy[body_mask]
    all_pd_pts = xy[pd]
    bx0, by0 = float(np.min(body_pts[:, 0])), float(np.min(body_pts[:, 1]))
    bx1, by1 = float(np.max(body_pts[:, 0])), float(np.max(body_pts[:, 1]))
    ax0, ay0 = float(np.min(all_pd_pts[:, 0])), float(np.min(all_pd_pts[:, 1]))
    ax1, ay1 = float(np.max(all_pd_pts[:, 0])), float(np.max(all_pd_pts[:, 1]))
    body_h = max(by1 - by0, 1e-6)
    body_w = max(bx1 - bx0, 1e-6)

    sp = spec or _spec_ky_tu(token)
    y_bot_u = float(sp.get("y_bot_u", 0.0))
    y_top_u = float(sp.get("y_top_u", 1.0))
    span_u = max(y_top_u - y_bot_u, 1e-6)
    baseline_y_raw = by0 + (y_top_u / span_u) * body_h

    # Nếu chữ có phần dưới dòng kẻ (g, p, q, y), khe hở chữ trong từ lấy theo phần thân trên baseline
    if y_bot_u < -1e-6:
        upper_m = body_mask & (xy[:, 1] <= baseline_y_raw + 0.05 * body_h)
        if np.any(upper_m):
            ux0 = float(np.min(xy[upper_m, 0]))
            ux1 = float(np.max(xy[upper_m, 0]))
        else:
            ux0, ux1 = bx0, bx1
    else:
        ux0, ux1 = bx0, bx1

    return {
        "tu_dong_tach_duoc": True,
        "so_net": len(runs),
        "body_runs": body_runs,
        "diacritic_runs": diac_runs,
        "body_mask": body_mask,
        "diac_mask": diac_mask,
        "body_box": [bx0, by0, bx1, by1],
        "all_box": [ax0, ay0, ax1, ay1],
        "upper_x_span": [ux0, ux1],
        "body_w": body_w,
        "body_h": body_h,
        "baseline_y_raw": float(baseline_y_raw),
        "anchor_raw": [bx0, float(baseline_y_raw)],
    }


def _slug_char(token: str) -> str:
    return "_".join(f"{ord(c):04X}" for c in str(token))


def _estimate_canonical_stroke_width_mm(gc_mod: Any, phien_ban: str, base_tok: str, z_abs_pd: np.ndarray) -> float:
    """Ước lượng bề rộng nét bút thực (mm) trên mẫu gốc (khi không co giãn chiều sâu Z)."""
    try:
        mods = gc_mod._load_xu_ly_anh_modules(phien_ban)
        rc = mods["robot_compose"]
        ep = mods["expressive_path"]
        rr = rc._resolve_token_runs(gc_mod._root_cho_phien_ban(phien_ban), base_tok, data_root=gc_mod.XU_LY_ANH_V424_ROOT)
        if rr.get("ok") and z_abs_pd is not None and len(z_abs_pd) > 0:
            press_vals = np.maximum(0.0, -np.asarray(z_abs_pd, dtype=np.float64))
            widths = np.asarray(ep.width_from_press(press_vals), dtype=np.float64)
            if len(widths) > 0 and np.all(np.isfinite(widths)):
                return round(float(np.median(widths)), 3)
    except Exception:
        pass
    return 1.2


def _lam_min_nut_cung_an_toan(
    xy_read: np.ndarray,
    z_abs: np.ndarray,
    rpy_deg: np.ndarray,
    t_s: np.ndarray,
    but_xuong: np.ndarray,
    *,
    max_ds_pd: float = 1.5,
    max_drpy_pd: float = 4.0,
    max_dz_pd: float = 0.6,
    max_ds_air: float = 4.0,
    max_drpy_air: float = 10.0,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Chia mịn tuyến tính trên đúng đa giác nút gốc để spline bậc 5 B1 không vọt lố Z/trục.

    Bảo toàn nguyên vẹn mọi nút gốc, hình học XY/Z, góc RPY và thứ tự/chiều nét;
    chỉ chèn thêm nút nội suy tuyến tính dọc các đoạn thẳng có bước `ds`, `|dZ|` hoặc `|dRPY|` lớn.
    """
    xy = np.asarray(xy_read, dtype=np.float64)
    z = np.asarray(z_abs, dtype=np.float64)
    rpy_unw = np.degrees(np.unwrap(np.radians(np.asarray(rpy_deg, dtype=np.float64)), axis=0))
    t = np.asarray(t_s, dtype=np.float64)
    pd = np.asarray(but_xuong, dtype=bool)
    if len(xy) < 2:
        return xy.copy(), z.copy(), rpy_unw.copy(), (t - t[0]).copy(), pd.copy()

    out_xy: List[np.ndarray] = [xy[0].copy()]
    out_z: List[float] = [float(z[0])]
    out_rpy: List[np.ndarray] = [rpy_unw[0].copy()]
    out_t: List[float] = [0.0]

    for i in range(1, len(xy)):
        p0 = out_xy[-1]
        z0 = out_z[-1]
        r0 = out_rpy[-1]
        t0 = out_t[-1]
        p1 = xy[i]
        z1 = float(z[i])
        r1 = rpy_unw[i]
        ds = float(math.hypot(math.hypot(float(p1[0] - p0[0]), float(p1[1] - p0[1])), z1 - z0))
        dz = abs(z1 - z0)
        d_rpy = (r1 - r0 + 180.0) % 360.0 - 180.0
        dr = float(np.max(np.abs(d_rpy)))
        if ds <= 1e-9 and dr <= 1e-6:
            continue
        near_paper = bool(pd[i - 1]) or bool(pd[i]) or (z0 < 3.0) or (z1 < 3.0)
        if near_paper:
            n_sub = max(
                1,
                int(math.ceil(ds / max(max_ds_pd, 0.2))),
                int(math.ceil(dr / max(max_drpy_pd, 0.5))),
                int(math.ceil(dz / max(max_dz_pd, 0.1))),
            )
        else:
            n_sub = max(
                1,
                int(math.ceil(ds / max(max_ds_air, 0.5))),
                int(math.ceil(dr / max(max_drpy_air, 1.0))),
            )
        dt_orig = float(t[i] - t[i - 1]) if i < len(t) else 0.05
        dt_tot = max(dt_orig, 0.005 * n_sub)
        for s_idx in range(1, n_sub + 1):
            alpha = float(s_idx) / float(n_sub)
            out_xy.append(p0 + alpha * (p1 - p0))
            out_z.append(z0 + alpha * (z1 - z0))
            out_rpy.append(r0 + alpha * d_rpy)
            out_t.append(t0 + alpha * dt_tot)

    xy_arr = np.asarray(out_xy, dtype=np.float64)
    z_arr = np.asarray(out_z, dtype=np.float64)
    rpy_arr = np.asarray(out_rpy, dtype=np.float64)
    t_arr = np.asarray(out_t, dtype=np.float64)
    for k in range(1, len(t_arr)):
        if t_arr[k] <= t_arr[k - 1] + 1e-4:
            t_arr[k] = t_arr[k - 1] + 1e-4
    pd_arr = z_arr < -0.01
    return xy_arr, z_arr, rpy_arr, t_arr, pd_arr


def lay_ky_tu_chuan(
    base_tok: str,
    phien_ban: str,
    *,
    tao_quy_dao_fn: Optional[Callable[..., QuyDao]] = None,
) -> Dict[str, Any]:
    """Quỹ đạo mẫu của 1 chữ cái, lấy từ dữ liệu 34 chữ đã hoàn thiện (C47: góc bút không xoay tại chỗ)."""
    from . import chu_hoan_thien
    return chu_hoan_thien.lay(unicodedata.normalize("NFC", str(base_tok).upper()), str(phien_ban).strip().upper(), False, tao_quy_dao_fn)


def canh_dau_nang_u(cfg: Dict[str, Any]) -> Tuple[float, float]:
    """(cạnh hộp ĐƯỜNG MŨI BÚT, bề rộng nét) của dấu nặng, theo u. `dau_nang_max_u` là đường kính chấm mực: trừ bề rộng nét thì ra phần bút được đi.
    Trước 31/12 lấy luôn 0,22u làm đường đi nên mực dài gần 0,4u, ra một cái móc chứ không phải dấu chấm."""
    d = float((cfg.get("dau_thanh") or {}).get("dau_nang_max_u", 0.22)); w = do_dam_net.be_rong_chung_u(cfg.get("do_dam_net"))
    return max(d - w, 0.02), w


def lay_dau_thanh_chuan(tone_key: str, phien_ban: str) -> Dict[str, Any]:
    """Quỹ đạo mẫu của 1 dấu thanh, lấy từ dữ liệu đã hoàn thiện."""
    from . import chu_hoan_thien
    return chu_hoan_thien.lay(str(tone_key).strip().upper(), str(phien_ban).strip().upper(), True)


def lay_ky_tu_tho(
    base_tok: str,
    phien_ban: str,
    *,
    tao_quy_dao_fn: Optional[Callable[..., QuyDao]] = None,
) -> Dict[str, Any]:
    """Quỹ đạo tính thẳng từ dữ liệu video (góc bút đo gốc), kích thước gốc ~40 mm (`A..Y, Ă, Â, Đ, Ê, Ô, Ơ, Ư`)."""
    tok = unicodedata.normalize("NFC", str(base_tok).upper())
    ver = str(phien_ban).strip().upper()
    key = (ver, tok)
    with _LOCK:
        if key in _MEM_GLYPH_CACHE:
            return copy.deepcopy(_MEM_GLYPH_CACHE[key])

    CACHE_DIR.mkdir(parents=True, exist_ok=True)
    slug = _slug_char(tok)
    npz_p = CACHE_DIR / f"{_GLYPH_CACHE_VERSION}_{ver}_{slug}.npz"
    json_p = CACHE_DIR / f"{_GLYPH_CACHE_VERSION}_{ver}_{slug}.json"
    if npz_p.is_file() and json_p.is_file():
        try:
            meta = json.loads(json_p.read_text(encoding="utf-8"))
            if meta.get("version") == _GLYPH_CACHE_VERSION:
                with np.load(npz_p) as z:
                    entry = {
                        "token": tok,
                        "phien_ban": ver,
                        "xy_read": np.asarray(z["xy_read"], dtype=np.float64),
                        "z_abs": np.asarray(z["z_abs"], dtype=np.float64),
                        "rpy_deg": np.asarray(z["rpy_deg"], dtype=np.float64),
                        "t_s": np.asarray(z["t_s"], dtype=np.float64),
                        "but_xuong": np.asarray(z["but_xuong"], dtype=bool),
                        "body_mask": np.asarray(z["body_mask"], dtype=bool),
                        "diac_mask": np.asarray(z["diac_mask"], dtype=bool),
                        **{k: v for k, v in meta.items() if k != "version"},
                    }
                with _LOCK:
                    _MEM_GLYPH_CACHE[key] = copy.deepcopy(entry)
                return copy.deepcopy(entry)
        except Exception:
            pass

    from . import ghep_chu as gc_mod

    fn = tao_quy_dao_fn or gc_mod.tao_quy_dao
    qd = fn(
        tok,
        co_chu_mm=40.0,
        khoang_chu=8.0,
        khoang_dong=15.0,
        vi_tri_giay={"tam_xy_mm": [400.0, 0.0], "paper_z_robot_mm": 0.0, "paper_yaw_deg": 0.0},
        cfg={
            "phien_ban_xu_ly_anh": ver,
            "che_do_dinh_thoi_v425": "tat",
            "ti_le_chu_viet": False,
        },
    )
    xy_read, z_abs = _robot_to_reading_canon(qd.xyz_mm, center_xy=(400.0, 0.0), paper_z=0.0)
    rpy_deg = np.asarray(qd.rpy_deg, dtype=np.float64).copy()
    t_s = np.asarray(qd.t_s - qd.t_s[0], dtype=np.float64)
    but_xuong = np.asarray(qd.but_xuong, dtype=bool)
    spec = _spec_ky_tu(tok)
    if ver == "V42.5":
        nhom_s = str(spec.get("nhom", ""))
        if nhom_s in ("2.5u_len", "2.5u_xuong"):
            max_ds_tok = 0.7
        elif float(spec.get("tong_cao_u", 1.0)) >= 1.5:
            max_ds_tok = 1.0
        else:
            max_ds_tok = 1.2
        xy_read, z_abs, rpy_deg, t_s, but_xuong = _lam_min_nut_cung_an_toan(
            xy_read,
            z_abs,
            rpy_deg,
            t_s,
            but_xuong,
            max_ds_pd=max_ds_tok,
            max_drpy_pd=4.0,
            max_dz_pd=0.6,
            max_ds_air=4.0,
            max_drpy_air=10.0,
        )
    sep = tach_than_va_dau_phu(xy_read, but_xuong, tok, spec=spec)
    comp = qd.meta.get("compose_summary") or {}
    b3x_val = None
    # Đọc giới hạn nghiêng & B1 Z từ compose_summary / dữ liệu thật
    tilt_rad = np.radians(rpy_deg)
    cx_w = _estimate_canonical_stroke_width_mm(gc_mod, ver, tok, z_abs[but_xuong])

    entry = {
        "token": tok,
        "phien_ban": ver,
        "xy_read": xy_read,
        "z_abs": z_abs,
        "rpy_deg": rpy_deg,
        "t_s": t_s,
        "but_xuong": but_xuong,
        "body_mask": sep["body_mask"],
        "diac_mask": sep["diac_mask"],
        "body_box": sep["body_box"],
        "all_box": sep["all_box"],
        "upper_x_span": sep["upper_x_span"],
        "body_w": float(sep["body_w"]),
        "body_h": float(sep["body_h"]),
        "baseline_y_raw": float(sep["baseline_y_raw"]),
        "anchor_raw": list(sep["anchor_raw"]),
        "so_net": int(sep["so_net"]),
        "body_runs": list(sep["body_runs"]),
        "diacritic_runs": list(sep["diacritic_runs"]),
        "tu_dong_tach_duoc": bool(sep["tu_dong_tach_duoc"]),
        "b1_z_max_mm": comp.get("b1_z_max_mm"),
        "full_file_z_min_mm": comp.get("full_file_z_min_mm"),
        "be_rong_net_chuan_mm": float(cx_w),
        "spec": spec,
    }
    try:
        np.savez(
            npz_p,
            xy_read=entry["xy_read"],
            z_abs=entry["z_abs"],
            rpy_deg=entry["rpy_deg"],
            t_s=entry["t_s"],
            but_xuong=entry["but_xuong"],
            body_mask=entry["body_mask"],
            diac_mask=entry["diac_mask"],
        )
        json_meta = {
            "version": _GLYPH_CACHE_VERSION,
            "body_box": entry["body_box"],
            "all_box": entry["all_box"],
            "upper_x_span": entry["upper_x_span"],
            "body_w": entry["body_w"],
            "body_h": entry["body_h"],
            "baseline_y_raw": entry["baseline_y_raw"],
            "anchor_raw": entry["anchor_raw"],
            "so_net": entry["so_net"],
            "body_runs": entry["body_runs"],
            "diacritic_runs": entry["diacritic_runs"],
            "tu_dong_tach_duoc": entry["tu_dong_tach_duoc"],
            "b1_z_max_mm": entry["b1_z_max_mm"],
            "full_file_z_min_mm": entry["full_file_z_min_mm"],
            "be_rong_net_chuan_mm": entry["be_rong_net_chuan_mm"],
            "spec": entry["spec"],
        }
        json_p.write_text(json.dumps(json_meta, ensure_ascii=False, indent=1), encoding="utf-8")
    except Exception:
        pass

    with _LOCK:
        _MEM_GLYPH_CACHE[key] = copy.deepcopy(entry)
    return copy.deepcopy(entry)


def lay_dau_thanh_tho(tone_key: str, phien_ban: str) -> Dict[str, Any]:
    """Nạp quỹ đạo gốc 5 dấu thanh (`DAU_SAC/HUYEN/HOI/NGA/NANG`) ở tọa độ đọc."""
    t_key = str(tone_key).strip().upper()
    ver = str(phien_ban).strip().upper()
    key = (ver, t_key)
    with _LOCK:
        if key in _MEM_TONE_CACHE:
            return copy.deepcopy(_MEM_TONE_CACHE[key])

    CACHE_DIR.mkdir(parents=True, exist_ok=True)
    npz_p = CACHE_DIR / f"{_GLYPH_CACHE_VERSION}_{ver}_{t_key}.npz"
    json_p = CACHE_DIR / f"{_GLYPH_CACHE_VERSION}_{ver}_{t_key}.json"
    if npz_p.is_file() and json_p.is_file():
        try:
            meta = json.loads(json_p.read_text(encoding="utf-8"))
            if meta.get("version") == _GLYPH_CACHE_VERSION:
                with np.load(npz_p) as z:
                    entry = {
                        "tone_key": t_key,
                        "phien_ban": ver,
                        "xy_read": np.asarray(z["xy_read"], dtype=np.float64),
                        "z_abs": np.asarray(z["z_abs"], dtype=np.float64),
                        "rpy_deg": np.asarray(z["rpy_deg"], dtype=np.float64),
                        "t_s": np.asarray(z["t_s"], dtype=np.float64),
                        "but_xuong": np.asarray(z["but_xuong"], dtype=bool),
                        **{k: v for k, v in meta.items() if k != "version"},
                    }
                with _LOCK:
                    _MEM_TONE_CACHE[key] = copy.deepcopy(entry)
                return copy.deepcopy(entry)
        except Exception:
            pass

    from . import ghep_chu as gc_mod

    mods = gc_mod._load_xu_ly_anh_modules(ver)
    rc = mods["robot_compose"]
    rde = mods["robot_d1_export"]
    xla_root = gc_mod._root_cho_phien_ban(ver)
    rd, _ = rc.resolve_letter_run(xla_root, t_key, data_root=gc_mod.XU_LY_ANH_V424_ROOT)
    if rd is None:
        raise FileNotFoundError(f"Không tìm thấy dữ liệu gốc dấu thanh {t_key}")

    cfg = dict(rde.DEFAULTS)
    cfg.update(gc_mod._doc_tool_config_v424(ver))
    cfg.update(
        letter_data_root=str(gc_mod.XU_LY_ANH_V424_ROOT),
        paper_yaw_deg=0.0,
        paper_z_robot_mm=0.0,
        letter_center_robot_mm=[400.0, 0.0],
        z_offset_mm=0.0,
        lock_true_video_angle=True,
        small_tilt_keep=1.0,
        medium_tilt_keep=1.0,
        small_tilt_vertical_bias=0.0,
        small_axis_smooth_mm=0.0,
    )
    Rr = rde.paper_to_reading(cfg)
    sig = hashlib.sha256(f"{ver}|{t_key}|scaleZ0".encode("utf-8")).hexdigest()[:16]
    raw_en = rc._load_single_run_entry(xla_root, rd, cfg, sig, Rr, use_disk_cache=False)
    sc_tr = rde.scale_trajectory(dict(P=raw_en["P"], A=raw_en["A"]), np.zeros(2), 1.0, False, cfg)
    dat, _ = rde.to_robot_rows(dict(P=sc_tr["P"], A=sc_tr["A"], t=raw_en["t"]), cfg, np.zeros(2), frame="reading")

    xy_read, z_abs = _robot_to_reading_canon(dat[:, :3], center_xy=(400.0, 0.0), paper_z=0.0)
    rpy_deg = np.asarray(dat[:, 3:6], dtype=np.float64)
    t_s = np.asarray(dat[:, 6] - dat[0, 6], dtype=np.float64)
    pd = z_abs < -0.01
    idx_pd = np.flatnonzero(pd)
    if len(idx_pd) == 0:
        raise RuntimeError(f"Dấu thanh {t_key} không có điểm bút xuống")

    # Giữ phần thân nét + đệm hạ/nhấc ngắn và lấy mẫu d1 gọn (tối đa ~24 điểm cho dấu thanh)
    i0 = max(0, int(idx_pd[0]) - 2)
    i1 = min(len(dat), int(idx_pd[-1]) + 3)
    xy_sub = xy_read[i0:i1]
    z_sub = z_abs[i0:i1]
    rpy_sub = rpy_deg[i0:i1]
    t_sub = t_s[i0:i1] - t_s[i0]
    pd_sub = pd[i0:i1]

    # Lấy mẫu thưa có kiểm soát các điểm bút xuống + giữ nguyên 100% góc RPY & độ sâu Z tại từng nút chọn
    n_pd_keep = 24 if ver == "V42.5" else (4 if t_key == "DAU_NANG" else 14)
    pd_local = np.flatnonzero(pd_sub)
    keep_idx: List[int] = [0]
    if len(pd_local) <= n_pd_keep:
        keep_idx.extend(int(i) for i in pd_local)
    else:
        sel = np.unique(np.round(np.linspace(0, len(pd_local) - 1, n_pd_keep)).astype(int))
        keep_idx.extend(int(pd_local[k]) for k in sel)
    keep_idx.append(len(xy_sub) - 1)
    keep_idx = sorted(set(keep_idx))

    xy_k = xy_sub[keep_idx]
    z_k = z_sub[keep_idx]
    rpy_k = np.degrees(np.unwrap(np.radians(rpy_sub[keep_idx]), axis=0))
    t_k = t_sub[keep_idx] - t_sub[keep_idx[0]]
    # Đảm bảo t_k tăng ngặt
    for j in range(1, len(t_k)):
        if t_k[j] <= t_k[j - 1] + 0.02:
            t_k[j] = t_k[j - 1] + 0.05
    pd_k = z_k < -0.01
    if ver == "V42.5":
        xy_k, z_k, rpy_k, t_k, pd_k = _lam_min_nut_cung_an_toan(
            xy_k,
            z_k,
            rpy_k,
            t_k,
            pd_k,
            max_ds_pd=1.0,
            max_drpy_pd=4.0,
            max_dz_pd=0.6,
            max_ds_air=4.0,
            max_drpy_air=10.0,
        )

    pts_pd = xy_k[pd_k]
    tx0, ty0 = float(np.min(pts_pd[:, 0])), float(np.min(pts_pd[:, 1]))
    tx1, ty1 = float(np.max(pts_pd[:, 0])), float(np.max(pts_pd[:, 1]))
    tw = max(tx1 - tx0, 1e-6)
    th = max(ty1 - ty0, 1e-6)
    center_raw = [0.5 * (tx0 + tx1), 0.5 * (ty0 + ty1)]

    entry = {
        "tone_key": t_key,
        "phien_ban": ver,
        "xy_read": xy_k,
        "z_abs": z_k,
        "rpy_deg": rpy_k,
        "t_s": t_k,
        "but_xuong": pd_k,
        "tone_box": [tx0, ty0, tx1, ty1],
        "tone_w": tw,
        "tone_h": th,
        "center_raw": center_raw,
    }
    try:
        np.savez(
            npz_p,
            xy_read=entry["xy_read"],
            z_abs=entry["z_abs"],
            rpy_deg=entry["rpy_deg"],
            t_s=entry["t_s"],
            but_xuong=entry["but_xuong"],
        )
        json_p.write_text(
            json.dumps(
                {
                    "version": _GLYPH_CACHE_VERSION,
                    "tone_box": entry["tone_box"],
                    "tone_w": entry["tone_w"],
                    "tone_h": entry["tone_h"],
                    "center_raw": entry["center_raw"],
                },
                ensure_ascii=False,
                indent=1,
            ),
            encoding="utf-8",
        )
    except Exception:
        pass

    with _LOCK:
        _MEM_TONE_CACHE[key] = copy.deepcopy(entry)
    return copy.deepcopy(entry)


def _snap_luoi(val_mm: float, grid_step_mm: float) -> float:
    if grid_step_mm <= 1e-9:
        return float(val_mm)
    return float(round(float(val_mm) / grid_step_mm) * grid_step_mm)


def _cau_noi_nhac_but(
    p0: np.ndarray,
    rpy0: np.ndarray,
    p1: np.ndarray,
    rpy1: np.ndarray,
    *,
    lift_abs_mm: float = 12.0,
    speed_mm_s: float = 60.0,
    hz: float = 20.0,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Cầu nối pen-up mịn giữa hai chữ cái hoặc giữa chữ cái với dấu thanh (tọa độ đọc XY + z_abs)."""
    p0 = np.asarray(p0, dtype=np.float64)
    p1 = np.asarray(p1, dtype=np.float64)
    rpy0 = np.asarray(rpy0, dtype=np.float64)
    rpy1 = np.asarray(rpy1, dtype=np.float64)
    xy_dist = float(np.hypot(p1[0] - p0[0], p1[1] - p0[1]))
    d_rpy = (rpy1 - rpy0 + 180.0) % 360.0 - 180.0
    max_drpy = float(np.max(np.abs(d_rpy)))
    z_apex = max(float(p0[2]), float(p1[2]), float(lift_abs_mm))
    path_3d_est = xy_dist + abs(z_apex - float(p0[2])) + abs(z_apex - float(p1[2]))
    dur = max(1.35 * path_3d_est / max(speed_mm_s, 15.0), 0.30)
    n = max(
        int(math.ceil(dur * hz)),
        int(math.ceil(path_3d_est / 3.5)),
        int(math.ceil(max_drpy / 8.0)),
        6,
    )
    u = np.linspace(0.0, 1.0, n + 2)[1:-1]
    s = u**3 * (10.0 - 15.0 * u + 6.0 * u**2)
    xy_mid = p0[:2][None, :] + s[:, None] * (p1[:2] - p0[:2])[None, :]
    z_lin = p0[2] + s * (p1[2] - p0[2])
    z_arc = np.maximum(z_lin, z_lin + (z_apex - np.minimum(p0[2], p1[2])) * 0.45 * np.sin(np.pi * u) ** 0.7)
    z_arc = np.maximum(z_arc, np.where((u > 0.15) & (u < 0.85), max(lift_abs_mm * 0.65, 6.5), z_lin))
    p_mid = np.column_stack([xy_mid, z_arc])
    rpy_mid = rpy0[None, :] + s[:, None] * d_rpy[None, :]
    dt_arr = np.full(len(u), dur / max(len(u) + 1, 1), dtype=np.float64)
    return p_mid, rpy_mid, dt_arr


def _tinh_to_chuoi_dong_de_xuat(tokens_raw: Sequence[Dict[str, Any]], max_cols_u: float) -> str:
    """Tạo chuỗi gợi ý chia dòng (ngắt giữa các từ) sao cho bề rộng nằm gọn trong `max_cols_u`."""
    words: List[str] = []
    cur: List[str] = []
    for t in tokens_raw:
        ch = t["raw_char"]
        if ch == "\n":
            if cur:
                words.append("".join(cur))
                cur = []
            words.append("\n")
        elif ch.isspace():
            if cur:
                words.append("".join(cur))
                cur = []
        else:
            cur.append(ch)
    if cur:
        words.append("".join(cur))

    lines_out: List[str] = [""]
    est_chars = max(int(max_cols_u // 1.25), 2)
    for w in words:
        if w == "\n":
            lines_out.append("")
            continue
        if not lines_out[-1]:
            lines_out[-1] = w
        elif len(lines_out[-1]) + 1 + len(w) <= est_chars:
            lines_out[-1] += " " + w
        else:
            lines_out.append(w)
    return "\\n".join(ln for ln in lines_out if ln)


def bo_cuc_va_ghep_ti_le(
    chuoi: str,
    co_chu_mm: float,
    phien_ban: str,
    *,
    he_so_rong: float = 1.0,
    khoang_chu_u: Optional[float] = None,
    khoang_tu_u: Optional[float] = None,
    khoang_dong_u: Optional[float] = None,
    chieu_rong_dong_mm: float = 0.0,
    tu_xuong_dong: bool = True,
    tao_quy_dao_fn: Optional[Callable[..., QuyDao]] = None,
) -> Dict[str, Any]:
    """Đo, co giãn đồng dạng (hoặc co giãn ngang X khi he_so_rong != 1.0) và đặt ký tự lên lưới ô li `0,5u`."""
    u = float(co_chu_mm)
    if u <= 0.0:
        raise ValueError(f"co_chu_mm (= 1u) phải > 0 khi bật tỉ lệ chữ Việt, nhận {u}")
    w_scale = float(he_so_rong)
    if w_scale <= 0.0:
        raise ValueError(f"he_so_rong phải > 0, nhận {w_scale}")

    cfg_tbl = doc_cau_hinh_ti_le_chu_viet()
    dv = cfg_tbl["don_vi_mac_dinh"]
    bc = cfg_tbl["bo_cuc_theo_u"]
    dt_cfg = cfg_tbl["dau_thanh"]
    he_so_cao_u = lay_he_so_chu_cao_u(cfg_tbl)

    gap_u = float(bc["khe_ho_ky_tu_u"]) if khoang_chu_u is None else float(khoang_chu_u)
    space_u = float(bc["khoang_cach_tu_u"]) if khoang_tu_u is None else float(khoang_tu_u)
    line_u = float(bc["khoang_cach_dong_u"]) if khoang_dong_u is None else float(khoang_dong_u)
    tone_collide_gap_u = float(bc.get("khe_tranh_va_cham_ngang_u", 0.15))
    snap_step_mm = float(dv.get("buoc_luoi_ngang_theo_u", 0.125)) * u

    tone_box_u = float(dt_cfg["o_vuong_u"])
    tone_gap_above_u = float(dt_cfg["khoang_cach_tren_u"])
    tone_gap_below_u = float(dt_cfg["khoang_cach_duoi_u"])
    dau_nang_max_u, nang_rong_u = canh_dau_nang_u(cfg_tbl)

    txt_nfc = unicodedata.normalize("NFC", str(chuoi))
    tokens: List[Dict[str, Any]] = []
    for raw_ch in txt_nfc:
        if raw_ch == "\n":
            tokens.append({"kind": "NL", "raw_char": "\n"})
        elif raw_ch.isspace():
            tokens.append({"kind": "SPACE", "raw_char": " "})
        else:
            pt = phan_tich_ky_tu_viet(raw_ch)
            glyph = lay_ky_tu_chuan(pt["base_tok"], phien_ban, tao_quy_dao_fn=tao_quy_dao_fn)
            spec = _spec_ky_tu(pt["base_tok"], cfg_tbl)
            y_bot_u = float(spec["y_bot_u"])
            y_top_u = float(spec["y_top_u"])
            span_u = max(y_top_u - y_bot_u, 1e-6)
            s_glyph = (span_u * u) / max(float(glyph["body_h"]), 1e-6)

            bbox = glyph["body_box"]
            anchor_x0 = float(bbox[0])
            anchor_y_base = float(bbox[1]) + (y_top_u / span_u) * float(glyph["body_h"])

            # Co giãn đồng dạng theo s_glyph, sau đó nhân he_so_rong riêng cho trục X đọc (khi != 1.0)
            xy_rel = s_glyph * (glyph["xy_read"] - np.array([anchor_x0, anchor_y_base], dtype=np.float64))
            if abs(w_scale - 1.0) > 1e-9:
                xy_rel[:, 0] *= w_scale
            pd_rel = glyph["but_xuong"]
            body_rel = glyph["body_mask"]
            ux0 = s_glyph * (float(glyph["upper_x_span"][0]) - anchor_x0) * w_scale
            ux1 = s_glyph * (float(glyph["upper_x_span"][1]) - anchor_x0) * w_scale

            all_pts_rel = xy_rel[pd_rel]
            full_x0 = float(np.min(all_pts_rel[:, 0]))
            full_x1 = float(np.max(all_pts_rel[:, 0]))
            full_y0 = float(np.min(all_pts_rel[:, 1]))
            full_y1 = float(np.max(all_pts_rel[:, 1]))

            body_pts_rel = xy_rel[body_rel]
            body_x0_rel = float(np.min(body_pts_rel[:, 0]))
            body_x1_rel = float(np.max(body_pts_rel[:, 0]))
            body_y0_rel = float(np.min(body_pts_rel[:, 1]))
            body_y1_rel = float(np.max(body_pts_rel[:, 1]))

            tone_obj = None
            if pt["tone_key"] is not None:
                tg = lay_dau_thanh_chuan(pt["tone_key"], phien_ban)
                if pt["tone_key"] == "DAU_NANG":
                    max_side = max(float(tg["tone_w"]), float(tg["tone_h"]), 1e-6)
                    s_tone = min((dau_nang_max_u * u) / max_side, (tone_box_u * u) / max_side)
                else:
                    s_tone = (tone_box_u * u) / max(float(tg["tone_w"]), float(tg["tone_h"]), 1e-6)
                t_center_raw = np.asarray(tg["center_raw"], dtype=np.float64)
                txy_rel = s_tone * (tg["xy_read"] - t_center_raw[None, :])
                if abs(w_scale - 1.0) > 1e-9:
                    txy_rel[:, 0] *= w_scale
                t_pd_pts = txy_rel[tg["but_xuong"]]
                tw_s = float(np.max(t_pd_pts[:, 0]) - np.min(t_pd_pts[:, 0]))
                th_s = float(np.max(t_pd_pts[:, 1]) - np.min(t_pd_pts[:, 1]))
                cx_t_rel = 0.5 * (ux0 + ux1)
                if pt["zone"] == "ABOVE":
                    # Chữ cái (gồm dấu phụ nếu có) đỉnh là full_y0; dấu thanh nằm trên cách 0,25u
                    bot_t = full_y0 - tone_gap_above_u * u
                    cy_t_rel = bot_t - float(np.max(t_pd_pts[:, 1]))
                else:
                    # Dấu nặng đặt dưới đáy chân chữ (thường baseline=0, hoặc dưới đuôi g/y nếu có)
                    top_t = max(0.0, body_y1_rel) + (tone_gap_below_u + 0.5 * nang_rong_u) * u
                    cy_t_rel = top_t - float(np.min(t_pd_pts[:, 1]))
                txy_placed_rel = txy_rel + np.array([cx_t_rel, cy_t_rel], dtype=np.float64)[None, :]
                t_placed_pd = txy_placed_rel[tg["but_xuong"]]
                full_x0 = min(full_x0, float(np.min(t_placed_pd[:, 0])))
                full_x1 = max(full_x1, float(np.max(t_placed_pd[:, 0])))
                full_y0 = min(full_y0, float(np.min(t_placed_pd[:, 1])))
                full_y1 = max(full_y1, float(np.max(t_placed_pd[:, 1])))
                tone_obj = {
                    "tone_key": pt["tone_key"],
                    "zone": pt["zone"],
                    "s_tone": float(s_tone),
                    "tone_anchor_raw": t_center_raw.tolist(),
                    "tone_offset_rel": [float(cx_t_rel), float(cy_t_rel)],
                    "xy_rel": txy_placed_rel,
                    "z_abs": tg["z_abs"],
                    "rpy_deg": tg["rpy_deg"],
                    "t_s": tg["t_s"] * max(float(s_tone), 0.35),
                    "but_xuong": tg["but_xuong"],
                    "w_mm": tw_s,
                    "h_mm": th_s,
                }

            tokens.append(
                {
                    "kind": "CHAR",
                    "raw_char": raw_ch,
                    "token": pt["token"],
                    "base_tok": pt["base_tok"],
                    "spec": spec,
                    "glyph": glyph,
                    "s_glyph": float(s_glyph),
                    "anchor_raw": [anchor_x0, anchor_y_base],
                    "xy_rel": xy_rel,
                    "z_abs": glyph["z_abs"],
                    "rpy_deg": glyph["rpy_deg"],
                    "t_s": glyph["t_s"] * max(float(s_glyph), 0.35),
                    "but_xuong": pd_rel,
                    "body_mask": body_rel,
                    "body_x0_rel": body_x0_rel,
                    "body_x1_rel": body_x1_rel,
                    "ux0": float(ux0),
                    "ux1": float(ux1),
                    "full_box_rel": [full_x0, full_y0, full_x1, full_y1],
                    "body_y_rel": [body_y0_rel, body_y1_rel],
                    "tone": tone_obj,
                }
            )

    if not any(t["kind"] == "CHAR" for t in tokens):
        raise ValueError("Chuỗi ký tự rỗng")

    # Tách thành từng từ (tính theo từ, không bẻ giữa 1 tiếng)
    words_blk: List[Any] = []
    cur_word: List[Dict[str, Any]] = []
    for t in tokens:
        if t["kind"] == "CHAR":
            cur_word.append(t)
        else:
            if cur_word:
                words_blk.append(cur_word)
                cur_word = []
            if t["kind"] == "NL":
                words_blk.append("NL")
    if cur_word:
        words_blk.append(cur_word)

    gap_mm = gap_u * u
    req_body_gap_mm = max(gap_mm, 0.30 * u) if khoang_chu_u is None else gap_mm
    space_mm = space_u * u
    line_mm = line_u * u if khoang_dong_u is not None else max(line_u, 5.0) * u
    collide_mm = tone_collide_gap_u * u
    max_line_eff = float(chieu_rong_dong_mm) if (tu_xuong_dong and float(chieu_rong_dong_mm) > 0.0) else math.inf

    def _dat_tu_vao_dong(word_list: List[Dict[str, Any]], start_x: float, prev_full_boxes: List[List[float]]) -> Tuple[List[float], float]:
        xs: List[float] = []
        cursor_x = float(start_x)
        prev_boxes = list(prev_full_boxes)
        prev_body_x1: Optional[float] = None
        for ch_obj in word_list:
            bx0 = float(ch_obj["body_x0_rel"])
            bx1 = float(ch_obj["body_x1_rel"])
            if prev_body_x1 is None:
                ox = _snap_luoi(cursor_x - bx0, snap_step_mm)
                while (ox + bx0) < (cursor_x - 1e-9):
                    ox += snap_step_mm
            else:
                ox = _snap_luoi(prev_body_x1 + req_body_gap_mm - bx0, snap_step_mm)
                while (ox + bx0) < (prev_body_x1 + req_body_gap_mm - 1e-9):
                    ox += snap_step_mm
            # Tránh va chạm ngang với dấu thanh / phần lên của chữ trước (nếu chồng theo Y), chỉ nới ngang không thu nhỏ chữ
            fb = ch_obj["full_box_rel"]
            while prev_boxes:
                pb = prev_boxes[-1]
                y_overlap = min(fb[3], pb[3]) - max(fb[1], pb[1]) > -1e-6
                if y_overlap and (ox + fb[0]) < (pb[2] + collide_mm - 1e-9):
                    ox += snap_step_mm
                else:
                    break
            xs.append(ox)
            prev_body_x1 = ox + bx1
            prev_boxes.append([ox + fb[0], fb[1], ox + fb[2], fb[3]])
        end_x = prev_body_x1 if prev_body_x1 is not None else start_x
        return xs, float(end_x)

    lines_placed: List[List[Tuple[Dict[str, Any], float]]] = [[]]
    line_ends_x: List[float] = [0.0]
    line_full_boxes: List[List[List[float]]] = [[]]

    for wd in words_blk:
        if wd == "NL":
            lines_placed.append([])
            line_ends_x.append(0.0)
            line_full_boxes.append([])
            continue
        assert isinstance(wd, list)
        if not lines_placed[-1]:
            start_try = 0.0
            prev_boxes_try: List[List[float]] = []
        else:
            start_try = _snap_luoi(line_ends_x[-1] + space_mm, snap_step_mm)
            prev_boxes_try = line_full_boxes[-1]
        xs_try, end_try = _dat_tu_vao_dong(wd, start_try, prev_boxes_try)
        if lines_placed[-1] and (end_try > max_line_eff + 1e-6):
            lines_placed.append([])
            line_ends_x.append(0.0)
            line_full_boxes.append([])
            xs_try, end_try = _dat_tu_vao_dong(wd, 0.0, [])
        for ch_obj, ox in zip(wd, xs_try):
            fb = ch_obj["full_box_rel"]
            lines_placed[-1].append((ch_obj, ox))
            line_full_boxes[-1].append([ox + fb[0], fb[1], ox + fb[2], fb[3]])
        line_ends_x[-1] = end_try

    # Căn giữa khối chữ trên tờ giấy (theo lưới đồng nhất cho cả dòng và toàn khối)
    placed_items: List[Dict[str, Any]] = []
    lo_all = np.array([math.inf, math.inf], dtype=np.float64)
    hi_all = np.array([-math.inf, -math.inf], dtype=np.float64)
    baselines_raw: List[float] = []

    y_base_cur = 0.0
    nhieu_dong = sum(1 for d in lines_placed if d) > 1
    for line_idx, line_items in enumerate(lines_placed):
        if not line_items:
            y_base_cur += line_mm
            continue
        baselines_raw.append(y_base_cur)
        if nhieu_dong:                     # 31/12: từng dòng tự căn giữa, trước đây các dòng canh theo lề trái của dòng 1
            giua = 0.5 * (min(ox + c["full_box_rel"][0] for c, ox in line_items) + max(ox + c["full_box_rel"][2] for c, ox in line_items))
            line_items = [(c, ox - giua) for c, ox in line_items]
        for ch_obj, ox in line_items:
            fb = ch_obj["full_box_rel"]
            lo_all[0] = min(lo_all[0], ox + fb[0])
            lo_all[1] = min(lo_all[1], y_base_cur + fb[1])
            hi_all[0] = max(hi_all[0], ox + fb[2])
            hi_all[1] = max(hi_all[1], y_base_cur + fb[3])
            placed_items.append(
                {
                    "line_idx": line_idx,
                    "origin_x": float(ox),
                    "baseline_y": float(y_base_cur),
                    "char": ch_obj,
                }
            )
        y_base_cur += line_mm

    center_shift = -0.5 * (lo_all + hi_all)
    # Làm tròn center_shift_x nhẹ? Không cần vì phép tịnh tiến đồng thời khối chữ và lưới ô li là phép biến đổi cứng
    xy_parts: List[np.ndarray] = []
    z_parts: List[np.ndarray] = []
    rpy_parts: List[np.ndarray] = []
    t_parts: List[np.ndarray] = []
    pd_parts: List[bool] = []
    per_char_records: List[Dict[str, Any]] = []

    t_cur = 0.0
    last_end_p: Optional[np.ndarray] = None
    last_end_rpy: Optional[np.ndarray] = None

    for item in placed_items:
        ch_obj = item["char"]
        ox_f = float(item["origin_x"] + center_shift[0])
        oy_f = float(item["baseline_y"] + center_shift[1])
        origin_cell = np.array([ox_f, oy_f], dtype=np.float64)

        xy_ch = ch_obj["xy_rel"] + origin_cell[None, :]
        z_ch = ch_obj["z_abs"].copy()
        rpy_ch = ch_obj["rpy_deg"].copy()
        t_ch = ch_obj["t_s"].copy()
        pd_ch = ch_obj["but_xuong"].copy()

        # Lắp nối chữ trước -> chữ này trên không nếu cần
        start_p = np.array([xy_ch[0, 0], xy_ch[0, 1], z_ch[0]], dtype=np.float64)
        if last_end_p is not None and last_end_rpy is not None:
            p_br, rpy_br, dt_br = _cau_noi_nhac_but(last_end_p, last_end_rpy, start_p, rpy_ch[0])
            if len(p_br) > 0:
                xy_parts.append(p_br[:, :2])
                z_parts.append(p_br[:, 2])
                rpy_parts.append(rpy_br)
                t_b = t_cur + np.cumsum(dt_br)
                t_parts.append(t_b)
                pd_parts.extend([False] * len(p_br))
                t_cur = float(t_b[-1]) + 0.03

        idx_start = sum(len(a) for a in xy_parts)
        xy_parts.append(xy_ch)
        z_parts.append(z_ch)
        rpy_parts.append(rpy_ch)
        t_parts.append(t_cur + t_ch)
        pd_parts.extend(bool(b) for b in pd_ch)
        idx_end_base = idx_start + len(xy_ch)
        t_cur = float(t_parts[-1][-1]) + 0.03

        last_end_p = np.array([xy_ch[-1, 0], xy_ch[-1, 1], z_ch[-1]], dtype=np.float64)
        last_end_rpy = rpy_ch[-1].copy()

        tone_idx_range: Optional[List[int]] = None
        if ch_obj["tone"] is not None:
            tn = ch_obj["tone"]
            txy = tn["xy_rel"] + origin_cell[None, :]
            tz = tn["z_abs"].copy()
            trpy = tn["rpy_deg"].copy()
            tt = tn["t_s"].copy()
            tpd = tn["but_xuong"].copy()

            t_start_p = np.array([txy[0, 0], txy[0, 1], tz[0]], dtype=np.float64)
            p_br_t, rpy_br_t, dt_br_t = _cau_noi_nhac_but(last_end_p, last_end_rpy, t_start_p, trpy[0])
            if len(p_br_t) > 0:
                xy_parts.append(p_br_t[:, :2])
                z_parts.append(p_br_t[:, 2])
                rpy_parts.append(rpy_br_t)
                t_bt = t_cur + np.cumsum(dt_br_t)
                t_parts.append(t_bt)
                pd_parts.extend([False] * len(p_br_t))
                t_cur = float(t_bt[-1]) + 0.03

            t_i0 = sum(len(a) for a in xy_parts)
            xy_parts.append(txy)
            z_parts.append(tz)
            rpy_parts.append(trpy)
            t_parts.append(t_cur + tt)
            pd_parts.extend(bool(b) for b in tpd)
            t_i1 = t_i0 + len(txy)
            tone_idx_range = [t_i0, t_i1]
            t_cur = float(t_parts[-1][-1]) + 0.03
            last_end_p = np.array([txy[-1, 0], txy[-1, 1], tz[-1]], dtype=np.float64)
            last_end_rpy = trpy[-1].copy()

        spec = ch_obj["spec"]
        by_top_u = float((oy_f - (oy_f + ch_obj["body_y_rel"][0])) / u)
        by_bot_u = float((oy_f - (oy_f + ch_obj["body_y_rel"][1])) / u)
        per_char_records.append(
            {
                "raw_char": ch_obj["raw_char"],
                "token": ch_obj["token"],
                "base_tok": ch_obj["base_tok"],
                "line_idx": int(item["line_idx"]),
                "origin_x_mm": round(ox_f, 6),
                "baseline_y_mm": round(oy_f, 6),
                "scale_factor": round(float(ch_obj["s_glyph"]), 6),
                "anchor_raw": list(ch_obj["anchor_raw"]),
                "nhom": spec.get("nhom"),
                "muc_tieu_y_bot_u": float(spec["y_bot_u"]),
                "muc_tieu_y_top_u": float(spec["y_top_u"]),
                "muc_tieu_cao_u": float(spec["tong_cao_u"]),
                "thuc_te_y_bot_u": round(by_bot_u, 6),
                "thuc_te_y_top_u": round(by_top_u, 6),
                "thuc_te_cao_mm": round(float(ch_obj["body_y_rel"][1] - ch_obj["body_y_rel"][0]), 4),
                "be_rong_net_chuan_mm": float(ch_obj["glyph"]["be_rong_net_chuan_mm"]),
                "ty_le_net_tren_u": round(float(ch_obj["glyph"]["be_rong_net_chuan_mm"]) / u, 4),
                "base_idx_range": [idx_start, idx_end_base],
                "tone_idx_range": tone_idx_range,
                "tone_info": None
                if ch_obj["tone"] is None
                else {
                    "tone_key": ch_obj["tone"]["tone_key"],
                    "zone": ch_obj["tone"]["zone"],
                    "s_tone": round(float(ch_obj["tone"]["s_tone"]), 6),
                    "tone_anchor_raw": list(ch_obj["tone"]["tone_anchor_raw"]),
                    "tone_origin_mm": [
                        round(ox_f + float(ch_obj["tone"]["tone_offset_rel"][0]), 6),
                        round(oy_f + float(ch_obj["tone"]["tone_offset_rel"][1]), 6),
                    ],
                    "w_mm": round(float(ch_obj["tone"]["w_mm"]), 3),
                    "h_mm": round(float(ch_obj["tone"]["h_mm"]), 3),
                },
            }
        )

    xy_all = np.vstack(xy_parts)
    z_all = np.concatenate(z_parts)
    rpy_all = np.vstack(rpy_parts)
    t_all = np.concatenate(t_parts)
    pd_all = np.asarray(pd_parts, dtype=bool)
    block_centered = [
        float(lo_all[0] + center_shift[0]),
        float(lo_all[1] + center_shift[1]),
        float(hi_all[0] + center_shift[0]),
        float(hi_all[1] + center_shift[1]),
    ]
    baselines_centered = [float(b + center_shift[1]) for b in baselines_raw]

    avg_stroke_w = float(np.mean([r["be_rong_net_chuan_mm"] for r in per_char_records]))
    if abs(he_so_cao_u - 2.5) <= 1e-6:
        cac_duong_u = list(dv.get("cac_duong_luoi_u", [-1.5, -1.0, 0.0, 1.0, 1.25, 1.5, 2.0, 2.5]))
    else:
        base_u = [x for x in dv.get("cac_duong_luoi_u", [-1.5, -1.0, 0.0, 1.0, 1.25, 1.5, 2.0, 2.5]) if abs(x - 2.5) > 1e-6 and abs(x + 1.5) > 1e-6]
        cac_duong_u = sorted(set(base_u + [round(1.0 - he_so_cao_u, 4), round(he_so_cao_u, 4)]))
    bo_cuc_out = {
        "u_mm": u,
        "he_so_chu_cao_u": float(he_so_cao_u),
        "he_so_rong": float(w_scale),
        "dong_dang": bool(abs(w_scale - 1.0) <= 1e-9),
        "o_li_mm": float(dv.get("o_li_theo_u", 0.5)) * u,
        "buoc_luoi_ngang_mm": snap_step_mm,
        "cac_duong_luoi_u": cac_duong_u,
        "xy_read": xy_all,
        "z_abs": z_all,
        "rpy_deg": rpy_all,
        "t_s": t_all,
        "but_xuong": pd_all,
        "block_box_read_mm": block_centered,
        "baselines_read_y_mm": baselines_centered,
        "center_shift_read_mm": [float(center_shift[0]), float(center_shift[1])],
        "char_records": per_char_records,
        "be_rong_net_tb_mm": round(avg_stroke_w, 3),
        "ty_le_net_tren_u": round(avg_stroke_w / u, 4),
        "canh_bao_net_manh": (avg_stroke_w / u) < 0.02 or (avg_stroke_w / u) > 0.25,
        "de_xuat_chia_dong_hint": _tinh_to_chuoi_dong_de_xuat(tokens, 6.0),
        "tokens": tokens,
    }
    kh_info = tinh_khe_ho_than_chu_theo_tieng(bo_cuc_out)
    bo_cuc_out["khe_ho_than_chu"] = kh_info
    return bo_cuc_out


def tinh_khe_ho_than_chu_theo_tieng(bo_cuc: Dict[str, Any], nguon_u_toi_thieu: float = 0.30) -> Dict[str, Any]:
    """Đo `khe_ho_nho_nhat` (mm và theo `u`) giữa các thân chữ liền kề trong từng tiếng (không tính dấu thanh/dấu phụ)."""
    u = float(bo_cuc["u_mm"])
    xy = np.asarray(bo_cuc["xy_read"], dtype=np.float64)
    recs = bo_cuc["char_records"]
    tokens = bo_cuc["tokens"]

    words: List[List[Tuple[Dict[str, Any], Dict[str, Any]]]] = []
    cur: List[Tuple[Dict[str, Any], Dict[str, Any]]] = []
    rec_idx = 0
    for tk in tokens:
        if tk.get("kind") == "CHAR":
            cur.append((recs[rec_idx], tk))
            rec_idx += 1
        else:
            if cur:
                words.append(cur)
                cur = []
    if cur:
        words.append(cur)

    theo_tieng: List[Dict[str, Any]] = []
    min_all_mm: Optional[float] = None
    min_all_word: str = ""
    min_all_pair: str = ""

    for wd in words:
        word_str = "".join(r["raw_char"] for r, _ in wd)
        line_idx = int(wd[0][0]["line_idx"])
        min_w_mm: Optional[float] = None
        min_w_pair: str = ""
        for (ra, tka), (rb, tkb) in zip(wd, wd[1:]):
            if int(ra["line_idx"]) != int(rb["line_idx"]):
                continue
            ia0, ia1 = ra["base_idx_range"]
            ib0, ib1 = rb["base_idx_range"]
            pts_a = xy[ia0:ia1][np.asarray(tka["body_mask"], dtype=bool)]
            pts_b = xy[ib0:ib1][np.asarray(tkb["body_mask"], dtype=bool)]
            if len(pts_a) == 0 or len(pts_b) == 0:
                continue
            gap_x_mm = float(np.min(pts_b[:, 0]) - np.max(pts_a[:, 0]))
            dmat = np.linalg.norm(pts_a[:, None, :] - pts_b[None, :, :], axis=2)
            gap_2d_mm = float(np.min(dmat))
            gap_mm = min(gap_x_mm, gap_2d_mm)
            pair_lbl = f"{ra['raw_char']}-{rb['raw_char']}"
            if min_w_mm is None or gap_mm < min_w_mm:
                min_w_mm = gap_mm
                min_w_pair = pair_lbl
        if min_w_mm is not None:
            min_w_u = min_w_mm / max(u, 1e-9)
            dat_03u = bool(min_w_u >= float(nguon_u_toi_thieu) - 1e-6)
            if min_all_mm is None or min_w_mm < min_all_mm:
                min_all_mm = min_w_mm
                min_all_word = word_str
                min_all_pair = min_w_pair
            theo_tieng.append(
                {
                    "tieng": word_str,
                    "line_idx": line_idx,
                    "so_ky_tu": len(wd),
                    "khe_ho_nho_nhat_mm": round(float(min_w_mm), 3),
                    "khe_ho_nho_nhat_u": round(float(min_w_u), 4),
                    "cap_nho_nhat": min_w_pair,
                    "dat_03u": dat_03u,
                }
            )
        else:
            theo_tieng.append(
                {
                    "tieng": word_str,
                    "line_idx": line_idx,
                    "so_ky_tu": len(wd),
                    "khe_ho_nho_nhat_mm": None,
                    "khe_ho_nho_nhat_u": None,
                    "cap_nho_nhat": "",
                    "dat_03u": True,
                }
            )

    min_all_u = None if min_all_mm is None else round(float(min_all_mm / max(u, 1e-9)), 4)
    min_all_mm_r = None if min_all_mm is None else round(float(min_all_mm), 3)
    dat_tat_ca = all(bool(item["dat_03u"]) for item in theo_tieng)
    summary_parts = [
        f"{it['tieng']}:{it['khe_ho_nho_nhat_mm']:.2f}mm({it['khe_ho_nho_nhat_u']:.3f}u)[{it['cap_nho_nhat']}]"
        for it in theo_tieng
        if it["khe_ho_nho_nhat_mm"] is not None
    ]
    return {
        "nguon_toi_thieu_u": float(nguon_u_toi_thieu),
        "theo_tieng": theo_tieng,
        "khe_ho_nho_nhat_mm": min_all_mm_r,
        "khe_ho_nho_nhat_u": min_all_u,
        "tieng_nho_nhat": min_all_word,
        "cap_nho_nhat": min_all_pair,
        "dat_tat_ca_03u": bool(dat_tat_ca),
        "khe_ho_theo_tieng_str": "; ".join(summary_parts),
    }


def chuyen_sang_he_robot_cung(
    bo_cuc: Dict[str, Any],
    *,
    letter_center_robot_mm: Sequence[float] = (400.0, 0.0),
    paper_z_robot_mm: float = 0.0,
    paper_yaw_deg: float = 0.0,
    z_offset_mm: float = 0.0,
    cfg_plane: Optional[Dict[str, Any]] = None,
    rde_mod: Optional[Any] = None,
) -> Tuple[np.ndarray, np.ndarray]:
    """Biến đổi cứng toàn bộ quỹ đạo & lưới từ hệ đọc trên giấy sang hệ robot.

    Khi xoay tờ giấy một góc `theta = paper_yaw_deg` quanh trục pháp tuyến (Z robot),
    toàn bộ tọa độ (X, Y) và góc `Yaw` cùng quay một phép cứng `theta`,
    giữ nguyên `Roll`, `Pitch` và độ sâu `Z`.
    """
    xy_r = np.asarray(bo_cuc["xy_read"], dtype=np.float64)
    z_abs = np.asarray(bo_cuc["z_abs"], dtype=np.float64)
    rpy_c = np.asarray(bo_cuc["rpy_deg"], dtype=np.float64)

    # Reading (+x phải, +y xuống) -> robot trước xoay: x_0 = -y_read, y_0 = -x_read
    x0 = -xy_r[:, 1]
    y0 = -xy_r[:, 0]
    cfg = dict(cfg_plane or {}, letter_center_robot_mm=letter_center_robot_mm,
               paper_z_robot_mm=paper_z_robot_mm, paper_yaw_deg=paper_yaw_deg)
    R, center = giay_sang_base(cfg)
    if (cfg.get("paper_plane") or {}).get("enabled"):
        xyz_out = np.column_stack([x0, y0, z_abs]) @ R.T + center
        xyz_out[:, 2] += z_offset_mm
        rpy_out = R_sang_rpy_deg_lien_tuc(R @ rpy_deg_sang_R(rpy_c), rpy_c[0] if len(rpy_c) else None)
    else:
        ct, st = R[0, 0], R[1, 0]
        xyz_out = np.column_stack([center[0] + (ct*x0 - st*y0), center[1] + (st*x0 + ct*y0),
                                   center[2] + z_offset_mm + z_abs])
        rpy_out = rpy_c.copy()
        rpy_out[:, 2] += float(paper_yaw_deg)
    return xyz_out, rpy_out


def kiem_tra_tam_voi_va_ik_ti_le(
    xyz_mm: np.ndarray,
    rpy_deg: np.ndarray,
    ik_mod: Any,
    ts_mod: Any,
) -> Dict[str, Any]:
    """Kiểm tra tầm với hình học & giải IK liên tục bằng đúng `dh_nghich.py`."""
    r_xy = np.hypot(xyz_mm[:, 0], xyz_mm[:, 1])
    r_3d = np.linalg.norm(xyz_mm, axis=1)
    tam_voi = {
        "r_xy_max_mm": round(float(r_xy.max()), 3),
        "r_3d_max_mm": round(float(r_3d.max()), 3),
        "r_tcp_max_gioi_han_mm": round(float(ts_mod.R_TCP_MAX_MM), 3),
        "z_min_mm": round(float(xyz_mm[:, 2].min()), 3),
        "z_max_mm": round(float(xyz_mm[:, 2].max()), 3),
        "z_gioi_han_mm": [round(float(ts_mod.Z_TCP_MIN_MM), 3), round(float(ts_mod.Z_TCP_MAX_MM), 3)],
        "trong_tam_voi_hinh_hoc": bool(
            float(r_3d.max()) <= float(ts_mod.R_TCP_MAX_MM) + 1e-6
            and float(xyz_mm[:, 2].min()) >= float(ts_mod.Z_TCP_MIN_MM) - 1e-6
            and float(xyz_mm[:, 2].max()) <= float(ts_mod.Z_TCP_MAX_MM) + 1e-6
        ),
    }
    q0_rad = np.radians([float(s) for s in ik_mod.Q0_MAC_DINH.split(",")])
    Rs = rpy_deg_sang_R(rpy_deg)
    Q_rad, loi_ik, nhay_ik = ik_mod.ik_lien_tuc(Rs, xyz_mm, q0_rad)

    q_min_margin_deg: Optional[float] = None
    if not loi_ik:
        q_deg: Optional[np.ndarray] = np.degrees(Q_rad)
        q_min = np.asarray(ts_mod.Q_MIN_DO, dtype=np.float64)
        q_max = np.asarray(ts_mod.Q_MAX_DO, dtype=np.float64)
        q_min_margin_deg = round(float(np.min(np.minimum(q_deg - q_min[None, :], q_max[None, :] - q_deg))), 3)
        q_range_deg = [[round(float(q_deg[:, j].min()), 3), round(float(q_deg[:, j].max()), 3)] for j in range(6)]
    else:
        q_deg = None
        q_range_deg = None

    failed_points = [
        {
            "index": int(k),
            "row_excel_1based": int(k) + 2,
            "xyz_mm": [round(float(v), 3) for v in xyz_mm[int(k)]],
            "rpy_deg": [round(float(v), 3) for v in rpy_deg[int(k)]],
            "reason": str(reason),
        }
        for k, reason in loi_ik[:50]
    ]
    branch_jumps = [
        {
            "index": int(k),
            "joint": int(j) + 1,
            "from_deg": round(float(np.degrees(a)), 3),
            "to_deg": round(float(np.degrees(b)), 3),
        }
        for k, j, a, b, *_ in nhay_ik[:50]
    ]
    ik_status = "IK_OK" if (not loi_ik and not nhay_ik) else ("IK_FAILED" if loi_ik else "IK_BRANCH_JUMP")
    ik_info = {
        "ok": len(loi_ik) == 0,
        "status": ik_status,
        "failed_count": int(len(loi_ik)),
        "failed_points": failed_points,
        "jump_count": int(len(nhay_ik)),
        "branch_jumps": branch_jumps,
        "q_range_deg": q_range_deg,
        "q_min_margin_deg": q_min_margin_deg,
        "dh": {
            "nguon_datn": ("v461" if abs(float(ts_mod.D_MM[0]) - 134.0) < 1e-6 else "datn_v1"),      # nhận theo d1: d6 đổi được
            "source": (
                "2_tool_dieu_khien/nguon_v461/python/modules/thong_so_robot.py"
                if abs(float(ts_mod.D_MM[0]) - 134.0) < 1e-6
                else "giao_dien_dieu_khien_stm32/modules/thong_so_robot.py"
            ),
            "a_mm": list(ts_mod.A_MM),
            "d_mm": list(ts_mod.D_MM),
            "alpha_deg": list(ts_mod.ALPHA_DO),
            "q_min_deg": list(ts_mod.Q_MIN_DO),
            "q_max_deg": list(ts_mod.Q_MAX_DO),
            "pulses_per_rev": float(getattr(ts_mod, "MOTOR_PULSES_PER_REV", 400.0)),
        },
    }
    return {
        "tam_voi_robot": tam_voi,
        "ik_info": ik_info,
        "q_deg": q_deg,
        "vua_tam_voi_va_ik": bool(tam_voi["trong_tam_voi_hinh_hoc"] and len(loi_ik) == 0 and len(nhay_ik) == 0),
    }


def tinh_de_xuat_khi_vuot_tam_voi(
    chuoi: str,
    co_chu_mm: float,
    phien_ban: str,
    *,
    letter_center_robot_mm: Sequence[float],
    paper_z_robot_mm: float,
    paper_yaw_deg: float,
    z_offset_mm: float,
    chieu_rong_dong_mm: float,
    tu_xuong_dong: bool,
    ik_mod: Any,
    ts_mod: Any,
    cfg_plane: Optional[Dict[str, Any]] = None,
    rde_mod: Optional[Any] = None,
    tao_quy_dao_fn: Optional[Callable[..., QuyDao]] = None,
) -> Dict[str, Any]:
    """Khi chữ vượt tầm với robot: KHÔNG tự thu nhỏ; tính cỡ `u` lớn nhất vừa và gợi ý chia dòng."""
    def _fits_u(u_test: float, line_w: float) -> bool:
        bc = bo_cuc_va_ghep_ti_le(
            chuoi,
            u_test,
            phien_ban,
            chieu_rong_dong_mm=line_w,
            tu_xuong_dong=bool(line_w > 0),
            tao_quy_dao_fn=tao_quy_dao_fn,
        )
        xyz, rpy = chuyen_sang_he_robot_cung(
            bc,
            letter_center_robot_mm=letter_center_robot_mm,
            paper_z_robot_mm=paper_z_robot_mm,
            paper_yaw_deg=paper_yaw_deg,
            z_offset_mm=z_offset_mm,
            cfg_plane=cfg_plane,
            rde_mod=rde_mod,
        )
        chk = kiem_tra_tam_voi_va_ik_ti_le(xyz, rpy, ik_mod, ts_mod)
        return bool(chk["vua_tam_voi_va_ik"])

    # 1. Thử đề xuất chia nhiều dòng ở chính cỡ u hiện tại (nếu chưa ép chiều rộng nhỏ ~260 mm)
    de_xuat_dong = None
    words = [w for w in str(chuoi).replace("\n", " ").split(" ") if w]
    if len(words) > 1:
        for lw_cand in (260.0, 200.0, 150.0):
            bc_w = bo_cuc_va_ghep_ti_le(
                chuoi,
                co_chu_mm,
                phien_ban,
                chieu_rong_dong_mm=lw_cand,
                tu_xuong_dong=True,
                tao_quy_dao_fn=tao_quy_dao_fn,
            )
            xyz_w, rpy_w = chuyen_sang_he_robot_cung(
                bc_w,
                letter_center_robot_mm=letter_center_robot_mm,
                paper_z_robot_mm=paper_z_robot_mm,
                paper_yaw_deg=paper_yaw_deg,
                z_offset_mm=z_offset_mm,
                cfg_plane=cfg_plane,
                rde_mod=rde_mod,
            )
            if kiem_tra_tam_voi_va_ik_ti_le(xyz_w, rpy_w, ik_mod, ts_mod)["vua_tam_voi_va_ik"]:
                # Dựng chuỗi phân dòng từ line_idx thực tế
                by_ln: Dict[int, List[str]] = {}
                for rec in bc_w["char_records"]:
                    by_ln.setdefault(rec["line_idx"], []).append(rec["raw_char"])
                de_xuat_dong = f"Chia dòng rộng ≤ {lw_cand:.0f} mm ({len(by_ln)} dòng)"
                break
        if de_xuat_dong is None:
            # Gợi ý số dòng dựa theo số từ
            n_lines = max(2, min(len(words), 4))
            de_xuat_dong = f"Chia {n_lines} dòng (~{math.ceil(len(words)/n_lines)} từ/dòng) kết hợp giảm u"
    else:
        de_xuat_dong = "1 từ duy nhất quá dài — cần giảm cỡ u"

    # 2. Tìm u_max vừa tầm với + IK bằng chia đôi
    lo, hi = 4.0, float(co_chu_mm)
    best_u = 0.0
    if _fits_u(lo, chieu_rong_dong_mm if tu_xuong_dong else 260.0):
        best_u = lo
        for _ in range(12):
            mid = 0.5 * (lo + hi)
            if _fits_u(mid, chieu_rong_dong_mm if tu_xuong_dong else 260.0):
                best_u = mid
                lo = mid
            else:
                hi = mid
    return {
        "vuot_tam_voi": True,
        "tu_thu_nho": False,
        "u_yeu_cau_mm": round(float(co_chu_mm), 2),
        "u_max_vua_tam_voi_mm": round(float(best_u), 1),
        "de_xuat_chia_dong": de_xuat_dong,
        "thong_bao": (
            f"VƯỢT TẦM VỚI ROBOT tại u = {co_chu_mm:g} mm (KHÔNG tự thu nhỏ). "
            f"Cỡ u lớn nhất vừa tầm với: {best_u:.1f} mm; {de_xuat_dong}."
        ),
    }


def kiem_tra_kho_giay_va_de_xuat(
    chuoi: str,
    co_chu_mm: float,
    phien_ban: str,
    kho_giay: Optional[str],
    block_box_read_mm: Sequence[float],
    *,
    vua_tam_voi_va_ik: bool = True,
    letter_center_robot_mm: Sequence[float] = (400.0, 0.0),
    paper_z_robot_mm: float = 0.0,
    paper_yaw_deg: float = 0.0,
    z_offset_mm: float = 0.0,
    ik_mod: Any = None,
    ts_mod: Any = None,
    cfg_plane: Optional[Dict[str, Any]] = None,
    rde_mod: Optional[Any] = None,
    tao_quy_dao_fn: Optional[Callable[..., QuyDao]] = None,
) -> Dict[str, Any]:
    """Kiểm tra khối chữ theo vùng viết khổ giấy A4/A3 (giao với tầm với robot), KHÔNG tự thu nhỏ."""
    kg = str(kho_giay or "FREE").strip().upper()
    if kg not in KHO_GIAY_VUNG_VIET_MM:
        return {
            "kho_giay": "FREE",
            "vua_giay": True,
            "vua_tam_voi_va_ik": bool(vua_tam_voi_va_ik),
            "tu_thu_nho": False,
            "thong_bao": None,
        }

    w_lim, h_lim = KHO_GIAY_VUNG_VIET_MM[kg]
    blk = [float(x) for x in block_box_read_mm]
    w_blk = max(0.0, blk[2] - blk[0])
    h_blk = max(0.0, blk[3] - blk[1])
    vua_giay = bool(w_blk <= w_lim + 1e-6 and h_blk <= h_lim + 1e-6)
    vua_tat_ca = bool(vua_giay and vua_tam_voi_va_ik)
    if vua_tat_ca:
        return {
            "kho_giay": kg,
            "vung_viet_mm": [w_lim, h_lim],
            "khoi_chu_mm": [round(w_blk, 1), round(h_blk, 1)],
            "vua_giay": True,
            "vua_tam_voi_va_ik": True,
            "tu_thu_nho": False,
            "u_yeu_cau_mm": round(float(co_chu_mm), 2),
            "u_max_mm": round(float(co_chu_mm), 1),
            "so_dong_de_xuat": 1,
            "thong_bao": None,
        }

    def _eval_u(u_test: float) -> Tuple[bool, int]:
        bc_t = bo_cuc_va_ghep_ti_le(
            chuoi,
            u_test,
            phien_ban,
            chieu_rong_dong_mm=w_lim,
            tu_xuong_dong=True,
            tao_quy_dao_fn=tao_quy_dao_fn,
        )
        bb = bc_t["block_box_read_mm"]
        wt = float(bb[2] - bb[0])
        ht = float(bb[3] - bb[1])
        n_lines = max(1, len(bc_t.get("baselines_read_y_mm") or []))
        if wt > w_lim + 1e-6 or ht > h_lim + 1e-6:
            return False, n_lines
        if ik_mod is not None and ts_mod is not None:
            xyz_t, rpy_t = chuyen_sang_he_robot_cung(
                bc_t,
                letter_center_robot_mm=letter_center_robot_mm,
                paper_z_robot_mm=paper_z_robot_mm,
                paper_yaw_deg=paper_yaw_deg,
                z_offset_mm=z_offset_mm,
                cfg_plane=cfg_plane,
                rde_mod=rde_mod,
            )
            chk_t = kiem_tra_tam_voi_va_ik_ti_le(xyz_t, rpy_t, ik_mod, ts_mod)
            return bool(chk_t["vua_tam_voi_va_ik"]), n_lines
        return True, n_lines

    # Kiểm thử chia dòng ở chính cỡ u hiện tại trước (thử w_lim hoặc số dòng thực tế)
    vua_chia_dong_u_goc, n_dong_u_goc = _eval_u(float(co_chu_mm))
    best_u = 0.0
    best_lines = max(1, n_dong_u_goc)
    lo, hi = 4.0, float(co_chu_mm)
    ok_lo, lines_lo = _eval_u(lo)
    if ok_lo:
        best_u = lo
        best_lines = lines_lo
        for _ in range(12):
            mid = 0.5 * (lo + hi)
            ok_mid, lines_mid = _eval_u(mid)
            if ok_mid:
                best_u = mid
                best_lines = lines_mid
                lo = mid
            else:
                hi = mid

    # Ước lượng thêm số dòng tối thiểu cần thiết nếu vẫn muốn giữ gần cỡ chữ hiện tại
    words = [w for w in str(chuoi).replace("\n", " ").split(" ") if w]
    n_dong_de_xuat = max(best_lines, 1)
    if len(words) > 1 and not vua_chia_dong_u_goc:
        n_dong_uoc = max(n_dong_u_goc, math.ceil(w_blk / max(w_lim, 1e-6)))
        n_dong_de_xuat = max(n_dong_de_xuat, min(len(words), max(2, int(n_dong_uoc))))

    ly_do = []
    if not vua_giay:
        ly_do.append(f"khối chữ {w_blk:.1f}×{h_blk:.1f} mm > vùng viết {kg} ({w_lim:.0f}×{h_lim:.0f} mm)")
    if not vua_tam_voi_va_ik:
        ly_do.append("vượt tầm với / IK robot")
    ly_do_str = " và ".join(ly_do) if ly_do else f"không vừa {kg}"
    de_xuat_str = f"Đề xuất: chia {n_dong_de_xuat} dòng và đặt u ≤ {best_u:.1f} mm (hoặc chọn A3/FREE)"
    msg = (
        f"KHÔNG VỪA {kg}: {ly_do_str} tại u={co_chu_mm:g} mm (KHÔNG tự thu nhỏ). "
        f"u_max vừa {kg} & tầm với: {best_u:.1f} mm | số dòng đề xuất: {n_dong_de_xuat}."
    )
    return {
        "kho_giay": kg,
        "vung_viet_mm": [w_lim, h_lim],
        "khoi_chu_mm": [round(w_blk, 1), round(h_blk, 1)],
        "vua_giay": bool(vua_giay),
        "vua_tam_voi_va_ik": bool(vua_tam_voi_va_ik),
        "vua_chia_dong_u_goc": bool(vua_chia_dong_u_goc),
        "tu_thu_nho": False,
        "u_yeu_cau_mm": round(float(co_chu_mm), 2),
        "u_max_mm": round(float(best_u), 1),
        "so_dong_de_xuat": int(n_dong_de_xuat),
        "de_xuat_chia_dong": de_xuat_str,
        "thong_bao": msg,
    }


def tao_quy_dao_ti_le_chu_viet(
    chuoi: str,
    co_chu_mm: float = 40.0,
    khoang_chu: Optional[float] = None,
    khoang_dong: Optional[float] = None,
    vi_tri_giay: Optional[Any] = None,
    cfg: Optional[Dict[str, Any]] = None,
    *,
    tao_quy_dao_fn: Optional[Callable[..., QuyDao]] = None,
) -> QuyDao:
    """Tạo `QuyDao` đầy đủ theo chuẩn chiều cao chữ viết tiếng Việt + lưới ô li `0,5u`."""
    from . import ghep_chu as gc_mod
    from ..dung_chung.nguon_dong_hoc import chuan_hoa_nguon_datn, lay_thong_so_nguon

    t0 = time.perf_counter()
    nguon_datn = chuan_hoa_nguon_datn((cfg or {}).get("nguon_datn"))
    spec_nguon = lay_thong_so_nguon(nguon_datn)
    phien_ban = gc_mod._chuan_hoa_phien_ban((cfg or {}).get("phien_ban_xu_ly_anh"))
    mods = gc_mod._load_xu_ly_anh_modules(phien_ban)
    rde = mods["robot_d1_export"]
    rc = mods["robot_compose"]
    ik_mod, ts_mod = gc_mod._load_giao_dien_ik(nguon_datn)

    cfg_eff: Dict[str, Any] = dict(rde.DEFAULTS)
    cfg_eff.update(gc_mod._doc_tool_config_v424(phien_ban))
    cfg_eff["letter_center_robot_mm"] = [
        float(spec_nguon.default_paper_center_xyz[0]),
        float(spec_nguon.default_paper_center_xyz[1]),
    ]
    cfg_eff["paper_z_robot_mm"] = float(spec_nguon.default_paper_center_xyz[2])
    if cfg:
        cfg_eff.update(cfg)
    cfg_eff.pop("nguon_datn", None)
    lay_eff: Dict[str, Any] = dict(rc.LAYOUT_DEFAULTS)
    for k in ("sheet", "sheet_orientation", "margin_mm"):
        if k in cfg_eff:
            lay_eff[k] = cfg_eff[k]

    # Chỉ coi là A4/A3 khi người dùng chọn rõ khổ giấy A4/A3 (mặc định & FREE không ép ngắt dòng theo A4)
    raw_kg = None
    explicit_wrap = None
    if isinstance(vi_tri_giay, dict):
        raw_kg = vi_tri_giay.get("kho_giay", vi_tri_giay.get("sheet", None))
        if "tu_xuong_dong" in vi_tri_giay and vi_tri_giay["tu_xuong_dong"] is not None:
            explicit_wrap = bool(vi_tri_giay["tu_xuong_dong"])
        elif "wrap" in vi_tri_giay and vi_tri_giay["wrap"] is not None:
            explicit_wrap = bool(vi_tri_giay["wrap"])

    raw_kg_up = str(raw_kg).strip().upper() if raw_kg is not None else ""
    kho_giay_chon = raw_kg_up if raw_kg_up in KHO_GIAY_VUNG_VIET_MM else "FREE"

    cfg_eff, lay_eff = gc_mod._chuan_hoa_vi_tri_giay(vi_tri_giay, cfg_eff, lay_eff)

    center_robot = list(cfg_eff.get("letter_center_robot_mm", [400.0, 0.0]))
    paper_z = float(cfg_eff.get("paper_z_robot_mm", 0.0))
    paper_yaw = float(cfg_eff.get("paper_yaw_deg", 0.0))
    z_offset = float(cfg_eff.get("z_offset_mm", 0.0))

    max_line_cfg = float(lay_eff.get("max_line_mm", 0.0))
    if kho_giay_chon in KHO_GIAY_VUNG_VIET_MM:
        w_giay, _ = KHO_GIAY_VUNG_VIET_MM[kho_giay_chon]
        chieu_rong_dong_mm = max_line_cfg if max_line_cfg > 0.0 else float(w_giay)
        tu_xuong_dong = bool(lay_eff.get("wrap", True)) if explicit_wrap is None else explicit_wrap
    else:
        sheet_wh = rc.SHEETS_MM.get(str(lay_eff.get("sheet", "A4")).upper(), rc.SHEETS_MM["A4"])
        if str(lay_eff.get("sheet_orientation", "landscape")) == "landscape":
            sheet_wh = (sheet_wh[1], sheet_wh[0])
        margin_mm = float(lay_eff.get("margin_mm", 15.0))
        chieu_rong_dong_mm = max_line_cfg if max_line_cfg > 0.0 else (float(sheet_wh[0]) - 2.0 * margin_mm)
        tu_xuong_dong = bool(explicit_wrap) if explicit_wrap is not None else False

    cfg_tbl = doc_cau_hinh_ti_le_chu_viet()
    bc_def = cfg_tbl["bo_cuc_theo_u"]
    he_so_rong = float((cfg or {}).get("he_so_rong") or 1.0)

    k_chu_u = (cfg or {}).get("khe_ho_ky_tu_u")
    if k_chu_u is None and (cfg or {}).get("khoang_chu_mm") is not None:
        k_chu_u = float((cfg or {})["khoang_chu_mm"]) / max(float(co_chu_mm), 1e-6)

    k_tu_u = (cfg or {}).get("khoang_cach_tu_u")
    if k_tu_u is None and (cfg or {}).get("khoang_tu_mm") is not None:
        k_tu_u = float((cfg or {})["khoang_tu_mm"]) / max(float(co_chu_mm), 1e-6)

    k_dong_u = (cfg or {}).get("khoang_cach_dong_u")
    if k_dong_u is None and (cfg or {}).get("khoang_dong_mm") is not None:
        k_dong_u = float((cfg or {})["khoang_dong_mm"]) / max(float(co_chu_mm), 1e-6)
    elif k_dong_u is None and khoang_dong is not None and float(khoang_dong) >= 5.0 * float(co_chu_mm):
        k_dong_u = float(khoang_dong) / max(float(co_chu_mm), 1e-6)

    # Vùng viết và tự xuống dòng: "vung_viet" = True thì tool tự chọn chỗ ngắt; là dict {chuoi, khoang_dong_u} thì dùng lại cách ngắt đã chọn
    muon_vung = (vi_tri_giay or {}).get("vung_viet") if isinstance(vi_tri_giay, dict) else None
    chuoi_xep, vung_kq = chuoi, None
    if muon_vung:
        def _bc(c: str, u_: float, kd: Optional[float]) -> Dict[str, Any]:
            ti = float(co_chu_mm) / u_              # khoảng cách người dùng gõ bằng mm thì giữ nguyên mm
            return bo_cuc_va_ghep_ti_le(c, co_chu_mm=u_, phien_ban=phien_ban, he_so_rong=he_so_rong,
                                        khoang_chu_u=None if k_chu_u is None else k_chu_u * ti, khoang_tu_u=None if k_tu_u is None else k_tu_u * ti,
                                        khoang_dong_u=kd, chieu_rong_dong_mm=0.0, tu_xuong_dong=False, tao_quy_dao_fn=tao_quy_dao_fn)

        def _thu(b: Dict[str, Any]) -> Dict[str, Any]:
            xyz, rpy = chuyen_sang_he_robot_cung(b, letter_center_robot_mm=center_robot, paper_z_robot_mm=paper_z, paper_yaw_deg=paper_yaw,
                                                 z_offset_mm=z_offset, cfg_plane=cfg_eff, rde_mod=rde)
            r = np.hypot(xyz[:, 0], xyz[:, 1])
            if r.max() > vung_viet.R_NGOAI + 60.0 or r.min() < vung_viet.R_TRONG - 60.0:
                return vung_viet.do_vung(xyz, None, ts_mod)          # quá xa ranh giới, khỏi giải động học
            if (cfg or {}).get("chan_goc_but", True):
                xyz, rpy, _ = goc_but.ap_dung(xyz, rpy, b["but_xuong"], cfg_eff)
            return vung_viet.do_vung(xyz, kiem_tra_tam_voi_va_ik_ti_le(xyz, rpy, ik_mod, ts_mod)["q_deg"], ts_mod)

        kd_dat = k_dong_u if (cfg or {}).get("khoang_dong_mm") is not None or (cfg or {}).get("khoang_cach_dong_u") is not None else None
        if isinstance(muon_vung, dict):
            chuoi_xep, k_dong_u = str(muon_vung["chuoi"]), muon_vung.get("khoang_dong_u")
        else:
            x = vung_viet.xep_dong(str(chuoi), float(co_chu_mm), _bc, _thu, kd_dat)
            chuoi_xep, k_dong_u = x["chuoi"], x["khoang_dong_u"]
            if not x["dat"]:
                vung_kq = {"co_lon_nhat_mm": vung_viet.co_lon_nhat(float(co_chu_mm), lambda v: vung_viet.xep_dong(
                    str(chuoi), v, _bc, _thu, None if kd_dat is None else kd_dat * float(co_chu_mm) / v)["dat"])}
        tu_xuong_dong = False

    bc = bo_cuc_va_ghep_ti_le(
        chuoi_xep,
        co_chu_mm=float(co_chu_mm),
        phien_ban=phien_ban,
        he_so_rong=he_so_rong,
        khoang_chu_u=k_chu_u,
        khoang_tu_u=k_tu_u,
        khoang_dong_u=k_dong_u,
        chieu_rong_dong_mm=chieu_rong_dong_mm,
        tu_xuong_dong=tu_xuong_dong,
        tao_quy_dao_fn=tao_quy_dao_fn,
    )
    xyz_mm, rpy_deg = chuyen_sang_he_robot_cung(
        bc,
        letter_center_robot_mm=center_robot,
        paper_z_robot_mm=paper_z,
        paper_yaw_deg=paper_yaw,
        z_offset_mm=z_offset,
        cfg_plane=cfg_eff,
        rde_mod=rde,
    )
    goc_but_info: Dict[str, Any] = {}
    if (cfg or {}).get("chan_goc_but", True):  # chỉ kiểm thử mới tắt
        xyz_mm, rpy_deg, goc_but_info = goc_but.ap_dung(xyz_mm, rpy_deg, bc["but_xuong"], cfg_eff)
    khoang = []                                    # C55: từng chữ, từng dấu → cùng độ đậm nét
    for r in bc["char_records"]:
        khoang.append((str(r["base_tok"]), *r["base_idx_range"]))
        if r.get("tone_idx_range"):
            khoang.append((str((r.get("tone_info") or {}).get("tone_key") or "dấu"), *r["tone_idx_range"]))
    xyz_mm, rpy_deg, do_dam_info = do_dam_net.ap_dung(xyz_mm, rpy_deg, cfg_eff, float(bc["u_mm"]), khoang, {**(cfg_tbl.get("do_dam_net") or {}), **((cfg or {}).get("do_dam_net") or {})})

    chk = kiem_tra_tam_voi_va_ik_ti_le(xyz_mm, rpy_deg, ik_mod, ts_mod)
    if muon_vung:
        vung_kq = {**(vung_kq or {}), **vung_viet.do_vung(xyz_mm, chk["q_deg"], ts_mod), "chuoi": chuoi_xep, "dong": chuoi_xep.split("\n"), "khoang_dong_u": k_dong_u}
    canh_bao_tv = None
    if not chk["vua_tam_voi_va_ik"] and not muon_vung:
        canh_bao_tv = tinh_de_xuat_khi_vuot_tam_voi(
            chuoi,
            float(co_chu_mm),
            phien_ban,
            letter_center_robot_mm=center_robot,
            paper_z_robot_mm=paper_z,
            paper_yaw_deg=paper_yaw,
            z_offset_mm=z_offset,
            chieu_rong_dong_mm=chieu_rong_dong_mm,
            tu_xuong_dong=tu_xuong_dong,
            ik_mod=ik_mod,
            ts_mod=ts_mod,
            cfg_plane=cfg_eff,
            rde_mod=rde,
            tao_quy_dao_fn=tao_quy_dao_fn,
        )

    canh_bao_giay = kiem_tra_kho_giay_va_de_xuat(
        chuoi,
        float(co_chu_mm),
        phien_ban,
        kho_giay_chon,
        bc["block_box_read_mm"],
        vua_tam_voi_va_ik=bool(chk["vua_tam_voi_va_ik"]),
        letter_center_robot_mm=center_robot,
        paper_z_robot_mm=paper_z,
        paper_yaw_deg=paper_yaw,
        z_offset_mm=z_offset,
        ik_mod=ik_mod,
        ts_mod=ts_mod,
        cfg_plane=cfg_eff,
        rde_mod=rde,
        tao_quy_dao_fn=tao_quy_dao_fn,
    )

    placement, origin = giay_sang_base(cfg_eff)
    reading = np.array([[0., -1., 0.], [-1., 0., 0.], [0., 0., -1.]])
    R_rob_paper = (placement @ reading).tolist()
    t_rob_paper = origin.tolist()
    b1_z_vals = [float(t["glyph"]["b1_z_max_mm"]) for t in bc["tokens"] if t.get("kind") == "CHAR" and t["glyph"].get("b1_z_max_mm") is not None]
    kc_u_eff = float(bc_def["khe_ho_ky_tu_u"]) if k_chu_u is None else float(k_chu_u)
    kt_u_eff = float(bc_def["khoang_cach_tu_u"]) if k_tu_u is None else float(k_tu_u)
    kd_u_eff = float(bc_def["khoang_cach_dong_u"]) if k_dong_u is None else float(k_dong_u)
    chk["ik_info"]["dh"]["canh_bao_lech_nhan_dh"] = spec_nguon.canh_bao_lech_nhan_dh
    meta = {
        "chuoi": chuoi,
        "nguon_datn": nguon_datn,
        "co_chu_mm": float(co_chu_mm),
        "khoang_chu_mm": round(kc_u_eff * float(co_chu_mm), 4),
        "khoang_tu_mm": round(kt_u_eff * float(co_chu_mm), 4),
        "khoang_dong_mm": round(kd_u_eff * float(co_chu_mm), 4),
        "vi_tri_giay": {
            "letter_center_robot_mm": center_robot,
            "paper_z_robot_mm": paper_z,
            "paper_yaw_deg": paper_yaw,
            "paper_plane": dict(cfg_eff.get("paper_plane") or {}),
            "z_offset_mm": z_offset,
            "kho_giay": kho_giay_chon,
            "sheet": kho_giay_chon if kho_giay_chon != "FREE" else lay_eff.get("sheet"),
            "sheet_orientation": lay_eff.get("sheet_orientation"),
            "wrap": tu_xuong_dong,
            "fit_to_sheet": False,
        },
        "phien_ban_xu_ly_anh": phien_ban,
        "sha1_xu_ly_anh": gc_mod._tinh_sha1_xu_ly_anh(phien_ban),
        "d1_step_mm": float(cfg_eff.get("d1_step_mm", 3.0)),
        "parts": [
            {
                "part": 1,
                "file": "ti_le_chu_viet_part_1.xlsx",
                "step_mm": float(cfg_eff.get("d1_step_mm", 3.0)),
                "raw_rows": int(len(bc["t_s"])),
                "start_idx": 0,
                "end_idx": int(len(bc["t_s"])),
                "handoff_dedup": False,
                "t_offset_s": 0.0,
            }
        ],
        "goc_but": goc_but_info,
        "do_dam_net": do_dam_info,
        "net_cham": _net_cham(bc["char_records"], bc["xy_read"], bc["but_xuong"], float(bc["u_mm"])),
        "ik": chk["ik_info"],
        "tam_voi_robot": chk["tam_voi_robot"],
        "thoi_gian_tao_s": round(time.perf_counter() - t0, 4),
        "ti_le_chu_viet": {
            "bat": True,
            "chuan": "QD 31/2002/QD-BGDDT",
            "u_mm": float(bc["u_mm"]),
            "he_so_chu_cao_u": float(bc["he_so_chu_cao_u"]),
            "he_so_rong": float(bc["he_so_rong"]),
            "dong_dang": bool(bc["dong_dang"]),
            "o_li_mm": float(bc["o_li_mm"]),
            "khoang_chu_mm": round(kc_u_eff * float(co_chu_mm), 4),
            "khoang_tu_mm": round(kt_u_eff * float(co_chu_mm), 4),
            "khoang_dong_mm": round(kd_u_eff * float(co_chu_mm), 4),
            "buoc_luoi_ngang_mm": float(bc["buoc_luoi_ngang_mm"]),
            "cac_duong_luoi_u": bc["cac_duong_luoi_u"],
            "baselines_read_y_mm": bc["baselines_read_y_mm"],
            "block_box_read_mm": bc["block_box_read_mm"],
            "char_records": bc["char_records"],
            "be_rong_net_tb_mm": bc["be_rong_net_tb_mm"],
            "ty_le_net_tren_u": bc["ty_le_net_tren_u"],
            "canh_bao_net_manh": bc["canh_bao_net_manh"],
            "canh_bao_tam_voi": canh_bao_tv,
            "vung_viet_robot": vung_kq,
            "kho_giay": kho_giay_chon,
            "vung_viet_mm": list(KHO_GIAY_VUNG_VIET_MM[kho_giay_chon]) if kho_giay_chon in KHO_GIAY_VUNG_VIET_MM else None,
            "vua_giay": bool(canh_bao_giay["vua_giay"]),
            "canh_bao_kho_giay": canh_bao_giay if kho_giay_chon in KHO_GIAY_VUNG_VIET_MM else None,
            "tu_thu_nho": False,
            "T_robot_paper": {"R": R_rob_paper, "t_mm": t_rob_paper},
            "khe_ho_nho_nhat_mm": bc["khe_ho_than_chu"]["khe_ho_nho_nhat_mm"],
            "khe_ho_nho_nhat_u": bc["khe_ho_than_chu"]["khe_ho_nho_nhat_u"],
            "khe_ho_theo_tieng": bc["khe_ho_than_chu"]["theo_tieng"],
            "khe_ho_theo_tieng_str": bc["khe_ho_than_chu"]["khe_ho_theo_tieng_str"],
            "dat_khe_ho_03u": bc["khe_ho_than_chu"]["dat_tat_ca_03u"],
        },
        "compose_summary": {
            "planner_name": "ti_le_chu_viet_qd31",
            "feasibility_status": "KHẢ THI" if chk["vua_tam_voi_va_ik"] else "VUOT_TAM_VOI",
            "b1_z_max_mm": max(b1_z_vals) if b1_z_vals else None,
            "full_file_z_min_mm": round(float(np.min(xyz_mm[:, 2])), 4),
            "split_status": "SINGLE_FILE",
            "text_size_mm": float(co_chu_mm),
            "v22_ik_error": (None if chk["vua_tam_voi_va_ik"] else (canh_bao_tv or {}).get("thong_bao")),
        },
    }

    qd = QuyDao(
        t_s=bc["t_s"],
        xyz_mm=xyz_mm,
        rpy_deg=rpy_deg,
        but_xuong=bc["but_xuong"],
        q_deg=chk["q_deg"],
        meta=meta,
    )
    qd.validate(check_consecutive_xyz=True, check_joint_limits=(chk["q_deg"] is not None))

    che_do_retime, hybrid_w_ref = tach_che_do_va_w_ref(
        (cfg or {}).get("che_do_dinh_thoi_v425"),
        (cfg or {}).get("hybrid_w_ref_step_per_s"),
    )
    if phien_ban == "V42.5" and che_do_retime != "tat":
        qd = ap_dung_dinh_thoi_quydao(
            qd,
            che_do=che_do_retime,
            hybrid_w_ref_step_per_s=hybrid_w_ref,
        )
    return qd


def _net_cham(records: Sequence[Dict[str, Any]], xy: np.ndarray, but_xuong: np.ndarray, u: float) -> List[int]:
    """Số thứ tự (từ 0) của các nét là DẤU CHẤM: dấu nặng, chấm của chữ i. Đường liền mạch vẽ chúng bằng cách ấn xuống, xoay một vòng nhỏ rồi nhấc thẳng."""
    d = np.diff(np.r_[0, np.asarray(but_xuong, dtype=int), 0]); ra = []
    nang = [r["tone_idx_range"] for r in records if (r.get("tone_info") or {}).get("tone_key") == "DAU_NANG" and r.get("tone_idx_range")]
    chu_i = [r["base_idx_range"] for r in records if r["base_tok"] == "I"]
    for k, (a, b) in enumerate(zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1))):
        if any(i0 <= a < i1 for i0, i1 in nang) or any(i0 <= a < i1 for i0, i1 in chu_i) and float(np.ptp(xy[a:b], axis=0).max()) < 0.2 * u:
            ra.append(int(k))
    return ra


def tao_quy_dao_dau_thanh_doc_lap(
    tone_key: str,
    co_chu_mm: float = 60.0,
    phien_ban: Optional[str] = None,
    *,
    he_so_rong: float = 1.0,
    letter_center_robot_mm: Sequence[float] = (400.0, 0.0),
    paper_z_robot_mm: float = 0.0,
    paper_yaw_deg: float = 0.0,
    z_offset_mm: float = 0.0,
    nguon_datn: Optional[str] = None,
) -> Tuple[QuyDao, Dict[str, Any]]:
    """Tạo `QuyDao` cho dấu thanh độc lập (`DAU_HOI/HUYEN/NANG/NGA/SAC`) giữ trọn điểm mượt + B1/IK."""
    from . import ghep_chu as gc_mod
    from ..dung_chung.nguon_dong_hoc import chuan_hoa_nguon_datn

    nguon_eff = chuan_hoa_nguon_datn(nguon_datn)
    t_key = str(tone_key).strip().upper()
    ver = gc_mod._chuan_hoa_phien_ban(phien_ban)
    cfg_tbl = doc_cau_hinh_ti_le_chu_viet()
    dt_cfg = cfg_tbl["dau_thanh"]
    u = float(co_chu_mm)
    w_scale = float(he_so_rong)
    o_vuong_u = float(dt_cfg["o_vuong_u"])
    dau_nang_max_u, _ = canh_dau_nang_u(cfg_tbl)

    ik_mod, ts_mod = gc_mod._load_giao_dien_ik(nguon_eff)

    # C62: dùng đúng dữ liệu dấu thanh đang ghép vào từ (trước đây dựng lại từ số đo thô nên góc bút khác với khi viết trong từ)
    dau = lay_dau_thanh_chuan(t_key, ver)
    xy_raw, z_raw = np.asarray(dau["xy_read"], dtype=np.float64), np.asarray(dau["z_abs"], dtype=np.float64)
    rpy_raw = np.asarray(dau["rpy_deg"], dtype=np.float64)
    t_raw = np.asarray(dau["t_s"], dtype=np.float64) - float(dau["t_s"][0])
    pd_raw = z_raw < -0.01
    if not np.any(pd_raw):
        raise RuntimeError(f"Dấu thanh {t_key} không có điểm bút xuống")

    pts_pd = xy_raw[pd_raw]
    tx0, ty0 = float(np.min(pts_pd[:, 0])), float(np.min(pts_pd[:, 1]))
    tx1, ty1 = float(np.max(pts_pd[:, 0])), float(np.max(pts_pd[:, 1]))
    w0 = max(tx1 - tx0, 1e-6)
    h0 = max(ty1 - ty0, 1e-6)
    cx0, cy0 = 0.5 * (tx0 + tx1), 0.5 * (ty0 + ty1)
    max_side = max(w0, h0)
    s_tone = (
        min((dau_nang_max_u * u) / max_side, (o_vuong_u * u) / max_side)
        if t_key == "DAU_NANG"
        else (o_vuong_u * u) / max_side
    )

    xy_scaled_dense = s_tone * (xy_raw - np.array([cx0, cy0], dtype=np.float64)[None, :])
    if abs(w_scale - 1.0) > 1e-9:
        xy_scaled_dense[:, 0] *= w_scale
    t_scaled_dense = t_raw * max(float(s_tone), 0.35)

    # Lọc nút khoảng cách >= 0.5 mm nhưng giữ trọn mọi điểm đầu/cuối bút xuống
    keep: List[int] = [0]
    for i in range(1, len(xy_scaled_dense)):
        d_prev = float(np.hypot(xy_scaled_dense[i, 0] - xy_scaled_dense[keep[-1], 0], xy_scaled_dense[i, 1] - xy_scaled_dense[keep[-1], 1]))
        dz_prev = abs(float(z_raw[i] - z_raw[keep[-1]]))
        if d_prev >= 0.5 or dz_prev >= 0.3 or i == len(xy_scaled_dense) - 1:
            keep.append(i)
    if len(keep) >= 2 and np.linalg.norm(xy_scaled_dense[keep[-1]] - xy_scaled_dense[keep[-2]]) < 1e-6 and abs(z_raw[keep[-1]] - z_raw[keep[-2]]) < 1e-6:
        keep.pop(-2)

    xy_k = xy_scaled_dense[keep]
    z_k = z_raw[keep]
    rpy_k = rpy_raw[keep]
    t_k = t_scaled_dense[keep] - t_scaled_dense[keep[0]]
    for j in range(1, len(t_k)):
        if t_k[j] <= t_k[j - 1] + 1e-4:
            t_k[j] = t_k[j - 1] + 0.01
    pd_k = z_k < -0.01

    xyz_rob, rpy_rob = chuyen_sang_he_robot_cung(
        {"xy_read": xy_k, "z_abs": z_k, "rpy_deg": rpy_k},
        letter_center_robot_mm=letter_center_robot_mm,
        paper_z_robot_mm=paper_z_robot_mm,
        paper_yaw_deg=paper_yaw_deg,
        z_offset_mm=z_offset_mm,
    )
    xyz_rob, rpy_rob, goc_but_info = goc_but.ap_dung(
        xyz_rob, rpy_rob, pd_k, {"letter_center_robot_mm": letter_center_robot_mm, "paper_z_robot_mm": paper_z_robot_mm,
                                 "paper_yaw_deg": paper_yaw_deg, "z_offset_mm": z_offset_mm}, lam_em=True)
    xyz_rob, rpy_rob, do_dam_info = do_dam_net.ap_dung(
        xyz_rob, rpy_rob, {"letter_center_robot_mm": letter_center_robot_mm, "paper_z_robot_mm": paper_z_robot_mm, "paper_yaw_deg": paper_yaw_deg,
                           "z_offset_mm": z_offset_mm}, u, [(t_key, 0, len(xyz_rob))], doc_cau_hinh_ti_le_chu_viet().get("do_dam_net"))
    chk = kiem_tra_tam_voi_va_ik_ti_le(xyz_rob, rpy_rob, ik_mod, ts_mod)
    pd_pts_out = xy_k[pd_k]
    w_out = float(np.max(pd_pts_out[:, 0]) - np.min(pd_pts_out[:, 0]))
    h_out = float(np.max(pd_pts_out[:, 1]) - np.min(pd_pts_out[:, 1]))
    spec_dt = __import__("tich_hop.dung_chung.nguon_dong_hoc", fromlist=["lay_thong_so_nguon"]).lay_thong_so_nguon(nguon_eff)
    chk["ik_info"]["dh"]["canh_bao_lech_nhan_dh"] = spec_dt.canh_bao_lech_nhan_dh
    meta = {
        "chuoi": t_key,
        "nguon_datn": nguon_eff,
        "co_chu_mm": u,
        "net_cham": [0] if t_key == "DAU_NANG" else [],
        "phien_ban_xu_ly_anh": ver,
        "sha1_xu_ly_anh": gc_mod._tinh_sha1_xu_ly_anh(ver),
        "goc_but": goc_but_info,
        "ik": chk["ik_info"],
        "tam_voi_robot": chk["tam_voi_robot"],
        "ti_le_chu_viet": {
            "bat": True,
            "u_mm": u,
            "o_li_mm": 0.5 * u,
            "he_so_rong": w_scale,
            "dong_dang": bool(abs(w_scale - 1.0) <= 1e-9),
            "tone_key": t_key,
            "s_tone": float(s_tone),
            "w_mm": w_out,
            "h_mm": h_out,
        },
    }
    qd = QuyDao(t_s=t_k, xyz_mm=xyz_rob, rpy_deg=rpy_rob, but_xuong=pd_k, q_deg=chk["q_deg"], meta=meta)
    qd.validate(check_consecutive_xyz=True, check_joint_limits=(chk["q_deg"] is not None))
    raw_info = {
        "xy_canon": xy_raw[keep],
        "xy_read": xy_k,
        "z_canon": z_k,
        "rpy_canon": rpy_k,
        "s_tone": float(s_tone),
        "dense_xyz": chuyen_sang_he_robot_cung(
            {"xy_read": xy_scaled_dense, "z_abs": z_raw, "rpy_deg": rpy_raw},
            letter_center_robot_mm=letter_center_robot_mm,
            paper_z_robot_mm=paper_z_robot_mm,
            paper_yaw_deg=paper_yaw_deg,
            z_offset_mm=z_offset_mm,
        )[0],
        "dense_rpy": chuyen_sang_he_robot_cung(
            {"xy_read": xy_scaled_dense, "z_abs": z_raw, "rpy_deg": rpy_raw},
            letter_center_robot_mm=letter_center_robot_mm,
            paper_z_robot_mm=paper_z_robot_mm,
            paper_yaw_deg=paper_yaw_deg,
            z_offset_mm=z_offset_mm,
        )[1],
        "dense_t": t_scaled_dense,
        "cfg_plane": {},
    }
    return qd, raw_info


__all__ = [
    "ENV_TI_LE_CHU_VIET",
    "MAC_DINH_TI_LE_CHU_VIET",
    "KHO_GIAY_VUNG_VIET_MM",
    "lay_che_do_ti_le_chu_viet_mac_dinh",
    "doc_cau_hinh_ti_le_chu_viet",
    "lay_he_so_chu_cao_u",
    "phan_tich_ky_tu_viet",
    "tach_cac_doan_but_xuong",
    "tach_than_va_dau_phu",
    "lay_ky_tu_chuan",
    "lay_dau_thanh_chuan",
    "bo_cuc_va_ghep_ti_le",
    "tinh_khe_ho_than_chu_theo_tieng",
    "chuyen_sang_he_robot_cung",
    "kiem_tra_tam_voi_va_ik_ti_le",
    "kiem_tra_kho_giay_va_de_xuat",
    "tao_quy_dao_ti_le_chu_viet",
    "tao_quy_dao_dau_thanh_doc_lap",
]
