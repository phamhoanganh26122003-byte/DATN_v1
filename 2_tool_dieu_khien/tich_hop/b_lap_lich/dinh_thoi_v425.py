"""Định thời lại chuỗi thời gian nguồn cho V42.5 sau cờ cấu hình (mặc định TẮT).

Mục tiêu:
- Giữ NGUYÊN hình học (XYZ, RPY, q_deg, but_xuong) của V42.5 để bảo toàn 100% các cổng góc B3x, 2a/2c=0, B1 Z.
- Chỉ thay thế hồ sơ phân bố thời gian nguồn t_s trong khoảng [t0, t0 + T] nhằm loại bỏ nút thắt bước nhảy
  vận tốc do khoảng thời gian nguồn quá ngắn ở V42.5 (ví dụ nút 21->22 chữ A: 0.056 s).
- Mặc định TẮT ("tat"); chỉ bật khi truyền cfg["che_do_dinh_thoi_v425"] hoặc env TOOL_TICH_HOP_V425_RETIME.
"""
from __future__ import annotations

import copy
import hashlib
import math
import os
from typing import Any, Dict, Optional, Sequence, Tuple

import numpy as np

from ..dung_chung.quy_dao import QuyDao

MAC_DINH_DINH_THOI_V425 = "tat"
ENV_DINH_THOI_V425 = "TOOL_TICH_HOP_V425_RETIME"
MAC_DINH_HYBRID_W_REF_STEP_S = 300.0
ENV_HYBRID_W_REF_STEP_S = "TOOL_TICH_HOP_V425_HYBRID_W_REF"

_DEFAULT_RATIOS: Tuple[int, ...] = (18, 70, 100, 33, 21, 1)
DEFAULT_SCALES_STEP_PER_DEG = tuple(400.0 * r / 360.0 for r in _DEFAULT_RATIOS)

_CHE_DO_HOP_LE = {
    "tat": "tat",
    "off": "tat",
    "none": "tat",
    "original": "tat",
    "false": "tat",
    "0": "tat",
    "mapped_v424_time_by_arc": "mapped_V424_time_by_arc",
    "uniform_knots": "uniform_knots",
    "xyz_arc": "XYZ_arc",
    "joint_linf_step": "joint_Linf_STEP",
    "hybrid": "hybrid",
}

CHE_DO_UNG_VIEN = (
    "mapped_V424_time_by_arc",
    "uniform_knots",
    "XYZ_arc",
    "hybrid",
    "joint_Linf_STEP",
)


def tach_che_do_va_w_ref(
    che_do: Optional[str] = None,
    w_ref_step_per_s: Optional[float] = None,
) -> Tuple[str, Optional[float]]:
    """Tách và chuẩn hóa tên chế độ định thời cùng tham số w_ref (STEP/s) nếu là 'hybrid'."""
    raw = os.environ.get(ENV_DINH_THOI_V425) if che_do is None else che_do
    if raw is None:
        return MAC_DINH_DINH_THOI_V425, None
    txt = str(raw).strip()
    if not txt:
        return MAC_DINH_DINH_THOI_V425, None

    parsed_w: Optional[float] = None
    low = txt.lower()
    if low.startswith("hybrid:"):
        mode_part, _, val_part = txt.partition(":")
        low = mode_part.strip().lower()
        try:
            parsed_w = float(val_part.strip())
        except ValueError as exc:
            raise ValueError(f"Tham so w_ref trong {raw!r} khong hop le") from exc

    if low not in _CHE_DO_HOP_LE:
        raise ValueError(
            f"Che do dinh thoi V42.5 khong hop le: {raw!r}. "
            "Chi ho tro: 'tat', 'mapped_V424_time_by_arc', 'uniform_knots', 'XYZ_arc', 'hybrid', 'joint_Linf_STEP'."
        )
    mode = _CHE_DO_HOP_LE[low]
    if mode != "hybrid":
        return mode, None

    if w_ref_step_per_s is not None:
        w_val = float(w_ref_step_per_s)
    elif parsed_w is not None:
        w_val = float(parsed_w)
    else:
        env_w = os.environ.get(ENV_HYBRID_W_REF_STEP_S)
        w_val = float(env_w) if env_w else float(MAC_DINH_HYBRID_W_REF_STEP_S)
    if not math.isfinite(w_val) or w_val <= 0.0:
        raise ValueError(f"hybrid_w_ref_step_per_s phai > 0 va huu han, nhan {w_val!r}")
    return mode, w_val


def chuan_hoa_che_do_dinh_thoi(che_do: Optional[str] = None) -> str:
    """Chuẩn hóa tên chế độ định thời lại V42.5; mặc định trả về 'tat'."""
    mode, _ = tach_che_do_va_w_ref(che_do)
    return mode


def lay_che_do_dinh_thoi_mac_dinh() -> str:
    """Trả về chế độ định thời V42.5 hiệu lực theo biến môi trường (mặc định 'tat')."""
    return chuan_hoa_che_do_dinh_thoi(None)


def sha256_hinh_hoc(
    xyz_mm: np.ndarray,
    rpy_deg: np.ndarray,
    q_deg: Optional[np.ndarray],
    but_xuong: np.ndarray,
) -> str:
    """Tính SHA-256 bất biến cho toàn bộ dữ liệu hình học (XYZ, RPY, q_deg, but_xuong)."""
    h = hashlib.sha256()
    arrays = [
        ("xyz", np.ascontiguousarray(xyz_mm, dtype=np.float64)),
        ("rpy", np.ascontiguousarray(rpy_deg, dtype=np.float64)),
        (
            "q_deg",
            np.ascontiguousarray(q_deg, dtype=np.float64)
            if q_deg is not None
            else np.zeros((0, 6), dtype=np.float64),
        ),
        ("but_xuong", np.ascontiguousarray(but_xuong, dtype=np.bool_)),
    ]
    for name, arr in arrays:
        h.update(f"{name}:{arr.shape}:{arr.dtype.str}|".encode("utf-8"))
        h.update(arr.tobytes())
    return h.hexdigest()


def _chuan_hoa_khoang_thoi_gian(t_s: np.ndarray, w: np.ndarray) -> np.ndarray:
    """Chuẩn hóa vector trọng số khoảng w > 0 thành chuỗi thời gian tăng nghiêm ngặt cùng [t0, t_end]."""
    t_arr = np.asarray(t_s, dtype=np.float64)
    w_arr = np.asarray(w, dtype=np.float64).copy()
    if t_arr.ndim != 1 or len(t_arr) < 2:
        raise ValueError(f"t_s khong hop le: shape={t_arr.shape}")
    if w_arr.shape != (len(t_arr) - 1,):
        raise ValueError(f"w shape {w_arr.shape} khong khop {(len(t_arr) - 1,)}")

    w_max = float(np.max(w_arr)) if len(w_arr) else 0.0
    floor_w = max(1e-12, w_max * 1e-9)
    w_arr = np.where(np.isfinite(w_arr), w_arr, 0.0)
    w_arr = np.maximum(w_arr, floor_w)

    tt = np.concatenate([[0.0], np.cumsum(w_arr, dtype=np.float64)])
    total_w = float(tt[-1])
    if not np.isfinite(total_w) or total_w <= 0.0:
        raise ValueError("Tong trong so dinh thoi khong duong")

    t0 = float(t_arr[0])
    dur = float(t_arr[-1] - t0)
    if not np.isfinite(dur) or dur <= 0.0:
        raise ValueError(f"Tong thoi luong nguon khong hop le: {dur}")

    t_new = t0 + (tt / total_w) * dur
    t_new[0] = t0
    t_new[-1] = float(t_arr[-1])
    if not np.all(np.diff(t_new) > 0.0):
        raise RuntimeError("Chuoi thoi gian sau dinh thoi khong tang nghiem ngat")
    return t_new


def _tinh_trong_so_mapped_v424(
    xyz_mm: np.ndarray,
    ref_xyz_mm: Optional[np.ndarray],
    ref_t_s: Optional[np.ndarray],
) -> np.ndarray:
    """Ánh xạ phân bố thời gian từ hồ sơ tham chiếu V42.4 theo độ dài cung chuẩn hóa [0, 1]."""
    if ref_xyz_mm is None or ref_t_s is None:
        raise ValueError("Che do 'mapped_V424_time_by_arc' can ref_xyz_mm va ref_t_s tu V42.4")
    r_xyz = np.asarray(ref_xyz_mm, dtype=np.float64)
    r_t = np.asarray(ref_t_s, dtype=np.float64)
    if len(r_xyz) < 2 or len(r_t) != len(r_xyz):
        raise ValueError("Ho so tham chieu V42.4 khong hop le cho mapped_V424_time_by_arc")

    s_ref = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(r_xyz, axis=0), axis=1))])
    s_cur = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(xyz_mm, axis=0), axis=1))])
    if s_ref[-1] <= 1e-12 or s_cur[-1] <= 1e-12:
        return np.ones(len(xyz_mm) - 1, dtype=np.float64)

    dur_ref = float(r_t[-1] - r_t[0])
    if dur_ref <= 1e-12:
        return np.ones(len(xyz_mm) - 1, dtype=np.float64)

    u_ref_s = s_ref / float(s_ref[-1])
    u_ref_t = (r_t - float(r_t[0])) / dur_ref
    u_cur_s = s_cur / float(s_cur[-1])
    mapped_u_t = np.interp(u_cur_s, u_ref_s, u_ref_t)
    return np.diff(mapped_u_t)


def tinh_tuong_quan_nhip_viet(
    xyz_mm: np.ndarray,
    but_xuong: np.ndarray,
    t_orig: np.ndarray,
    t_cand: np.ndarray,
) -> Dict[str, Any]:
    """Đo tương quan Pearson của tốc độ trên giấy chuẩn hóa (trọng số theo độ dài cung) giữa ứng viên và gốc."""
    xyz = np.asarray(xyz_mm, dtype=np.float64)
    pd = np.asarray(but_xuong, dtype=bool)
    dt_o = np.diff(np.asarray(t_orig, dtype=np.float64))
    dt_c = np.diff(np.asarray(t_cand, dtype=np.float64))
    ds_all = np.linalg.norm(np.diff(xyz, axis=0), axis=1)

    mask = pd[:-1] & pd[1:] & (ds_all > 1e-9) & (dt_o > 1e-12) & (dt_c > 1e-12)
    n_seg = int(np.sum(mask))
    if n_seg < 2:
        return {"pearson_r": None, "n_on_paper_segments": n_seg, "toc_do_hang": False}

    ds = ds_all[mask]
    w = ds / float(np.sum(ds))
    dto = dt_o[mask]
    dtc = dt_c[mask]

    v_bar_o = float(np.sum(ds)) / float(np.sum(dto))
    v_bar_c = float(np.sum(ds)) / float(np.sum(dtc))
    v_on = (ds / dto) / max(v_bar_o, 1e-12)
    v_cn = (ds / dtc) / max(v_bar_c, 1e-12)

    mu_o = float(np.sum(w * v_on))
    mu_c = float(np.sum(w * v_cn))
    do = v_on - mu_o
    dc = v_cn - mu_c
    var_o = float(np.sum(w * do * do))
    var_c = float(np.sum(w * dc * dc))
    std_o = math.sqrt(max(var_o, 0.0))
    std_c = math.sqrt(max(var_c, 0.0))

    if std_c < 1e-9:
        return {
            "pearson_r": None,
            "n_on_paper_segments": n_seg,
            "toc_do_hang": True,
            "std_v_orig_norm": round(std_o, 6),
            "std_v_cand_norm": round(std_c, 6),
        }
    if std_o < 1e-9:
        return {
            "pearson_r": 1.0 if std_c < 1e-9 else None,
            "n_on_paper_segments": n_seg,
            "toc_do_hang": False,
            "std_v_orig_norm": round(std_o, 6),
            "std_v_cand_norm": round(std_c, 6),
        }

    r = float(np.sum(w * do * dc)) / (std_o * std_c)
    r = max(-1.0, min(1.0, r))
    return {
        "pearson_r": r,
        "n_on_paper_segments": n_seg,
        "toc_do_hang": False,
        "std_v_orig_norm": round(std_o, 6),
        "std_v_cand_norm": round(std_c, 6),
    }


def tinh_thoi_gian_moi(
    t_s: np.ndarray,
    xyz_mm: np.ndarray,
    q_deg: Optional[np.ndarray] = None,
    *,
    che_do: Optional[str] = None,
    ref_xyz_mm: Optional[np.ndarray] = None,
    ref_t_s: Optional[np.ndarray] = None,
    scales_step_per_deg: Sequence[float] = DEFAULT_SCALES_STEP_PER_DEG,
    hybrid_w_ref_step_per_s: Optional[float] = None,
) -> Tuple[np.ndarray, Dict[str, Any]]:
    """Tính chuỗi t_s mới theo ứng viên định thời mà không thay đổi hình học."""
    mode, w_ref_val = tach_che_do_va_w_ref(che_do, hybrid_w_ref_step_per_s)
    t_orig = np.asarray(t_s, dtype=np.float64)
    xyz = np.asarray(xyz_mm, dtype=np.float64)
    dt_orig = np.diff(t_orig)

    if mode == "tat":
        info = {
            "che_do": mode,
            "kich_hoat": False,
            "hybrid_w_ref_step_per_s": None,
            "tong_thoi_gian_nguon_s": float(t_orig[-1] - t_orig[0]),
            "raw_dt_min_truoc_s": float(np.min(dt_orig)),
            "raw_dt_max_truoc_s": float(np.max(dt_orig)),
            "raw_dt_min_sau_s": float(np.min(dt_orig)),
            "raw_dt_max_sau_s": float(np.max(dt_orig)),
        }
        return t_orig.copy(), info

    if mode == "mapped_V424_time_by_arc":
        w = _tinh_trong_so_mapped_v424(xyz, ref_xyz_mm, ref_t_s)
    elif mode == "uniform_knots":
        w = np.ones(len(t_orig) - 1, dtype=np.float64)
    elif mode == "XYZ_arc":
        w = np.linalg.norm(np.diff(xyz, axis=0), axis=1)
    elif mode in ("joint_Linf_STEP", "hybrid"):
        if q_deg is None:
            raise ValueError(f"Che do {mode!r} can q_deg hop le")
        sc = np.asarray(scales_step_per_deg, dtype=np.float64)
        dsq = np.diff(np.asarray(q_deg, dtype=np.float64) * sc[None, :], axis=0)
        dq_linf = np.max(np.abs(dsq), axis=1)
        if mode == "joint_Linf_STEP":
            w = dq_linf
        else:
            assert w_ref_val is not None
            dt_u = float(t_orig[-1] - t_orig[0]) / max(len(t_orig) - 1, 1)
            w = np.maximum(dt_u, dq_linf / float(w_ref_val))
    else:  # pragma: no cover - da chuan hoa o tren
        raise ValueError(f"Che do khong ho tro: {mode!r}")

    t_new = _chuan_hoa_khoang_thoi_gian(t_orig, w)
    dt_new = np.diff(t_new)
    info = {
        "che_do": mode,
        "kich_hoat": True,
        "hybrid_w_ref_step_per_s": w_ref_val,
        "tong_thoi_gian_nguon_s": float(t_new[-1] - t_new[0]),
        "raw_dt_min_truoc_s": float(np.min(dt_orig)),
        "raw_dt_max_truoc_s": float(np.max(dt_orig)),
        "raw_dt_min_sau_s": float(np.min(dt_new)),
        "raw_dt_max_sau_s": float(np.max(dt_new)),
    }
    return t_new, info


def ap_dung_dinh_thoi_quydao(
    qd: QuyDao,
    *,
    che_do: Optional[str] = None,
    ref_qd: Optional[QuyDao] = None,
    scales_step_per_deg: Sequence[float] = DEFAULT_SCALES_STEP_PER_DEG,
    hybrid_w_ref_step_per_s: Optional[float] = None,
) -> QuyDao:
    """Trả về QuyDao mới đã định thời lại, kiểm SHA-256 hình học trùng 100% trước/sau."""
    mode, w_ref_val = tach_che_do_va_w_ref(che_do, hybrid_w_ref_step_per_s)
    sha_before = sha256_hinh_hoc(qd.xyz_mm, qd.rpy_deg, qd.q_deg, qd.but_xuong)
    ref_xyz = ref_qd.xyz_mm if ref_qd is not None else None
    ref_t = ref_qd.t_s if ref_qd is not None else None
    t_new, info = tinh_thoi_gian_moi(
        qd.t_s,
        qd.xyz_mm,
        qd.q_deg,
        che_do=mode,
        ref_xyz_mm=ref_xyz,
        ref_t_s=ref_t,
        scales_step_per_deg=scales_step_per_deg,
        hybrid_w_ref_step_per_s=w_ref_val,
    )

    xyz_c = qd.xyz_mm.copy()
    rpy_c = qd.rpy_deg.copy()
    but_c = qd.but_xuong.copy()
    q_c = qd.q_deg.copy() if qd.q_deg is not None else None
    sha_after = sha256_hinh_hoc(xyz_c, rpy_c, q_c, but_c)
    if sha_after != sha_before:
        raise RuntimeError(f"Vi pham bat bien hinh hoc khi dinh thoi: {sha_before} != {sha_after}")

    meta_new = copy.deepcopy(qd.meta)
    parts_meta = meta_new.get("parts") or []
    for pm in parts_meta:
        s_idx = pm.get("start_idx")
        if s_idx is not None and 0 <= int(s_idx) < len(t_new):
            pm["t_offset_s"] = float(t_new[int(s_idx)]) if int(pm.get("part", 1)) > 1 else 0.0

    nhip = tinh_tuong_quan_nhip_viet(xyz_c, but_c, qd.t_s, t_new)
    info.update(
        {
            "sha256_hinh_hoc_truoc": sha_before,
            "sha256_hinh_hoc_sau": sha_after,
            "hinh_hoc_trung_khop": sha_after == sha_before,
            "nguon_tham_chieu": (ref_qd.meta.get("phien_ban_xu_ly_anh") if ref_qd is not None else None),
            "pearson_nhip_viet": nhip.get("pearson_r"),
            "nhip_viet_chi_tiet": nhip,
        }
    )
    meta_new["dinh_thoi_v425"] = info

    qd_out = QuyDao(
        t_s=t_new,
        xyz_mm=xyz_c,
        rpy_deg=rpy_c,
        but_xuong=but_c,
        q_deg=q_c,
        meta=meta_new,
    )
    qd_out.validate(check_consecutive_xyz=True, check_joint_limits=(q_c is not None))
    return qd_out


__all__ = [
    "MAC_DINH_DINH_THOI_V425",
    "ENV_DINH_THOI_V425",
    "MAC_DINH_HYBRID_W_REF_STEP_S",
    "ENV_HYBRID_W_REF_STEP_S",
    "CHE_DO_UNG_VIEN",
    "tach_che_do_va_w_ref",
    "chuan_hoa_che_do_dinh_thoi",
    "lay_che_do_dinh_thoi_mac_dinh",
    "sha256_hinh_hoc",
    "tinh_tuong_quan_nhip_viet",
    "tinh_thoi_gian_moi",
    "ap_dung_dinh_thoi_quydao",
]
