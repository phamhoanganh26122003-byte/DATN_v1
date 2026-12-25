"""Nhận dạng tần số dao động khớp & Bộ định hình đầu vào (Input Shaping ZV / ZVD / EI) — LENH_ANTIGRAVITY_11.

Mục tiêu:
- Nhận dạng chính xác tần số tự nhiên `f_n` và hệ số cản `zeta` từ mô hình vật lý ghép đôi
  `tich_hop/d_lqr_lqg/mo_hinh.py` (cả dạng không ghép `sqrt(k/M_jj)` lẫn hệ 24 trạng thái `continuous(q)`).
- Thiết kế các bộ định hình xung chuẩn ZV, ZVD, EI (Singer-Seering / Singhose), ghép đa mode
  (`ghep_bo_dinh_hinh`), đồng bộ trễ nhóm từng khớp (`dong_bo_tre_nhom`), và rời rạc hóa kết hợp
  tùy chọn cửa sổ S-curve (`t_giat_s`) để tích hợp đồng bộ trên tham số cung đường `s(t)`.
"""
from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

from ..d_lqr_lqg.mo_hinh import bl, cc, continuous, geo, jm, kk, mg, wn, zz

Q_VIET_CHUAN_DEG: Tuple[float, ...] = (-4.88, 57.25, -22.09, 5.28, -73.32, -8.14)


def nhan_dang_tan_so_khop(q_rad: Optional[Sequence[float]] = None) -> Dict[str, Any]:
    """Nhận dạng tần số dao động riêng & hệ số cản từng khớp từ mô hình `mo_hinh.py`.

    Trả về dict gồm:
    - `q_rad`: tư thế đánh giá (rad)
    - `khop_doc_lap`: thông số 6 khớp khóa động cơ (`k_Nm_rad`, `M_jj`, `K_drv_Nm_rad`, `f_load_hz`, `zeta_load`, `f_drv_hz`, `j_tcp_mm_rad`)
    - `mode_ghep`: toàn bộ mode dao động (`Im(λ) > 1 rad/s`) của hệ ghép 24 trạng thái `continuous(q)`
    - `khop_ghep_chinh`: mode tải ghép chính gắn với từng khớp `J1..J6`
    """
    q_arr = np.radians(Q_VIET_CHUAN_DEG) if q_rad is None else np.asarray(q_rad, dtype=float).reshape(6)
    M, Gv = mg(q_arr)
    _, _, _, _, J = geo(q_arr)
    j_norms_mm = np.linalg.norm(J, axis=0) * 1000.0

    khop_doc_lap: List[Dict[str, Any]] = []
    for j in range(6):
        k_j = float(kk[j])
        m_jj = float(M[j, j])
        jm_j = float(jm[j])
        c_j = float(cc[j])
        bl_j = float(bl[j])
        wn_j = float(wn[j])
        zz_j = float(zz[j])
        k_drv = jm_j * (wn_j * wn_j)
        f_load = math.sqrt(max(1e-12, k_j / m_jj)) / (2.0 * math.pi)
        zeta_load = (c_j + bl_j) / (2.0 * math.sqrt(max(1e-12, k_j * m_jj)))
        f_2m = math.sqrt(max(1e-12, k_j * (1.0 / m_jj + 1.0 / jm_j))) / (2.0 * math.pi)
        f_drv = wn_j / (2.0 * math.pi)
        khop_doc_lap.append(
            {
                "khop": f"J{j + 1}",
                "chi_so": j,
                "k_Nm_rad": round(k_j, 4),
                "K_drv_Nm_rad": round(k_drv, 4),
                "M_jj_kgm2": round(m_jj, 6),
                "Jm_kgm2": round(jm_j, 6),
                "c_Nms_rad": round(c_j, 4),
                "b_load_Nms_rad": round(bl_j, 4),
                "f_load_hz": round(f_load, 4),
                "zeta_load": round(zeta_load, 5),
                "f_2m_hz": round(f_2m, 4),
                "f_drv_hz": round(f_drv, 4),
                "zeta_drv": round(zz_j, 4),
                "j_tcp_mm_rad": round(float(j_norms_mm[j]), 2),
            }
        )

    A, _, _, _, _ = continuous(q_arr)
    vals, vecs = np.linalg.eig(A)
    mode_ghep: List[Dict[str, Any]] = []
    for i, val in enumerate(vals):
        if val.imag <= 1.0:
            continue
        w = float(abs(val))
        fn = w / (2.0 * math.pi)
        zeta = float(-val.real / max(w, 1e-12))
        zeta_eff = max(0.0, min(0.99, zeta))
        td_ms = 1000.0 / (fn * math.sqrt(max(1e-9, 1.0 - zeta_eff * zeta_eff)))
        vr_l = np.abs(vecs[6:12, i])
        vr_m = np.abs(vecs[0:6, i])
        jl = int(np.argmax(vr_l))
        jm_d = int(np.argmax(vr_m))
        loai = "LOAD" if float(np.max(vr_l)) >= float(np.max(vr_m)) else "MOTOR"
        r_load = vr_l / max(float(np.max(vr_l)), 1e-12)
        thanh_phan = {f"J{k + 1}": round(float(r_load[k]), 3) for k in range(6) if r_load[k] > 0.15}
        mode_ghep.append(
            {
                "f_n_hz": round(fn, 4),
                "zeta": round(zeta, 5),
                "T_ms": round(1000.0 / fn, 3),
                "T_d_ms": round(td_ms, 3),
                "loai": loai,
                "khop_chinh": f"J{jl + 1}",
                "khop_dong_co_chinh": f"J{jm_d + 1}",
                "r_load": [round(float(x), 4) for x in r_load],
                "thanh_phan_tai": thanh_phan,
            }
        )
    mode_ghep.sort(key=lambda d: float(d["f_n_hz"]))

    khop_ghep_chinh: Dict[str, Dict[str, Any]] = {}
    load_modes = [m for m in mode_ghep if m["loai"] == "LOAD"]
    for j in range(6):
        jk = f"J{j + 1}"
        # Với J1..J6, ưu tiên mode tải có khop_chinh == jk và độ cản thấp nhất (chi phối dao động lâu nhất),
        # nếu không có thì chọn mode tải mà khớp j tham gia lớn nhất.
        direct = [m for m in load_modes if m["khop_chinh"] == jk]
        if direct:
            chosen = min(direct, key=lambda m: (float(m["f_n_hz"]), float(m["zeta"])))
        else:
            # Kiểm xem khớp j góp mặt mạnh trong mode nào ở vùng tần số thấp-trung (< 50 Hz nếu có)
            cands = [m for m in load_modes if m["r_load"][j] > 0.5]
            if not cands:
                cands = load_modes
            chosen = max(cands, key=lambda m: float(m["r_load"][j]) / max(float(m["f_n_hz"]), 1.0))
        khop_ghep_chinh[jk] = {
            "f_n_hz": float(chosen["f_n_hz"]),
            "zeta": float(chosen["zeta"]),
            "T_d_ms": float(chosen["T_d_ms"]),
            "loai": chosen["loai"],
            "f_load_uncoupled_hz": float(khop_doc_lap[j]["f_load_hz"]),
            "j_tcp_mm_rad": float(khop_doc_lap[j]["j_tcp_mm_rad"]),
        }

    return {
        "q_rad": [round(float(x), 6) for x in q_arr],
        "q_deg": [round(float(x), 3) for x in np.degrees(q_arr)],
        "khop_doc_lap": khop_doc_lap,
        "mode_ghep": mode_ghep,
        "khop_ghep_chinh": khop_ghep_chinh,
    }


def _td_va_k(f_n_hz: float, zeta: float) -> Tuple[float, float]:
    fn = float(f_n_hz)
    z = float(zeta)
    if fn <= 0.0 or not (0.0 <= z < 1.0):
        raise ValueError(f"f_n_hz > 0 và 0 <= zeta < 1, nhận f_n={f_n_hz}, zeta={zeta}")
    sq = math.sqrt(max(1e-12, 1.0 - z * z))
    k_val = math.exp(-z * math.pi / sq)
    td = 1.0 / (fn * sq)
    return td, k_val


def tao_bo_dinh_hinh_zv(f_n_hz: float, zeta: float) -> List[Tuple[float, float]]:
    """Bộ định hình ZV (Zero Vibration) 2 xung cho mode (f_n_hz, zeta)."""
    td, k_val = _td_va_k(f_n_hz, zeta)
    denom = 1.0 + k_val
    return [(1.0 / denom, 0.0), (k_val / denom, 0.5 * td)]


def tao_bo_dinh_hinh_zvd(f_n_hz: float, zeta: float) -> List[Tuple[float, float]]:
    """Bộ định hình ZVD (Zero Vibration & Derivative) 3 xung bền vững sai số tần số."""
    td, k_val = _td_va_k(f_n_hz, zeta)
    denom = (1.0 + k_val) ** 2
    return [(1.0 / denom, 0.0), ((2.0 * k_val) / denom, 0.5 * td), ((k_val * k_val) / denom, td)]


def tao_bo_dinh_hinh_ei(f_n_hz: float, zeta: float, v_tol: float = 0.05) -> List[Tuple[float, float]]:
    """Bộ định hình EI (Extra-Insensitive) 3 xung chuẩn Singer-Seering / Singhose."""
    v = float(v_tol)
    if not (0.0 <= v <= 0.20):
        raise ValueError(f"v_tol phải nằm trong [0, 0.20], nhận {v_tol}")
    td, _ = _td_va_k(f_n_hz, zeta)
    z = float(zeta)
    z2 = z * z
    z3 = z2 * z
    v2 = v * v
    a1 = 0.24968 + 0.24962 * v + 0.80008 * z + 1.23328 * v * z + 0.49599 * z2 + 3.17316 * v * z2
    a3 = 0.25149 + 0.21474 * v - 0.83249 * z + 1.41498 * v * z + 0.85181 * z2 - 4.90094 * v * z2
    a1 = max(0.0, a1)
    a3 = max(0.0, a3)
    a2 = max(0.0, 1.0 - a1 - a3)
    s = a1 + a2 + a3
    a1, a2, a3 = a1 / s, a2 / s, a3 / s
    t2 = (
        0.49990
        + 0.46159 * v * z
        + 4.26169 * v * z2
        + 1.75601 * v * z3
        + 8.57843 * v2 * z
        - 108.644 * v2 * z2
        + 336.989 * v2 * z3
    ) * td
    t2 = max(0.0, min(td, t2))
    return [(a1, 0.0), (a2, t2), (a3, td)]


def ghep_bo_dinh_hinh(
    imps1: Sequence[Tuple[float, float]],
    imps2: Sequence[Tuple[float, float]],
) -> List[Tuple[float, float]]:
    """Tích chập hai chuỗi xung thành bộ định hình đa mode (trọng số tổng = 1.0)."""
    out: List[Tuple[float, float]] = []
    for a1, t1 in imps1:
        for a2, t2 in imps2:
            out.append((float(a1) * float(a2), float(t1) + float(t2)))
    out.sort(key=lambda x: x[1])
    total = sum(a for a, _ in out)
    if total > 0.0:
        out = [(a / total, t) for a, t in out]
    return out


def dong_bo_tre_nhom(
    imps_6_khop: Sequence[Sequence[Tuple[float, float]]],
) -> List[List[Tuple[float, float]]]:
    """Dịch trễ từng khớp sao cho trễ nhóm trung bình `sum(A_k * t_k)` bằng nhau giữa 6 khớp."""
    if len(imps_6_khop) != 6:
        raise ValueError(f"Cần đúng 6 chuỗi xung cho 6 khớp, nhận {len(imps_6_khop)}")
    means = [sum(float(a) * float(t) for a, t in imps) for imps in imps_6_khop]
    target = max(means)
    return [[(float(a), float(t) + (target - m)) for a, t in imps] for imps, m in zip(imps_6_khop, means)]


def tao_nhan_roi_rac(
    imps: Sequence[Tuple[float, float]],
    dt_s: float,
    *,
    t_giat_s: float = 0.0,
) -> np.ndarray:
    """Rời rạc hóa chuỗi xung trên lưới `dt_s` (nội suy tuyến tính 2 mẫu kề, tùy chọn gộp cửa sổ S-curve)."""
    if dt_s <= 0.0:
        raise ValueError("dt_s phải > 0")
    if not imps:
        h = np.array([1.0], dtype=np.float64)
    else:
        t_max = max(float(tk) for _, tk in imps)
        n_k = max(1, int(math.ceil(t_max / float(dt_s))) + 1)
        h = np.zeros(n_k, dtype=np.float64)
        for amp, tk in imps:
            pos = float(tk) / float(dt_s)
            i0 = max(0, min(n_k - 1, int(math.floor(pos))))
            frac = max(0.0, min(1.0, pos - i0))
            if i0 + 1 < n_k:
                h[i0] += float(amp) * (1.0 - frac)
                h[i0 + 1] += float(amp) * frac
            else:
                h[i0] += float(amp)
        # Cắt phần 0 ở đuôi nếu có
        nz = np.flatnonzero(h > 1e-12)
        if len(nz):
            h = h[: int(nz[-1]) + 1]
        s = float(np.sum(h))
        if s > 0.0:
            h /= s
    if t_giat_s and float(t_giat_s) > 0.0:
        m_win = max(1, int(round(float(t_giat_s) / float(dt_s))))
        if m_win > 1:
            win = np.ones(m_win, dtype=np.float64) / float(m_win)
            h = np.convolve(h, win, mode="full")
    s_tot = float(np.sum(h))
    if s_tot > 0.0:
        h /= s_tot
    return np.ascontiguousarray(h, dtype=np.float64)


def tao_cau_hinh_dinh_hinh(
    loai: str,
    *,
    f_n_hz: float | Sequence[float] = 12.73,
    zeta: float | Sequence[float] = 0.118,
    v_tol: float = 0.05,
    t_giat_s: float = 0.0,
    corner_cos_init: float = 0.50,
    du_init: float = 0.90,
) -> Dict[str, Any]:
    """Tạo từ điển cấu hình chuẩn cho bộ lập lịch không giãn đều + định hình đầu vào."""
    key = str(loai).strip().lower()
    if key in ("khong", "none", ""):
        imps: List[Tuple[float, float]] = [(1.0, 0.0)]
    elif key == "scurve":
        imps = [(1.0, 0.0)]
    elif key in ("zv", "zvd", "ei"):
        if isinstance(f_n_hz, (list, tuple)) or isinstance(zeta, (list, tuple)):
            raise ValueError(f"Loại '{key}' chỉ nhận một cặp (f_n_hz, zeta)")
        fn_f, z_f = float(f_n_hz), float(zeta)
        if key == "zv":
            imps = tao_bo_dinh_hinh_zv(fn_f, z_f)
        elif key == "zvd":
            imps = tao_bo_dinh_hinh_zvd(fn_f, z_f)
        else:
            imps = tao_bo_dinh_hinh_ei(fn_f, z_f, v_tol=float(v_tol))
    elif key in ("zv_2mode", "zvd_2mode"):
        if not isinstance(f_n_hz, (list, tuple)) or not isinstance(zeta, (list, tuple)) or len(f_n_hz) != 2 or len(zeta) != 2:
            raise ValueError(f"Loại '{key}' cần đúng 2 tần số và 2 hệ số cản")
        fn_fn = tao_bo_dinh_hinh_zv if key == "zv_2mode" else tao_bo_dinh_hinh_zvd
        imps = ghep_bo_dinh_hinh(
            fn_fn(float(f_n_hz[0]), float(zeta[0])),
            fn_fn(float(f_n_hz[1]), float(zeta[1])),
        )
    else:
        raise ValueError(f"Loại bộ định hình không hỗ trợ: '{loai}'")

    tre_shaper_ms = max((t for _, t in imps), default=0.0) * 1000.0
    tre_tong_ms = tre_shaper_ms + max(0.0, float(t_giat_s)) * 1000.0
    return {
        "loai": key,
        "f_n_hz": f_n_hz if isinstance(f_n_hz, (list, tuple)) else float(f_n_hz),
        "zeta": zeta if isinstance(zeta, (list, tuple)) else float(zeta),
        "v_tol": float(v_tol),
        "t_giat_s": max(0.0, float(t_giat_s)),
        "impulses": [(float(a), float(t)) for a, t in imps],
        "tre_shaper_ms": round(tre_shaper_ms, 3),
        "tre_tong_ms": round(tre_tong_ms, 3),
        "corner_cos_init": float(corner_cos_init),
        "du_init": float(du_init),
    }


def ap_dung_dinh_hinh_len_q(
    t_s: np.ndarray,
    q_deg: np.ndarray,
    but_xuong: np.ndarray,
    imps_6_khop: Sequence[Sequence[Tuple[float, float]]],
    *,
    dt_out_s: float = 0.01,
) -> Tuple[np.ndarray, np.ndarray]:
    """Định hình trực tiếp lên quỹ đạo khớp `q(t)` theo từng nét `but_xuong` (dùng để đối chiếu `q(t)` vs `s(t)`)."""
    t_arr = np.asarray(t_s, dtype=np.float64)
    q_arr = np.asarray(q_deg, dtype=np.float64)
    pd_arr = np.asarray(but_xuong, dtype=bool)
    if len(imps_6_khop) != 6:
        raise ValueError("imps_6_khop phải có đúng 6 phần tử")
    n = len(t_arr)
    splits: List[int] = [0]
    for k in range(1, n - 1):
        if bool(pd_arr[k]) != bool(pd_arr[k - 1]):
            splits.append(k)
    splits.append(n - 1)

    dt_f = 0.002
    max_t = max(max((float(tk) for _, tk in imps), default=0.0) for imps in imps_6_khop)
    t_parts: List[np.ndarray] = [np.array([0.0], dtype=np.float64)]
    q_parts: List[np.ndarray] = [q_arr[0:1].copy()]
    pd_parts: List[np.ndarray] = [pd_arr[0:1].copy()]
    t_off = 0.0
    for i in range(len(splits) - 1):
        k0, k1 = splits[i], splits[i + 1]
        if k1 <= k0:
            continue
        ts_sub = t_arr[k0 : k1 + 1] - float(t_arr[k0])
        dur = float(ts_sub[-1])
        if dur <= 1e-9:
            continue
        t_tot = dur + max_t
        nf = max(2, int(math.ceil(t_tot / dt_f)))
        tf = np.arange(nf + 1, dtype=np.float64) * dt_f
        tf[-1] = t_tot
        q_sh = np.zeros((nf + 1, 6), dtype=np.float64)
        for j in range(6):
            qj = q_arr[k0 : k1 + 1, j]
            for amp, tk in imps_6_khop[j]:
                q_sh[:, j] += float(amp) * np.interp(tf - float(tk), ts_sub, qj, left=qj[0], right=qj[-1])
        is_pd = bool(np.mean(pd_arr[k0 : k1 + 1]) > 0.5)
        pd_f = np.full(nf + 1, is_pd, dtype=bool)
        pd_f[0] = bool(pd_arr[k0])
        pd_f[-1] = bool(pd_arr[k1])
        t_parts.append(t_off + tf[1:])
        q_parts.append(q_sh[1:])
        pd_parts.append(pd_f[1:])
        t_off += float(tf[-1])

    t_all = np.concatenate(t_parts)
    q_all = np.vstack(q_parts)
    pd_all = np.concatenate(pd_parts)
    n_out = max(1, int(math.ceil(float(t_all[-1]) / float(dt_out_s))))
    t_out = np.arange(n_out + 1, dtype=np.float64) * float(dt_out_s)
    t_ev = t_out * (float(t_all[-1]) / max(float(t_out[-1]), 1e-12))
    t_ev[0] = 0.0
    t_ev[-1] = float(t_all[-1])
    q_out = np.column_stack([np.interp(t_ev, t_all, q_all[:, j]) for j in range(6)])
    q_out[0] = q_arr[0]
    q_out[-1] = q_arr[-1]
    pd_out = np.interp(t_ev, t_all, pd_all.astype(np.float64)) > 0.5
    pd_out[0] = bool(pd_arr[0])
    pd_out[-1] = bool(pd_arr[-1])
    return np.column_stack([t_out, q_out]), pd_out
