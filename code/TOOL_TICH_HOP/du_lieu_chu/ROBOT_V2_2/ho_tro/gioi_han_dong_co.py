# -*- coding: utf-8 -*-
"""T6 / T9 — Mô hình mô-men Newton-Euler từ bảng DH (dh_thuan/thong_so_robot), kiểm định mức hộp số,
ước lượng rung đầu bút theo tần số riêng f1 (LQR), tính dòng driver chống quá tải va chạm và suy ra giới hạn V/A riêng từng khớp.

Nguyên tắc an toàn bắt buộc:
- Chỉ cho phép nâng/đổi giới hạn từng khớp khi file `gioi_han_dong_co.json` ĐỦ dữ liệu thật
  (`la_du_lieu_gia == False`) hoặc đã đo thực tế T7 (`do_thuc_te_t7.a_dung_60pct_vong_s2`).
- Thiếu bất kỳ trường nào -> GIỮ trần firmware mặc định và trả về danh sách trường thiếu.
- Dữ liệu GIẢ (`tao_du_lieu_gia_nema23`) CHỈ dùng kiểm thử đường tính toán; KHÔNG dùng để xuất file thật.
- Trần cứng vận tốc mọi khớp luôn <= 80% * 4200 = 3360 xung/s.
- Điều kiện mô-men động cơ: |tau_m| <= 60% * T_keo(omega) (dư >= 40%).
- Điều kiện hộp số (khi có định mức): |tau_out| <= 0,8 * T2B (đỉnh lặp); tau_out_RMS <= T2N (và <= T_avg_max); n_in <= n_in_max.
- Hộp số tự thiết kế chưa có định mức (J4/J5): ghi rõ 'chua_co_dinh_muc', giới hạn theo động cơ dư >= 40% VÀ <= 2x mô-men đỉnh hiện hành.
"""
from __future__ import annotations

import json
import math
import os
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
from thong_so_robot import A_MM, D_MM, ALPHA_DO, Q_MIN_DO, Q_MAX_DO

DUONG_DAN_JSON = os.path.join(os.path.dirname(os.path.abspath(__file__)), "gioi_han_dong_co.json")
TRAN_V_CUNG_XUNG_S = 3360.0   # 80% của 4200 xung/s
V_FW_MAC_DINH = 3992.0
A_FW_MAC_DINH = 1197.6
TI_SO_MAC_DINH = (18.0, 70.0, 100.0, 33.0, 21.0, 1.0)
XUNG_VONG_MAC_DINH = 400.0

MA_SAT_COULOMB_MAC_DINH = (0.50, 2.35, 1.20, 1.00, 0.70, 0.02)      # N·m ở trục ra (5% T2N bảo thủ)
MA_SAT_NHOT_MAC_DINH = (0.05, 0.20, 0.25, 0.05, 0.03, 0.005)        # N·m·s/rad ở trục ra (bảo thủ)

_TRUONG_KHOP_BAT_BUOC = (
    "ma_dong_co",
    "goc_buoc_do",
    "vi_buoc",
    "dong_driver_A",
    "dien_ap_nguon_V",
    "duong_cong_mo_men_keo_vong_s_nm",
    "quan_tinh_roto_kgm2",
    "ti_so_hop_so",
    "hieu_suat_hop_so",
    "khoi_luong_khau_kg",
    "trong_tam_khau_m",
    "quan_tinh_khau_diag_kgm2",
)


def doc_du_lieu_dong_co(duong_dan: Optional[str] = None) -> Dict[str, Any]:
    p = duong_dan or DUONG_DAN_JSON
    if not os.path.isfile(p):
        return {"trang_thai": "KHONG_CO_FILE", "khop": []}
    with open(p, "r", encoding="utf-8-sig") as f:
        return json.load(f)


def _vec3_hop_le(v) -> bool:
    return isinstance(v, (list, tuple)) and len(v) == 3 and all(
        x is not None and isinstance(x, (int, float)) and math.isfinite(float(x)) for x in v
    )


def _duong_cong_hop_le(dc) -> bool:
    if not isinstance(dc, (list, tuple)) or len(dc) < 2:
        return False
    prev = -1.0
    for pt in dc:
        if not isinstance(pt, (list, tuple)) or len(pt) != 2:
            return False
        w, tau = pt
        if w is None or tau is None or not (math.isfinite(float(w)) and math.isfinite(float(tau))):
            return False
        if float(w) < prev or float(tau) < 0.0:
            return False
        prev = float(w)
    return True


def kiem_tra_du_lieu(cfg: Dict[str, Any], cho_phep_du_lieu_gia: bool = False) -> Tuple[bool, List[str]]:
    """Kiểm tra tính đầy đủ của dữ liệu mô hình mô-men. Trả về (hop_le, danh_sach_thieu)."""
    thieu: List[str] = []
    if not isinstance(cfg, dict):
        return False, ["cau_truc_json_khong_hop_le"]
    if bool(cfg.get("la_du_lieu_gia", False)) and not cho_phep_du_lieu_gia:
        thieu.append("la_du_lieu_gia=true (KHONG duoc dung du lieu gia cho file robot that)")
    cb = cfg.get("cum_but") or {}
    if cb.get("khoi_luong_kg") is None:
        thieu.append("cum_but.khoi_luong_kg")
    if not _vec3_hop_le(cb.get("trong_tam_khau6_m")):
        thieu.append("cum_but.trong_tam_khau6_m")
    if not _vec3_hop_le(cb.get("quan_tinh_diag_kgm2")):
        thieu.append("cum_but.quan_tinh_diag_kgm2")
    khop = cfg.get("khop")
    if not isinstance(khop, list) or len(khop) != 6:
        thieu.append("khop (can dung 6 khop q1..q6)")
        return False, thieu
    for i, k in enumerate(khop):
        ten = k.get("ten") or f"q{i+1}"
        for tr in _TRUONG_KHOP_BAT_BUOC:
            val = k.get(tr)
            if tr == "duong_cong_mo_men_keo_vong_s_nm":
                if not _duong_cong_hop_le(val):
                    thieu.append(f"{ten}.{tr}")
            elif tr in ("trong_tam_khau_m", "quan_tinh_khau_diag_kgm2"):
                if not _vec3_hop_le(val):
                    thieu.append(f"{ten}.{tr}")
            elif tr == "ma_dong_co":
                if not isinstance(val, str) or not val.strip():
                    thieu.append(f"{ten}.{tr}")
            else:
                if val is None or not isinstance(val, (int, float)) or not math.isfinite(float(val)) or float(val) <= 0.0:
                    thieu.append(f"{ten}.{tr}")
    return len(thieu) == 0, thieu


def kiem_tra_du_lieu_do_t7(cfg: Dict[str, Any]) -> Tuple[bool, List[str], List[float]]:
    """Kiểm tra dữ liệu đo thực tế từng khớp (T7, đã nhân 60% dự phòng 40%)."""
    thieu: List[str] = []
    a_vong_s2: List[float] = []
    khop = cfg.get("khop") if isinstance(cfg, dict) else None
    if not isinstance(khop, list) or len(khop) != 6:
        return False, ["khop (can 6 khop)"], []
    for i, k in enumerate(khop):
        ten = k.get("ten") or f"q{i+1}"
        d7 = k.get("do_thuc_te_t7") or {}
        av = d7.get("a_dung_60pct_vong_s2")
        nd = d7.get("ngay_do")
        if av is None or not isinstance(av, (int, float)) or float(av) <= 0.0 or not nd:
            thieu.append(f"{ten}.do_thuc_te_t7")
            a_vong_s2.append(0.0)
        else:
            a_vong_s2.append(float(av))
    return len(thieu) == 0, thieu, a_vong_s2


def _mo_men_keo_tai_toc_do(dc: List[List[float]], omega_vong_s: np.ndarray) -> np.ndarray:
    """Nội suy tuyến tính đường cong mô-men kéo (vòng/s -> N·m); ngoài miền kẹp đầu cuối."""
    arr = np.asarray(dc, dtype=np.float64)
    ws = arr[:, 0]
    ts = arr[:, 1]
    w_abs = np.abs(np.asarray(omega_vong_s, dtype=np.float64))
    return np.interp(w_abs, ws, ts, left=float(ts[0]), right=float(ts[-1]))


def _gop_khau6_va_cum_but(k6: Dict[str, Any], cum_but: Dict[str, Any]) -> Tuple[float, np.ndarray, np.ndarray]:
    """Gộp khối lượng, trọng tâm và ten-xơ quán tính của khâu 6 + cụm bút theo định lý trục song song."""
    m6 = float(k6["khoi_luong_khau_kg"])
    c6 = np.asarray(k6["trong_tam_khau_m"], dtype=np.float64)
    I6 = np.diag(np.asarray(k6["quan_tinh_khau_diag_kgm2"], dtype=np.float64))
    mp = float(cum_but["khoi_luong_kg"])
    cp = np.asarray(cum_but["trong_tam_khau6_m"], dtype=np.float64)
    Ip = np.diag(np.asarray(cum_but["quan_tinh_diag_kgm2"], dtype=np.float64))
    mt = m6 + mp
    if mt <= 1e-12:
        return 0.0, np.zeros(3), np.zeros((3, 3))
    ct = (m6 * c6 + mp * cp) / mt

    def _shift(I, m, c):
        r = c - ct
        return I + m * (float(r @ r) * np.eye(3) - np.outer(r, r))

    return mt, ct, _shift(I6, m6, c6) + _shift(Ip, mp, cp)


def newton_euler_mo_men(
    Q: np.ndarray,
    Qd: np.ndarray,
    Qdd: np.ndarray,
    cfg: Dict[str, Any],
    cho_phep_du_lieu_gia: bool = False,
    tinh_ma_sat: bool = True,
) -> Dict[str, Any]:
    """Động lực học ngược Newton-Euler đệ quy cho chuỗi điểm (N, 6) dùng ĐÚNG bảng DH trong `thong_so_robot.py`.

    Quy ước DH chuẩn của `dh_thuan.py`:
        A_i = Rz(q_i) · Tz(d_i) · Tx(a_i) · Rx(alpha_i)
    Trục quay khớp i (i = 0..5) là z_{i-1} của khung i-1; biểu diễn trong khung i:
        z_axis_in_i = (R_{i-1}^i)^T @ [0, 0, 1] = [0, sin(alpha_i), cos(alpha_i)].
    Trọng tâm `trong_tam_khau_m` của khâu i biểu diễn trong khung i (gốc O_i).
    """
    ok, thieu = kiem_tra_du_lieu(cfg, cho_phep_du_lieu_gia=cho_phep_du_lieu_gia)
    if not ok:
        raise ValueError("Thiếu dữ liệu động cơ/cánh tay: " + ", ".join(thieu))

    Q = np.atleast_2d(np.asarray(Q, dtype=np.float64))
    Qd = np.atleast_2d(np.asarray(Qd, dtype=np.float64))
    Qdd = np.atleast_2d(np.asarray(Qdd, dtype=np.float64))
    N = len(Q)

    a_m = np.asarray(A_MM, dtype=np.float64) * 1e-3
    d_m = np.asarray(D_MM, dtype=np.float64) * 1e-3
    alpha = np.radians(np.asarray(ALPHA_DO, dtype=np.float64))
    g_val = float(cfg.get("g_m_s2", 9.80665))
    ms = cfg.get("ma_sat_mac_dinh_bao_thu") or {}
    fc = np.asarray(ms.get("coulomb_khop_Nm", MA_SAT_COULOMB_MAC_DINH), dtype=np.float64) if tinh_ma_sat else np.zeros(6)
    fv = np.asarray(ms.get("nhot_khop_Nms_rad", MA_SAT_NHOT_MAC_DINH), dtype=np.float64) if tinh_ma_sat else np.zeros(6)

    khop = cfg["khop"]
    masses = np.zeros(6)
    coms = np.zeros((6, 3))
    inertias = np.zeros((6, 3, 3))
    ti_so = np.zeros(6)
    hieu_suat = np.zeros(6)
    j_roto = np.zeros(6)
    for i in range(6):
        ti_so[i] = float(khop[i]["ti_so_hop_so"])
        hieu_suat[i] = float(khop[i]["hieu_suat_hop_so"])
        hs = khop[i].get("hop_so") or {}
        j_gb = float(hs.get("quan_tinh_dau_vao_kgm2") or 0.0)
        j_roto[i] = float(khop[i]["quan_tinh_roto_kgm2"]) + j_gb
        if i < 5:
            masses[i] = float(khop[i]["khoi_luong_khau_kg"])
            coms[i] = np.asarray(khop[i]["trong_tam_khau_m"], dtype=np.float64)
            inertias[i] = np.diag(np.asarray(khop[i]["quan_tinh_khau_diag_kgm2"], dtype=np.float64))
        else:
            masses[5], coms[5], inertias[5] = _gop_khau6_va_cum_but(khop[5], cfg["cum_but"])

    # Tiền tính R_{i-1}^i (N, 6, 3, 3) và p_{i-1->i} trong khung i (N, 6, 3)
    R_rel = np.zeros((N, 6, 3, 3))
    p_in_i = np.zeros((N, 6, 3))
    z_in_i = np.zeros((6, 3))
    for i in range(6):
        cq, sq = np.cos(Q[:, i]), np.sin(Q[:, i])
        ca, sa = math.cos(alpha[i]), math.sin(alpha[i])
        R_rel[:, i, 0, 0] = cq
        R_rel[:, i, 0, 1] = -sq * ca
        R_rel[:, i, 0, 2] = sq * sa
        R_rel[:, i, 1, 0] = sq
        R_rel[:, i, 1, 1] = cq * ca
        R_rel[:, i, 1, 2] = -cq * sa
        R_rel[:, i, 2, 1] = sa
        R_rel[:, i, 2, 2] = ca
        # p_{i-1->i} trong khung i-1 là [a_i*cq, a_i*sq, d_i]; chiếu sang khung i: (R_{i-1}^i)^T @ p = [a_i, d_i*sa, d_i*ca]
        p_in_i[:, i, 0] = a_m[i]
        p_in_i[:, i, 1] = d_m[i] * sa
        p_in_i[:, i, 2] = d_m[i] * ca
        z_in_i[i] = np.array([0.0, sa, ca])

    # Đệ quy thuận: omega, alpha_ang, a_origin (tại O_i), a_com trong khung i
    w = np.zeros((N, 6, 3))
    wd = np.zeros((N, 6, 3))
    ae = np.zeros((N, 6, 3))
    ac = np.zeros((N, 6, 3))

    w_prev = np.zeros((N, 3))
    wd_prev = np.zeros((N, 3))
    ae_prev = np.zeros((N, 3))
    ae_prev[:, 2] = g_val
    z0_vec = np.array([0.0, 0.0, 1.0])

    for i in range(6):
        Rt = np.swapaxes(R_rel[:, i], 1, 2)   # (R_{i-1}^i)^T
        qd_z = Qd[:, i:i+1] * z0_vec[None, :]
        qdd_z = Qdd[:, i:i+1] * z0_vec[None, :]
        w_cur = np.einsum("nij,nj->ni", Rt, w_prev + qd_z)
        wd_cur = np.einsum("nij,nj->ni", Rt, wd_prev + qdd_z + np.cross(w_prev, qd_z))
        r_i = p_in_i[:, i]
        ae_cur = np.einsum("nij,nj->ni", Rt, ae_prev) + np.cross(wd_cur, r_i) + np.cross(w_cur, np.cross(w_cur, r_i))
        ci = coms[i][None, :]
        ac_cur = ae_cur + np.cross(wd_cur, ci) + np.cross(w_cur, np.cross(w_cur, ci))
        w[:, i], wd[:, i], ae[:, i], ac[:, i] = w_cur, wd_cur, ae_cur, ac_cur
        w_prev, wd_prev, ae_prev = w_cur, wd_cur, ae_cur

    # Đệ quy nghịch: lực f_i và mô-men n_i tại gốc khớp i (tức O_{i-1}), biểu diễn trong khung i
    # Sửa chuẩn Craig/Siciliano: lực f_{i+1} đặt tại O_i cách O_{i-1} đúng p_{i-1->i} (KHÔNG cộng p_to_next!).
    tau_joint = np.zeros((N, 6))
    f_next = np.zeros((N, 3))
    n_next = np.zeros((N, 3))
    for i in range(5, -1, -1):
        F_i = masses[i] * ac[:, i]
        Iw = np.einsum("jk,nk->nj", inertias[i], w[:, i])
        Iwd = np.einsum("jk,nk->nj", inertias[i], wd[:, i])
        N_i = Iwd + np.cross(w[:, i], Iw)

        if i < 5:
            R_next = R_rel[:, i + 1]   # R_i^{i+1}
            f_from_next = np.einsum("nij,nj->ni", R_next, f_next)
            n_from_next = np.einsum("nij,nj->ni", R_next, n_next)
        else:
            f_from_next = np.zeros((N, 3))
            n_from_next = np.zeros((N, 3))

        f_i = F_i + f_from_next
        r_ci_from_prev = p_in_i[:, i] + coms[i][None, :]
        n_i = (
            N_i
            + n_from_next
            + np.cross(r_ci_from_prev, F_i)
            + np.cross(p_in_i[:, i], f_from_next)
        )
        tau_dyn = np.einsum("ni,i->n", n_i, z_in_i[i])
        # Khi Qd == 0 vẫn cộng ma sát tĩnh Coulomb theo chiều tăng tải để bảo thủ ở điểm đứng yên
        if tinh_ma_sat:
            sgn = np.where(np.abs(Qd[:, i]) > 1e-6, np.sign(Qd[:, i]), np.where(np.abs(tau_dyn) > 1e-9, np.sign(tau_dyn), 1.0))
            tau_fric = fc[i] * sgn + fv[i] * Qd[:, i]
        else:
            tau_fric = 0.0
        tau_joint[:, i] = tau_dyn + tau_fric
        f_next, n_next = f_i, n_i

    # Quy đổi về trục động cơ (kể cả hiệu suất hộp số và quán tính rô-to + đầu vào hộp số)
    omega_motor_vong_s = np.abs(Qd) * ti_so[None, :] / (2.0 * math.pi)
    n_in_rpm = omega_motor_vong_s * 60.0
    tau_motor = np.abs(tau_joint) / (ti_so[None, :] * hieu_suat[None, :]) + j_roto[None, :] * ti_so[None, :] * np.abs(Qdd)
    tau_keo = np.zeros((N, 6))
    for i in range(6):
        tau_keo[:, i] = _mo_men_keo_tai_toc_do(khop[i]["duong_cong_mo_men_keo_vong_s_nm"], omega_motor_vong_s[:, i])
    ty_le_tai = tau_motor / np.maximum(tau_keo, 1e-9)
    du_mo_men_pct = 100.0 * (1.0 - ty_le_tai)
    du_toi_thieu = float(cfg.get("he_so_du_mo_men_toi_thieu", 0.40)) * 100.0
    he_so_t2b = float(cfg.get("he_so_dinh_lap_hop_so", 0.80))

    # Kiểm tra hộp số từng khớp
    tau_out_abs = np.abs(tau_joint)
    tau_out_max = [round(float(tau_out_abs[:, i].max()), 3) for i in range(6)]
    tau_out_rms = [round(float(math.sqrt(float(np.mean(tau_joint[:, i] ** 2)))), 3) for i in range(6)]
    n_in_max_rpm = [round(float(n_in_rpm[:, i].max()), 1) for i in range(6)]

    hop_so_chi_tiet = []
    dat_hop_so = True
    for i in range(6):
        hs = khop[i].get("hop_so") or {}
        co_dm = bool(hs.get("co_dinh_muc", False))
        t2n = hs.get("T2N_dinh_muc_Nm")
        tavg = hs.get("T_trung_binh_max_Nm") or t2n
        t2b = hs.get("T2B_dinh_lap_Nm")
        n_lim = hs.get("n_vao_dinh_muc_rpm") or hs.get("n_vao_max_rpm")
        pct_dinh_lap = None
        pct_rms = None
        ok_hs = True
        if co_dm and t2b is not None and float(t2b) > 0:
            lim_peak = he_so_t2b * float(t2b)
            pct_dinh_lap = round(100.0 * tau_out_max[i] / lim_peak, 2)
            if tau_out_max[i] > lim_peak + 1e-6:
                ok_hs = False
        if co_dm and tavg is not None and float(tavg) > 0:
            pct_rms = round(100.0 * tau_out_rms[i] / float(tavg), 2)
            if tau_out_rms[i] > float(tavg) + 1e-6:
                ok_hs = False
        if n_lim is not None and float(n_lim) > 0 and n_in_max_rpm[i] > float(n_lim) + 1e-6:
            ok_hs = False
        if not ok_hs:
            dat_hop_so = False
        hop_so_chi_tiet.append({
            "khop": f"q{i+1}",
            "co_dinh_muc": co_dm,
            "tau_out_max_Nm": tau_out_max[i],
            "tau_out_rms_Nm": tau_out_rms[i],
            "gioi_han_0p8_T2B_Nm": round(he_so_t2b * float(t2b), 2) if (co_dm and t2b) else None,
            "gioi_han_rms_Nm": round(float(tavg), 2) if (co_dm and tavg) else None,
            "pct_so_0p8_T2B": pct_dinh_lap,
            "pct_rms_so_dinh_muc": pct_rms,
            "n_in_max_rpm": n_in_max_rpm[i],
            "n_in_lim_rpm": float(n_lim) if n_lim else None,
            "dat": ok_hs,
        })

    return {
        "la_du_lieu_gia": bool(cfg.get("la_du_lieu_gia", False)),
        "tau_joint_Nm": tau_joint,
        "tau_motor_Nm": tau_motor,
        "tau_keo_Nm": tau_keo,
        "omega_motor_vong_s": omega_motor_vong_s,
        "du_mo_men_pct": du_mo_men_pct,
        "du_mo_men_min_pct_khop": [round(float(du_mo_men_pct[:, i].min()), 2) for i in range(6)],
        "tau_motor_max_Nm_khop": [round(float(tau_motor[:, i].max()), 4) for i in range(6)],
        "tau_keo_min_Nm_khop": [round(float(tau_keo[:, i].min()), 4) for i in range(6)],
        "tau_out_max_Nm_khop": tau_out_max,
        "tau_out_rms_Nm_khop": tau_out_rms,
        "n_in_max_rpm_khop": n_in_max_rpm,
        "hop_so_chi_tiet": hop_so_chi_tiet,
        "dat_du_40pct": bool(float(du_mo_men_pct.min()) >= du_toi_thieu - 1e-6),
        "dat_hop_so": dat_hop_so,
        "nguong_du_pct": du_toi_thieu,
    }


def tinh_dong_driver_khuyen_nghi(cfg: Dict[str, Any], he_so_an_toan_va_cham: float = 0.90) -> List[Dict[str, Any]]:
    """T9 Mục 2.5: Tính dòng đặt driver khuyến nghị từng khớp sao cho mô-men đỉnh động cơ × N × η_max <= T2NOT hộp số."""
    out = []
    for i, k in enumerate(cfg.get("khop") or []):
        ten = k.get("ten") or f"q{i+1}"
        i_rated = float(k.get("dong_driver_A") or 0.0)
        t_hold = float(k.get("mo_men_giu_max_va_cham_Nm") or k.get("mo_men_giu_Nm") or 0.0)
        ti = float(k.get("ti_so_hop_so") or 1.0)
        hs = k.get("hop_so") or {}
        eta_vc = float(hs.get("hieu_suat_va_cham") or k.get("hieu_suat_hop_so") or 1.0)
        t2not = hs.get("T2NOT_tuc_thoi_Nm")
        co_dm = bool(hs.get("co_dinh_muc", False))
        t_coll_full = t_hold * ti * eta_vc
        if co_dm and t2not is not None and float(t2not) > 0 and t_coll_full > 1e-9:
            t2not_f = float(t2not)
            vuot = t_coll_full > t2not_f
            ratio_raw = min(1.0, t2not_f / t_coll_full)
            ratio_safe = min(1.0, (he_so_an_toan_va_cham * t2not_f) / t_coll_full)
            i_gioi_han = i_rated * ratio_raw
            i_khuyen_nghi = round(i_rated * ratio_safe, 2)
            # Làm tròn xuống nấc 0,1 A bảo thủ
            i_khuyen_nghi = math.floor(i_khuyen_nghi * 10.0) / 10.0
            t_coll_sau = t_hold * (i_khuyen_nghi / max(i_rated, 1e-9)) * ti * eta_vc
            ghi_chu = (
                f"NGUY CO QUA TAI VA CHAM ({t_coll_full:.1f} > {t2not_f:.1f} N.m): giam dong driver <= {i_khuyen_nghi:.1f} A va bat bao loi sai lech vi tri."
                if vuot else
                f"An toan va cham o dong danh dinh ({t_coll_full:.1f} <= {t2not_f:.1f} N.m); khuyen nghi bat bao loi sai lech vi tri."
            )
        else:
            vuot = None
            t2not_f = None
            i_gioi_han = None
            i_khuyen_nghi = round(0.60 * i_rated, 1) if i_rated > 0 else None
            t_coll_sau = t_hold * (i_khuyen_nghi / max(i_rated, 1e-9)) * ti * eta_vc if (i_khuyen_nghi and i_rated > 0) else None
            ghi_chu = "Hop so tu thiet ke CHUA CO DINH MUC T2NOT: khuyen nghi dat tam <= 60% dong danh dinh + bat bao loi sai lech vi tri cho toi khi xac nhan ben co khi."
        out.append({
            "khop": ten,
            "dong_co": k.get("ma_dong_co"),
            "hop_so": hs.get("ma"),
            "co_dinh_muc": co_dm,
            "T_giu_max_Nm": t_hold,
            "ti_so": ti,
            "eta_va_cham": eta_vc,
            "I_danh_dinh_A": i_rated,
            "T_va_cham_full_Nm": round(t_coll_full, 2),
            "T2NOT_Nm": t2not_f,
            "vuot_T2NOT_o_full": vuot,
            "I_gioi_han_T2NOT_A": round(i_gioi_han, 2) if i_gioi_han is not None else None,
            "I_khuyen_nghi_A": i_khuyen_nghi,
            "T_va_cham_sau_cap_Nm": round(t_coll_sau, 2) if t_coll_sau is not None else None,
            "ghi_chu": ghi_chu,
        })
    return out


def uoc_luong_rung_dau_but(
    Q: np.ndarray,
    Qdd: Optional[np.ndarray],
    dt: Any,
    cfg: Dict[str, Any],
    on_paper_mask: Optional[np.ndarray] = None,
) -> Dict[str, Any]:
    """T9 Mục 2.4 + Kiểm 23:00: Ước lượng rung đầu bút 3D thật bằng mô hình bậc 2 theo gia tốc đầu bút FK:
        e_dd + 2*zeta*w1*e_d + w1^2*e = -a_tip(t),  với a_tip(t) = d^2 p_FK(q(t)) / dt^2
    Dùng tần số riêng thấp nhất f1 = 8,4815 Hz và zeta = 0,0849 BẢO THỦ cho cả 3 trục Descartes (kể cả trục J1).
    Báo cáo đồng thời:
    - Độ lệch đàn hồi tổng e_tot = e_stat + e_ring (mm) và biên độ rung dư động lực e_ring = e_tot - (-a_tip/w1^2) (mm);
    - Tại toàn bộ các đoạn bút chạm giấy (z < 0) VÀ trong cửa sổ hạ bút [0, +0,25 s] ngay sau mỗi lần chạm giấy.
    `dt` có thể là float (bước đều) hoặc mảng `dt_seg` độ dài len(Q)-1 (bước từng đoạn thực tế từ ticks/tick).
    """
    from dh_thuan import fk6_nhieu
    from scipy.signal import cont2discrete, lfilter

    Q = np.atleast_2d(np.asarray(Q, dtype=np.float64))
    N = len(Q)
    f1 = float(cfg.get("tan_so_rieng_f1_Hz") or 8.4815)
    zeta = float(cfg.get("he_so_tat_dan_zeta") or 0.0849)
    nguong_mm = float(cfg.get("rung_dau_but_toi_da_mm") or 0.05)

    p_mm = fk6_nhieu(Q)[:, :3, 3]  # (N, 3) mm
    if N < 3:
        return {
            "f1_Hz": round(f1, 4), "zeta": round(zeta, 4), "nguong_rung_mm": nguong_mm,
            "so_lan_ha_but": 0,
            "rung_tong_tren_giay_max_mm": 0.0, "rung_tong_tren_giay_p95_mm": 0.0,
            "rung_du_tren_giay_max_mm": 0.0, "rung_du_tren_giay_p95_mm": 0.0,
            "rung_tong_ha_but_max_mm": 0.0, "rung_du_ha_but_max_mm": 0.0,
            "rung_toan_bai_max_mm": 0.0, "rung_du_toan_bai_max_mm": 0.0,
            "dat_rung_0p05mm": True, "dat_rung_du_0p05mm": True, "dat_rung_ha_but_0p05mm": True,
        }

    dt_arr = np.asarray(dt, dtype=np.float64)
    if dt_arr.ndim == 0:
        dt_seg = np.full(N - 1, float(dt_arr), dtype=np.float64)
    else:
        dt_seg = dt_arr.ravel()
        if len(dt_seg) != N - 1:
            dt_seg = np.full(N - 1, float(np.median(dt_seg)), dtype=np.float64)
    dt_seg = np.maximum(dt_seg, 1e-6)
    t = np.r_[0.0, np.cumsum(dt_seg)]

    # Lấy mẫu lưới mịn h = 2 ms (500 Hz >> 8,48 Hz) và tính a_tip(t) từ vận tốc đoạn FK
    h = 0.002
    n_f = max(4, int(math.ceil(t[-1] / h)) + 1)
    tf = np.linspace(0.0, t[-1], n_f)
    pf = np.column_stack([np.interp(tf, t, p_mm[:, k]) for k in range(3)])
    v_seg = np.diff(p_mm, axis=0) / dt_seg[:, None]  # (N-1, 3) mm/s
    t_mid = 0.5 * (t[:-1] + t[1:])
    vf = np.column_stack([np.interp(tf, t_mid, v_seg[:, k], left=0.0, right=0.0) for k in range(3)])
    af = np.gradient(vf, h, axis=0)  # (n_f, 3) mm/s^2

    w1 = 2.0 * math.pi * f1
    bz, az, _ = cont2discrete((np.array([-1.0]), np.array([1.0, 2.0 * zeta * w1, w1 * w1])), h, method="zoh")
    bz = np.asarray(bz, dtype=np.float64).ravel()
    az = np.asarray(az, dtype=np.float64).ravel()

    e_tot = np.column_stack([lfilter(bz, az, af[:, k]) for k in range(3)])  # (n_f, 3) mm
    e_stat = -af / (w1 * w1)                                                # độ võng chuẩn tĩnh (mm)
    e_ring = e_tot - e_stat                                                 # rung dư động lực (mm)

    mag_tot = np.linalg.norm(e_tot, axis=1)
    mag_ring = np.linalg.norm(e_ring, axis=1)

    if on_paper_mask is not None and len(on_paper_mask) == N:
        on_coarse = np.asarray(on_paper_mask, dtype=np.float64)
        on_p = np.interp(tf, t, on_coarse) >= 0.5
    else:
        on_p = pf[:, 2] < 0.0

    # Cửa sổ hạ bút: [0, +0,25 s] trên giấy ngay sau mỗi lần chuyển không khí -> chạm giấy
    pd_idx = np.flatnonzero((~on_p[:-1]) & on_p[1:]) + 1
    pd_mask = np.zeros(n_f, dtype=bool)
    win = int(round(0.25 / h))
    for i0 in pd_idx:
        i1 = min(n_f, i0 + win)
        pd_mask[i0:i1] |= on_p[i0:i1]

    def _stats(arr, m):
        if np.any(m):
            return round(float(arr[m].max()), 5), round(float(np.percentile(arr[m], 95)), 5)
        return 0.0, 0.0

    tot_on_max, tot_on_p95 = _stats(mag_tot, on_p)
    ring_on_max, ring_on_p95 = _stats(mag_ring, on_p)
    tot_pd_max, _ = _stats(mag_tot, pd_mask)
    ring_pd_max, _ = _stats(mag_ring, pd_mask)

    return {
        "f1_Hz": round(f1, 4),
        "zeta": round(zeta, 4),
        "nguong_rung_mm": nguong_mm,
        "so_lan_ha_but": int(len(pd_idx)),
        "rung_tong_tren_giay_max_mm": tot_on_max,
        "rung_tong_tren_giay_p95_mm": tot_on_p95,
        "rung_du_tren_giay_max_mm": ring_on_max,
        "rung_du_tren_giay_p95_mm": ring_on_p95,
        "rung_tong_ha_but_max_mm": tot_pd_max,
        "rung_du_ha_but_max_mm": ring_pd_max,
        "rung_toan_bai_max_mm": round(float(mag_tot.max()), 5),
        "rung_du_toan_bai_max_mm": round(float(mag_ring.max()), 5),
        "dat_rung_0p05mm": bool(ring_on_max <= nguong_mm + 1e-6 and ring_pd_max <= nguong_mm + 1e-6),
        "dat_rung_du_0p05mm": bool(ring_on_max <= nguong_mm + 1e-6),
        "dat_rung_ha_but_0p05mm": bool(ring_pd_max <= nguong_mm + 1e-6),
        "dat_rung_tong_0p05mm": bool(tot_on_max <= nguong_mm + 1e-6),
    }


def suy_ra_gioi_han_khop(
    cfg: Dict[str, Any],
    info: Optional[Dict[str, Any]] = None,
    Q_mau: Optional[np.ndarray] = None,
    cho_phep_du_lieu_gia: bool = False,
    tau_out_hien_hanh_max_khop: Optional[List[float]] = None,
    dung_dong_khuyen_nghi: Optional[bool] = None,
) -> Dict[str, Any]:
    """Từ `gioi_han_dong_co.json` suy ra `v_khop_xung_s`, `a_khop_xung_s2`, và `j_khop_xung_s3` RIÊNG từng khớp
    trên tư thế xấu nhất của vùng viết thư pháp, đồng thời ràng buộc:
    1. Động cơ dư >= 40% tại dòng driver khuyến nghị chống va chạm `I_rec` (mặc định bật);
    2. Hộp số có định mức: |tau_out| <= 0,8 * T2B; tốc độ đầu vào <= n_in_lim;
    3. Hộp số tự thiết kế chưa định mức (J4/J5): GIỮ gia tốc a <= mức V38 (1.197,6 xung/s^2) tới khi người dùng xác nhận;
    4. Giới hạn rung theo tay đòn Jacobi từng khớp ở tần số riêng bảo thủ f1 = 8,4815 Hz:
       a_khop * L_i * rad_moi_xung <= gia_toc_dau_but_tran_khop (0,35 m/s^2 -> độ võng tĩnh đơn khớp <= 0,123 mm);
    5. Giới hạn giật riêng từng khớp theo chu kỳ 1/f1 (lên gia tốc đúng 1 chu kỳ f1 -> triệt cộng hưởng tại f1): j_i = a_i * f1.
    """
    from dh_thuan import fk6_nhieu

    info = info or {}
    v_fw = list(info["vmax_khop"]) if info.get("vmax_khop") is not None else [float(info.get("vmax", V_FW_MAC_DINH))] * 6
    a_fw = list(info["amax_khop"]) if info.get("amax_khop") is not None else [float(info.get("amax", A_FW_MAC_DINH))] * 6
    v_def = [min(float(x), TRAN_V_CUNG_XUNG_S) for x in v_fw]
    a_def = [float(x) for x in a_fw]
    spr = float(info.get("spr", XUNG_VONG_MAC_DINH))

    ok_mo_hinh, thieu_mh = kiem_tra_du_lieu(cfg, cho_phep_du_lieu_gia=cho_phep_du_lieu_gia)
    if not ok_mo_hinh:
        ok_t7, thieu_t7, a_t7_vong = kiem_tra_du_lieu_do_t7(cfg)
        if ok_t7 and not bool(cfg.get("la_du_lieu_gia", False)):
            a_out = [round(min(av * spr, a_fw[i] * 5.0), 1) for i, av in enumerate(a_t7_vong)]
            return {
                "du_du_lieu": True,
                "nguon": "DO_THUC_TE_T7_60PCT",
                "la_du_lieu_gia": False,
                "v_khop_xung_s": [round(x, 1) for x in v_def],
                "a_khop_xung_s2": a_out,
                "thieu_mo_hinh_mo_men": thieu_mh,
            }
        return {
            "du_du_lieu": False,
            "nguon": "GIU_TRAN_FIRMWARE",
            "la_du_lieu_gia": bool(cfg.get("la_du_lieu_gia", False)),
            "v_khop_xung_s": [round(x, 1) for x in v_def],
            "a_khop_xung_s2": [round(x, 1) for x in a_def],
            "thieu": thieu_mh,
            "thieu_t7": thieu_t7,
        }

    # Lưới tư thế xấu nhất phủ toàn bộ vùng viết thư pháp A4/A3 (kèm góc nghiêng tối đa 45°)
    if Q_mau is not None and len(Q_mau) > 0:
        Qs = np.atleast_2d(np.asarray(Q_mau, dtype=np.float64))
        if len(Qs) > 120:
            idx = np.linspace(0, len(Qs) - 1, 120, dtype=int)
            Qs = Qs[idx]
    else:
        Qs = np.radians(np.array([
            [  0.0,  90.0,   0.0,   0.0,  -90.0, 0.0],   # Gốc / Tâm giấy A4
            [-25.0, 102.0, -20.0,   0.0,  -82.0, 0.0],   # Gần trái A4
            [ 25.0, 102.0, -20.0,   0.0,  -82.0, 0.0],   # Gần phải A4
            [-25.0,  72.0,  15.0,   0.0,  -87.0, 0.0],   # Xa trái A4
            [ 25.0,  72.0,  15.0,   0.0,  -87.0, 0.0],   # Xa phải A4
            [  0.0,  58.0,  32.0,   0.0,  -90.0, 0.0],   # Biên xa A3 (bút thẳng đứng)
            [  0.0,  58.0,  32.0,  45.0,  -45.0, 0.0],   # Biên xa A3 + nghiêng max 45°
            [  0.0,  58.0,  32.0, -45.0,  -45.0, 0.0],   # Biên xa A3 - nghiêng max 45°
            [-30.0,  62.0,  28.0,  30.0,  -60.0, 0.0],   # Góc xa A3 trái + nghiêng
            [ 30.0,  62.0,  28.0, -30.0,  -60.0, 0.0],   # Góc xa A3 phải + nghiêng
        ], dtype=np.float64))

    du_toi_thieu = float(cfg.get("he_so_du_mo_men_toi_thieu", 0.40))
    he_so_dung = max(0.1, 1.0 - du_toi_thieu)    # 0.60
    he_so_t2b = float(cfg.get("he_so_dinh_lap_hop_so", 0.80))
    f1_hz = float(cfg.get("tan_so_rieng_f1_Hz") or 8.4815)
    a_tip_tran_m_s2 = float(cfg.get("gia_toc_dau_but_tran_khop_m_s2") or 0.35)
    a_tran_thuc_dung = float(cfg.get("tran_a_thuc_dung_xung_s2") or 3600.0)
    use_irec = bool(cfg.get("dung_dong_driver_khuyen_nghi", True)) if dung_dong_khuyen_nghi is None else bool(dung_dong_khuyen_nghi)
    if bool(cfg.get("la_du_lieu_gia", False)):
        use_irec = False

    khop = cfg["khop"]
    recs_driver = tinh_dong_driver_khuyen_nghi(cfg)
    z0 = np.zeros_like(Qs)

    # 1. Mô-men tĩnh xấu nhất (trọng lực + ma sát Coulomb)
    res_static = newton_euler_mo_men(Qs, z0, z0, cfg, cho_phep_du_lieu_gia=cho_phep_du_lieu_gia)
    tau_stat_m = np.max(res_static["tau_motor_Nm"], axis=0)
    tau_stat_out = np.max(np.abs(res_static["tau_joint_Nm"]), axis=0)

    # 2. Quán tính tương đương thuần M_ii(q) (không dính nhảy dấu ma sát tĩnh)
    J_eff_motor = np.zeros(6)
    J_eff_out = np.zeros(6)
    for i in range(6):
        qdd_u = np.zeros_like(Qs)
        qdd_u[:, i] = 1.0
        r_p = newton_euler_mo_men(Qs, z0, qdd_u, cfg, cho_phep_du_lieu_gia=cho_phep_du_lieu_gia, tinh_ma_sat=False)
        qdd_m = np.zeros_like(Qs)
        qdd_m[:, i] = -1.0
        r_m = newton_euler_mo_men(Qs, z0, qdd_m, cfg, cho_phep_du_lieu_gia=cho_phep_du_lieu_gia, tinh_ma_sat=False)
        M_ii = 0.5 * np.abs(r_p["tau_joint_Nm"][:, i] - r_m["tau_joint_Nm"][:, i])
        J_out_max = float(max(np.max(M_ii), 1e-9))
        hs_i = khop[i].get("hop_so") or {}
        j_r_i = float(khop[i]["quan_tinh_roto_kgm2"]) + float(hs_i.get("quan_tinh_dau_vao_kgm2") or 0.0)
        ti_i = float(khop[i]["ti_so_hop_so"])
        eta_i = float(khop[i]["hieu_suat_hop_so"])
        J_eff_out[i] = J_out_max
        J_eff_motor[i] = float(max(J_out_max / (ti_i * eta_i) + j_r_i * ti_i, 1e-9))

    # 3. Tay đòn Jacobi xấu nhất L_max[i] = max_q ||d(p_FK)/d(q_i)|| (m/rad) trong vùng viết
    eps_j = 1e-5
    L_max_m = np.zeros(6)
    for j in range(6):
        Qp, Qm = Qs.copy(), Qs.copy()
        Qp[:, j] += eps_j
        Qm[:, j] -= eps_j
        J_j_mm = (fk6_nhieu(Qp)[:, :3, 3] - fk6_nhieu(Qm)[:, :3, 3]) / (2.0 * eps_j)
        L_max_m[j] = float(np.max(np.linalg.norm(J_j_mm, axis=1))) * 1e-3

    v_out = []
    a_out = []
    j_out = []
    chi_tiet = []
    for i in range(6):
        ti = float(khop[i]["ti_so_hop_so"])
        spr_i = float(info.get("spr", round(360.0 / float(khop[i]["goc_buoc_do"]) * float(khop[i]["vi_buoc"]))))
        dc_raw = khop[i]["duong_cong_mo_men_keo_vong_s_nm"]
        hs = khop[i].get("hop_so") or {}
        co_dm = bool(hs.get("co_dinh_muc", False))
        t2b = hs.get("T2B_dinh_lap_Nm")
        n_in_lim = float(hs.get("n_vao_dinh_muc_rpm") or hs.get("n_vao_max_rpm") or 3000.0)

        # Quy đổi đường cong mô-men kéo về dòng driver khuyến nghị I_rec (khi bật)
        scale_i = 1.0
        if use_irec and i < len(recs_driver):
            ir = float(recs_driver[i].get("I_danh_dinh_A") or 0.0)
            ic = recs_driver[i].get("I_khuyen_nghi_A")
            if ir > 0.0 and ic is not None and float(ic) > 0.0:
                scale_i = min(1.0, float(ic) / ir)
        dc = [[w, t * scale_i] for w, t in dc_raw]

        # Giới hạn tốc độ động cơ tại dòng áp dụng (I_rec)
        w_cap_rev_s = min(TRAN_V_CUNG_XUNG_S / spr_i, n_in_lim / 60.0, float(dc[-1][0]))
        w_grid = np.linspace(0.5, max(0.6, w_cap_rev_s), 120)
        tau_allow_w = he_so_dung * _mo_men_keo_tai_toc_do(dc, w_grid)
        ok_w = w_grid[tau_allow_w >= max(tau_stat_m[i] * 1.20, 0.05)]
        w_max_rev_s = float(ok_w[-1]) if len(ok_w) else 1.0
        v_xung = min(w_max_rev_s * spr_i, TRAN_V_CUNG_XUNG_S)

        # (a) Gia tốc theo động cơ (tại 85% v_xung, dư >= 40% tại I_rec)
        w_eval = 0.85 * (v_xung / spr_i)
        tau_allow_m = float(he_so_dung * _mo_men_keo_tai_toc_do(dc, np.array([w_eval]))[0])
        tau_du_m = max(0.0, tau_allow_m - float(tau_stat_m[i]))
        qdd_motor_rad = tau_du_m / max(J_eff_motor[i], 1e-9)
        a_motor_xung = qdd_motor_rad * (spr_i * ti) / (2.0 * math.pi)

        # (b) Gia tốc theo hộp số (0,8 * T2B với hộp số có định mức; giữ <= V38 1197,6 với J4/J5 chưa định mức)
        a_gb_xung = float("inf")
        tau_gb_lim = None
        if co_dm and t2b is not None and float(t2b) > 0:
            tau_gb_lim = he_so_t2b * float(t2b)
            tau_du_out = max(0.0, tau_gb_lim - float(tau_stat_out[i]))
            a_gb_xung = (tau_du_out / max(J_eff_out[i], 1e-9)) * (spr_i * ti) / (2.0 * math.pi)
        elif not co_dm and not bool(cfg.get("la_du_lieu_gia", False)):
            # Kiểm 23:00 mục (3): J4/J5 chưa định mức -> GIỮ a <= mức V38 (1197,6 xung/s^2) tới khi người dùng xác nhận
            a_gb_xung = A_FW_MAC_DINH

        # (c) Gia tốc theo giới hạn rung đầu bút tại f1 bảo thủ (8,4815 Hz) qua tay đòn Jacobi L_max[i]
        rad_per_pulse = (2.0 * math.pi) / (spr_i * ti)
        mm_per_pulse = L_max_m[i] * rad_per_pulse * 1000.0
        a_vib_xung = (a_tip_tran_m_s2 * 1000.0) / mm_per_pulse if mm_per_pulse > 1e-6 else float("inf")

        # Chọn ràng buộc chặt nhất trong 4 nguồn: động cơ(I_rec), hộp số/chưa định mức, rung f1, trần Timer4 thực dụng
        cands = [
            ("DONG_CO_IREC" if use_irec and scale_i < 0.999 else "DONG_CO", a_motor_xung),
            ("HOP_SO_0p8_T2B" if co_dm else "CHUA_DINH_MUC_GIU_V38", a_gb_xung),
            ("RUNG_F1_JACOBI", a_vib_xung),
            ("TRAN_TIMER4", a_tran_thuc_dung),
        ]
        gioi_han_bi_chan_boi, a_xung_raw = min(cands, key=lambda kv: kv[1])
        a_xung = max(200.0, float(a_xung_raw))

        # (d) Giới hạn giật riêng từng khớp theo chu kỳ cộng hưởng 1/f1 (sinc(f1*T_ramp)=0 tại T_ramp=1/f1)
        j_xung = a_xung * f1_hz

        # % dư mô-men động cơ tại (w_eval, a_xung) — ở cả dòng danh định và dòng khuyến nghị I_rec
        qdd_used_rad = a_xung * rad_per_pulse
        tau_m_at_a = float(tau_stat_m[i]) + J_eff_motor[i] * qdd_used_rad
        tau_keo_irec = float(_mo_men_keo_tai_toc_do(dc, np.array([w_eval]))[0])
        tau_keo_rated = float(_mo_men_keo_tai_toc_do(dc_raw, np.array([w_eval]))[0])
        du_m_irec_pct = round(100.0 * (1.0 - tau_m_at_a / max(tau_keo_irec, 1e-9)), 1)
        du_m_rated_pct = round(100.0 * (1.0 - tau_m_at_a / max(tau_keo_rated, 1e-9)), 1)
        tau_out_at_a = float(tau_stat_out[i]) + J_eff_out[i] * qdd_used_rad
        pct_gb = round(100.0 * tau_out_at_a / tau_gb_lim, 1) if (tau_gb_lim and tau_gb_lim > 0) else None
        a_tip_used_m_s2 = a_xung * mm_per_pulse * 1e-3
        vong_tinh_mm = (a_tip_used_m_s2 / ((2.0 * math.pi * f1_hz) ** 2)) * 1000.0

        v_out.append(round(v_xung, 1))
        a_out.append(round(a_xung, 1))
        j_out.append(round(j_xung, 1))
        chi_tiet.append({
            "khop": f"q{i+1}",
            "dong_co": khop[i]["ma_dong_co"],
            "hop_so": hs.get("ma"),
            "co_dinh_muc_hop_so": co_dm,
            "ti_le_dong_Irec": round(scale_i, 3),
            "L_jacobi_max_m_rad": round(float(L_max_m[i]), 4),
            "mm_moi_xung": round(float(mm_per_pulse), 4),
            "tau_tinh_out_Nm": round(float(tau_stat_out[i]), 3),
            "tau_tinh_motor_Nm": round(float(tau_stat_m[i]), 4),
            "J_eff_out_kgm2": round(float(J_eff_out[i]), 4),
            "J_eff_motor_Nm_s2_rad": round(float(J_eff_motor[i]), 5),
            "tau_cho_phep_motor_60pct_Nm": round(tau_allow_m, 4),
            "tau_cho_phep_hop_so_Nm": round(float(tau_gb_lim), 2) if tau_gb_lim is not None else None,
            "v_suy_ra_xung_s": round(v_xung, 1),
            "a_suy_ra_xung_s2": round(a_xung, 1),
            "a_theo_dong_co_xung_s2": round(float(a_motor_xung), 1),
            "a_theo_rung_f1_xung_s2": round(float(a_vib_xung), 1) if math.isfinite(a_vib_xung) else None,
            "j_gioi_han_f1_xung_s3": round(j_xung, 1),
            "a_dau_but_don_khop_m_s2": round(float(a_tip_used_m_s2), 3),
            "do_vong_tinh_don_khop_mm": round(float(vong_tinh_mm), 4),
            "du_mo_men_motor_rated_pct": du_m_rated_pct,
            "du_mo_men_motor_Irec_pct": du_m_irec_pct,
            "du_mo_men_motor_tai_tran_pct": du_m_irec_pct,
            "pct_hop_so_tai_tran": pct_gb,
            "chan_boi": gioi_han_bi_chan_boi,
        })

    return {
        "du_du_lieu": True,
        "nguon": "MO_HINH_MO_MEN_GIA_CHI_THU" if bool(cfg.get("la_du_lieu_gia", False)) else "MO_HINH_MO_MEN_THAT_T9",
        "la_du_lieu_gia": bool(cfg.get("la_du_lieu_gia", False)),
        "dung_dong_khuyen_nghi": use_irec,
        "f1_Hz": f1_hz,
        "gia_toc_dau_but_tran_khop_m_s2": a_tip_tran_m_s2,
        "t_len_gia_toc_toi_thieu_s": round(1.0 / f1_hz, 4),
        "v_khop_xung_s": v_out,
        "a_khop_xung_s2": a_out,
        "j_khop_xung_s3": j_out,
        "chi_tiet": chi_tiet,
        "dong_driver_khuyen_nghi": recs_driver,
    }


def tao_du_lieu_gia_nema23() -> Dict[str, Any]:
    """Tạo bộ dữ liệu GIẢ (NEMA23 1,9 N·m cho q1..q3, NEMA17 0,55 N·m cho q4..q5, NEMA17 0,40 N·m cho q6)
    CHỈ DÙNG ĐỂ KIỂM THỬ ĐƯỜNG TÍNH TOÁN T6 — KHÔNG DÙNG XUẤT FILE ROBOT THẬT."""
    dc_nema23 = [[0.0, 1.90], [1.0, 1.80], [2.5, 1.55], [5.0, 1.20], [8.0, 0.85], [10.0, 0.65], [12.0, 0.50]]
    dc_nema17_m = [[0.0, 0.55], [1.0, 0.52], [2.5, 0.45], [5.0, 0.35], [8.0, 0.25], [10.0, 0.18], [12.0, 0.13]]
    dc_nema17_s = [[0.0, 0.40], [1.0, 0.38], [2.5, 0.33], [5.0, 0.26], [8.0, 0.19], [10.0, 0.14], [12.0, 0.10]]
    spec = [
        ("q1", "NEMA23_1.9Nm_GIA", 2.8, dc_nema23,   4.8e-5, 18.0,  0.80, 1.80, [-0.010, -0.015, -0.040], [0.008, 0.008, 0.006]),
        ("q2", "NEMA23_1.9Nm_GIA", 2.8, dc_nema23,   4.8e-5, 70.0,  0.75, 1.50, [-0.160,  0.000,  0.000], [0.004, 0.018, 0.018]),
        ("q3", "NEMA23_1.9Nm_GIA", 2.8, dc_nema23,   4.8e-5, 100.0, 0.72, 1.20, [ 0.000,  0.000,  0.150], [0.014, 0.014, 0.003]),
        ("q4", "NEMA17_0.55Nm_GIA",1.7, dc_nema17_m, 0.8e-5, 33.0,  0.80, 0.60, [ 0.000,  0.050,  0.000], [0.003, 0.003, 0.001]),
        ("q5", "NEMA17_0.55Nm_GIA",1.7, dc_nema17_m, 0.8e-5, 21.0,  0.82, 0.40, [ 0.000,  0.000,  0.050], [0.001, 0.001, 0.0006]),
        ("q6", "NEMA17_0.40Nm_GIA",1.5, dc_nema17_s, 0.5e-5, 1.0,   0.95, 0.20, [ 0.000,  0.000, -0.080], [0.0005, 0.0005, 0.0003]),
    ]
    khop = []
    for ten, ma, I_a, dc, jr, ti, eff, m, com, diagI in spec:
        khop.append({
            "ten": ten,
            "ma_dong_co": ma,
            "goc_buoc_do": 1.8,
            "vi_buoc": 2,
            "dong_driver_A": I_a,
            "dien_ap_nguon_V": 24.0,
            "duong_cong_mo_men_keo_vong_s_nm": dc,
            "quan_tinh_roto_kgm2": jr,
            "ti_so_hop_so": ti,
            "hieu_suat_hop_so": eff,
            "khoi_luong_khau_kg": m,
            "trong_tam_khau_m": com,
            "quan_tinh_khau_diag_kgm2": diagI,
            "do_thuc_te_t7": {"a_dat_cao_nhat_vong_s2": None, "a_dung_60pct_vong_s2": None, "ngay_do": None},
        })
    return {
        "trang_thai": "DU_LIEU_GIA_CHI_DE_THU_KHONG_DUNG_XUAT_FILE",
        "la_du_lieu_gia": True,
        "ngay_do": None,
        "he_so_du_mo_men_toi_thieu": 0.40,
        "g_m_s2": 9.80665,
        "ma_sat_mac_dinh_bao_thu": {
            "coulomb_khop_Nm": [0.05, 0.08, 0.08, 0.03, 0.02, 0.01],
            "nhot_khop_Nms_rad": [0.01, 0.02, 0.02, 0.005, 0.003, 0.001],
        },
        "cum_but": {
            "khoi_luong_kg": 0.18,
            "trong_tam_khau6_m": [0.0, 0.0, -0.10],
            "quan_tinh_diag_kgm2": [0.0004, 0.0004, 0.0001],
        },
        "khop": khop,
    }
