"""C25 (20/12/2026, Claude): đo lệch VỊ TRÍ + HƯỚNG đầu bút dọc quỹ đạo ĐÃ LẬP LỊCH (robot chạy thật),
so với đường Descartes của QuyDao gốc (đoạn thẳng XYZ + quay đều slerp RPY giữa hai điểm).

Khác `kiem_rpy_dau_but` (chỉ đúng TẠI các điểm QuyDao): ở đây kiểm cả các điểm lịch và điểm giữa hai điểm lịch
(nội suy khớp như firmware), nên bắt được lệch "giữa hai điểm" và ấn bút sâu hơn thiết kế.
"""
from __future__ import annotations

from typing import Any, Dict, Optional

import numpy as np

from .chuan_he_truc import GIAY_Z_MM, fk_dau_but, goc_lech_do
from .he_truc import rpy_deg_sang_R


def _slerp_mang(Ra, Rb, f):
    """Ra, Rb (N,3,3), f (N,) → (N,3,3)."""
    Rrel = np.einsum("nji,njk->nik", Ra, Rb)
    c = np.clip((np.trace(Rrel, axis1=1, axis2=2) - 1.0) / 2.0, -1.0, 1.0)
    th = np.arccos(c)
    w = np.stack([Rrel[:, 2, 1] - Rrel[:, 1, 2], Rrel[:, 0, 2] - Rrel[:, 2, 0], Rrel[:, 1, 0] - Rrel[:, 0, 1]], 1)
    s = np.sin(th)
    k = np.where(s[:, None] > 1e-12, w / np.maximum(2 * s, 1e-300)[:, None], 0.0)
    ang = th * f
    K = np.zeros((len(f), 3, 3))
    K[:, 0, 1], K[:, 0, 2], K[:, 1, 0], K[:, 1, 2], K[:, 2, 0], K[:, 2, 1] = -k[:, 2], k[:, 1], k[:, 2], -k[:, 0], -k[:, 1], k[:, 0]
    E = np.eye(3)[None] + np.sin(ang)[:, None, None] * K + (1 - np.cos(ang))[:, None, None] * (K @ K)
    return Ra @ E


def do_lech_duong(q_lich_deg, pd_lich, qd, *, chen_giua: int = 1, cua_so: int = 60) -> Dict[str, Any]:
    """q_lich_deg (N,6) độ, pd_lich (N,) bool: quỹ đạo đã lập lịch (pha d2). qd: QuyDao gốc (xyz, rpy, but_xuong).

    Trả lệch vị trí max/p99 (mm), lệch hướng max/p99 (độ) khi bút xuống, ấn bút max (mm), nghiêng max (độ).
    chen_giua: số điểm nội suy khớp chèn giữa hai điểm lịch (như firmware nội suy).
    """
    q = np.asarray(q_lich_deg, float); pd = np.asarray(pd_lich, bool)
    if chen_giua > 0 and len(q) > 1:
        f = np.arange(1, chen_giua + 1) / (chen_giua + 1)
        mid = q[:-1, None, :] + f[None, :, None] * (q[1:] - q[:-1])[:, None, :]
        pd_mid = np.repeat((pd[:-1] & pd[1:])[:, None], chen_giua, 1)
        q = np.concatenate([np.concatenate([q[:-1, None, :], mid], 1).reshape(-1, 6), q[-1:]])
        pd = np.concatenate([np.concatenate([pd[:-1, None], pd_mid], 1).reshape(-1), pd[-1:]])
    R, p = fk_dau_but(np.radians(q))
    X = np.asarray(qd.xyz_mm, float); Rq = rpy_deg_sang_R(np.asarray(qd.rpy_deg, float))
    pdq = np.asarray(qd.but_xuong, bool)
    seg_ok = pdq[:-1] & pdq[1:]
    A = X[:-1]; D = X[1:] - X[:-1]; L2 = np.maximum(np.einsum("ij,ij->i", D, D), 1e-18)
    ns = len(A)
    # Gán mỗi điểm lịch bút xuống vào đoạn QuyDao bút xuống gần nhất, đi đơn điệu (không nhảy sang nét khác)
    k = 0; e_p = []; e_r = []
    idx_pd = np.flatnonzero(pd)
    seg_of = np.empty(len(idx_pd), int); f_of = np.empty(len(idx_pd))
    for n, i in enumerate(idx_pd):
        lo = max(0, k - 2); hi = min(ns, k + cua_so)
        cand = np.arange(lo, hi)
        cand = cand[seg_ok[cand]] if seg_ok[cand].any() else cand
        ff = np.clip(np.einsum("ij,ij->i", p[i] - A[cand], D[cand]) / L2[cand], 0.0, 1.0)
        dd = np.linalg.norm(A[cand] + ff[:, None] * D[cand] - p[i], axis=1)
        j = int(np.argmin(dd))
        if dd[j] > 0.5:  # lạc: tìm toàn cục
            cand = np.flatnonzero(seg_ok) if seg_ok.any() else np.arange(ns)
            ff = np.clip(np.einsum("ij,ij->i", p[i] - A[cand], D[cand]) / L2[cand], 0.0, 1.0)
            dd = np.linalg.norm(A[cand] + ff[:, None] * D[cand] - p[i], axis=1)
            j = int(np.argmin(dd))
        k = int(cand[j]); seg_of[n] = k; f_of[n] = ff[j]; e_p.append(dd[j])
    out: Dict[str, Any] = {"so_diem_kiem": int(len(q)), "so_diem_but_xuong": int(len(idx_pd))}
    if len(idx_pd):
        R_ref = _slerp_mang(Rq[seg_of], Rq[seg_of + 1], f_of)
        e_r = goc_lech_do(R[idx_pd], R_ref)
        e_p = np.asarray(e_p)
        out.update({"lech_vi_tri_max_mm": float(e_p.max()), "lech_vi_tri_p99_mm": float(np.percentile(e_p, 99)),
                    "lech_huong_max_do": float(e_r.max()), "lech_huong_p99_do": float(np.percentile(e_r, 99))})
    z6 = R[:, :, 2]
    out["an_but_max_mm"] = float(GIAY_Z_MM - p[:, 2].min())
    out["an_but_thiet_ke_mm"] = float(GIAY_Z_MM - X[:, 2].min())
    out["nghieng_max_do"] = float(np.degrees(np.arccos(np.clip(-z6[:, 2], -1, 1))).max())
    out["truc_but_xuong"] = bool((z6[:, 2] < 0).all())
    return out
