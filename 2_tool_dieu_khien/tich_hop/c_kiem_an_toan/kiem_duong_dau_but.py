"""C25 (20/12/2026): đo lệch VỊ TRÍ + HƯỚNG đầu bút dọc quỹ đạo ĐÃ LẬP LỊCH (robot chạy thật),
so với đường Descartes của QuyDao gốc (đoạn thẳng XYZ + quay đều slerp RPY giữa hai điểm).

Khác `kiem_rpy_dau_but` (chỉ đúng TẠI các điểm QuyDao): ở đây kiểm cả các điểm lịch và điểm giữa hai điểm lịch
(nội suy khớp như firmware), nên bắt được lệch "giữa hai điểm" và ấn bút sâu hơn thiết kế.
"""
from __future__ import annotations

from typing import Any, Dict, Optional

import numpy as np

from ..dung_chung.chuan_he_truc import GIAY_Z_MM, fk_dau_but, goc_lech_do
from ..dung_chung.he_truc import rpy_deg_sang_R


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


def do_lech_duong(q_lich_deg, pd_lich, qd, *, chen_giua: int = 1, dung_sai_giao_mm: float = 0.05,
                  tra_mang: bool = False, theo_thu_tu: bool = False) -> Dict[str, Any]:
    """q_lich_deg (N,6) độ, pd_lich (N,) bool: quỹ đạo đã lập lịch (pha d2). qd: QuyDao gốc (xyz, rpy, but_xuong).

    Trả lệch vị trí max/p99 (mm), lệch hướng max/p99 (độ) khi bút xuống, ấn bút max (mm), nghiêng max (độ).
    chen_giua: số điểm nội suy khớp chèn giữa hai điểm lịch (như firmware nội suy).
    Mỗi điểm so với đoạn QuyDao bút xuống gần nhất (toàn cục); chỗ nét giao nhau, trong các đoạn cách nhau
    ≤ dung_sai_giao_mm thì lấy đoạn có hướng khớp nhất.
    theo_thu_tu (C62): lịch đi hết đường một lượt từ đầu tới cuối nên chỉ tìm quanh đoạn vừa khớp; không nhầm sang nét khác đè lên cùng chỗ.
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
    if not seg_ok.any():
        seg_ok = np.ones(len(X) - 1, bool)
    sidx = np.flatnonzero(seg_ok)
    A = X[:-1][sidx]; D = (X[1:] - X[:-1])[sidx]; L2 = np.maximum(np.einsum("ij,ij->i", D, D), 1e-18)
    Ra_all = Rq[:-1][sidx]; Rb_all = Rq[1:][sidx]
    idx_pd = np.flatnonzero(pd)
    out: Dict[str, Any] = {"so_diem_kiem": int(len(q)), "so_diem_but_xuong": int(len(idx_pd))}
    if len(idx_pd):
        e_p = np.empty(len(idx_pd)); e_r = np.empty(len(idx_pd))
        if theo_thu_tu:
            hien = 0
            for n, i in enumerate(idx_pd):
                a0, a1 = max(0, hien - 8), min(len(A), hien + 15)      # 15 đoạn 0,4 mm = 6 mm, quá đủ cho 10 ms; nhìn xa hơn thì dấu chấm đi hai vòng tròn bị so nhầm vòng
                rel = p[i] - A[a0:a1]
                ff = np.clip(np.einsum("sj,sj->s", rel, D[a0:a1]) / L2[a0:a1], 0.0, 1.0)
                dd = np.linalg.norm(ff[:, None] * D[a0:a1] - rel, axis=1)
                j = int(np.argmin(dd + 3e-3 * np.arange(a1 - a0)))
                hien = a0 + j
                e_p[n] = dd[j]
                e_r[n] = float(goc_lech_do(R[i][None], _slerp_mang(Ra_all[hien:hien + 1], Rb_all[hien:hien + 1], ff[j:j + 1]))[0])
        for s0 in range(0, 0 if theo_thu_tu else len(idx_pd), 256):
            ii = idx_pd[s0:s0 + 256]
            rel = p[ii][:, None, :] - A[None]
            ff = np.clip(np.einsum("nsj,sj->ns", rel, D) / L2[None], 0.0, 1.0)
            dd = np.linalg.norm(A[None] + ff[..., None] * D[None] - p[ii][:, None, :], axis=2)
            dmin = dd.min(1)
            e_p[s0:s0 + 256] = dmin
            # Ứng viên: các đoạn gần ngang nhau (chỗ nét giao/đi lại) → lấy hướng khớp nhất
            for n, i in enumerate(ii):
                c = np.flatnonzero(dd[n] <= dmin[n] + dung_sai_giao_mm)
                Rr = _slerp_mang(Ra_all[c], Rb_all[c], ff[n, c])
                e_r[s0 + n] = float(goc_lech_do(np.repeat(R[i][None], len(c), 0), Rr).min())
        out.update({"lech_vi_tri_max_mm": float(e_p.max()), "lech_vi_tri_p99_mm": float(np.percentile(e_p, 99)),
                    "lech_huong_max_do": float(e_r.max()), "lech_huong_p99_do": float(np.percentile(e_r, 99))})
        if tra_mang:  # để vẽ: vị trí đầu bút + lệch từng điểm bút xuống (chỉ số trên chuỗi đã chèn điểm giữa)
            out["_mang"] = {"p": p[idx_pd], "e_p": e_p, "e_r": e_r, "k": idx_pd, "buoc_chen": chen_giua + 1}
    z6 = R[:, :, 2]
    out["an_but_max_mm"] = float(GIAY_Z_MM - p[:, 2].min())
    out["an_but_thiet_ke_mm"] = float(GIAY_Z_MM - X[:, 2].min())
    out["nghieng_max_do"] = float(np.degrees(np.arccos(np.clip(-z6[:, 2], -1, 1))).max())
    out["truc_but_xuong"] = bool((z6[:, 2] < 0).all())
    return out
