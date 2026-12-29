"""C25 (20/12/2026): làm mịn QuyDao theo đường Descartes để giữ ĐÚNG vị trí + hướng đầu bút giữa các điểm.

Vấn đề (đo ở C24): IK chỉ đúng TẠI các điểm QuyDao (lệch ≤ 1e-12 mm / 1e-13°). Bộ lập lịch và firmware nội suy
góc khớp THẲNG giữa hai điểm, nên giữa hai điểm đầu bút đi lệch khỏi đoạn thẳng XYZ và lệch hướng khỏi phép
quay đều (slerp) RPY. Đo trên 34 chữ: ấn bút sau lập lịch lên tới 8,063 mm (quỹ đạo thiết kế 8,000 mm).

Cách làm: với mỗi đoạn (a, b), lấy mẫu nội suy khớp tại f = 1/4, 1/2, 3/4, so với đích Descartes
(p = lerp(p_a, p_b), R = slerp(R_a, R_b)). Nếu lệch > ngưỡng thì chèn điểm giữa đúng đích (IK Newton bắt đầu từ
điểm nội suy khớp → cùng nhánh IK, không nhảy nhánh) rồi xét lại hai nửa (đệ quy, tối đa `sau_toi_da` lần chia).
Không đổi điểm cũ, không đổi thời gian tổng, không giảm góc (k = 1,0), không nới ngưỡng nào.
FK/IK dùng DH chuẩn v461 của `chuan_he_truc` (trùng FK v461 tới 5e-13 mm).
"""
from __future__ import annotations

import math
from typing import Any, Dict, Optional, Tuple

import numpy as np

from ..dung_chung import chuan_he_truc as cht
from ..dung_chung.chuan_he_truc import A_MM, ALPHA_DO, GIAY_Z_MM, fk_dau_but, goc_lech_do
from ..dung_chung.he_truc import R_sang_rpy_deg_lien_tuc, rpy_deg_sang_R
from ..dung_chung.quy_dao import QuyDao

# Ngưỡng mặc định (ĐỘ CHÍNH XÁC giữa hai điểm, không phải ngưỡng an toàn)
TOL_VI_TRI_XUONG_MM = 0.002     # bút chạm giấy
TOL_HUONG_XUONG_DO = 0.02
TOL_VI_TRI_LEN_MM = 0.05        # bút nhấc (đi trên không)
TOL_HUONG_LEN_DO = 0.2
TOL_AN_SAU_MM = 0.0005          # bút xuống: không ấn sâu hơn điểm thấp hơn của hai đầu đoạn quá 0,5 µm
SAU_TOI_DA = 6                  # tối đa 2^6 = 64 đoạn con / đoạn gốc
_F_MAU = np.array([0.25, 0.5, 0.75])


# --------------------------------------------------------------------------------------------- FK/IK cục bộ
def _fk1(q: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """FK một tư thế + các trục z_{i-1} và gốc o_{i-1} (để lập Jacobi hình học)."""
    T = np.eye(4); zs = np.empty((6, 3)); os_ = np.empty((6, 3))
    for j in range(6):
        zs[j] = T[:3, 2]; os_[j] = T[:3, 3]
        c, s = math.cos(q[j]), math.sin(q[j])
        al = math.radians(ALPHA_DO[j]); ca, sa = math.cos(al), math.sin(al)
        A = np.array([[c, -s * ca, s * sa, A_MM[j] * c], [s, c * ca, -c * sa, A_MM[j] * s],
                      [0.0, sa, ca, cht.D_MM[j]], [0.0, 0.0, 0.0, 1.0]])
        T = T @ A
    return T[:3, :3], T[:3, 3], zs, os_


def _log_so3(R: np.ndarray) -> np.ndarray:
    c = max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))
    th = math.acos(c)
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if th < 1e-9:
        return 0.5 * w
    if math.pi - th < 1e-6:  # gần 180°: lấy trục từ đường chéo
        k = int(np.argmax(np.diag(R)))
        v = R[:, k] + np.eye(3)[k]
        return th * v / np.linalg.norm(v)
    return th / (2.0 * math.sin(th)) * w


def _exp_so3(w: np.ndarray) -> np.ndarray:
    th = float(np.linalg.norm(w))
    if th < 1e-12:
        return np.eye(3)
    k = w / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


def slerp_R(Ra: np.ndarray, Rb: np.ndarray, f: float) -> np.ndarray:
    return Ra @ _exp_so3(f * _log_so3(Ra.T @ Rb))


def ik_newton(p_dich: np.ndarray, R_dich: np.ndarray, q0: np.ndarray, *, so_vong: int = 30,
              tol_p_mm: float = 1e-9, tol_r_rad: float = 1e-11) -> Tuple[np.ndarray, bool]:
    """IK số (Gauss-Newton, Jacobi hình học) từ q0 gần nghiệm → giữ cùng nhánh IK với hai điểm kề."""
    q = np.asarray(q0, float).copy()
    for _ in range(so_vong):
        R, p, zs, os_ = _fk1(q)
        ep = p_dich - p
        er = R @ _log_so3(R.T @ R_dich)  # sai số quay trong hệ base
        if np.linalg.norm(ep) < tol_p_mm and np.linalg.norm(er) < tol_r_rad:
            return q, True
        J = np.empty((6, 6))
        for j in range(6):
            J[:3, j] = np.cross(zs[j], p - os_[j]); J[3:, j] = zs[j]
        e = np.concatenate([ep, er * 1000.0])  # cân đơn vị: 1 rad ~ 1000 mm
        Jw = J.copy(); Jw[3:] *= 1000.0
        dq = np.linalg.lstsq(Jw, e, rcond=None)[0]
        q = q + dq
    R, p, _, _ = _fk1(q)
    ok = np.linalg.norm(p_dich - p) < 1e-6 and np.linalg.norm(_log_so3(R.T @ R_dich)) < 1e-8
    return q, bool(ok)


# --------------------------------------------------------------------------------------------- đo lệch đoạn
def lech_doan(q_a, q_b, p_a, p_b, R_a, R_b, f=_F_MAU) -> Tuple[float, float, float]:
    """Lệch lớn nhất (vị trí mm, hướng độ) của nội suy khớp so với đoạn Descartes; và z thấp nhất (mm)."""
    f = np.asarray(f, float)
    qf = q_a[None, :] + f[:, None] * (q_b - q_a)[None, :]
    Rf, pf = fk_dau_but(qf)
    p_t = p_a[None, :] + f[:, None] * (p_b - p_a)[None, :]
    w = _log_so3(R_a.T @ R_b)
    R_t = np.stack([R_a @ _exp_so3(fi * w) for fi in f])
    return (float(np.linalg.norm(pf - p_t, axis=1).max()), float(goc_lech_do(Rf, R_t).max()), float(pf[:, 2].min()))


# --------------------------------------------------------------------------------------------- làm mịn
def lam_min_quy_dao(qd: QuyDao, *, tol_xuong_mm: float = TOL_VI_TRI_XUONG_MM, tol_xuong_do: float = TOL_HUONG_XUONG_DO,
                    tol_len_mm: float = TOL_VI_TRI_LEN_MM, tol_len_do: float = TOL_HUONG_LEN_DO,
                    tol_an_sau_mm: float = TOL_AN_SAU_MM, sau_toi_da: int = SAU_TOI_DA, q_min_do=None, q_max_do=None) -> Tuple[QuyDao, Dict[str, Any]]:
    """Trả (QuyDao mới, thông tin). Điểm cũ giữ nguyên thứ tự và giá trị; chỉ chèn điểm giữa đúng đích Descartes."""
    if qd.q_deg is None or len(qd) < 2:
        return qd, {"bat": False, "ly_do": "không có q_deg"}
    q = np.radians(np.asarray(qd.q_deg, float))
    R_all, p_all = fk_dau_but(q)
    xyz = np.asarray(qd.xyz_mm, float); rpy = np.asarray(qd.rpy_deg, float)
    t = np.asarray(qd.t_s, float); pd = np.asarray(qd.but_xuong, bool)
    qmin = None if q_min_do is None else np.radians(np.asarray(q_min_do, float))
    qmax = None if q_max_do is None else np.radians(np.asarray(q_max_do, float))

    out_t, out_q, out_p, out_R, out_pd, out_rpy, moi = [t[0]], [q[0]], [p_all[0]], [R_all[0]], [pd[0]], [rpy[0]], [False]
    truoc = {"vi_tri_mm": 0.0, "huong_do": 0.0, "z_min_mm": float(p_all[:, 2].min())}
    so_chen = 0; so_ik_loi = 0; so_doan_cham_sau = 0

    def _xu_ly(ta, tb, qa, qb, pa, pb, Ra, Rb, pda, pdb, sau):
        nonlocal so_chen, so_ik_loi, so_doan_cham_sau
        xuong = bool(pda and pdb)
        e_p, e_r, z_f = lech_doan(qa, qb, pa, pb, Ra, Rb)
        tp, tr = (tol_xuong_mm, tol_xuong_do) if xuong else (tol_len_mm, tol_len_do)
        dat = e_p <= tp and e_r <= tr and (not xuong or z_f >= min(pa[2], pb[2]) - tol_an_sau_mm)
        if dat or sau >= sau_toi_da:
            if not dat:
                so_doan_cham_sau += 1
            out_t.append(tb); out_q.append(qb); out_p.append(pb); out_R.append(Rb); out_pd.append(pdb)
            out_rpy.append(None); moi.append(False)
            return
        pm = 0.5 * (pa + pb); Rm = slerp_R(Ra, Rb, 0.5)
        qm, ok = ik_newton(pm, Rm, 0.5 * (qa + qb))
        if ok and qmin is not None and (np.any(qm < qmin - 1e-9) or np.any(qm > qmax + 1e-9)):
            ok = False
        if not ok or np.max(np.abs(qm - 0.5 * (qa + qb))) > math.radians(5.0):
            so_ik_loi += 1
            out_t.append(tb); out_q.append(qb); out_p.append(pb); out_R.append(Rb); out_pd.append(pdb)
            out_rpy.append(None); moi.append(False)
            return
        tm = 0.5 * (ta + tb); pdm = xuong
        so_chen += 1
        _xu_ly(ta, tm, qa, qm, pa, pm, Ra, Rm, pda, pdm, sau + 1)
        out_rpy[-1] = "moi"; moi[-1] = True  # điểm vừa thêm ở cuối = điểm giữa
        _xu_ly(tm, tb, qm, qb, pm, pb, Rm, Rb, pdm, pdb, sau + 1)

    for k in range(len(q) - 1):
        e_p, e_r, _ = lech_doan(q[k], q[k + 1], p_all[k], p_all[k + 1], R_all[k], R_all[k + 1])
        if pd[k] and pd[k + 1]:
            truoc["vi_tri_mm"] = max(truoc["vi_tri_mm"], e_p); truoc["huong_do"] = max(truoc["huong_do"], e_r)
        n0 = len(out_t)
        _xu_ly(t[k], t[k + 1], q[k], q[k + 1], p_all[k], p_all[k + 1], R_all[k], R_all[k + 1], pd[k], pd[k + 1], 0)
        out_rpy[-1] = rpy[k + 1]  # điểm cuối đoạn là điểm gốc: giữ RPY gốc
        moi[-1] = False
        del n0

    # RPY cho điểm chèn: từ R đích, chọn nhánh liên tục theo điểm trước
    rpy_out = np.empty((len(out_t), 3))
    for i, r in enumerate(out_rpy):
        if isinstance(r, np.ndarray):
            rpy_out[i] = r
        else:
            rpy_out[i] = R_sang_rpy_deg_lien_tuc(out_R[i], truoc=rpy_out[i - 1])
    moi_arr = np.asarray(moi, bool)
    xyz_out = np.asarray(out_p, float)
    # Điểm gốc giữ nguyên XYZ đúng như QuyDao (không thay bằng FK)
    goc_idx = np.flatnonzero(~moi_arr)
    xyz_out[goc_idx] = xyz
    q_out = np.degrees(np.asarray(out_q, float))
    q_out[goc_idx] = np.asarray(qd.q_deg, float)

    meta = dict(qd.meta) if isinstance(qd.meta, dict) else {}
    qd_moi = QuyDao(t_s=np.asarray(out_t, float), xyz_mm=xyz_out, rpy_deg=rpy_out, but_xuong=np.asarray(out_pd, bool),
                    q_deg=q_out, meta=meta)

    # đo lại sau làm mịn (đoạn bút xuống)
    qr = np.radians(q_out); Rn, pn = fk_dau_but(qr)
    sau = {"vi_tri_mm": 0.0, "huong_do": 0.0}
    for k in range(len(qr) - 1):
        if out_pd[k] and out_pd[k + 1]:
            e_p, e_r, _ = lech_doan(qr[k], qr[k + 1], pn[k], pn[k + 1], Rn[k], Rn[k + 1])
            sau["vi_tri_mm"] = max(sau["vi_tri_mm"], e_p); sau["huong_do"] = max(sau["huong_do"], e_r)
    # đúng tư thế tại mọi điểm (gồm điểm chèn)
    R_rpy = rpy_deg_sang_R(rpy_out)
    lech_diem_mm = float(np.linalg.norm(pn - xyz_out, axis=1).max())
    lech_diem_do = float(goc_lech_do(Rn, R_rpy).max())
    info = {"bat": True, "so_diem_truoc": int(len(qd)), "so_diem_sau": int(len(out_t)), "so_diem_chen": int(so_chen),
            "so_ik_loi": int(so_ik_loi), "so_doan_cham_sau_toi_da": int(so_doan_cham_sau),
            "lech_giua_diem_truoc": truoc, "lech_giua_diem_sau": sau,
            "lech_tai_diem_mm": lech_diem_mm, "lech_tai_diem_do": lech_diem_do,
            "z_min_truoc_mm": truoc["z_min_mm"], "z_min_sau_mm": float(pn[:, 2].min()),
            "nguong": {"an_sau_mm": tol_an_sau_mm, "xuong_mm": tol_xuong_mm, "xuong_do": tol_xuong_do, "len_mm": tol_len_mm, "len_do": tol_len_do,
                       "sau_toi_da": sau_toi_da}}
    qd_moi.meta = dict(meta); qd_moi.meta["lam_min_descartes"] = info
    return qd_moi, info


def an_but_toi_da_mm(q_deg) -> float:
    _, p = fk_dau_but(np.radians(np.asarray(q_deg, float)))
    return float(GIAY_Z_MM - p[:, 2].min())
