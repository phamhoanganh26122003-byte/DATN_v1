r"""V42.4 - ĐIỂM SẠCH: đo và làm sạch chuỗi điểm tọa độ (XYZ + trục bút) của phần hạ bút.

Một chuỗi điểm "sạch" khi (trên từng đoạn hạ bút):
  - không có điểm TRÙNG liên tiếp (cùng XYZ và cùng trục bút) -> robot không nhận đoạn dài 0;
  - không có điểm QUAY ĐẦU gắt (bước đi rồi bước về > 150° với bước ngắn < 1 mm = rung/ria vi mô);
  - thời gian tăng nghiêm ngặt;
  - không tự cắt thành vòng nhỏ (<= 20 mm);
  - Z và góc trục bút không giật (đo bước lớn nhất giữa 2 điểm liên tiếp).
Điểm bút đứng tại chỗ nhưng Z/trục thay đổi (ấn/nhấc tại chỗ) KHÔNG phải điểm trùng - đó là dữ liệu thật.
"""
from __future__ import annotations

from typing import Any, Dict

import numpy as np

DUP_XY_MM = 0.02
DUP_Z_MM = 0.01
DUP_A_DEG = 0.1
SPIKE_DEG = 150.0
SPIKE_STEP_MM = 1.0
MIN_MOVE_MM = 0.05


def _runs(on):
    idx = np.flatnonzero(np.asarray(on, bool))
    if not len(idx):
        return []
    return np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1)


def _hit(P, A):
    Az = np.maximum(A[:, 2], 0.2)
    return P[:, :2] - A[:, :2] * (P[:, 2] / Az)[:, None]


def _ang_deg(A):
    An = A / np.maximum(np.linalg.norm(A, axis=1, keepdims=True), 1e-12)
    c = np.clip(np.sum(An[1:] * An[:-1], axis=1), -1, 1)
    return np.degrees(np.arccos(c))


def _spikes(H):
    """Chỉ số các điểm quay đầu gắt với 2 bước ngắn (bỏ qua bước đứng yên)."""
    out = []
    n = len(H)
    if n < 3:
        return out
    # nén các điểm đứng yên để xét hướng giữa các điểm thật sự di chuyển
    keep = [0]
    for i in range(1, n):
        if np.linalg.norm(H[i] - H[keep[-1]]) >= MIN_MOVE_MM:
            keep.append(i)
    for a, b, c in zip(keep[:-2], keep[1:-1], keep[2:]):
        u, v = H[b] - H[a], H[c] - H[b]
        lu, lv = np.linalg.norm(u), np.linalg.norm(v)
        if lu < 1e-9 or lv < 1e-9:
            continue
        ang = float(np.degrees(np.arccos(np.clip(u @ v / (lu * lv), -1, 1))))
        if ang > SPIKE_DEG and min(lu, lv) < SPIKE_STEP_MM:
            out.append(b)
    return out


RIA_MIN_MM = 0.3   # nhánh chồi ra ngắn hơn -> góc nhọn (không phải ria)
RIA_MAX_MM = 3.0   # nhánh sát nhau dài hơn -> điểm quay lại của đoạn đi-về trên CÙNG 1 đường (không phải ria)


def arm_mm(H, b, gap_mm: float = 0.6) -> float:
    """Chiều dài (theo cung) mà 2 nhánh quanh đỉnh quay đầu b còn sát nhau (<= gap_mm)."""
    s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(H, axis=0), axis=1))]
    L = 0.0; i = b; j = b
    while i > 0 and j < len(H) - 1:
        i -= 1; j += 1
        while j < len(H) - 1 and s[j] - s[b] < s[b] - s[i]:
            j += 1
        if np.linalg.norm(H[i] - H[j]) > gap_mm:
            break
        L = s[b] - s[i]
    return float(L)


def ria_points(H):
    """Đỉnh ria vi mô: quay đầu gắt mà nhánh chồi ra chỉ dài RIA_MIN_MM..RIA_MAX_MM."""
    return [b for b in _spikes(H) if RIA_MIN_MM <= arm_mm(H, b) < RIA_MAX_MM]


def _loops(H, max_loop_mm=20.0):
    from .v42_noi_thang import _collapse_loops
    seg = dict(H=H, z=np.zeros(len(H)), A=np.tile([0, 0, 1.0], (len(H), 1)), t=np.arange(len(H), dtype=float),
               src=np.arange(len(H)))
    return int(_collapse_loops(seg, max_loop_mm, count_only=True) or 0)


def metrics(tr: Dict[str, Any]) -> Dict[str, Any]:
    P = np.asarray(tr["P"], float); A = np.asarray(tr["A"], float); t = np.asarray(tr["t"], float)
    m = dict(trung=0, quay_dau=0, quay_lai_1_duong=0, goc_nhon=0, t_lui=int(np.sum(np.diff(t) <= 0)), vong=0, z_buoc_max=0.0, goc_buoc_max=0.0,
             xyz_buoc_max=0.0, n_diem=0)
    for r in _runs(tr["on"]):
        if len(r) < 2:
            continue
        p, a = P[r], A[r]
        H = _hit(p, a)
        dxy = np.linalg.norm(np.diff(H, axis=0), axis=1)
        dz = np.abs(np.diff(p[:, 2]))
        dA = _ang_deg(a)
        m["trung"] += int(np.sum((dxy < DUP_XY_MM) & (dz < DUP_Z_MM) & (dA < DUP_A_DEG)))
        for b in _spikes(H):
            L = arm_mm(H, b)
            if L >= RIA_MAX_MM:
                m["quay_lai_1_duong"] += 1
            elif L < RIA_MIN_MM:
                m["goc_nhon"] += 1
            else:
                m["quay_dau"] += 1
        m["vong"] += _loops(H)
        m["z_buoc_max"] = max(m["z_buoc_max"], float(dz.max()))
        m["goc_buoc_max"] = max(m["goc_buoc_max"], float(dA.max()))
        m["xyz_buoc_max"] = max(m["xyz_buoc_max"], float(np.linalg.norm(np.diff(p, axis=0), axis=1).max()))
        m["n_diem"] += len(r)
    m["z_buoc_max"] = round(m["z_buoc_max"], 3); m["goc_buoc_max"] = round(m["goc_buoc_max"], 2)
    m["xyz_buoc_max"] = round(m["xyz_buoc_max"], 3)
    m["sach"] = bool(m["trung"] == 0 and m["quay_dau"] == 0 and m["t_lui"] == 0 and m["vong"] == 0)
    return m


def clean_seg(seg: Dict[str, Any], dups: bool = True, spikes: bool = True, only_spike=None) -> Dict[str, Any]:
    """Làm sạch 1 đoạn hạ bút (dạng seg của v42_noi_thang: H, z, A, t, src):
    bỏ điểm trùng liên tiếp, bỏ điểm quay đầu gắt (ria vi mô), giữ nguyên thời gian của các điểm còn lại."""
    H = np.asarray(seg["H"], float); z = np.asarray(seg["z"], float); A = np.asarray(seg["A"], float)
    n = len(H)
    if n < 3:
        return seg
    keep = np.ones(n, bool)
    # 1) điểm trùng: giữ điểm đầu của mỗi chuỗi trùng (giữ điểm cuối đoạn)
    for i in range(1, n if dups else 1):
        j = i - 1
        while j > 0 and not keep[j]:
            j -= 1
        if (np.linalg.norm(H[i] - H[j]) < DUP_XY_MM and abs(z[i] - z[j]) < DUP_Z_MM
                and _ang_deg(np.vstack([A[j], A[i]]))[0] < DUP_A_DEG):
            if i != n - 1:
                keep[i] = False
            elif j > 0:
                keep[j] = False   # điểm cuối trùng: giữ điểm cuối, bỏ điểm trước
    idx = np.flatnonzero(keep)
    # 2) quay đầu gắt: đưa đỉnh gai về trung điểm 2 điểm kề (thẳng hàng, không tăng bước), lặp tối đa 5 lượt
    H = H.copy()
    removed_spk = 0
    for _ in range((1 if only_spike is not None else 5) if spikes else 0):
        sp = [s_ for s_ in ria_points(H[idx]) if 0 < s_ < len(idx) - 1]
        if only_spike is not None:
            sp = sp[only_spike:only_spike + 1]
        if not sp:
            break
        for s_ in sp:
            # cắt cả đoạn đi-về vi mô quanh đỉnh: mở rộng k khi 2 nhánh còn sát nhau (<= 0,6 mm) và mỗi nhánh <= 2 mm
            kk = 1
            Hi = H[idx]
            while (s_ - kk - 1 >= 0 and s_ + kk + 1 < len(idx)
                   and np.linalg.norm(Hi[s_ - kk - 1] - Hi[s_ + kk + 1]) <= 0.6
                   and np.linalg.norm(Hi[s_] - Hi[s_ - kk - 1]) <= RIA_MAX_MM and np.linalg.norm(Hi[s_] - Hi[s_ + kk + 1]) <= RIA_MAX_MM):
                kk += 1
            a_, c_ = s_ - kk, s_ + kk
            if np.linalg.norm(Hi[a_] - Hi[c_]) > 0.6:
                a_, c_ = s_ - 1, s_ + 1
            w = np.linspace(0.0, 1.0, c_ - a_ + 1)[1:-1]
            H[idx[a_ + 1:c_]] = (1 - w)[:, None] * Hi[a_] + w[:, None] * Hi[c_]
        removed_spk += len(sp)
    # điểm vừa nắn có thể trùng điểm kề -> bỏ
    if removed_spk:
        keep2 = [idx[0]]
        for i in idx[1:]:
            if (np.linalg.norm(H[i] - H[keep2[-1]]) < DUP_XY_MM and abs(z[i] - z[keep2[-1]]) < DUP_Z_MM
                    and _ang_deg(np.vstack([A[keep2[-1]], A[i]]))[0] < DUP_A_DEG and i != idx[-1]):
                continue
            keep2.append(i)
        idx = np.asarray(keep2)
    if len(idx) == n and not removed_spk:
        return seg
    out = dict(seg)
    for k in ("z", "A", "t", "src"):
        out[k] = np.asarray(seg[k])[idx]
    out["H"] = H[idx]
    out["diem_sach"] = dict(bo_trung=int(n - keep.sum()), nan_quay_dau=int(removed_spk))
    return out


# --- bản sao đúng bộ đếm vòng xoắn nhỏ của tools/audit_v40.py (để cổng làm sạch không sinh vòng) ---
import math
def _detect_tiny_loops(P: np.ndarray, W: np.ndarray, ref_pts: np.ndarray | None = None) -> int:
    """Đếm số vòng xoắn nhỏ bất thường (bán kính < 0,5*w) bằng tổng góc quay tiếp tuyến >= 260°
    trong đoạn ngắn (chiều dài <= max(2.2*pi*r_loc, 14 mm) và đường kính bounding <= 1.2*w_loc),
    bỏ qua những vòng kín thật có trong đường mẫu."""
    P = np.asarray(P, float)
    W = np.asarray(W, float)
    if len(P) < 8:
        return 0
    ds = np.linalg.norm(np.diff(P, axis=0), axis=1)
    s = np.r_[0.0, np.cumsum(ds)]
    if s[-1] < 8.0:
        return 0
    # Nếu là vòng kín lớn (chữ O/Ơ/Ô), bỏ qua vòng lớn
    v = np.diff(P, axis=0)
    vn = np.linalg.norm(v, axis=1)
    ok = vn > 1e-6
    if ok.sum() < 6:
        return 0
    P_u = np.vstack([P[0:1], P[1:][ok]])
    W_u = np.r_[W[0:1], W[1:][ok]]
    v_u = np.diff(P_u, axis=0)
    ang = np.arctan2(v_u[:, 1], v_u[:, 0])
    dang = np.diff(ang)
    dang = (dang + np.pi) % (2.0 * np.pi) - np.pi
    s_u = np.r_[0.0, np.cumsum(np.linalg.norm(v_u, axis=1))]

    # Kiểm tra cửa sổ trượt tìm tổng góc quay cùng dấu >= 260° với bán kính hiệu dụng < 0.5*w
    loops = 0
    i = 0
    n_d = len(dang)
    while i < n_d - 3:
        cum = 0.0
        found_j = -1
        for j in range(i, n_d):
            if s_u[j + 1] - s_u[i] > 28.0:
                break
            # Dừng nếu đổi chiều mạnh kiểu quay đầu 180° thẳng (U-turn không phải vòng xoắn)
            if abs(dang[j]) > math.radians(150.0):
                break
            cum += dang[j]
            if abs(cum) >= math.radians(260.0):
                pts_w = P_u[i:j + 2]
                w_loc = float(np.median(W_u[i:j + 2]))
                span = float(np.linalg.norm(pts_w.max(0) - pts_w.min(0)))
                arc_l = float(s_u[j + 1] - s_u[i])
                r_eff = arc_l / max(abs(cum), 1e-6)
                # Vòng nhỏ bất thường: bán kính hiệu dụng < 0.5*w_loc (hoặc < 4 mm) và đường kính nhỏ
                if r_eff < max(0.5 * w_loc, 3.0) and span < max(1.3 * w_loc, 10.0):
                    # Nếu điểm nằm gần đoạn mẫu cũng có vòng nhỏ cùng kích thước thì không tính là "lạ"
                    in_ref = False
                    if ref_pts is not None and len(ref_pts) >= 8:
                        c_lp = pts_w.mean(0)
                        d_r = np.linalg.norm(ref_pts - c_lp, axis=1)
                        near_r = np.flatnonzero(d_r <= max(span, 6.0))
                        if len(near_r) >= 6:
                            vr = np.diff(ref_pts[near_r], axis=0)
                            vrn = np.linalg.norm(vr, axis=1)
                            vr = vr[vrn > 1e-6]
                            if len(vr) >= 4:
                                ar = np.arctan2(vr[:, 1], vr[:, 0])
                                dar = (np.diff(ar) + np.pi) % (2.0 * np.pi) - np.pi
                                if abs(float(dar.sum())) >= math.radians(230.0):
                                    in_ref = True
                    if not in_ref:
                        found_j = j
                        break
        if found_j >= 0:
            loops += 1
            i = found_j + 2
        else:
            i += 1
    return loops


def tiny_loops_tr(tr) -> int:
    from . import expressive_path as ep
    P, A = np.asarray(tr["P"], float), np.asarray(tr["A"], float)
    hit = _hit(P, A); w = ep.width_from_press(P[:, 2]); n = 0
    for r in _runs(tr["on"]):
        if len(r) >= 2:
            n += _detect_tiny_loops(hit[r], w[r], ref_pts=None)
    return n
