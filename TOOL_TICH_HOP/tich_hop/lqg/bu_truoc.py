"""Bù trước biến dạng đàn hồi (feedforward) — Claude 14/12/2026.

Ý tưởng: encoder đặt phía ĐỘNG CƠ nên phản hồi (LQR/LQG) không thấy được độ xoắn hộp số/khớp.
Độ xoắn cần có để tạo mô-men ở khâu: k·(q_m − q_l) = M(q)·a + b·v + [g(q) − g(q0)].
=> Lệnh khớp gửi cho động cơ: q_cmd = q_ref + K⁻¹·(M(q_ref)·a_ref + b·v_ref + g(q_ref) − g(q_ref[0])).
Tính hoàn toàn trên PC, cộng vào quỹ đạo khớp TRƯỚC khi lập lịch/gửi MOVE; firmware không đổi.
Dùng chung mô hình vật lý với tich_hop/lqg/mo_hinh.py (k_nom, b_load, khối lượng M2026 — GIẢ ĐỊNH, chưa đo).
Kết quả mô hình tuyến tính chữ c (results/claude_c4_bu_truoc.txt): TCP RMS 0,082 → 0,039 mm (lượng tử xung thật).
"""
import numpy as np
from .mo_hinh import mg, kk, bl

def bu_truoc_bien_dang(q_ref_rad, t_s, *, buoc_mau_s=0.01, he_so=1.0):
    """q_ref_rad (N,6) rad khớp, t_s (N,) tăng nghiêm ngặt -> (q_cmd (N,6), du (N,6)).
    M, g tính tại các điểm cách nhau buoc_mau_s rồi nội suy; a, v bằng sai phân trung tâm."""
    q = np.asarray(q_ref_rad, float); t = np.asarray(t_s, float)
    if q.ndim != 2 or q.shape[1] != 6 or len(t) != len(q) or len(t) < 3 or not (np.diff(t) > 0).all():
        raise ValueError('q_ref (N,6) và t tăng nghiêm ngặt')
    v = np.gradient(q, t, axis=0); a = np.gradient(v, t, axis=0)
    tk = np.arange(t[0], t[-1] + buoc_mau_s, buoc_mau_s); tk[-1] = min(tk[-1], t[-1])
    qk = np.column_stack([np.interp(tk, t, q[:, j]) for j in range(6)])
    Ms = []; gs = []
    for x in qk:
        M, gv = mg(x); Ms.append(M); gs.append(gv)
    Ms = np.array(Ms); gs = np.array(gs)
    Mi = np.stack([np.stack([np.interp(t, tk, Ms[:, r, c]) for c in range(6)], 1) for r in range(6)], 1)  # (N,6,6)
    gi = np.column_stack([np.interp(t, tk, gs[:, j]) for j in range(6)])
    # mg() trả về G = −(trọng lực tổng quát); giữ đúng dấu như mô hình tuyến tính (forcing = −(M a + b v + G Δq))
    tau = np.einsum('nij,nj->ni', Mi, a) + v * np.asarray(bl) + (gi - gi[0])
    du = he_so * tau / np.asarray(kk)
    return q + du, du
