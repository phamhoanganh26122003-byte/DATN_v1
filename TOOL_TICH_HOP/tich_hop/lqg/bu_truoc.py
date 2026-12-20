"""Bù trước biến dạng đàn hồi (feedforward) — Claude 14/12/2026.

Ý tưởng: encoder đặt phía ĐỘNG CƠ nên phản hồi (LQR/LQG) không thấy được độ xoắn hộp số/khớp.
Độ xoắn cần có để tạo mô-men ở khâu: k·(q_m − q_l) = M(q)·a + b·v + [g(q) − g(q0)].
=> Lệnh khớp gửi cho động cơ: q_cmd = q_ref + K⁻¹·(M(q_ref)·a_ref + b·v_ref + g(q_ref) − g(q_ref[0])).
Tính hoàn toàn trên PC, cộng vào quỹ đạo khớp TRƯỚC khi lập lịch/gửi MOVE; firmware không đổi.
Dùng chung mô hình vật lý với tich_hop/lqg/mo_hinh.py (k_nom, b_load, khối lượng M2026 — GIẢ ĐỊNH, chưa đo).
Kết quả mô hình tuyến tính chữ c (results/claude_c4_bu_truoc.txt): TCP RMS 0,082 → 0,039 mm (lượng tử xung thật).
"""
import numpy as np
from .mo_hinh import mg_batch, kk, bl, mg_v461, kk_v461, bl_v461


def _mg_batch_v461(Q):
    """19/12 (Claude): M, G theo mo hinh v461 tai tung diem (mg_v461 khong co ban lo)."""
    out = [mg_v461(qq) for qq in np.asarray(Q, float)]
    return np.array([o[0] for o in out]), np.array([o[1] for o in out])

def bu_truoc_bien_dang(q_ref_rad, t_s, *, buoc_mau_s=0.01, he_so=1.0, model='m2026'):
    """q_ref_rad (N,6) rad khớp, t_s (N,) tăng nghiêm ngặt -> (q_cmd (N,6), du (N,6)).
    M, g tính theo lô tại các điểm cách nhau buoc_mau_s rồi nội suy vector hoá; a, v bằng sai phân trung tâm."""
    # 19/12 (Claude): model='v461' dung M, G, k, b cua mo hinh v461 (truoc day luon dung M2026 du nha may la v461 -> bu sai).
    use_v461 = str(model).lower() == 'v461'
    _mgb = _mg_batch_v461 if use_v461 else mg_batch
    _kk = kk_v461 if use_v461 else kk
    _bl = bl_v461 if use_v461 else bl
    q = np.asarray(q_ref_rad, float); t = np.asarray(t_s, float)
    if q.ndim != 2 or q.shape[1] != 6 or len(t) != len(q) or len(t) < 3 or not (np.diff(t) > 0).all():
        raise ValueError('q_ref (N,6) và t tăng nghiêm ngặt')
    v = np.gradient(q, t, axis=0); a = np.gradient(v, t, axis=0)
    tk = np.arange(t[0], t[-1] + buoc_mau_s, buoc_mau_s); tk[-1] = min(tk[-1], t[-1])
    if len(tk) >= 2:
        idx_k = np.clip(np.searchsorted(tk, t, side='right') - 1, 0, len(tk) - 2)
        den_k = tk[idx_k + 1] - tk[idx_k]
        w_k = np.where(den_k > 0.0, np.clip((t - tk[idx_k]) / np.maximum(den_k, 1e-15), 0.0, 1.0), 0.0)
        # Noi suy tung kenh qk (giong np.interp)
        idx_t = np.clip(np.searchsorted(t, tk, side='right') - 1, 0, len(t) - 2)
        den_t = t[idx_t + 1] - t[idx_t]
        w_t = np.where(den_t > 0.0, np.clip((tk - t[idx_t]) / np.maximum(den_t, 1e-15), 0.0, 1.0), 0.0)
        qk = q[idx_t] + w_t[:, None] * (q[idx_t + 1] - q[idx_t])
        Ms, gs = _mgb(qk)
        Mi = Ms[idx_k] + w_k[:, None, None] * (Ms[idx_k + 1] - Ms[idx_k])
        gi = gs[idx_k] + w_k[:, None] * (gs[idx_k + 1] - gs[idx_k])
    else:
        qk = np.broadcast_to(q[:1], (len(tk), 6))
        Ms, gs = _mgb(qk)
        Mi = np.broadcast_to(Ms[:1], (len(t), 6, 6))
        gi = np.broadcast_to(gs[:1], (len(t), 6))
    # mg() trả về G = −(trọng lực tổng quát); giữ đúng dấu như mô hình tuyến tính (forcing = −(M a + b v + G Δq))
    tau = np.einsum('nij,nj->ni', Mi, a) + v * np.asarray(_bl) + (gi - gi[0])
    du = he_so * tau / np.asarray(_kk)
    return q + du, du
