"""Bộ điều khiển DUY NHẤT của tool: LQR (giảm rung) và LQG (LQR + Kalman, tối ưu thêm). 21/12/2026, Claude (C28).

Người dùng 21/12: "tool chỉ giữ 1 bản tối ưu mới nhất"; "LQR đã giúp giảm rung rồi LQG tối ưu thêm".

Cả hai dùng chung MỘT luật u = −K·x̂ + K_τ·τ trên mô hình ghép 6 khớp (động cơ – lò xo truyền động – khâu,
`lqg_rung_khau.thiet_ke_rung_khau`, phạt lệch góc khâu q_load 1, J6 không bù; τ là mô-men của quỹ đạo, biết trước):
  • LQR : x̂ = trạng thái DỰ BÁO từ mô hình + mô-men tham chiếu của quỹ đạo + xung bù đã phát
          (không hiệu chỉnh bằng đo — "LQR với trạng thái mô hình"; firmware v463: chế độ 1).
  • LQG : cùng K, x̂ được Kalman hiệu chỉnh mỗi 1 ms bằng GÓC + VẬN TỐC 6 encoder (nguyên lý tách;
          firmware v463: chế độ 3).
C40 (23/12): driver thật trễ 19 ms → Kalman chạy trên phần dư encoder đã canh trễ, xem lqg_rung_khau.py.
LQR v461 cũ (vùng chết 4 bước, mỗi khớp riêng) gần như không phát xung bù nên không còn dùng (C27/C28).
Số 34 chữ (mô phỏng): chạy python -m tich_hop.d_lqr_lqg.mo_phong_34_chu.
"""
from __future__ import annotations

import numpy as np

TEN_LQR = "LQR (trạng thái mô hình)"
TEN = "LQG (LQR + Kalman góc + vận tốc encoder)"
HYST = 0.55             # C54: trước 1,5 bước → xung bù nhảy từng nấc 2 bước, chính nó làm đầu bút giật; phải > 0,5 để không nhảy qua lại
KHOP_TAT = (5,)
W_LUC_LQG = 0.01
# C50 (23/12/2026): trễ lệnh → encoder từng khớp, đo từ log robot thật 23/12 17:01–17:39 (chạy tay + chữ A):
#   K1 17,0–18,6 ms;  K6 19,1 ms;  K2 3–5, K3 3–4, K5 3 ms (đáp ứng xung bù 8–40 Hz, hệ số 0,6–1,0);  K4 1,6–7 ms (tín hiệu nhỏ).
# C40 khai 19 ms cho cả 6 khớp là SAI ở K2–K5 → LQG tự kích 16–24 Hz (K3 43 bước RMS, không bù chỉ 1–2 bước).
TRE_LENH_MS = (18.0, 3.0, 3.0, 3.0, 3.0, 19.0)
# C51 (23/12/2026): quét rw 0,03–0,50 (chung và riêng từng khớp) × HE_SO_HC 0,1–0,8 trên robot mô phỏng lệch trễ, độ cứng,
#   khối lượng, và trên quỹ đạo H/O gắt hơn, có lúc nhanh hơn 20 %.
#   - rw < 0,3: chữ thường giảm rung thêm 4–6 điểm %, nhưng quỹ đạo gắt đẩy u tới giới hạn tốc độ phát xung
#     (K1 2 bước/ms, K2–K3 4–5 bước/ms) và khớp tự dao động, cả LQR lẫn LQG. Giữ rw = 0,3.
#   - HE_SO_HC 0,5 → 0,25: trường hợp xấu nhất của LQG (H, trễ dài thêm 12 ms) từ 31,8 % lên 60,8 %; lúc đúng mô hình mất 0,3–0,6 điểm.
# C54 (23/12/2026 tối): dò lại bằng đúng dữ liệu PVT robot nhận, cả đường HOME → viết → HOME, 11 robot lệch thông số; kiểm chéo trên
#   10 chữ và 24 robot ngẫu nhiên không dùng khi dò. Phần lớn xung bù nay đi theo mô-men biết trước (HE_SO_TAU) nên K nhẹ hơn (RW lớn hơn),
#   chỉ lo phần rung còn lại.
RW = (2.0, 1.0, 0.8, 1.5, 1.0, 1.0)           # trọng số xung bù trong LQR, từng khớp
HE_SO_TAU = (0.4, 0.9, 0.8, 0.6, 0.8, 0.0)  # phần bù trực tiếp mô-men quỹ đạo, từng khớp (1 = hết lệch tĩnh)
HE_SO_MA_SAT = 0.7                            # ma sát khô đổi dấu đột ngột khi khớp đổi chiều: tin một phần thì êm hơn
HE_SO_HC = 0.25         # phần tin vào encoder (K2 = HE_SO_HC·K·A^d)
LOC_CHAM_HZ = 1.0       # bỏ phần sai lệch trôi chậm (do trễ khai lệch), chỉ giữ phần rung


def tham_so():
    from .lqg_rung_khau import MAC_DINH
    p = dict(MAC_DINH)
    p.update(rw=RW, w_luc=W_LUC_LQG, tre_lenh_ms=TRE_LENH_MS, he_so_hc=HE_SO_HC, loc_cham_hz=LOC_CHAM_HZ,
             he_so_tau=HE_SO_TAU, he_so_ma_sat=HE_SO_MA_SAT)
    return p


def thiet_ke(gains):
    """Thiết kế LQG (K + Kalman L)."""
    from .lqg_rung_khau import Q_THIET_KE_DO, thiet_ke_rung_khau
    return thiet_ke_rung_khau(np.radians(Q_THIET_KE_DO), delta_enc=gains["DELTA_ENC"], **tham_so())


def thiet_ke_lqr(gains, thiet_ke_lqg=None):
    """LQR: cùng K, không hiệu chỉnh Kalman (L = 0)."""
    d = dict(thiet_ke_lqg if thiet_ke_lqg is not None else thiet_ke(gains))
    d["L"] = np.zeros_like(d["L"])   # x_e = 0 → chỉ còn u = −K·x_m
    return d


def tao_bo_dieu_khien(gains, thiet_ke_san=None):
    """LQG — factory cho mo_phong_3_che_do(lqg_ghep=..., tau_lqg_tham_chieu=True)."""
    from .lqg_rung_khau import tao
    return tao(thiet_ke_san if thiet_ke_san is not None else thiet_ke(gains), hyst=HYST, khop_tat=KHOP_TAT)


def tao_lqr(gains, thiet_ke_san=None):
    """LQR — factory cho mo_phong_3_che_do(lqr_ghep=..., tau_lqg_tham_chieu=True)."""
    from .lqg_rung_khau import tao
    return tao(thiet_ke_san if thiet_ke_san is not None else thiet_ke_lqr(gains), hyst=HYST, khop_tat=KHOP_TAT)


def kw_mo_phong(gains, thiet_ke_san=None):
    """Tham số cho mo_phong_3_che_do: cột LQR và LQG đều là bản tối ưu (một lần chạy, 3 chế độ)."""
    d = thiet_ke_san if thiet_ke_san is not None else thiet_ke(gains)
    return {"lqg_ghep": tao_bo_dieu_khien(None, d), "lqr_ghep": tao_lqr(None, thiet_ke_lqr(None, d)),
            "tau_lqg_tham_chieu": True, "tre_driver_ms": d.get("tre_lenh_ms")}
