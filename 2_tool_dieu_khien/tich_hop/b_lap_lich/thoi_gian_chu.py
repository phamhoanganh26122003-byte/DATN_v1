"""Tự chọn tốc độ để mỗi chữ viết xong trong 10–15 giây ở MỌI cỡ chữ (yêu cầu 29/12/2026), dùng chung cho chạy thường và chạy LQG.

Đích: đoạn viết d2 dài 10,5 giây cho mỗi chữ. Một chữ thì cả bài là 2 (đi vào) + 10,5 + 2 (về HOME) = 14,5 giây, nên tính riêng lúc viết hay tính cả bài đều nằm trong 10–15 giây.
Cách làm: không co giãn từ một cỡ chữ mẫu. Mỗi chữ, mỗi cỡ đều lập lịch thật nhiều lần (qua đủ mọi cổng kiểm) để dò một số u gộp mọi thông số nhanh, chậm của đường bút:
u = 0 là bộ "chạy êm" (15 mm/s), u lớn là nhanh hơn, u âm là viết chậm lại cho chữ quá ngắn. Lấy lịch gần đích nhất.
Hình chữ không đổi: chỉ đổi thời gian đi trên cùng một đường. Lịch làm nét lệch đường chữ quá loc_quy_dao.LECH_NET_MAX_MM (0,30 mm) thì loại, dù chưa kịp giờ.
Trần tốc độ, gia tốc động cơ không đổi. Chữ quá lớn hoặc v/s, v/s² đặt quá thấp thì lấy lịch nhanh nhất còn đạt và nói rõ là chưa kịp giờ.
"""
from __future__ import annotations

from typing import Any, Callable, Dict, List, Optional, Tuple

import numpy as np

from . import duong_lien_mach as D

GIAY_MOI_CHU = (10.0, 15.0)            # yêu cầu của người dùng
DICH_VIET_S = 10.5                     # d2 mỗi chữ
SAI_SO_S = 0.3                         # đích ± số này là đạt (mỗi chữ)
U_MIN, U_MAX = -0.9, 1.35
TOI_DA_LAN = 8
# Bộ ở u = 1. Tự chọn: dò 29/12 trên các chữ dài nhất, cỡ 70 và 120 mm. Gia tốc đầu bút vừa phải (220 mm/s²) giữ nét ở chỗ cong, tốc độ cao chỉ đạt ở đoạn thẳng dài;
# so với cách nâng gia tốc (500 mm/s², 70 mm/s) thì cùng thời gian mà nét lệch ít hơn.
NHANH: Dict[str, float] = {"v_viet_mm_s": 200.0, "a_dau_but_mm_s2": 220.0, "ty_le_gia_toc_khop": 0.6, "t_em_s": 0.15, "v_doi_chieu_min_mm_s": 100.0, "v_nhac_mm_s": 250.0, "a_nhac_mm_s2": 1200.0,
                           "ty_le_gia_toc_khop_nhac": 0.9, "v_ve_mm_s": 150.0, "a_ve_mm_s2": 700.0, "ty_le_gia_toc_khop_ve": 0.93}
TY_LE_MAX = 0.95                       # phần trần gia tốc khớp dùng tối đa
TU_DONG = [False]                      # app bật; tắt thì viết đúng tốc độ trong cấu hình hoặc ô "Tốc độ viết"


def muc(u: float) -> Dict[str, float]:
    """Bộ thông số ở mức u: nội suy theo tỉ lệ giữa bộ êm và bộ nhanh. u âm chỉ hạ tốc độ kéo bút, các gia tốc giữ mức êm."""
    if u <= 0:
        v = float(D.CHAY_EM["v_viet_mm_s"]) * (NHANH["v_viet_mm_s"] / float(D.CHAY_EM["v_viet_mm_s"])) ** u
        return {"v_viet_mm_s": v, "v_doi_chieu_min_mm_s": min(float(D.CHAY_EM["v_doi_chieu_min_mm_s"]), v)}
    m = {k: float(D.CHAY_EM[k]) * (b / float(D.CHAY_EM[k])) ** u for k, b in NHANH.items()}
    return {k: min(v, TY_LE_MAX) if k.startswith("ty_le") else v for k, v in m.items()}


def so_chu(chuoi: str) -> int:
    """Số chữ cái phải viết; dấu cách và dấu câu không tính, dấu thanh đi cùng chữ của nó."""
    import unicodedata

    if "_" in str(chuoi or ""):                             # tên dấu trong bộ 34 ký tự, ví dụ DAU_HUYEN
        return 1
    return max(1, sum(c.isalnum() for c in unicodedata.normalize("NFC", str(chuoi or ""))))


def lap(lap_lich: Callable[[], Any], chuoi: str) -> Any:
    """Kế hoạch chạy có đoạn viết dài đúng đích. lap_lich: hàm lập và kiểm lịch theo thông số hiện hành của duong_lien_mach. Ghi kết quả dò vào info["thoi_gian_chu"]."""
    n = so_chu(chuoi); dich, sai = DICH_VIET_S * n, SAI_SO_S * n; da: List[Tuple[float, float, Any]] = []; hong: Optional[Any] = None
    truoc = dict(D._DANG_CHON)

    def thu(u: float) -> Optional[float]:
        nonlocal hong
        D._DANG_CHON.clear(); D._DANG_CHON.update(muc(u)); kh = lap_lich()
        if not kh.ok or (kh.info.get("loc_quy_dao") or {}).get("bat") is False:      # không qua cổng kiểm, hoặc nét lệch quá mức nên tool phải bỏ bước lọc (rung hơn): coi như quá nhanh
            hong = hong or kh; return None
        d2 = float(kh.phase_durations_s[1]); da.append((u, d2, kh)); return d2

    try:
        cham: Optional[Tuple[float, float]] = None        # (u, d2) nhanh nhất mà vẫn lâu hơn đích
        nhanh: Optional[Tuple[float, Optional[float]]] = None      # (u, d2) chậm nhất mà đã ngắn hơn đích; d2 None: không qua cổng kiểm
        u, lech_cu = 0.0, np.inf
        for _ in range(TOI_DA_LAN):
            d2 = thu(u)
            if d2 is not None and abs(d2 - dich) <= sai:
                break
            if d2 is not None and d2 > dich:
                cham = (u, d2)
            else:
                nhanh = (u, d2)
            if cham and nhanh:
                a, b = cham[0], nhanh[0]
                if b - a < 0.02:
                    break
                if nhanh[1] is None or (d2 is not None and abs(d2 - dich) > 0.5 * lech_cu):      # chưa có mốc nhanh dùng được, hoặc nội suy tiến chậm: chia đôi
                    u = 0.5 * (a + b)
                else:                                     # nội suy theo ln(thời gian)
                    u = a + (b - a) * np.log(cham[1] / dich) / np.log(cham[1] / nhanh[1]); u = min(max(u, a + 0.05 * (b - a)), b - 0.05 * (b - a))
                lech_cu = abs(d2 - dich) if d2 is not None else np.inf
            elif cham:                                    # còn chậm: thời gian giảm khoảng e lần khi u thêm 0,6
                if cham[0] >= U_MAX:
                    break
                u = min(U_MAX, cham[0] + max(0.08, 0.6 * float(np.log(cham[1] / dich))))
            else:                                         # quá nhanh, hoặc chưa qua cổng kiểm: chậm lại
                if u <= U_MIN:
                    break
                u = max(U_MIN, u - (0.3 if d2 is None else max(0.08, 0.5 * float(np.log(dich / d2)))))
    finally:
        D._DANG_CHON.clear(); D._DANG_CHON.update(truoc)
    if not da:
        return hong
    lo, hi = GIAY_MOI_CHU[0] * n, GIAY_MOI_CHU[1] * n
    u, d2, kh = min(da, key=lambda z: (not lo <= z[1] <= hi, abs(z[1] - dich)))      # ưu tiên lịch trong 10–15 giây, rồi tới gần đích nhất
    moi, tong = d2 / n, float(kh.duration_s)
    kh.info["thoi_gian_chu"] = {"u": round(float(u), 3), "so_chu": n, "viet_moi_chu_s": round(moi, 2), "tong_s": round(tong, 2), "dat": bool(GIAY_MOI_CHU[0] - 0.005 <= moi <= GIAY_MOI_CHU[1] + 0.005), "so_lan_do": len(da), **{k: round(v, 3) for k, v in muc(u).items()}}
    if not kh.info["thoi_gian_chu"]["dat"]:
        kh.warnings.append(cau(kh))
    return kh


def cau(kh: Any) -> str:
    """Một câu cho người dùng về thời gian viết; rỗng nếu lịch này không do phần tự chọn lập."""
    i = (getattr(kh, "info", None) or {}).get("thoi_gian_chu")
    if not i:
        return ""
    c = f"mỗi chữ viết {i['viet_moi_chu_s']:.1f} giây".replace(".", ",")
    if i["dat"]:
        return c
    return c + (", chưa xuống được 15 giây: đi nhanh hơn thì nét lệch quá 0,30 mm hoặc vượt v/s, v/s² đang đặt; giảm cỡ chữ" if i["viet_moi_chu_s"] > GIAY_MOI_CHU[1] else ", chưa đủ 10 giây")
