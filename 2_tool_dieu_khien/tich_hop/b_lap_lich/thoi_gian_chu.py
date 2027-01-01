"""Tự chọn tốc độ để mỗi chữ viết xong trong khoảng thời gian đã chọn, dùng chung cho chạy thường và chạy LQG.

Hai mức, chọn ở tab Điều khiển robot:
  "nhanh" (30/12/2026): v/s và v/s² từng khớp trong bảng THÔNG SỐ là TRẦN, tốc độ tính theo trần đó, một luật chung cho mọi chữ. Không ép thời gian: chữ ngắn xong sớm, chữ dài lâu hơn.
          Chỉ chặn hai đầu: nhanh hơn 5 giây thì chậm lại cho đủ 5; quá 8 giây thì dùng nốt phần gia tốc còn lại. Hạ v/s, v/s² trong bảng thì chữ viết chậm lại theo.
  "em"    (29/12/2026): mỗi chữ 10–15 giây ở mọi cỡ, tool dò tốc độ cho đúng giờ.
Chỉ tính lúc viết (từ hạ bút tới nhấc bút cuối), chưa kể 2 giây đi vào và 2 giây về HOME.

Đích mức êm: đoạn viết d2 dài 10,5 giây cho mỗi chữ. Một chữ thì cả bài là 2 (đi vào) + 10,5 + 2 (về HOME) = 14,5 giây, nên tính riêng lúc viết hay tính cả bài đều nằm trong 10–15 giây.
Cách làm: không co giãn từ một cỡ chữ mẫu. Mỗi chữ, mỗi cỡ đều lập lịch thật nhiều lần (qua đủ mọi cổng kiểm) để dò một số u gộp mọi thông số nhanh, chậm của đường bút:
u = 0 là bộ "chạy êm" (15 mm/s), u lớn là nhanh hơn, u âm là viết chậm lại cho chữ quá ngắn. Lấy lịch gần đích nhất.
Hình chữ không đổi: chỉ đổi thời gian đi trên cùng một đường. Lịch làm nét lệch đường chữ quá loc_quy_dao.LECH_NET_MAX_MM (0,30 mm) thì loại, dù chưa kịp giờ.
Trần tốc độ, gia tốc động cơ không đổi. Chữ quá lớn hoặc v/s, v/s² đặt quá thấp thì lấy lịch nhanh nhất còn đạt và nói rõ là chưa kịp giờ.
"""
from __future__ import annotations

from typing import Any, Callable, Dict, List, Optional, Tuple

import numpy as np

from . import duong_lien_mach as D

MUC_GIAY: Dict[str, Tuple[float, float, float]] = {"em": (10.0, 15.0, 10.5), "nhanh": (5.0, 8.0, 6.5)}      # từ, tới, đích (giây viết mỗi chữ); mức nhanh không dùng đích
U_NHANH = 1.0                          # mức nhanh: bộ thông số chung của mọi chữ khi v/s, v/s² để ở mức an toàn tối đa của động cơ
MUC_CHON = ["em"]                      # mức đang chọn; app đặt theo ô ở tab Điều khiển robot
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


def ty_le_bang(v: Optional[Any], a: Optional[Any]) -> Tuple[float, float]:
    """v/s và v/s² đang đặt trong bảng bằng mấy phần mức an toàn của động cơ (khớp thấp nhất trong 5 khớp đầu; khớp 6 gần như không quay lúc viết)."""
    from ..dung_chung.nguon_dong_hoc import lay_thong_so_nguon

    sp = lay_thong_so_nguon("v461"); f = lambda x, m: 1.0 if x is None else float(np.clip(np.min(np.broadcast_to(np.asarray(x, float), (6,))[:5] / np.asarray(m, float)[:5]), 0.02, 1.0))
    return f(v, sp.safe_motor_rps), f(a, sp.safe_motor_accel_rps2)


def muc_theo_bang(u: float, rv: float, ra: float) -> Dict[str, float]:
    """Như `muc`, tốc độ và gia tốc đầu bút giảm cùng tỉ lệ với v/s, v/s² trong bảng. Trần từng khớp thì bộ lập lịch tự lấy từ bảng."""
    return {k: x * (rv if k.startswith("v_") else ra if k.startswith("a_") else 1.0) for k, x in muc(u).items()}


def lap(lap_lich: Callable[[], Any], chuoi: str, v: Optional[Any] = None, a: Optional[Any] = None) -> Any:
    """Kế hoạch chạy có đoạn viết dài đúng đích. lap_lich: hàm lập và kiểm lịch theo thông số hiện hành của duong_lien_mach. Ghi kết quả dò vào info["thoi_gian_chu"]."""
    tu, toi, dich1 = MUC_GIAY[MUC_CHON[0]]; n = so_chu(chuoi); dich, sai = dich1 * n, SAI_SO_S * n; da: List[Tuple[float, float, Any]] = []; hong: Optional[Any] = None
    truoc = dict(D._DANG_CHON); nhanh_ = MUC_CHON[0] == "nhanh"; rv, ra = ty_le_bang(v, a) if nhanh_ else (1.0, 1.0); thong_so = lambda u: muc_theo_bang(u, rv, ra) if nhanh_ else muc(u)

    def thu(u: float) -> Optional[float]:
        nonlocal hong
        D._DANG_CHON.clear(); D._DANG_CHON.update(thong_so(u)); kh = lap_lich()
        if not kh.ok or (kh.info.get("loc_quy_dao") or {}).get("bat") is False:      # không qua cổng kiểm, hoặc nét lệch quá mức nên tool phải bỏ bước lọc (rung hơn): coi như quá nhanh
            hong = hong or kh; return None
        d2 = float(kh.phase_durations_s[1]); da.append((u, d2, kh)); return d2

    try:
        cham: Optional[Tuple[float, float]] = None        # (u, d2) nhanh nhất mà vẫn lâu hơn đích
        nhanh: Optional[Tuple[float, Optional[float]]] = None      # (u, d2) chậm nhất mà đã ngắn hơn đích; d2 None: không qua cổng kiểm
        u, lech_cu = 0.0, np.inf
        if nhanh_:
            _do_nhanh(thu, tu * n, toi * n, SAI_SO_S * n)
        for _ in range(0 if nhanh_ else TOI_DA_LAN):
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
    lo, hi = tu * n, toi * n
    u, d2, kh = da[-1] if nhanh_ else min(da, key=lambda z: (not lo <= z[1] <= hi, abs(z[1] - dich)))      # ưu tiên lịch trong khoảng đã chọn, rồi tới gần đích nhất
    moi, tong = d2 / n, float(kh.duration_s)
    kh.info["thoi_gian_chu"] = {"u": round(float(u), 3), "so_chu": n, "viet_moi_chu_s": round(moi, 2), "tong_s": round(tong, 2), "muc": MUC_CHON[0], "ty_le_v": round(rv, 3), "ty_le_a": round(ra, 3), "tu_s": tu, "toi_s": toi, "dat": bool(tu - 0.005 <= moi <= toi + 0.005), "so_lan_do": len(da), **{k: round(v, 3) for k, v in thong_so(u).items()}}
    if not kh.info["thoi_gian_chu"]["dat"]:
        kh.warnings.append(cau(kh))
    return kh


def _do_nhanh(thu: Callable[[float], Optional[float]], lo: float, hi: float, sai: float) -> None:
    """Mức nhanh: chạy bộ thông số chung U_NHANH; chỉ đổi khi viết xong sớm hơn `lo`, lâu hơn `hi` hoặc nét lệch quá mức. Lần thử cuối cùng qua được cổng kiểm là lịch được chọn."""
    d = thu(U_NHANH)
    if d is not None and lo <= d <= hi:
        return
    if d is None or d < lo:                                  # quá nhanh cho chữ này: tìm u lớn nhất còn đạt
        a, b, tot = U_MIN, U_NHANH, None
        for u in (0.75, 0.5, 0.25, 0.0, U_MIN) if d is None else (0.5, 0.0, U_MIN):
            x = thu(u)
            if x is not None and x >= lo:
                a = tot = u; break
            b = u
        for _ in range(5):
            if tot is None or b - a < 0.04:
                break
            u = 0.5 * (a + b); x = thu(u)
            if x is not None and x >= lo:
                a = tot = u
                if x - lo <= sai:
                    return
            else:
                b = u
        if tot is not None:
            thu(tot)
        return
    a, b, tot = U_NHANH, None, U_NHANH                       # còn lâu hơn `hi`: dùng nốt phần gia tốc còn lại, miễn nét không lệch quá mức
    for u in (1.15, U_MAX):
        x = thu(u)
        if x is None:
            b = u; break
        a = tot = u
        if x <= hi:
            return
    for _ in range(3):
        if b is None or b - a < 0.03:
            break
        u = 0.5 * (a + b); x = thu(u)
        if x is None:
            b = u
        else:
            a = tot = u
            if x <= hi:
                return
    thu(tot)


def cau(kh: Any) -> str:
    """Một câu cho người dùng về thời gian viết; rỗng nếu lịch này không do phần tự chọn lập."""
    i = (getattr(kh, "info", None) or {}).get("thoi_gian_chu")
    if not i:
        return ""
    c = f"mỗi chữ viết {i['viet_moi_chu_s']:.1f} giây".replace(".", ",")
    if i["dat"]:
        return c
    return c + (f", chưa xuống được {i['toi_s']:g} giây: đi nhanh hơn thì nét lệch quá 0,30 mm hoặc vượt v/s, v/s² đang đặt; giảm cỡ chữ hoặc tăng v/s, v/s²" if i["viet_moi_chu_s"] > i["toi_s"] else f", chưa đủ {i['tu_s']:g} giây")
