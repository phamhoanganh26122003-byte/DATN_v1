"""Chọn Chạy thường / Chạy LQG, và chạy tay có bù LQG (nút −/+, CHẠY và jog đầu bút ở khung CHẠY TAY của bảng điều khiển).

Vì sao cần: bảng gửi lệnh chạy tay bằng MOVE, STM32 chỉ bù khi đang phát quỹ đạo PVT, nên trước đây chạy tay không bao giờ có bù.
Khi chọn Chạy LQG, file này đổi đúng một thứ: cùng đích, cùng các bước kiểm của bảng (kết nối, phanh, ON, gốc, cảnh báo, giới hạn khớp),
nhưng đường đi được gửi thành PVT đã cộng sẵn u, và STM32 chạy chế độ 4 (Kalman + khử gợn) như nút LQG. Chạy tay xong trả STM32 về chế độ cũ.
HOME vẫn là MOVE. Không sửa file nào của bảng: chỉ nối trong bộ nhớ.
"""
from __future__ import annotations

import importlib
import time
from typing import Any, Dict, List, Optional, Sequence

import numpy as np
from scipy.interpolate import CubicSpline

from ..d_lqr_lqg import he_so_lqr as H

NUT_S = 0.02                    # nhịp nút, như lịch chữ
YEN_DAU_S = 0.16                # đứng yên trước khi đi: u vào dần trong 0,15 s (he_so_lqr.tinh_u) nên phải xong trước lúc tay bắt đầu đi
YEN_CUOI_S = 0.30               # đứng yên để rung tắt, u về 0
YEN_THU_BU_S = 0.30             # mọi đoạn còn lại dp = 0: STM32 kéo phần Kalman về 0 (main.c, R18#12), nhờ vậy dừng đúng vị trí máy tính đã tính
# Hai số dưới chọn bằng mô phỏng ngày 28/12: 21 lệnh chạy tay × 3 độ cứng × 4 robot, mã C của STM32 (chưa đo trên robot thật).
# Giữ kiểu tăng tốc gấp của MOVE mà chỉ bật bù thì rung không giảm; 0,5 s và nửa gia tốc cho ít ca bị rung thêm nhất (2/252 ca quá 20 µm).
TANG_TOC_S = 0.5                 # mỗi lần tăng hoặc giảm tốc kéo dài ít nhất chừng này
HE_GIA_TOC = 0.5                 # phần gia tốc cho phép được dùng
TOC_DO_TAY = 7.3                # vòng/s: chừa chỗ cho u dưới trần 7,8 vòng/s của lịch PVT


def duong_em(n0: Sequence[int], n1: Sequence[int], v_max: Sequence[float], a_max: Sequence[float], ta_min: float = TANG_TOC_S) -> Dict[str, Any]:
    """Đường thẳng trong không gian khớp từ n0 tới n1 (xung), nhịp 1 ms, sáu khớp đi cùng tỉ lệ. Vận tốc lên, xuống theo 10ξ³ − 15ξ⁴ + 6ξ⁵ (gia tốc đầu, cuối bằng 0)
    trong ta giây, ta không ngắn hơn ta_min. v_max: xung/s, a_max: xung/s²."""
    n0, n1 = np.asarray(n0, float), np.asarray(n1, float); d = np.abs(n1 - n0); co = d > 0; v, a = np.asarray(v_max, float)[co], np.asarray(a_max, float)[co]; d = d[co]
    vp = float((v / d).min()); ap = float((a / d).min())      # tính theo quãng đường chung s từ 0 tới 1
    ta = max(ta_min, 1.875 * vp / ap)
    if vp * ta > 1:                                          # quãng ngắn: chưa tới tốc độ lớn nhất đã phải giảm
        ta = max(ta_min, (1.875 / ap) ** .5, 1 / vp); vp = 1 / ta
    T = 1 / vp + ta; n = int(np.ceil((YEN_DAU_S + T + YEN_CUOI_S) / NUT_S - 1e-9)) * int(round(NUT_S * 1000)); t = np.clip(np.arange(n + 1) * 1e-3 - YEN_DAU_S, 0, T)
    w = lambda z: z ** 4 * (2.5 - 3 * z + z * z)              # tích phân của 10ξ³ − 15ξ⁴ + 6ξ⁵
    s = np.where(t < ta, vp * ta * w(np.minimum(t / ta, 1)), np.where(t > T - ta, 1 - vp * ta * w(np.minimum((T - t) / ta, 1)), vp * (t - ta / 2)))
    return {"x": n0 + s[:, None] * (n1 - n0), "x0": n0, "x1": n1, "T": T, "ta": ta}


def lap_lich(d: Dict[str, Any], hs: Optional[Dict[str, Any]], *, co_u: bool = True) -> Dict[str, Any]:
    """Bảng nút PVT 20 ms (dt_slots, dp, v0, v1 tính bằng xung/s) theo đường của duong_em, đã cộng u. Quá trần thì báo lỗi."""
    x = d["x"]; u = np.zeros((len(x), 5)); ghi: List[str] = []
    if co_u:
        loi = H.kiem(hs)
        if loi:
            raise ValueError("; ".join(loi[:3]))
        y = x * H.DQ; het = np.ones(len(y), bool); r, ghi = H._u_vua(hs, H.tinh_u(hs, y, het), het, y); u = r / H.DQ[:5]
    c = x.copy(); c[:, :5] += u; b = int(round(NUT_S * 1000)); X = c[::b]; X[0], X[-1] = d["x0"], d["x1"]; t = np.arange(len(X)) * NUT_S
    N = np.floor(X + .5).astype(np.int64); V = np.rint(CubicSpline(t, X, bc_type="clamped")(t, 1)).astype(np.int64); V[[0, -1]] = 0
    m = int(round(YEN_THU_BU_S / NUT_S)); N = np.vstack([N, np.repeat(N[-1:], m, 0)]); V = np.vstack([V, np.zeros((m, 6), np.int64)])
    dt, dp, v0, v1 = np.full(len(N) - 1, int(round(NUT_S * 400000)), np.int64), np.diff(N, axis=0), V[:-1], V[1:]
    v, a, cat = H.dinh_bang(dt, dp, v0, v1)
    if cat or v.max() > H.TOC_DO_TRAN + 0.15:
        raise ValueError(f"khớp {v.argmax() + 1} lên {v.max():.1f} vòng/s, trần {H.TOC_DO_TRAN:g}")
    tran = 1.5 * H.GIA_TOC_TRAN                            # cùng ngưỡng với lịch Excel có u (he_so_lqr.bu_bang)
    if (a > tran).any():
        j = int((a / tran).argmax()); raise ValueError(f"gia tốc khớp {j + 1} lên {a[j]:.0f} vòng/s², trần {tran[j]:.0f}")
    return {"dt_slots": dt, "dp": dp, "v0": v0, "v1": v1, "u_max": np.abs(u).max(0).round(0).astype(int).tolist(), "v_rps": v, "a_rps2": a, "ghi_chu": ghi, "x": x, "c": c}


# ---- nối vào nút chạy tay của bảng (trong bộ nhớ) ------------------------------------------------------------------------------------------------
def _bang(ud: Any) -> Any:
    b = getattr(ud, "bang_stm32", None)
    return b if b is not None and not getattr(b, "da_dong", False) and b.la_gon() else None


def _bat_lqg(ud: Any, b: Any) -> None:
    """Đưa STM32 vào chế độ 4 có bù, nhớ chế độ đang dùng để trả lại khi chạy tay xong. Đang sẵn ở chế độ đó thì không gửi."""
    k = b.kenh; d = k.tlm_cuoi or {}; cu = (ud._rt_mode_da_gui or 0, int(bool(ud._rt_ap_da_gui)))
    if cu == (4, 1) and int(d.get("mode", -1)) == 4 and d.get("apply") and not d.get("da_ngat"):
        return
    st = k.doc_trang_thai()
    if not (st or {}).get("image_b"):
        raise RuntimeError("STM32 không trả lời hoặc đang chạy firmware cũ, không bù được. Bấm NẠP LQR/LQG, hoặc chọn Chạy thường")
    r = _gui_thang(k, 4, 1)
    if r["kq"] != "ack":
        raise RuntimeError(f"STM32 không nhận chế độ LQG ({r['kq']}, {r['ly_do']}). Chọn Chạy thường nếu muốn chạy không bù")
    if getattr(ud, "_tay_tra", None) is None:
        ud._tay_tra = cu
    ud._rt_mode_da_gui, ud._rt_ap_da_gui = 4, 1


def _gui_thang(k: Any, mode: int, ap: int) -> Dict[str, Any]:
    """Gửi chế độ mà không qua phần kiểm u của file Excel: chạy tay có đường riêng, không dính tới quỹ đạo đang nằm trong bảng."""
    w = getattr(k, "_he_so_bang", None); k._he_so_bang = None
    try:
        return k.gui_che_do(mode, ap, cho_phep_ap_dung=bool(ap))
    finally:
        k._he_so_bang = w


def tra_che_do(ud: Any) -> bool:
    """Chạy tay xong: trả STM32 về chế độ trước đó. Vừa STOP hoặc STM32 tự ngắt bù thì về KHÔNG bù. True khi không còn gì phải trả."""
    cu = getattr(ud, "_tay_tra", None); b = _bang(ud)
    if cu is None or b is None or not b.dang_ket_noi():
        ud._tay_tra = None; return True
    if b.dang_chay():
        return False
    k = b.kenh; d = k.tlm_cuoi or {}; ud._tay_tra = None; ngat = bool(d.get("da_ngat"))
    if ngat or (int(d.get("mode", 4)) == 4 and not d.get("apply", True)):
        cu = (0, 0)
    r = _gui_thang(k, *cu)
    if r["kq"] != "ack":
        ud._rt_mode_da_gui, ud._rt_ap_da_gui = None, 0; ud.var_rt_info.set("Chạy tay xong nhưng STM32 chưa nhận lệnh đổi chế độ. Bấm Chạy quỹ đạo thì tool gửi lại."); return True
    ud._rt_mode_da_gui, ud._rt_ap_da_gui = cu
    if ngat:
        ud.var_rt_lan_chay.set("STM32 đã tự ngắt bù khi chạy tay. Kiểm encoder và SÉT GỐC lại trước khi chạy tiếp.")
    return True


def _chay_tay(ud: Any, b: Any, goc: Any, target: Any) -> bool:
    """Gọi đúng hàm chạy tay của bảng. Bảng kiểm xong mới gọi plan_manual, ngay trước ARM: lập lịch PVT và bật LQG ở đúng chỗ đó, nên lệnh bị bảng chặn thì không có gì được gửi."""
    a = b.app; man = importlib.import_module("modules.manual"); tr = importlib.import_module("modules.trajectory"); lap_goc = man.plan_manual; kq: Dict[str, Any] = {}

    def lap(hien: Any, dich: Any, scales: Any, *p: Any, **kw: Any) -> Any:
        diem, doan = lap_goc(hien, dich, scales, *p, **kw)
        if not doan:
            return diem, doan
        sc = np.asarray(scales, float); n0, n1 = np.asarray(a.commanded, np.int64), np.rint(np.asarray(dich, float) * sc).astype(np.int64)
        if (n0 == n1).all():
            return diem, doan
        if not np.allclose(sc * np.degrees(H.DQ), 1.0, atol=1e-6):
            kq["thuong"] = "xung/vòng trong bảng khác 4000"; return diem, doan
        if abs(float(a.feed_override_var.get()) - 100.0) > 0.5:
            kq["thuong"] = "Feed khác 100 %"; return diem, doan
        try:
            v, g = (np.minimum(np.asarray(kw[t], float), np.asarray(z, float) * sc) for t, z in (("motor_rate_steps", p[0]), ("motor_accel_steps", p[1])))
            kq["r"] = lap_lich(duong_em(n0, n1, np.minimum(v, TOC_DO_TAY * H.XUNG_VONG), HE_GIA_TOC * np.minimum(g, H.GIA_TOC_TRAN * H.XUNG_VONG)), H.doc())
        except (ValueError, RuntimeError) as exc:            # không cộng u được thì chạy như cũ, có ghi lý do
            kq["thuong"] = str(exc); return diem, doan
        _bat_lqg(ud, b); return diem, doan

    man.plan_manual = lap
    try:
        ok = bool(goc(target_angles=target))
    finally:
        man.plan_manual = lap_goc
    if not ok:
        ud.var_rt_lan_chay.set("Chưa chạy tay: " + (b.ghi_chu_cuoi() or "xem nhật ký của bảng.")); return False
    r = kq.get("r")
    if r is None:
        if kq.get("thuong"):
            a._log(f"Lần này chạy tay KHÔNG bù: {kq['thuong']}", "CHẠY TAY"); ud.var_rt_lan_chay.set(f"Chạy tay KHÔNG bù: {kq['thuong']}.")
        return ok
    if a._active_motion_mode != "manual" or a._pending_motion_segments is None:
        return ok
    # Bảng vừa gửi ARM, STM32 chưa trả lời (câu trả lời được đọc ở chính luồng này): đổi các đoạn sắp phát từ MOVE sang PVT.
    a._pending_motion_segments = list(tr._pvt_arrays_to_segments(r["dt_slots"], r["dp"], r["v0"], r["v1"], 1.0))
    a._pending_motion_cmd_kind = b.mod.PVT_Q46 if a.use_host_q46_var.get() else (b.mod.PVT_BATCH if a.use_adaptive_pvt_var.get() else b.mod.PVT)
    from .noi_u_excel import _nguong_dung

    b.kenh._he_so_dung, b.kenh._he_so_ok, b.kenh._he_so_nguong = None, [False] * 5, _nguong_dung()      # tự dừng khi mất bước, như lúc chạy chữ
    t = f"Chạy tay có bù LQG: {len(r['dp'])} đoạn PVT, {len(r['dp']) * NUT_S:.1f} giây, u lớn nhất K1–K5 {r['u_max']} xung"
    a._log(t, "CHẠY TAY"); ud.var_rt_lan_chay.set(t.replace(".", ",") + "."); return ok


def noi(ud: Any) -> None:
    """Gắn vào bảng đang mở (mỗi lần mở bảng một lần). Chọn Chạy thường thì nút chạy tay chạy đúng hàm cũ."""
    b = _bang(ud)
    if b is None or b.kenh is None or getattr(b, "_tay_da_noi", False):
        return
    b._tay_da_noi = True; goc = b.app.run_manual_angles

    def chay(target_angles: Any = None) -> bool:
        if int(ud.var_rt_cd.get()) != 4:
            return goc(target_angles=target_angles)
        if b.dang_ket_noi() and not b.viec_tiep_theo() and not xac_nhan_lqg(ud):
            return False
        return _chay_tay(ud, b, goc, target_angles)
    b.app.run_manual_angles = chay                           # nút −/+ và jog đầu bút gọi qua đây
    n = getattr(b.app, "btn_run", None)
    if n is not None:                                        # nút CHẠY đã giữ thẳng hàm cũ từ lúc tạo
        n.configure(command=chay)


def nhip(ud: Any) -> None:
    """Gọi trong vòng cập nhật của Tab 5."""
    noi(ud)
    if getattr(ud, "_tay_tra", None) is None:
        return
    b = _bang(ud); now = time.monotonic()
    if b is not None and b.dang_chay():
        ud._tay_xong = now; return
    if now - getattr(ud, "_tay_xong", 0.0) > (3.0 if b is not None and b.kenh.dang_ghi else 0.3):      # đợi log của lần chạy tay đóng lại, không ghi lẫn hai chế độ vào một file
        tra_che_do(ud)


def xac_nhan_lqg(ud: Any) -> bool:
    """Hỏi một lần cho mỗi lần chọn Chạy LQG (và sau mỗi lần nối lại COM), trước chuyển động có bù đầu tiên."""
    from tkinter import messagebox

    if not ud._rt_da_hoi:
        ud._rt_da_hoi = bool(messagebox.askyesno("Chạy LQG trên robot thật",
                                                 "STM32 sẽ bù xung thật vào động cơ, cho cả quỹ đạo lẫn chạy tay (HOME vẫn chạy thường).\n"
                                                 "Mức giảm rung mới có số mô phỏng. Lần đầu nên đi bước nhỏ hoặc chữ ngắn, bút nhấc cao.\n\n"
                                                 "Có người đứng cạnh nút dừng khẩn và vùng làm việc trống?\nChỉ hỏi một lần cho tới khi bạn đổi chế độ hoặc nối lại.", icon="warning", default="no"))
    return ud._rt_da_hoi


def doi_che_do(ud: Any) -> None:
    """Vừa chọn Chạy thường hoặc Chạy LQG. Chỉ tắt bù ngay; bật bù thì chờ tới lúc chạy."""
    b = _bang(ud); m = int(ud.var_rt_cd.get())
    if b is not None and b.dang_chay():
        ud.var_rt_cd.set(0 if m else 4); ud.var_rt_lan_chay.set("Robot đang chạy: đợi xong hoặc bấm DỪNG ROBOT rồi mới đổi chế độ."); return
    ud._rt_da_hoi = False; ud._tay_tra = None
    if m == 0 and b is not None and b.dang_ket_noi() and ud._rt_ap_da_gui:
        r = _gui_thang(b.kenh, 0, 0)
        if r["kq"] != "ack":
            raise RuntimeError(f"STM32 chưa nhận lệnh tắt bù ({r['kq']}, {r['ly_do']}). Bấm Chạy quỹ đạo thì tool gửi lại.")
        ud._rt_mode_da_gui, ud._rt_ap_da_gui = 0, 0
    ud.var_rt_lan_chay.set("Đang chọn Chạy LQG: quỹ đạo và chạy tay đều có bù." if m else "Đang chọn Chạy thường: không bù.")
