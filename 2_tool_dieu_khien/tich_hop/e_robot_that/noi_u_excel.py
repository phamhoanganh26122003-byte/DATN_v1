"""Nối phần bù vào bảng điều khiển cho file Excel tự NHẬP, và tự dừng khi động cơ mất bước.

app.py gọi gan(AppTichHop) một lần. Nối vào những chỗ sau, tất cả trong bộ nhớ, không sửa file của bảng:
  1. Mọi quỹ đạo do bảng tự lập lịch: hạ trần tốc độ động cơ xuống 7,8 vòng/s (trên 8 vòng/s bảng cắt vận tốc; khớp 2 đã mất bước hai lần lúc bản
     cho về HOME nhanh hơn mức này, 24/12 và 28/12 14:08).
  2. File Excel tự NHẬP: tính sẵn u (he_so_lqr.py). Chạy LQG thì chạy lịch đã cộng u, STM32 ở chế độ 4. Chạy thường thì chạy lịch gốc.
  3. Log của lần chạy Excel có thêm đường gốc, để tính được rung và lệch ở đầu bút.
  4. Đang chạy mà encoder một khớp bỗng lệch quá mức cho phép (động cơ mất bước) thì gửi STOP ngay.
Chữ ghép trong tool dùng bu_san.py, không đi qua đây.
Không mở COM, không tự chạy robot, không nạp firmware."""
from __future__ import annotations

import weakref
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from ..d_lqr_lqg import he_so_lqr as H

_BANG: "weakref.WeakKeyDictionary[Any, Dict[str, Any]]" = weakref.WeakKeyDictionary()          # bảng điều khiển → lịch Excel vừa lập và bản đã cộng u


def _bang_dang_co(b: Any) -> Optional[Dict[str, Any]]:
    """Lịch Excel còn đúng là lịch bảng sắp chạy không (so từng đoạn đầu, cuối bằng chính đối tượng)."""
    if b is None or getattr(b, "da_dong", False):
        return None
    m, ds = _BANG.get(b), getattr(getattr(b, "app", None), "pvt_segments", None)
    return m if m and ds and len(ds) == len(m["goc"]) and ds[0] is m["goc"][0] and ds[-1] is m["goc"][-1] else None


def _ghi_bang(b: Any, t: str) -> None:
    try:
        (b.app._log if b.la_gon() else b.app._note)(t, "TOOL")
    except Exception:
        pass


def _muc_an_toan() -> Tuple[np.ndarray, np.ndarray]:
    """v/s, v/s² an toàn từng khớp của động cơ, cùng số mà lịch chữ của tool dùng."""
    from ..dung_chung.nguon_dong_hoc import lay_thong_so_nguon

    sp = lay_thong_so_nguon("v461"); return np.asarray(sp.safe_motor_rps, float), np.asarray(sp.safe_motor_accel_rps2, float)


def _lap_d1_d3(goc: Any, du_lieu: Any, kw: Dict[str, Any], bg: Any, bao: bool = True) -> Dict[str, Any]:
    """Lịch bảng tự tính (Excel, hoặc tick T(s)): đoạn đi vào d1 và về HOME d3 luôn dài đúng số giây cố định (loc_quy_dao.D1_D3_S), đoạn viết d2 giữ như bảng tính hoặc như bạn gõ."""
    from ..b_lap_lich.loc_quy_dao import tuy_chon

    so2 = lambda x: f"{x:.2f}".rstrip("0").rstrip(".").replace(".", ",")
    T = tuy_chon()["d1_d3_s"]; tay = bool(kw.get("manual_timing")); d2 = (tuple(kw.get("phase_durations") or ()) + (None,) * 3)[1] if tay else None
    if T is None:
        return goc(du_lieu, **kw)
    chay = lambda x, z: goc(du_lieu, **{**kw, "manual_timing": True, "phase_durations": (round(x, 2), d2, round(z, 2))}); d = (T, T); res = None
    try:
        res = chay(T, T); ngan = res.get("auto_durations") or (T, 0.0, T)      # thời gian ngắn nhất bảng tính được trong v/s, v/s² đang đặt
    except ValueError as exc:                              # 2 giây vượt trần, bảng không nhận. File hỏng thì lần gọi này báo đúng lỗi của bảng
        loi = exc; ngan = goc(du_lieu, **{**kw, "manual_timing": False, "phase_durations": None})["durations"]
    can = tuple(max(T, float(ngan[k]) + (0.01 if float(ngan[k]) > T else 0.0)) for k in (0, 2))
    if res is None or max(can) > T + 1e-9:                 # bảng không tự kiểm gia tốc khi kéo ngắn lại (28/12: AN TOÀN, d1 từ 3,6 xuống 2 giây mà không báo), nên không bao giờ cho ngắn hơn mức tự tính
        for he in (1.0, 1.05, 1.2, 1.5):
            try:
                res = chay(can[0] * he, can[1] * he); break
            except ValueError as exc:
                loi = exc
        else:
            raise loi
    t = tuple(float(x) for x in res["durations"])
    if bao and max(t[0], t[2]) > T + 1e-6:
        _ghi_bang(bg, f"d1 = {so2(t[0])}, d3 = {so2(t[2])} giây thay vì {so2(T)} giây vì v/s, v/s² đang đặt không cho nhanh hơn.")
    if tay and bg is not None and hasattr(bg.app, "seg_times_var"):
        bg.app.seg_times_var.set(f"{t[0]:.2f}, {t[1]:.2f}, {t[2]:.2f}")
    return {**res, "auto_durations": t, "manual_timing": tay, "info": {**(res.get("info") or {}), "optimized_durations": t}}


def _boc_lap_lich(b: Any) -> None:
    """Bọc hàm lập lịch của bảng trong bộ nhớ: hạ trần tốc độ, rồi tính sẵn bản đã cộng u."""
    import importlib

    tr = importlib.import_module("modules.trajectory"); goc = getattr(tr, "_tool_goc_plan_ui", None) or getattr(tr, "plan_trajectory_for_ui", None)      # _tool_goc_plan_ui: hàm gốc của bảng, tool giữ lại khi thay lịch chữ
    if goc is None or getattr(goc, "_he_so", False):
        return

    def lap(du_lieu: Any, **kw: Any) -> Dict[str, Any]:
        tran = False
        if kw.get("use_pvt", True) and "v_max_rps" in kw:
            v, g = (np.broadcast_to(np.asarray(kw[k], float), 6) for k in ("v_max_rps", "a_max_rps2")); v_an, g_an = _muc_an_toan(); tran = bool((v > v_an + 1e-9).any() or (g > g_an + 1e-9).any()); v_an = np.minimum(v_an, H.TOC_DO_TRAN)
            kw = {**kw, "v_max_rps": tuple(float(x) for x in np.minimum(v, v_an)), "a_max_rps2": tuple(float(x) for x in np.minimum(g, g_an))}      # như chữ của tool: gõ cao hơn mức an toàn của động cơ thì dùng mức an toàn
        bg = _BANG_HIEN[0]() if _BANG_HIEN[0] is not None else None; res = _lap_d1_d3(goc, du_lieu, kw, bg, getattr(bg, "_du_lieu_tool", None) is not du_lieu)      # chữ của tool có lịch riêng, báo riêng
        if bg is not None and not getattr(bg, "da_dong", False) and getattr(bg, "_du_lieu_tool", None) is du_lieu and du_lieu is not None:
            _BANG.pop(bg, None); _LOI.pop(bg, None)          # chữ của tool: phần LQR do bu_san.py lo, không tính ở đây
        elif bg is not None and not getattr(bg, "da_dong", False):
            try:
                _tinh_bu_excel(bg, tr, res, kw, tran)
            except Exception as exc:                       # noqa: BLE001 - không bù được thì bảng vẫn chạy lịch gốc như cũ
                _BANG.pop(bg, None); _LOI[bg] = str(exc); _ghi_bang(bg, f"Chưa tính sẵn được u cho quỹ đạo này: {exc}. Vẫn chạy thường được.")
        return res
    lap._he_so = True; tr.plan_trajectory_for_ui = lap
    if hasattr(tr, "_tool_goc_plan_ui"):
        tr._tool_goc_plan_ui = lap


_BANG_HIEN: List[Any] = [None]
_LOI: "weakref.WeakKeyDictionary[Any, str]" = weakref.WeakKeyDictionary()          # bảng → lý do lần tính u gần nhất không được


def san_sang_excel(b: Any) -> str:
    """Lý do chưa chạy LQG được cho file Excel đang nằm trong bảng; rỗng là chạy được."""
    m = _bang_dang_co(b)
    return "" if m is not None and m.get("bu") is not None else (_LOI.get(b) or "chưa có u cho quỹ đạo này; bấm TÍNH ở bảng") + "."


def _tinh_bu_excel(b: Any, tr: Any, res: Dict[str, Any], kw: Dict[str, Any], ha_tran: bool) -> None:
    _BANG.pop(b, None); _LOI.pop(b, None); ds = list(res.get("pvt_segments") or ())
    if not ds:
        raise ValueError("bảng không lập lịch PVT (đã tắt PVT?)")
    adv = kw.get("adv_cfg") or {}; ppr = [float(x) for x in (adv.get("axis_pprs") or np.broadcast_to(kw.get("motor_ppr", 0.0), 6))]
    if ppr != [4000.0] * 6:
        raise ValueError("xung/vòng trong bảng khác 4000")
    vs = float(getattr(ds[0], "_vel_scale", 1.0) or 1.0); dt, dp, v0, v1 = (np.array([s[i] for s in ds]) for i in range(4)); v0, v1 = v0 / vs, v1 / vs; q0 = np.asarray(res["points"][0], float)[1:7]
    m: Dict[str, Any] = {"goc": ds, "bu": None, "y": None, "lai": (tr, {"pvt_segments": ds, "points": [tuple(res["points"][0])]}, dict(kw))}; hs = H.doc()
    if ha_tran:
        _ghi_bang(b, "v/s hoặc v/s² đang đặt cao hơn mức an toàn của động cơ: tool dùng mức an toàn để lập lịch.")
    r = H.bu_bang(hs, q0, dt, dp, v0, v1); m["bu"] = list(tr._pvt_arrays_to_segments(r["dt_slots"], r["dp"], r["v0"], r["v1"], 1.0)); y, c = r["y"], r["c"]
    i = H._nhip(y, 20); i = i[:-1] if i[-1] % 20 else i; m.update(y=y, but=r["but"], nut_do=np.degrees(y[i]), ghi_log={"nut_ms": 20.0, "phat_som_ms": [0] * 6, "goc_do_x1e5": np.rint(np.degrees(y[i]) * 1e5).astype(int).tolist(),
        "phan_bu_do_x1e5": np.rint(np.degrees(np.column_stack([c[i] - y[i, :5], np.zeros(len(i))])) * 1e5).astype(int).tolist()}, bo=H.ten_day_du(hs), u_max=np.abs(r["u_xung"]).max(0).round(0).astype(int).tolist()); _BANG[b] = m
    _ghi_bang(b, f"Đã tính sẵn u (bộ '{m['bo']}'), lớn nhất K1–K5: {m['u_max']} xung. Chọn Chạy LQG thì có u, Chạy thường thì chạy lịch gốc. Để Feed 100 %." + ("" if not r["ghi_chu"] else " " + "; ".join(r["ghi_chu"]) + "."))


def gan(App: Any) -> List[str]:
    """Nối vào bảng điều khiển và kênh STM32, app.py gọi một lần trước khi tạo cửa sổ. Trả danh sách phần chưa nối được (rỗng là đủ)."""
    from . import bang_stm32_day_du as BS
    from . import du_lieu_robot as DL

    thieu: List[str] = []
    if getattr(App, "_he_so_da_gan", False):
        return thieu
    App._he_so_da_gan = True

    Bang = getattr(BS, "BangStm32DayDu", None); Kenh = getattr(DL, "KenhLqg", None)
    if Bang is None or not all(hasattr(Bang, x) for x in ("chay_quy_dao", "la_gon", "_gan_kenh_lqg")) or Kenh is None or not all(hasattr(Kenh, x) for x in ("gui_che_do", "bat_dau_ghi")):
        thieu.append("phần bù sẵn cho Excel"); return thieu
    tao, chay, gui, ghi, nhan = Bang.__init__, Bang.chay_quy_dao, Kenh.gui_che_do, Kenh.bat_dau_ghi, getattr(Kenh, "_nhan", None)

    def tao_moi(self: Any, *a: Any, **k: Any) -> None:
        tao(self, *a, **k)
        try:
            if self.la_gon():
                _BANG_HIEN[0] = weakref.ref(self); _boc_lap_lich(self)
                if self.kenh is not None:
                    self.kenh._he_so_bang = weakref.ref(self)
        except Exception as exc:                           # noqa: BLE001
            _ghi_bang(self, f"Chưa nối được phần bù sẵn cho Excel: {exc}")

    def gui_moi(self: Any, mode: int, ap_dung: int = 0, **k: Any) -> Any:
        """Excel, nút LQG (chế độ 4): chạy lịch đã cộng u. Chạy thường và chữ ghép đi đường cũ."""
        w = getattr(self, "_he_so_bang", None); b = w() if w is not None else None; self._he_so_chay_bu = False
        if not int(ap_dung) or b is None or b.giu_chu_cua_tool():
            return gui(self, mode, ap_dung, **k)
        if int(mode) != 4:
            return gui(self, mode, ap_dung, **k)
        ly = san_sang_excel(b)
        if ly:
            raise RuntimeError("Chưa chạy LQG được: " + ly)
        r = gui(self, 4, 1, **k); self._he_so_chay_bu = r.get("kq") == "ack"; return r

    def chay_moi(self: Any) -> bool:
        m = _bang_dang_co(self)
        if self.kenh is not None:
            self.kenh._he_so_dung, self.kenh._he_so_ok, self.kenh._he_so_nguong = None, [False] * 5, _nguong_dung()
        if m is None or m.get("bu") is None or not getattr(self.kenh, "_he_so_chay_bu", False):
            return chay(self)
        feed = float(self.app.feed_override_var.get()) if hasattr(self.app, "feed_override_var") else 100.0
        if abs(feed - 100.0) > 0.5:
            raise RuntimeError(f"Lịch đã cộng sẵn u chỉ đúng ở Feed 100 %, đang để {feed:.0f} %. Đặt lại Feed 100 %. Muốn chạy chậm thì chọn preset chậm hơn rồi bấm TÍNH.")
        self.app.pvt_segments = list(m["bu"])
        try:
            ok = chay(self)
        finally:
            self.app.pvt_segments = m["goc"]               # chỉ đổi cho lần chạy này; run_trajectory đã chép danh sách đoạn trước khi gửi
        if ok:
            _ghi_bang(self, f"Đang chạy lịch đã cộng sẵn u, {len(m['bu'])} đoạn.")
        return ok

    def ghi_moi(self: Any, path: Any = None, *, nhan: str = "", meta: Optional[Dict[str, Any]] = None) -> Any:
        w = getattr(self, "_he_so_bang", None); m = _bang_dang_co(w() if w is not None else None)
        if m is not None and m.get("ghi_log") and "TAY" not in str(nhan).upper():
            bu = bool(getattr(self, "_he_so_chay_bu", False)); g = m["ghi_log"]; meta = {**(meta or {}), "lich_excel": g if bu else {k: v for k, v in g.items() if k != "phan_bu_do_x1e5"}, "u_tinh_san": {"bat": bu, "bo": m["bo"], "u_max_xung": m["u_max"]}}
        return ghi(self, path, nhan=nhan, meta=meta)
    def nhan_moi(self: Any, kind: int, seq: int, payload: bytes) -> None:
        """Chạy ở luồng đọc COM, mỗi 7 ms một khung: chỉ so vài số, thấy mất bước thì gửi STOP luôn, không đợi giao diện."""
        nhan(self, kind, seq, payload)
        if int(kind) != ma_tlm or not getattr(self, "_he_so_nguong", 0) or getattr(self, "_he_so_dung", None) is not None:
            return
        d = self.tlm_cuoi or {}; w = getattr(self, "_he_so_bang", None); b = w() if w is not None else None
        if b is None or not d.get("dang_phat"):
            return
        j = _mat_buoc(d["e"], self._he_so_ok, self._he_so_nguong)
        if j is not None:
            self._he_so_dung = (j + 1, int(d["e"][-1][j]))
            try:
                b.app.link.cancel_stream(); b.app.link.send(b.mod.STOP, b"")
            except Exception:                              # noqa: BLE001 - luồng đọc không được chết; giao diện sẽ gửi STOP lại
                pass
    Bang.__init__, Bang.chay_quy_dao, Kenh.gui_che_do, Kenh.bat_dau_ghi = tao_moi, chay_moi, gui_moi, ghi_moi
    ma_tlm, tick = int(getattr(DL, "ROBOT_CTRL_TLM", 0x97)), getattr(App, "_rt_tick", None)
    if nhan is None or tick is None:
        thieu.append("tự dừng khi mất bước"); return thieu
    Kenh._nhan = nhan_moi

    def tick_moi(self: Any) -> None:
        tick(self)
        try:
            _bao_mat_buoc(self)
        except Exception as exc:                           # noqa: BLE001
            print(f"[tự dừng khi mất bước] {exc}")
    App._rt_tick = tick_moi
    return thieu


def _nguong_dung() -> float:
    try:
        return float(H.doc()["dung_khi_lech"])
    except RuntimeError:
        return float(H.MAC_DINH["dung_khi_lech"])


def _mat_buoc(e: Any, ok: List[bool], nguong: float) -> Optional[int]:
    """Khớp (0–4) vừa mất bước, hoặc None. Khớp nào đầu bài đã lệch sẵn (mốc encoder chưa đúng) thì không xét: chỉ tính khi đang bám tốt rồi mới văng ra."""
    for j in range(5):
        if ok[j] and min(abs(x[j]) for x in e[-3:]) > nguong:
            return j
        if abs(e[-1][j]) < 400:
            ok[j] = True
    return None


def _bao_mat_buoc(ud: Any) -> None:
    """Luồng giao diện: dọn trạng thái chạy của bảng và báo cho người đứng máy."""
    b = getattr(ud, "bang_stm32", None); k = getattr(b, "kenh", None); d = getattr(k, "_he_so_dung", None)
    if not d or getattr(k, "_he_so_da_bao", None) is d:
        return
    k._he_so_da_bao = d; b.dung(); t = f"ĐÃ DỪNG: khớp {d[0]} mất bước, encoder lệch lệnh {abs(d[1])} xung. Đỡ tay máy, xem đèn báo của driver khớp {d[0]}, đưa robot về đúng HOME rồi SÉT GỐC lại trước khi chạy."
    _ghi_bang(b, t); ud.root.after(10, lambda: ud._show_error("Động cơ mất bước", RuntimeError(t)))      # hộp báo mở sau, không giữ vòng _rt_tick
