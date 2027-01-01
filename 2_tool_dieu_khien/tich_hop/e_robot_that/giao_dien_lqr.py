"""Tab "Điều khiển LQR": thông số từng khớp, số giám sát và đồ thị 6 khớp trên một màn hình.

Bố cục theo trang "Điều khiển LQR" (bản v12, 29/12/2026) của Nguyễn Văn Tuấn, repo Nvtalibaba/datn. Mã viết riêng cho bộ LQG phần lệch của tool này.
Chọn chế độ và chạy quỹ đạo ở tab Điều khiển robot; ở đây chỉ có DỪNG ROBOT để bấm được ngay lúc đang xem đồ thị. K, L nằm cứng trong firmware nên ở đây chỉ xem; muốn đổi thì
bấm "K, L và rung…". Số liệu lấy từ khung 0x97 (1 kHz) mà bộ chạm đã nhặt sẵn, giữ 10 giây gần nhất trong RAM, không ghi đĩa.
"""
from __future__ import annotations

import tkinter as tk
from pathlib import Path
from tkinter import ttk
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

from . import du_lieu_robot as DL

NEN, THE, MAT, VIEN, CHU, CHU2, DAM, XANH, CAM, DO, DAU = "#f1f5f9", "#ffffff", "#f8fafc", "#cbd5e1", "#0f172a", "#334155", "#334155", "#15803d", "#c2410c", "#dc2626", "#e2e8f0"
MAU_KHOP = ("#1d4ed8", "#c2410c", "#15803d", "#7c3aed", "#0891b2", "#475569"); KIEU = ("-", "-", "-", "--", "--", ":")
F, FB, FN = ("Segoe UI", 10), ("Segoe UI", 10, "bold"), ("Segoe UI", 9)
# lệch còn lại = lệch khi chưa bù (Kalman ước lượng) + xung bù đang phát: phần khớp thật sự còn sai. Lệch encoder còn gồm cả phần tool cố ý phát sớm và phát thêm để bù ma sát.
KENH = (("con", "Lệch còn lại", "Lệch còn lại sau khi bù (xung)", "xung"), ("uoc", "Lệch khi chưa bù", "Lệch khi chưa bù, Kalman ước lượng (xung)", "xung"), ("xung", "Xung bù", "Xung bù LQG (xung)", "xung"), ("goc", "Góc bù", "Góc bù LQG (°)", "°"), ("lech", "Lệch encoder", "Lệch encoder so với lệnh (°)", "°"))
THONG_SO = (("L", "L (Kalman, lệch chậm d)"), ("K", "K (LQR, lệch chậm d)"), ("Q", "Q (phạt độ lệch)"), ("R", "R (phạt đổi xung bù)"), ("W", "W (nhiễu của d, xung)"), ("V", "V (bước đọc encoder, xung)"), ("T", "T (trễ xung bù, ms)"), ("gm", "Dự trữ biên độ (lần)"))
NHIP_MS, DAI_S, DIEM_VE = 250, 10.0, 2000                   # vẽ lại 4 lần mỗi giây, cửa sổ 10 giây


def _so(x: float, le: int) -> str:
    return f"{x:.{le}f}".replace(".", ",") if np.isfinite(x) else "—"


def doc_khung(ds: Sequence[Dict[str, Any]], dq: np.ndarray) -> Optional[Dict[str, Any]]:
    """Khung 0x97 → mảng theo thời gian. Kalman chỉ được báo khi bộ LQG phần lệch đang chạy (ô khớp 6 là số hiệu bản nên khớp 6 không có)."""
    if len(ds) < 2:
        return None
    k = next((i for i in range(len(ds) - 1, 0, -1) if ds[i]["tick"] < ds[i - 1]["tick"]), 0); ds = ds[k:]         # STM32 đặt lại bộ đếm lúc bấm chạy: chỉ lấy đoạn mới nhất
    if len(ds) < 2:
        return None
    e = np.concatenate([np.asarray(d["e"], float) for d in ds]); t = np.concatenate([d["tick"] + np.arange(d["n"]) for d in ds]) / DL.FS_TLM
    h = np.asarray([d["hold"] for d in ds], float) * np.asarray([bool(d["apply"]) for d in ds], float)[:, None]; tk_ = np.asarray([d["tick"] + d["n"] - 1 for d in ds], float) / DL.FS_TLM
    ban = next((d["rung_urad"][5] for d in reversed(ds) if d["mode"] == 4 and d["rung_urad"][5] in DL.TEN_BAN_LQG), None)       # STM32 chỉ báo số hiệu trong lúc phát quỹ đạo
    u = np.asarray([d["rung_urad"] for d in ds], float) / 100.0; co = np.asarray([d["mode"] == 4 and d["rung_urad"][5] in DL.TEN_BAN_LQG for d in ds]); u[~co] = np.nan; u[:, 5] = np.nan
    phat = np.concatenate([np.full(d["n"], bool(d["dang_phat"])) for d in ds])
    return {"lech": (t, e * dq), "xung": (tk_, h), "goc": (tk_, h * dq), "uoc": (tk_, u), "con": (tk_, u + h), "phat": phat, "phat_k": np.asarray([bool(d["dang_phat"]) for d in ds]), "ban": ban, "mode": ds[-1]["mode"], "apply": ds[-1]["apply"], "ngat": any(d["da_ngat"] for d in ds)}


def rms(d: Dict[str, Any], kenh: str) -> np.ndarray:
    x = d[kenh][1]; m = d["phat"] if kenh == "lech" else d["phat_k"]; x = x[m] if m.sum() > 20 else x       # chỉ tính lúc đang phát quỹ đạo, nếu có
    with np.errstate(invalid="ignore"):
        return np.sqrt(np.mean(x ** 2, axis=0))


class TrangLQR:
    def __init__(self, ud: Any, cha: tk.Widget) -> None:
        self.ud, self.cha = ud, cha; self.kenh, self.luoi, self.log = "con", False, None                 # log: dữ liệu một lần chạy đã ghi, None = trực tiếp
        self.doc = tk.BooleanVar(master=cha, value=True); self._dq: Optional[np.ndarray] = None; self._ve_khoa: Any = None; self._hs: Dict[str, Sequence[str]] = {}
        s = ttk.Style(cha); s.configure("LQR.TFrame", background=NEN); s.configure("LQR.TCombobox", fieldbackground=THE, background=MAT); s.map("LQR.TCombobox", fieldbackground=[("readonly", THE)], selectbackground=[("readonly", THE)], selectforeground=[("readonly", CHU)])
        goc = tk.Frame(cha, bg=NEN); goc.pack(fill=tk.BOTH, expand=True); goc.columnconfigure(0, weight=38, uniform="t"); goc.columnconfigure(1, weight=62, uniform="t"); goc.rowconfigure(1, weight=1)
        self._the_dieu_khien(self._the(goc, "ĐIỀU KHIỂN & THÔNG SỐ LQR", 0, 0, padx=(6, 6), pady=6)); self._the_giam_sat(self._the(goc, "GIÁM SÁT LQR THỜI GIAN THỰC (6 KHỚP K1..K6)", 0, 1, padx=(0, 6), pady=6))
        self._the_do_thi(self._the(goc, "ĐỒ THỊ LQR THỜI GIAN THỰC (6 KHỚP)", 1, 0, columnspan=2, padx=6, pady=(0, 6)))
        self._mau_doc(); self._hien_thong_so(); self._ve(True); ud._hen("trang_lqr", NHIP_MS, self._nhip)

    # ---------------------------------------------------------------- mảnh dùng chung
    def _the(self, cha: tk.Widget, ten: str, r: int, c: int, **g: Any) -> tk.Frame:
        v = tk.Frame(cha, bg=THE, highlightthickness=1, highlightbackground=VIEN, highlightcolor=VIEN); v.grid(row=r, column=c, sticky=tk.NSEW, **g)
        tk.Label(v, text=ten, bg=MAT, fg=CHU, font=FB, anchor=tk.W, padx=8, pady=4).pack(fill=tk.X); tk.Frame(v, bg=DAU, height=1).pack(fill=tk.X)
        t = tk.Frame(v, bg=THE, padx=7, pady=6); t.pack(fill=tk.BOTH, expand=True); return t

    def _nut(self, cha: tk.Widget, chu: str, lenh: Any, mau: str = MAT, fg: str = CHU2, font: Any = F, **kw: Any) -> tk.Button:
        return tk.Button(cha, text=chu, command=lenh, bg=mau, fg=fg, activebackground=DAU if mau == MAT else mau, activeforeground=fg, font=font, relief="flat", bd=0, highlightthickness=1, highlightbackground=VIEN if mau == MAT else mau, highlightcolor=VIEN, padx=9, pady=3, cursor="hand2", **kw)

    def _to(self, b: tk.Button, bat: bool, mau: str = DAM) -> None:
        b.configure(bg=mau if bat else MAT, fg="white" if bat else CHU2, activebackground=mau if bat else DAU, activeforeground="white" if bat else CHU2, highlightbackground=mau if bat else VIEN, font=FB if bat else F)

    # ---------------------------------------------------------------- thẻ trái
    def _the_dieu_khien(self, f: tk.Frame) -> None:
        r = tk.Frame(f, bg=THE); r.pack(fill=tk.X)
        self.nut_doc = self._nut(r, "", self._doi_doc); b = self._nut(r, "K, L và rung…", self.ud.on_mo_he_so)
        for i, x in enumerate((self.nut_doc, b)): r.columnconfigure(i, weight=1, uniform="n"); x.grid(row=0, column=i, sticky=tk.EW, padx=(0 if i == 0 else 5, 0))
        self.ud._add_tooltip(self.nut_doc, "Đọc số liệu STM32 gửi về và vẽ 4 lần mỗi giây. Chỉ đọc, không gửi lệnh.")
        self.ud._add_tooltip(b, "Đổi trọng số để tính lại K, L, xem rung trước và sau trên log thật, rồi ghi vào firmware. K, L nằm trong firmware nên phải nạp lại STM32 mới có hiệu lực.")
        r = tk.Frame(f, bg=THE); r.pack(fill=tk.X, pady=(8, 0)); tk.Label(r, text="Thông số:", bg=THE, fg=CHU2, font=FN).pack(side=tk.LEFT)
        self.ts = tk.StringVar(master=f, value=THONG_SO[0][1]); c = ttk.Combobox(r, textvariable=self.ts, values=[x[1] for x in THONG_SO], state="readonly", font=F, style="LQR.TCombobox"); c.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(6, 0)); c.bind("<<ComboboxSelected>>", lambda _e: self._hien_thong_so())
        g = tk.Frame(f, bg=THE); g.pack(fill=tk.X, pady=(6, 0)); self.o: List[tk.Label] = []
        for j in range(6):
            g.columnconfigure(j % 3, weight=1, uniform="k"); o = tk.Frame(g, bg=THE, highlightthickness=1, highlightbackground=VIEN); o.grid(row=j // 3, column=j % 3, sticky=tk.EW, padx=(0 if j % 3 == 0 else 5, 0), pady=(0, 4))
            tk.Label(o, text=f"K{j + 1}", bg=DAU, fg=CHU2, font=FB, width=4).pack(side=tk.LEFT); x = tk.Label(o, bg=THE, fg=CHU, font=F); x.pack(side=tk.LEFT, fill=tk.X, expand=True); self.o.append(x)
        self._nut(f, "■ DỪNG ROBOT", self.ud.on_rt_stop, mau=DO, fg="white", font=FB).pack(fill=tk.X, pady=(4, 0))

    def _mau_doc(self) -> None:
        self._to(self.nut_doc, self.doc.get(), XANH); self.nut_doc.configure(text="● Đọc 4 Hz" if self.doc.get() else "○ Đọc 4 Hz")

    def _doi_doc(self) -> None:
        self.doc.set(not self.doc.get()); self.log = None; self._mau_doc(); self._ve(True)

    def _hien_thong_so(self) -> None:
        k = next(a for a, b in THONG_SO if b == self.ts.get())
        if k not in self._hs:
            from ..d_lqr_lqg import lqg_phan_lech as G
            try:
                s = G.THAM_SO
                if k in ("L", "K", "gm"):
                    a = [G.khop(s, j) for j in range(6)]; v = [x["Kf"][0] if k == "L" else x["kd"] if k == "K" else G.du_tru(x)[0] for x in a]; self._hs[k] = [_so(float(x), 1 if k == "gm" else 4) for x in v]
                else:
                    self._hs[k] = [f"{float(x):g}".replace(".", ",") for x in s[k]]
            except Exception as exc:
                self.ud._log_exception("Không tính được thông số LQG", exc) if hasattr(self.ud, "_log_exception") else None; self._hs[k] = ["—"] * 6
        for o, v in zip(self.o, self._hs[k]): o.configure(text=v)

    # ---------------------------------------------------------------- thẻ phải
    def _the_giam_sat(self, f: tk.Frame) -> None:
        r = tk.Frame(f, bg=THE); r.pack(fill=tk.X); self.kpi: List[tk.Label] = []
        for i, t in enumerate(("CHẾ ĐỘ MCU", "BẢN LQG TRONG STM32", "RMS LỆCH ENCODER")):
            r.columnconfigure(i, weight=1, uniform="p"); o = tk.Frame(r, bg=MAT, highlightthickness=1, highlightbackground=VIEN, padx=8, pady=5); o.grid(row=0, column=i, sticky=tk.EW, padx=(0 if i == 0 else 5, 0))
            tk.Label(o, text=t, bg=MAT, fg=CHU2, font=FN, anchor=tk.W).pack(fill=tk.X); x = tk.Label(o, text="—", bg=MAT, fg=CHU, font=("Segoe UI", 11, "bold"), anchor=tk.W); x.pack(fill=tk.X); self.kpi.append(x)
        g = tk.Frame(f, bg=VIEN); g.pack(fill=tk.X, pady=(6, 0)); g.columnconfigure(0, weight=2); self.bang: List[List[tk.Label]] = []
        for j in range(7):
            if j: g.columnconfigure(j, weight=1, uniform="b")
            x = tk.Label(g, text="" if j == 0 else f"K{j}", bg=DAU, fg=CHU, font=FB, anchor=tk.W if j == 0 else tk.CENTER, padx=8, pady=2); x.grid(row=0, column=j, sticky=tk.NSEW, padx=(1 if j == 0 else 0, 1), pady=1)
            if j == 0: self.goc_bang = x
        for i, t in enumerate(("Lệch còn lại (xung)", "Khi chưa bù (xung)", "Xung bù LQG (xung)", "Góc bù LQG (°)", "Lệch encoder (°)")):
            nen = THE if i % 2 == 0 else MAT; tk.Label(g, text=t, bg=nen, fg=CHU2, font=FB, anchor=tk.W, padx=8, pady=2).grid(row=i + 1, column=0, sticky=tk.NSEW, padx=1, pady=(0, 1)); h = []
            for j in range(6): x = tk.Label(g, text="—", bg=nen, fg=CHU, font=F, width=7); x.grid(row=i + 1, column=j + 1, sticky=tk.NSEW, padx=(0, 1), pady=(0, 1)); h.append(x)
            self.bang.append(h)

    def _hien_so(self, d: Optional[Dict[str, Any]]) -> None:
        ud = self.ud; b = ud.bang_stm32 if ud._bang_stm32_dang_mo() else None; noi = b is not None and b.dang_ket_noi()
        if d is None:
            self.kpi[0].configure(text="Chưa có dữ liệu" if noi else "Chưa kết nối", fg=CHU); self.kpi[1].configure(text="—", fg=CHU); self.kpi[2].configure(text="—"); self.goc_bang.configure(text="Giá trị / Khớp")
            for h in self.bang:
                for x in h: x.configure(text="—")
            return
        ten = {0: "Chạy thường", 4: "LQG"}.get(d["mode"], DL.TEN_CHE_DO.get(d["mode"], str(d["mode"]))) + (", đang bù" if d["apply"] else ", chưa bù" if d["mode"] else "")
        self.kpi[0].configure(text="LQG đã tự ngắt" if d["ngat"] else ten, fg=DO if d["ngat"] else XANH if d["apply"] else CHU)
        self.kpi[1].configure(text=DL.TEN_BAN_LQG.get(d["ban"], "chờ robot chạy") if d["mode"] == 4 else "chưa bật LQG", fg=CAM if d["ban"] not in (None, DL.SO_HIEU_LQG) else CHU)
        self.goc_bang.configure(text="RMS cả lần chạy" if self.log else "Giá trị lúc này"); self.kpi[2].configure(text=_so(float(np.sqrt(np.mean(rms(d, "lech") ** 2))), 4) + "°" + (" (cả lần chạy)" if self.log else " (10 giây)"))
        for h, (k, *_), le in zip(self.bang, KENH, (2, 2, 1 if self.log else 0, 4, 4)):
            v = rms(d, k) if self.log else d[k][1][-1]
            for x, y in zip(h, v): x.configure(text=_so(float(y), le))

    # ---------------------------------------------------------------- đồ thị
    def _the_do_thi(self, f: tk.Frame) -> None:
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        from matplotlib.figure import Figure

        r = tk.Frame(f, bg=THE); r.pack(fill=tk.X, pady=(0, 5)); tk.Label(r, text="Kênh:", bg=THE, fg=CHU2, font=FN).pack(side=tk.LEFT, padx=(0, 5)); self.nk: Dict[str, tk.Button] = {}
        for k, t, *_ in KENH: b = self.nk[k] = self._nut(r, t, lambda k=k: self._doi_kenh(k)); b.pack(side=tk.LEFT, padx=(0, 3))
        tk.Frame(r, bg=VIEN, width=1, height=22).pack(side=tk.LEFT, padx=6); tk.Label(r, text="Bố cục:", bg=THE, fg=CHU2, font=FN).pack(side=tk.LEFT, padx=(0, 5))
        self.nb = [self._nut(r, t, lambda x=x: self._doi_luoi(x)) for t, x in (("Gộp 6 khớp", False), ("Lưới 2×3", True))]
        for b in self.nb: b.pack(side=tk.LEFT, padx=(0, 3))
        self._nut(r, "Phóng to ↗", self._phong_to).pack(side=tk.RIGHT); self.nut_log = self._nut(r, "Lần chạy gần nhất", self._doi_log); self.nut_log.pack(side=tk.RIGHT, padx=(0, 4)); self.dong = tk.Label(r, text="", bg=MAT, fg=CHU2, font=FN, padx=8, pady=3, highlightthickness=1, highlightbackground=DAU); self.dong.pack(side=tk.RIGHT, padx=(0, 6))
        self.fig = Figure(figsize=(8, 3), dpi=100, facecolor=THE); self.cv = FigureCanvasTkAgg(self.fig, master=f); w = self.cv.get_tk_widget(); w.configure(highlightthickness=1, highlightbackground=VIEN, highlightcolor=VIEN, bg=THE); w.pack(fill=tk.BOTH, expand=True); self._mau_do_thi()

    def _mau_do_thi(self) -> None:
        for k, b in self.nk.items(): self._to(b, k == self.kenh)
        for b, x in zip(self.nb, (False, True)): self._to(b, x == self.luoi)
        self._to(self.nut_log, self.log is not None)

    def _doi_kenh(self, k: str) -> None: self.kenh = k; self._mau_do_thi(); self._ve(True)
    def _doi_luoi(self, x: bool) -> None: self.luoi = x; self._mau_do_thi(); self._ve(True)

    def _doi_log(self) -> None:
        if self.log is not None: self.log = None
        else:
            ds = sorted(Path(DL.THU_MUC_LOG).glob("robot_*.jsonl"), key=lambda p: p.stat().st_mtime, reverse=True) if Path(DL.THU_MUC_LOG).is_dir() else []
            for p in ds[:5]:                                 # file mới nhất có thể trống vì vừa bấm dừng
                try: d = doc_khung(DL.doc_log(p)["tlm"], self._dq_do())
                except Exception: d = None
                if d is not None: self.log = {"ten": p.stem, **d}; break
            else: self.dong.configure(text="Chưa có lần chạy nào được ghi"); return
        self._mau_do_thi(); self._ve(True)

    def _dq_do(self) -> np.ndarray:
        if self._dq is None:
            from ..d_lqr_lqg.gains import DEFAULT_LQG_V461_HEADER, doc_he_so
            self._dq = np.degrees(np.asarray(doc_he_so(DEFAULT_LQG_V461_HEADER)["DQ_STEP"], float))
        return self._dq

    def du_lieu(self) -> Optional[Dict[str, Any]]:
        """Dữ liệu đang hiện: lần chạy đã ghi nếu người dùng chọn, không thì 10 giây gần nhất từ STM32."""
        if self.log is not None: return self.log
        k = getattr(self.ud.bang_stm32, "kenh", None) if self.ud._bang_stm32_dang_mo() else None
        return doc_khung(k.gan_day(), self._dq_do()) if self.doc.get() and k is not None and self.ud.bang_stm32.dang_ket_noi() else None

    def _ve_hinh(self, fig: Any, d: Optional[Dict[str, Any]]) -> None:
        fig.clear(); ten = next(x for x in KENH if x[0] == self.kenh); trai = lambda a: ([a.spines[s].set_visible(False) for s in ("top", "right")], [a.spines[s].set_color(VIEN) for s in ("left", "bottom")], a.tick_params(labelsize=8, colors=CHU2), a.grid(True, color=DAU, lw=.8, ls=":"))
        ax = fig.subplots(2, 3, sharex=True).ravel() if self.luoi else [fig.subplots()]; [trai(a) for a in ax]
        if d is None or not np.isfinite(d[self.kenh][1]).any():
            for a in ax: a.set_xlim(0, DAI_S); a.set_ylim(-1, 1); a.set_yticks([])
            loi = "Chưa có dữ liệu trực tiếp\nKết nối COM ở tab Điều khiển robot, hoặc bấm “Lần chạy gần nhất”" if d is None else "Kalman chỉ được báo khi STM32 đang chạy LQG"
            fig.text(.5, .5, loi, ha="center", va="center", fontsize=10, color=CHU2, bbox=dict(boxstyle="round,pad=.5", fc=MAT, ec=VIEN)); fig.tight_layout(); return
        t, x = d[self.kenh]; b = max(1, len(t) // DIEM_VE); t = t - (t[0] if self.log else t[-1])
        if b > 1:                                            # gộp từng nhóm mẫu, giữ cả đỉnh trên và đỉnh dưới
            n = len(t) // b; y = x[:n * b].reshape(n, b, 6); t = np.repeat(t[:n * b:b], 2); x = np.stack([y.min(1), y.max(1)], 1).reshape(-1, 6)
        for j in range(6):
            if not np.isfinite(x[:, j]).any(): ax[j].text(.5, .5, "STM32 không gửi số này", transform=ax[j].transAxes, ha="center", fontsize=8, color=CHU2) if self.luoi else None; continue
            a = ax[j] if self.luoi else ax[0]; a.plot(t, x[:, j], color=MAU_KHOP[j], ls="-" if self.luoi else KIEU[j], lw=1.0, label=f"K{j + 1}")
        for j, a in enumerate(ax):
            a.set_xlim(t[0], t[-1]); a.margins(y=.08)
            if self.luoi: a.set_title(f"K{j + 1}", fontsize=9, loc="left", color=CHU)
            if not self.luoi or j >= 3: a.set_xlabel("Thời gian (s)" if self.log else "Thời gian so với lúc này (s)", fontsize=9, color=CHU2)
            if not self.luoi: a.set_ylabel(ten[2], fontsize=9, color=CHU2)
        if self.luoi: fig.supylabel(ten[2], fontsize=9, color=CHU2)                    # một nhãn chung, để hai hàng không chồng chữ
        else: ax[0].legend(loc="center left", bbox_to_anchor=(1.0, .5), frameon=False, fontsize=9)
        fig.tight_layout()

    def _ve(self, ep: bool = False) -> None:
        d = self.du_lieu(); self._hien_so(d); khoa = (id(self.log), self.kenh, self.luoi, d["lech"][0][-1] if d else None)
        if ep or khoa != self._ve_khoa:
            self._ve_khoa = khoa; self._ve_hinh(self.fig, d); self.cv.draw_idle(); self.dong.configure(text="Mẫu: 0" if d is None else f"{self.log['ten']}" if self.log else f"Mẫu: {len(d['lech'][0])}")

    def _phong_to(self) -> None:
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
        from matplotlib.figure import Figure

        w = tk.Toplevel(self.cha); w.title("Đồ thị LQR: " + next(x[1] for x in KENH if x[0] == self.kenh)); w.geometry("1200x700"); f = Figure(dpi=100, facecolor=THE); c = FigureCanvasTkAgg(f, master=w); NavigationToolbar2Tk(c, w); c.get_tk_widget().pack(fill=tk.BOTH, expand=True); self._ve_hinh(f, self.du_lieu()); c.draw()

    def _nhip(self) -> None:
        try:
            if self.ud.notebook.select() == str(self.cha):
                if self.log is None: self._ve()
        except tk.TclError:
            return
        finally:
            self.ud._hen("trang_lqr", NHIP_MS, self._nhip)
