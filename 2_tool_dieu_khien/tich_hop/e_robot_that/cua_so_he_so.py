"""Cửa sổ "K, L và rung": đổi các số sinh ra K (LQR) và L (Kalman), xem rung đầu bút trước và sau LQG, dò từng số, ghi vào firmware.

Cả 6 khớp chạy LQG (C116). Số nào không ảnh hưởng tới K, L thì không có ở đây.
Rung tính từ encoder ghi trong log robot thật (rung_sau_lqg.py); K, L và phép tính của STM32 ở d_lqr_lqg/lqg_phan_lech.py.
Không mở COM, không chạy robot, không nạp firmware: bấm Ghi chỉ sửa file lqg_phan_lech_he_so.h, robot đổi theo sau khi bạn bấm NẠP."""
from __future__ import annotations

import json
import queue
import threading
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk
from typing import Any, Callable, Dict, List, Optional, Tuple

import numpy as np

from ..d_lqr_lqg import lqg_phan_lech as G
from . import rung_sau_lqg as R

DO, XANH, XAM = "#B91C1C", "#15803D", "#4B5563"
MAU_TRUOC, MAU_DO, MAU_TINH = "#9CA3AF", "#15803D", "#1D4ED8"      # chưa bù; đo khi chạy LQG; tính với bộ đang thử
HANG = (  # khóa, đơn vị, giải thích
    ("Q", "", "LQR, phạt lệch. Lớn hơn: K lớn, sửa lệch nhanh hơn, dự trữ ổn định giảm."),
    ("R", "", "LQR, phạt đổi u. Lớn hơn: K nhỏ, êm và chắc hơn, giảm rung ít hơn. K chỉ phụ thuộc tỉ số Q/R nên dò R là đủ."),
    ("W", "xung/ms", "Kalman, lệch chậm (ma sát, tải) đổi nhanh chừng nào. Lớn hơn: L lớn, tin encoder hơn, dự trữ giảm."),
    ("W_v", "xung/ms²", "Kalman, tốc độ của lệch chậm đổi nhanh chừng nào. Để 0: Kalman chỉ ước lượng độ lệch. Lớn hơn: đoán trước được lệch đang tăng hay giảm, dự trữ giảm. Khớp 4 không có."),
    ("W_n", "xung/ms", "Kalman, rung riêng của động cơ quanh 110 Hz mạnh chừng nào. Lớn hơn: Kalman gạt phần rung nhanh ra khỏi u nhiều hơn, chắc hơn."),
    ("W_g", "xung/ms", "Kalman, gợn bước động cơ (chu kỳ 80 xung) đổi nhanh chừng nào. Chỉ khớp 4 có. Lớn hơn: học gợn nhanh hơn. Dự trữ ổn định không tính phần này nên tool chỉ cho tới 0,02."),
    ("V", "xung", "Kalman, sai số đọc encoder. Lớn hơn: L nhỏ, ít tin encoder."),
)
SO_LOG = 25                                                  # liệt kê chừng này lần chạy gần nhất


def _p(x: float, n: int = 1) -> str:
    return f"{x:.{n}f}".replace(".", ",")


def _doc_so(t: str) -> float:
    return float(str(t).strip().replace(",", "."))


def _so(x: float) -> str:
    return f"{float(x):g}".replace(".", ",")


def _meta(f: Path) -> Dict[str, Any]:
    try:
        with f.open(encoding="utf-8") as h:
            m = json.loads(h.readline())
        return m if isinstance(m, dict) else {}
    except (OSError, ValueError):
        return {}


def ten_log(m: Dict[str, Any], f: Path) -> str:
    """Ví dụ: 29/12 11:28  a, 60 mm  Chạy LQG"""
    t = str(m.get("bat_dau", "")); luc = f"{t[8:10]}/{t[5:7]} {t[11:16]}" if len(t) >= 16 else f.stem
    return f"{luc}   {m.get('chuoi') or 'Excel'}" + (f", {_so(m['co_chu_mm'])} mm" if m.get("co_chu_mm") else "") + ("   Chạy LQG" if m.get("che_do") == 4 else "   Chạy thường")


def chua_nap() -> bool:
    """Mã STM32 đã đổi sau lần biên dịch file nạp gần nhất: robot chưa thể chạy bộ đang nằm trong file .h."""
    from .nap_firmware import nguon_da_doi

    return nguon_da_doi()


def cac_log(thu_muc: Optional[Path] = None) -> List[Tuple[str, Path]]:
    """Các lần chạy gần nhất dùng được, mới nhất trước. Chỉ đọc dòng đầu mỗi file."""
    from .du_lieu_robot import THU_MUC_LOG

    ra: List[Tuple[str, Path]] = []
    for f in sorted(Path(thu_muc or THU_MUC_LOG).glob("robot_*.jsonl"), key=lambda x: x.name, reverse=True):
        if "TAY" in f.name or R.dung_duoc(f):
            continue
        ra.append((ten_log(_meta(f), f), f))
        if len(ra) >= SO_LOG:
            break
    return ra


def ban_cap(f: Path, ds: List[Tuple[str, Path]]) -> Optional[Path]:
    """Lần chạy LQG gần nhất của cùng chữ, cùng cỡ, để đặt số đo thật cạnh số tính. f đã là LQG thì chính nó."""
    m = _meta(f)
    if m.get("che_do") == 4:
        return f
    for _, x in ds:
        n = _meta(x)
        if n.get("che_do") == 4 and n.get("chuoi") and all(n.get(k) == m.get(k) for k in ("chuoi", "co_chu_mm", "d6_mm")):
            return x
    return None


class CuaSoKL(tk.Toplevel):
    def __init__(self, master: Any, ung_dung: Any = None) -> None:
        super().__init__(master)
        self.ud = ung_dung; self.title("K, L và rung đầu bút sau LQG"); self.geometry("1380x800"); self.minsize(1180, 680)
        self.ds: List[Tuple[str, Path]] = []; self.kho: Dict[Path, Dict[str, Any]] = {}; self._q: "queue.Queue[Any]" = queue.Queue(); self._ban = False; self._chon = ("R", G.KHOP[0])
        try:
            self.goc = G.doc_h(); loi = ""
        except (OSError, ValueError) as exc:
            self.goc = {k: tuple(v) for k, v in G.THAM_SO.items()}; loi = f"{exc}. Đang hiện bộ gốc 31/12."
        self._dung(); self.dat_bo(self.goc); self.cap_nhat_nguon()
        if loi:
            self._bao(loi, DO)
        self.after(80, self._bom)
        if self.ds:
            self.after(200, self.tinh)

    # ---------------------------------------------------------------- màn hình
    def _dung(self) -> None:
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        from matplotlib.figure import Figure

        tren = ttk.Frame(self, padding=(10, 8, 10, 4)); tren.pack(fill=tk.X)
        ttk.Label(tren, text="Lần chạy robot").pack(side=tk.LEFT)
        self.var_log = tk.StringVar(); self.cb_log = ttk.Combobox(tren, textvariable=self.var_log, width=46, state="readonly"); self.cb_log.pack(side=tk.LEFT, padx=6)
        self.cb_log.bind("<<ComboboxSelected>>", lambda _e: self.tinh())
        ttk.Button(tren, text="File khác…", command=self.chon_file).pack(side=tk.LEFT)
        self.lb_bao = tk.Label(self, text="", anchor=tk.W, justify=tk.LEFT, font=("Segoe UI", 10, "bold"), fg=XAM, padx=10, wraplength=1240); self.lb_bao.pack(fill=tk.X)
        than = ttk.Frame(self, padding=(10, 4, 10, 10)); than.pack(fill=tk.BOTH, expand=True)
        trai = ttk.Frame(than); trai.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 10)); phai = ttk.Frame(than); phai.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        f = ttk.LabelFrame(trai, text="Số đang thử", padding=8); f.pack(fill=tk.X)
        for c, t in enumerate(("", *(f"J{j + 1}" for j in G.KHOP), "")):
            ttk.Label(f, text=t, font=("Segoe UI", 9, "bold")).grid(row=0, column=c, padx=4, pady=(0, 4))
        self.o: Dict[Tuple[str, int], tk.StringVar] = {}; self.ent: Dict[Tuple[str, int], tk.Entry] = {}; dong = 1
        for nhom, ten in ((G.O_K, "Sinh ra K (LQR)"), (("W", "W_v", "W_n", "W_g", "V"), "Sinh ra L (Kalman)")):
            ttk.Label(f, text=ten, foreground="#1E3A5F", font=("Segoe UI", 9, "bold")).grid(row=dong, column=0, columnspan=2 + len(G.KHOP), sticky=tk.W, pady=(6, 2)); dong += 1
            for k, dv, tip in HANG:
                if k not in nhom:
                    continue
                lb = ttk.Label(f, text=k.replace("_", ""), font=("Cambria", 12, "italic")); lb.grid(row=dong, column=0, sticky=tk.E, padx=4); self._goi_y(lb, tip)
                for c, j in enumerate(G.KHOP):
                    if k == "W_g" and not G.THAM_SO["gon"][j] or k == "W_v" and G.THAM_SO["gon"][j]:
                        continue
                    v = self.o[k, j] = tk.StringVar(); e = self.ent[k, j] = tk.Entry(f, textvariable=v, width=7, justify=tk.RIGHT, relief=tk.SOLID, bd=1); e.grid(row=dong, column=1 + c, padx=2, pady=2)
                    e.bind("<FocusIn>", lambda _e, x=(k, j): self._chon_o(x)); e.bind("<Return>", lambda _e: self.tinh()); v.trace_add("write", lambda *_: self._ve_kl()); self._goi_y(e, tip)
                ttk.Label(f, text=dv, foreground=XAM).grid(row=dong, column=1 + len(G.KHOP), sticky=tk.W); dong += 1
        g = ttk.LabelFrame(trai, text="K, L tính ra", padding=8); g.pack(fill=tk.X, pady=8)
        self.lb_kl = tk.Label(g, justify=tk.LEFT, font=("Consolas", 8), anchor=tk.W, text=""); self.lb_kl.pack(fill=tk.X)
        self._goi_y(self.lb_kl, f"Dự trữ: phải tăng độ lợi lên chừng ấy lần thì vòng mới mất ổn định, tính cả khi động cơ có rung riêng 85–135 Hz và trễ thêm 1,5 ms; khớp 1 tính cả cánh tay lắc 3,5–6 Hz. "
                                 f"Dưới {_so(G.DU_TRU_MIN[0])} lần (khớp 3: {_so(G.DU_TRU_MIN[2])} lần) thì tool không cho ghi. Độ lợi ở 110 Hz càng nhỏ càng khó tự rung kiểu khớp 3 trước đây.")
        n = ttk.Frame(trai); n.pack(fill=tk.X)
        self.nut: List[ttk.Button] = []
        for i, (t, ham, tip) in enumerate((("Tính rung", self.tinh, "Tính rung đầu bút khi chạy bộ số trong các ô."),
                                           ("Dò ô đang chọn", self.do, "Bấm vào một ô rồi bấm nút này: tool thử 1/8 đến 8 lần giá trị đó, vẽ rung và dự trữ ổn định. Bấm vào một điểm trên đồ thị để lấy giá trị."),
                                           ("Về bộ trong mã STM32", self.ve_goc, "Bộ đang nằm trong lqg_phan_lech_he_so.h."),
                                           ("Về bộ C116 (mới nhất)", lambda: self.ve_bo(G.THAM_SO), "Khớp 1 tính cả cánh tay lắc 3,5–6 Hz, giảm phần lắc nhiều hơn C115."),
                                           ("Về bộ C115 (đã chạy êm)", lambda: self.ve_bo(G.C115), "Đã chạy êm trên robot 13:29 ngày 31/12. Các bộ C114, C112, C111 không còn ở đây vì chưa tính chỗ này: C114 đã làm tay lắc liên tục trên robot."))):
            b = ttk.Button(n, text=t, command=ham); b.grid(row=i // 2, column=i % 2, sticky=tk.EW, padx=2, pady=2); self._goi_y(b, tip); self.nut.append(b)
        n.columnconfigure((0, 1), weight=1)
        b = ttk.Button(trai, text="GHI VÀO FIRMWARE", command=self.ghi); b.pack(fill=tk.X, pady=(8, 0), ipady=4, padx=2); self.nut.append(b)
        self._goi_y(b, "Ghi K, L vào mã STM32 trên máy. Robot chỉ đổi sau khi bạn bấm NẠP ở 'Nạp firmware, chi tiết'; tool tự biên dịch lại lúc nạp.")
        tk.Label(trai, justify=tk.LEFT, anchor=tk.W, fg=XAM, wraplength=470, text="Khớp 1 và 5 chạy thêm phần khử gợn có sẵn trong firmware. Khớp 3 từng tự rung 118–121 Hz (29/12) nên phải giữ dự trữ ít nhất 4 lần. Nghe khớp nào kêu thì bấm STOP.").pack(fill=tk.X, pady=(8, 0))
        self.fig = Figure(figsize=(8.6, 6.4), dpi=96, facecolor="white", layout="constrained"); self.cv = FigureCanvasTkAgg(self.fig, master=phai); self.cv.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self.cv.mpl_connect("button_press_event", self._bam_do_thi); self._do: Optional[Tuple[str, int, List[Dict[str, Any]]]] = None

    def _goi_y(self, w: Any, t: str) -> None:
        if hasattr(self.ud, "_add_tooltip"):
            self.ud._add_tooltip(w, t)

    def _bao(self, t: str, mau: str = XAM) -> None:
        self.lb_bao.configure(text=t, fg=mau)

    def _chon_o(self, x: Tuple[str, int]) -> None:
        self._chon = x
        for k, e in self.ent.items():
            e.configure(bg="#FEF3C7" if k == x else "white")

    def dat_bo(self, ts: Dict[str, Any]) -> None:
        for (k, j), v in self.o.items():
            v.set(_so(ts[k][j]))
        self._ve_kl()

    def lay_bo(self) -> Dict[str, Tuple[float, ...]]:
        ts = {k: tuple(v) for k, v in self.goc.items()}
        for (k, j), v in self.o.items():
            try:
                x = _doc_so(v.get())
            except ValueError:
                raise ValueError(f"ô {k} khớp {j + 1} chưa phải số") from None
            ts = R.doi_bo(ts, j, k, x)
        return ts

    def _ve_kl(self) -> None:
        if len(self.o) < 11 or not hasattr(self, "lb_kl"):
            return
        try:
            ts = self.lay_bo(); d = []
            d.append("     K (d; v; u)               L (d; v; n; n')                   dự trữ  110 Hz")
            for j in G.KHOP:
                if not ts["bat"][j]:
                    d.append(f"J{j + 1}   không chạy LQG"); continue
                a = G.khop(ts, j); g, g110 = G.du_tru(a); K = "; ".join(_p(x, 3) for x in (a["kd"], a["kv"], a["ku"][0])); L = "; ".join(_p(x, 3) for x in a["Kf"])
                d.append(f"J{j + 1}   {K:<24}  {L:<32}  {_p(g):>5}   {_p(g110, 3)}")
            ly = G.kiem_bo(ts); self.lb_kl.configure(text="\n".join(d) + (f"\n{ly}" if ly else ""), fg=DO if ly else "#111827", wraplength=0)
        except Exception as exc:                           # noqa: BLE001 - đang gõ dở
            self.lb_kl.configure(text=str(exc), fg=DO)

    # ---------------------------------------------------------------- log
    def cap_nhat_nguon(self) -> None:
        cu = self._file(); self.ds = cac_log(); self.cb_log.configure(values=[t for t, _ in self.ds])
        if self.ds:
            i = next((i for i, (_, f) in enumerate(self.ds) if f == cu), 0); self.cb_log.current(i)
        else:
            self._bao("Chưa có lần chạy nào dùng được. Chạy một chữ (Chạy thường hoặc Chạy LQG) rồi mở lại cửa sổ này.")

    def _file(self) -> Optional[Path]:
        i = self.cb_log.current(); return self.ds[i][1] if 0 <= i < len(self.ds) else None

    def chon_file(self) -> None:
        from .du_lieu_robot import THU_MUC_LOG

        x = filedialog.askopenfilename(parent=self, title="Chọn file ghi của robot", initialdir=str(THU_MUC_LOG), filetypes=[("Dữ liệu robot", "*.jsonl")])
        if x:
            f = Path(x); ly = R.dung_duoc(f)
            if ly:
                self._bao(f"Không dùng được file này: {ly}.", DO); return
            self.ds = [(ten_log(_meta(f), f), f)] + [y for y in self.ds if y[1] != f]; self.cb_log.configure(values=[t for t, _ in self.ds]); self.cb_log.current(0); self.tinh()

    def _lay(self, f: Path) -> Dict[str, Any]:
        if f not in self.kho:
            while len(self.kho) > 3:
                self.kho.pop(next(iter(self.kho)))
            self.kho[f] = R.lay_log(f)
        return self.kho[f]

    # ---------------------------------------------------------------- việc nền
    def _robot_dang_chay(self) -> bool:
        b = getattr(self.ud, "bang_stm32", None)
        return b is not None and not getattr(b, "da_dong", False) and bool(b.dang_chay())

    def _viec(self, ten: str, ham: Callable[[], Any], xong: Callable[[Any], None]) -> None:
        if self._ban:
            return
        if self._robot_dang_chay():
            self._bao("Robot đang chạy: đợi xong rồi mới tính, để máy không khựng lúc gửi lệnh.", DO); return
        self._ban = True; self._bao(ten)
        for b in self.nut:
            b.configure(state="disabled")

        def chay() -> None:
            try:
                self._q.put((xong, ham(), None))
            except Exception as exc:                       # noqa: BLE001
                self._q.put((xong, None, exc))
        threading.Thread(target=chay, daemon=True).start()

    def _bom(self) -> None:
        try:
            while True:
                x = self._q.get_nowait()
                if isinstance(x, str):
                    self._bao(x); continue
                xong, kq, loi = x; self._ban = False
                for b in self.nut:
                    b.configure(state="normal")
                if loi is not None:
                    self._bao(f"Chưa tính được: {loi}.", DO)
                else:
                    xong(kq)
        except queue.Empty:
            pass
        if self.winfo_exists():
            self.after(80, self._bom)

    # ---------------------------------------------------------------- tính, dò
    def _chuan_bi(self) -> Optional[Tuple[Path, Dict[str, Any]]]:
        f = self._file()
        if f is None:
            self._bao("Chưa chọn lần chạy nào.", DO); return None
        try:
            ts = self.lay_bo(); ly = G.kiem_bo(ts)
        except ValueError as exc:
            ly = str(exc)
        if ly:
            self._bao(f"Chưa tính: {ly}.", DO); return None
        return f, ts

    def tinh(self) -> None:
        x = self._chuan_bi()
        if x is None:
            return
        f, ts = x; cap = ban_cap(f, self.ds)

        def ham() -> Dict[str, Any]:
            z = self._lay(f); r = {"z": z, "truoc": R.truoc(z), "sau": R.sau(z, ts), "do": None, "luc": ""}
            if z["lqg"]:
                r["do"] = R.do_that(z)
            elif cap is not None:                          # không có cặp dùng được thì thôi, phần chính vẫn hiện
                try:
                    y = self._lay(cap); r["do_cap"] = R.do_that(y); r["luc"] = y["luc"][11:16]
                except ValueError:
                    pass
            return r
        self._viec("Đang đọc log và tính rung…", ham, self._hien)

    def _hien(self, r: Dict[str, Any]) -> None:
        z, a, s = r["z"], r["truoc"], r["sau"]; do = r["do"]; g = lambda x: f"giảm {_p(100 * (1 - x / a['um']), 0)} %" if x <= a["um"] else f"tăng {_p(100 * (x / a['um'] - 1), 0)} %"
        tong = lambda r: float(np.sqrt(np.sum(np.square(r["lech_um"]))))
        c = f"Rung đầu bút lúc viết (RMS, 5–40 Hz): chưa bù {_p(a['um'])} µm" + (" (đo)" if not z["lqg"] else " (tính từ số đo)")
        c += f"; sau LQG với bộ đang thử {_p(s['um'])} µm (tính), {g(s['um'])}. Lệch chậm khỏi quỹ đạo, gộp 5 khớp: {_p(tong(a))} → {_p(tong(s))} µm"
        if do is not None:
            c += f". Robot đo được ở lần chạy này: {_p(do['um'])} µm"
        elif r.get("do_cap"):
            c += f". Lần chạy LQG cùng chữ lúc {r['luc']} đo được {_p(r['do_cap']['um'])} µm"
        if not z["lqg"]:
            c += ". Số tính chưa kể phần u tool cộng sẵn vào lịch"
        if s["tu_ngat"]:
            c += f". Khớp {', '.join(map(str, s['tu_ngat']))} TỰ NGẮT LQG: bộ này không dùng được"
        if chua_nap():
            c += ". CHÚ Ý: bộ vừa ghi chưa nạp vào robot"
        self._bao(c + ".", DO if s["tu_ngat"] else "#111827"); self._do = None; self._ve(z, a, s, do, r.get("do_cap"))

    def _ve(self, z: Dict[str, Any], a: Dict[str, Any], s: Dict[str, Any], do: Optional[Dict[str, Any]], cap: Optional[Dict[str, Any]]) -> None:
        fg = self.fig; fg.clear(); gs = fg.add_gridspec(3, 2, height_ratios=(1, 1, 0.95)); x1, x2, x3, x4 = (fg.add_subplot(g) for g in (gs[0, :], gs[1, :], gs[2, 0], gs[2, 1])); t = z["t"]; v = z["viet"]
        do_lon = lambda p: np.linalg.norm(p, axis=1); ten_a = "chưa bù, " + ("tính từ số đo" if z["lqg"] else "đo"); ds = [(a, MAU_TRUOC, ten_a, 0.9, "-"), (s, MAU_TINH, "sau LQG, tính với bộ đang thử", 0.9, "-")]
        if do is not None:
            ds.append((do, MAU_DO, "sau LQG, đo", 0.9, "--"))
        for r, m, n, lw, net in ds[:2]:
            x1.plot(t[::2], do_lon(r["p"])[::2], color=m, lw=0.7, label=n)
        x1.set_ylabel("độ lớn rung (µm)"); x1.set_xlim(t[0], t[-1]); x1.set_ylim(0, None); x1.set_title("Rung đầu bút cả bài (nền xám: lúc bút chạm giấy)", fontsize=9, loc="left")
        d = np.flatnonzero(np.diff(np.r_[0, v.astype(int), 0]))
        for i in range(0, len(d), 2):
            x1.axvspan(t[d[i]], t[min(d[i + 1], len(t) - 1)], color="#F3F4F6", zorder=0, lw=0)
        n = 800; cs = np.convolve(np.where(v, (a["p"] ** 2).sum(1), 0.0), np.ones(n), "valid"); i = int(np.argmax(cs)); w = slice(i, i + n); U = np.linalg.svd(a["p"][w] - a["p"][w].mean(0), full_matrices=False)[2][0]
        for r, m, nh, lw, net in ds:
            x2.plot(t[w], r["p"][w] @ U, color=m, lw=1.3, ls=net, label=nh)
        x2.set_xlim(t[w][0], t[w][-1]); x2.set_ylabel("rung (µm)"); x2.set_xlabel("giây", fontsize=8, labelpad=1); x2.set_title("0,8 giây rung mạnh nhất lúc chưa bù, theo phương rung chính", fontsize=9, loc="left"); x2.axhline(0, color="#D1D5DB", lw=0.6)
        cot = [(a, MAU_TRUOC, ten_a), (s, MAU_TINH, "sau LQG, tính")] + ([(do, MAU_DO, "sau LQG, đo")] if do is not None else [(cap, MAU_DO, "lần chạy LQG cùng chữ, đo")] if cap is not None else []); b = 0.8 / len(cot); k = np.arange(5)
        for ax, khoa, td in ((x3, "lech_um", "Lệch khỏi quỹ đạo do từng khớp (dưới 5 Hz)"), (x4, "tung_khop_um", "Rung nhanh do từng khớp (5–40 Hz)")):
            for i, (r, m, nh) in enumerate(cot):
                y = r[khoa][:5]; q = k + (i - (len(cot) - 1) / 2) * b; ax.bar(q, y, b * 0.92, color=m, label=nh, hatch=("", "", "//")[i], edgecolor="white", lw=0)
                for xx, yy in zip(q, y):
                    ax.text(xx, yy, _p(yy, 0 if yy >= 9.5 else 1), ha="center", va="bottom", fontsize=6.5)
            ax.set_xticks(k, [f"Khớp {q + 1}" for q in range(5)]); ax.set_ylim(0, (1.18 if ax is x3 else 1.55) * max(float(r[khoa][:5].max()) for r, *_ in cot)); ax.set_title(td, fontsize=9, loc="left")
        x3.set_ylabel("µm ở đầu bút")
        for x in (x1, x2, x3, x4):
            x.tick_params(labelsize=8); x.yaxis.label.set_size(8); x.spines[["top", "right"]].set_visible(False)
        x4.legend(fontsize=7, frameon=False, ncols=1, loc="upper right"); x2.legend(fontsize=8, frameon=False, ncols=3, loc="upper center", bbox_to_anchor=(0.5, -0.16)); self.cv.draw_idle()

    def do(self) -> None:
        x = self._chuan_bi()
        if x is None:
            return
        f, ts = x; k, j = self._chon

        def ham() -> Any:
            z = self._lay(f); return k, j, float(ts[k][j]), R.truoc(z)["um"], R.do_mot_so([z], ts, j, k, bao=lambda i, n: self._q.put(f"Đang dò {k} khớp {j + 1}: {i}/{n}…"))
        self._viec(f"Đang dò {k} khớp {j + 1}…", ham, self._hien_do)

    def _hien_do(self, r: Any) -> None:
        k, j, x0, um0, ds = r; ok = [d for d in ds if d["um"] is not None and not d["ly_do"]]; self._do = (k, j, ds)
        if not ok:
            self._bao("Không có giá trị nào dùng được trong khoảng vừa dò.", DO); return
        tot = min(ok, key=lambda d: d["um"]); nay = next((d for d in ok if abs(d["gia_tri"] / x0 - 1) < 1e-6), None); lech = (nay["um"] - tot["um"]) if nay else 0.0
        self._bao(f"Dò {k.replace('_', '')} khớp {j + 1}: thấp nhất {_p(tot['um'])} µm ở {_so(tot['gia_tri'])}" + (f"; đang để {_so(x0)} ra {_p(nay['um'])} µm" if nay else "")
                  + (". Chênh dưới 0,5 µm: đổi ô này gần như không giảm thêm rung" if nay and lech < 0.5 else "") + ". Bấm vào một điểm trên đồ thị để lấy giá trị đó.", "#111827")
        fg = self.fig; fg.clear(); x1, x2 = fg.subplots(2, 1, sharex=True); g = [d["gia_tri"] for d in ds]
        x1.plot([d["gia_tri"] for d in ok], [d["um"] for d in ok], "o-", color=MAU_TINH, lw=1.6); x1.axhline(um0, color=MAU_TRUOC, ls="--", lw=1.2)
        x1.annotate("chưa bù", (1, um0), xycoords=("axes fraction", "data"), xytext=(-4, 3), textcoords="offset points", ha="right", color="#6B7280", fontsize=8)
        for d in ok:
            x1.annotate(_p(d["um"]), (d["gia_tri"], d["um"]), xytext=(0, 7), textcoords="offset points", ha="center", fontsize=8)
        x1.set_ylim(0, 1.15 * max(um0, max(d["um"] for d in ok))); x1.set_ylabel("rung đầu bút sau LQG (µm, tính)", fontsize=9); x1.set_title(f"Dò {k.replace('_', '')} khớp {j + 1}, các ô khác giữ nguyên", fontsize=10, loc="left")
        x2.plot(g, [d["du_tru"] for d in ds], "s-", color="#B45309", lw=1.6); x2.axhspan(0, G.DU_TRU_MIN[j], color="#FEE2E2", zorder=0); x2.set_ylim(0, None); x2.set_ylabel("dự trữ ổn định (lần)", fontsize=9)
        x2.annotate("vùng đỏ: không cho ghi", (0.01, G.DU_TRU_MIN[j]), xycoords=("axes fraction", "data"), xytext=(0, -11), textcoords="offset points", color=DO, fontsize=8)
        x2.set_xscale("log"); x2.set_xticks(g, [_so(v) for v in g]); x2.minorticks_off(); x2.set_xlabel(f"{k.replace('_', '')} khớp {j + 1}", fontsize=9)
        for x in (x1, x2):
            x.axvline(x0, color="#111827", lw=0.8, ls=":"); x.spines[["top", "right"]].set_visible(False); x.tick_params(labelsize=8)
        self.cv.draw_idle()

    def _bam_do_thi(self, e: Any) -> None:
        if self._do is None or e.inaxes is None or e.xdata is None or self._ban:
            return
        k, j, ds = self._do; ok = [d for d in ds if not d["ly_do"]]
        if ok:
            d = min(ok, key=lambda d: abs(np.log(d["gia_tri"] / e.xdata))); self.o[k, j].set(_so(d["gia_tri"])); self._bao(f"Đã lấy {k} khớp {j + 1} = {_so(d['gia_tri'])}. Bấm Tính rung để xem, hoặc dò tiếp ô khác.")

    # ---------------------------------------------------------------- bộ số
    def ve_goc(self) -> None:
        try:
            self.goc = G.doc_h()
        except (OSError, ValueError) as exc:
            self._bao(str(exc), DO); return
        self.dat_bo(self.goc); self.tinh()

    def ve_bo(self, ts: Dict[str, Tuple[float, ...]]) -> None:
        self.goc = {k: tuple(v) for k, v in ts.items()}; self.dat_bo(self.goc); self.tinh()          # goc giữ cả các số không có ô, như vùng chết

    def ghi(self) -> None:
        try:
            ts = self.lay_bo(); ly = G.kiem_bo(ts)
        except ValueError as exc:
            ly = str(exc)
        if not ly and self._robot_dang_chay():
            ly = "robot đang chạy"
        if ly:
            self._bao(f"Chưa ghi: {ly}.", DO); return
        try:
            cu = G.doc_h()
        except (OSError, ValueError):
            cu = self.goc
        doi = [f"{k} khớp {j + 1}: {_so(cu[k][j])} → {_so(ts[k][j])}" for (k, j) in self.o if abs(ts[k][j] - cu[k][j]) > 1e-12]
        if doi and not messagebox.askyesno("Ghi K, L vào mã STM32", "Đổi trong lqg_phan_lech_he_so.h:\n\n" + "\n".join(doi) + "\n\nRobot vẫn chạy bộ cũ cho tới khi bạn nạp firmware. Ghi?", parent=self, default="no"):
            return
        try:
            moi = G.ghi_h(ts)
        except (OSError, ValueError) as exc:
            self._bao(f"Chưa ghi được: {exc}.", DO); return
        self.goc = ts; self._bao("Đã ghi. Mở 'Nạp firmware, chi tiết' rồi bấm NẠP: tool tự biên dịch và nạp, sau đó chạy lại chữ này để đo." if moi else "Mã STM32 đã đúng bộ này, không ghi lại.", XANH)
        if hasattr(self.ud, "_nap_kiem_file"):
            self.ud._nap_kiem_file()


def mo_cua_so(ud: Any) -> CuaSoKL:
    c = getattr(ud, "_cua_so_he_so", None)
    if c is not None and c.winfo_exists():
        c.lift(); c.cap_nhat_nguon(); return c
    ud._cua_so_he_so = c = CuaSoKL(ud.root, ud); return c


def main() -> int:
    """Mở riêng cửa sổ, không cần robot: python -m tich_hop.e_robot_that.cua_so_he_so"""
    r = tk.Tk(); r.withdraw(); c = CuaSoKL(r); c.protocol("WM_DELETE_WINDOW", r.destroy); r.mainloop(); return 0


if __name__ == "__main__":
    raise SystemExit(main())
