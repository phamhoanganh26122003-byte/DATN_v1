"""Xử lý trực tiếp trên video: 12 bước chạy như thường, cùng lúc kết quả được vẽ lên chính video đó.

Trong lúc bước 1 đến 3 đọc video, cửa sổ hiện khung hình đang đọc, tem nhận được và trục bút vừa đo. Xong bước 12, cửa sổ phát lại video với đủ các lớp vẽ;
kéo thanh trượt để tới khung hình cần xem, bấm vào từng ô để bật tắt từng lớp.
Lần chạy ghi vào ket_qua/_dang_chay, xong mới thay kết quả cũ của chữ đó. Ngoài file của 12 bước còn có 00_video_da_xu_ly.mp4, 12_truc_but.json và
05_bon_diem_tren_but.csv (tâm đáy khối mã, cổ bút, tâm xoay, mũi bút ở từng khung hình, cùng hệ giấy)."""
from __future__ import annotations
import os
import queue
import shutil
import threading
import time
import traceback
from fractions import Fraction
from pathlib import Path
import cv2
import numpy as np
from ma_nguon.dung_chung import chuoi
from ma_nguon.dung_chung.chung import ghi_json, tam_viec, ten_tep, thu_muc_ra
from ma_nguon.xem_va_kiem.ve_tren_video import BEN, CAO, LOP, RONG, BangSong, Canh

TEN_VIDEO_RA = "00_video_da_xu_ly.mp4"


# ---------------------------------------------------------------- chạy 12 bước, đưa hình ra ngoài trong lúc chạy
class Chay:
    """Chạy các bước ở luồng riêng. `dua(ảnh)` nhận khung cảnh mới; chỉ đọc ảnh và số đo đi ngang qua, không sửa gì nên kết quả giống hệt chạy không có cửa sổ."""

    def __init__(self, video: Path, chu: str, dua, luu_video: bool, tren_chu=print):
        self.video, self.chu, self.dua, self.luu, self.noi = video, chu, dua, luu_video, tren_chu
        self.bang = BangSong(chu, video.name, chuoi.TEN); self.b = 0; self.moc = 0.0; self.d = chuoi.DANG_CHAY / ten_tep(chu); self.canh = None; self.loi = None; self.xong = False

    def _nhip(self) -> bool:
        t = time.monotonic()
        if t - self.moc < 0.06:
            return False
        self.moc = t; return True

    def _gan(self):
        """Nghe khung hình bộ đọc video trả ra và tư thế bút vừa giải ở bước 2. Trả hàm gỡ."""
        from ma_nguon.giai_doan_1_do_tu_video.thu_vien.doc_video.doc_video import VideoLoader as VL
        from ma_nguon.giai_doan_1_do_tu_video.thu_vien.tu_the_but import do_the_but as vpt
        f0, o0 = VL.frames, vpt.overlay_frame; toi = self

        def frames(doi):
            for r in f0(doi):
                if toi.b != 2 and r.image is not None and toi._nhip():
                    try:
                        toi.dua(toi.bang.khung(r.image, f"Bước {toi.b}: đang đọc khung hình {r.frame_id}"))
                    except Exception:                                  # noqa: BLE001 - lỗi vẽ không được làm hỏng phép đo
                        pass
                yield r

        def tu_the(anh, row, corners, T, proc):
            try:
                uv = None
                if T is not None:
                    uv = cv2.projectPoints(np.array([[0, 0, 0.0], [0, 0, -54.0], [0, 0, -88.0]]) @ T[:3, :3].T + T[:3, 3], np.zeros(3), np.zeros(3), proc.K, proc.dist)[0].reshape(-1, 2)
                toi.dua(toi.bang.khung(anh, f"Bước 2: khung {row['frame_id']}, {len(corners)} tem, " + ("đã giải tư thế bút" if T is not None else "chưa giải được tư thế"), corners, uv))
            except Exception:                                          # noqa: BLE001
                pass
            return anh
        VL.frames, vpt.overlay_frame = frames, tu_the
        return lambda: (setattr(VL, "frames", f0), setattr(vpt, "overlay_frame", o0))

    def chay(self) -> None:
        go = None
        try:
            chuoi.bat_dau(self.chu); go = self._gan()
            for self.b in range(1, 13):
                self.dua(self.bang.buoc(self.b, "chay", "đang chạy")); ghi = []
                chuoi.mot_chu(self.chu, self.b, self.b, self.video, chuoi.DANG_CHAY, noi=ghi.append)
                s = " ".join(ghi).strip(); self.noi("  " + s); self.dua(self.bang.buoc(self.b, "xong", s.split("s  ", 1)[-1].split("  →")[0].strip()))
            go(); go = None
            from ma_nguon.xem_va_kiem.kiem_tam_xoay import kiem
            self.noi("  kiểm trục bút và tâm xoay: " + ", ".join(f"{k} {v}" for k, v in kiem(self.d, self.video).items() if k != "gioi_han"))
            from ma_nguon.xem_va_kiem import ve_tung_buoc
            ve_tung_buoc.ve(self.d, self.chu); self.canh = Canh(self.d, self.chu); self.canh.ghi_diem(self.d / "05_bon_diem_tren_but.csv")
            if self.luu:
                self.noi(f"  Vẽ lên video: {xuat_video(self.canh, self.video, self.d / TEN_VIDEO_RA, self.dua)}")
            self.d = chuoi.thay_ket_qua(self.chu)
            from ma_nguon.xem_va_kiem import gom_excel
            gom_excel.mot_chu(self.chu); gom_excel.danh_muc()
        except Exception as e:                                          # noqa: BLE001
            self.loi = f"Bước {self.b}: {e}"; self.noi("  LỖI " + self.loi); self.dua(self.bang.buoc(self.b, "loi", str(e)[:58])); ghi_json(self.d / "LOI.json", {"loi": self.loi, "chi_tiet": traceback.format_exc()})
        finally:
            if go:
                go()
            shutil.rmtree(tam_viec(self.d), ignore_errors=True); self.xong = True


def xuat_video(canh: Canh, video: Path, ra: Path, dua=None) -> str:
    """Vẽ mọi khung hình, giữ nguyên nhịp của video gốc. Ghi H.264."""
    import av
    tam = ra.with_suffix(".tam.mp4"); cap = cv2.VideoCapture(str(video)); nhip = Fraction(cap.get(cv2.CAP_PROP_FPS)).limit_denominator(1001); i, moc, t0 = 0, 0.0, time.time()
    with av.open(str(tam), "w") as o:
        s = o.add_stream("libx264", rate=nhip, options={"preset": "veryfast", "crf": "24"}); cd = s.codec_context; cd.width, cd.height, cd.pix_fmt = RONG + BEN, CAO, "yuv420p"
        while i < canh.n:
            co, anh = cap.read()
            if not co:
                break
            a = canh.ve(anh, i); [o.mux(p) for p in s.encode(av.VideoFrame.from_ndarray(a, format="bgr24"))]; i += 1
            if dua is not None and time.monotonic() - moc > 0.08:
                moc = time.monotonic(); dua(a)
        [o.mux(p) for p in s.encode()]
    cap.release(); os.replace(tam, ra)
    return f"{ra.name}, {i} khung hình, {ra.stat().st_size / 1e6:.1f} MB, {time.time() - t0:.0f} giây"


# ---------------------------------------------------------------- cửa sổ
class CuaSo:
    def __init__(self, video: Path, chu: str, luu: bool, chi_xem: bool):
        import tkinter as tk
        from PIL import ImageTk
        self.tk, self.ImageTk = tk, ImageTk; self.g = g = tk.Tk(); g.title(f"Xử lý trực tiếp trên video: {video.name}, chữ {chu}"); w = min(RONG + BEN, g.winfo_screenwidth() - 40); self.k = min(1.0, w / (RONG + BEN), (g.winfo_screenheight() - 190) / CAO)
        self.o = tk.Label(g, bd=0); self.o.pack(); self.hang = queue.Queue(maxsize=1); self.video, self.canh, self.cap, self.i, self.phat, self.anh = video, None, None, -1, False, None
        h = tk.Frame(g); h.pack(fill="x", padx=8, pady=4); self.nut = tk.Button(h, text="Phát", width=8, command=self.bam, state="disabled"); self.nut.pack(side="left"); self.keo = tk.Scale(h, from_=0, to=1, orient="horizontal", showvalue=False, command=self.toi, state="disabled"); self.keo.pack(side="left", fill="x", expand=True, padx=8)
        h = tk.Frame(g); h.pack(fill="x", padx=8, pady=(0, 6)); self.lop = {}
        for m, t in LOP.items():
            v = self.lop[m] = tk.BooleanVar(value=True); tk.Checkbutton(h, text=t, variable=v, command=lambda: self.hien(self.i, True)).pack(side="left")
        g.bind("<space>", lambda e: self.bam()); g.bind("<Left>", lambda e: self.hien(self.i - 1)); g.bind("<Right>", lambda e: self.hien(self.i + 1)); g.protocol("WM_DELETE_WINDOW", self.dong)
        self.viec = Chay(video, chu, self.dua, luu)
        if chi_xem:
            self.viec.canh = Canh(thu_muc_ra(chu), chu); self.viec.xong = True
        else:
            threading.Thread(target=self.viec.chay, daemon=True).start()
        self.nhin()

    def dua(self, a) -> None:
        try:
            self.hang.get_nowait()
        except queue.Empty:
            pass
        self.hang.put(a)

    def in_ra(self, a) -> None:
        from PIL import Image
        if self.k < 1:
            a = cv2.resize(a, None, fx=self.k, fy=self.k, interpolation=cv2.INTER_AREA)
        self.anh = self.ImageTk.PhotoImage(Image.fromarray(a[:, :, ::-1])); self.o.configure(image=self.anh)

    def nhin(self) -> None:
        try:
            self.in_ra(self.hang.get_nowait())
        except queue.Empty:
            pass
        if self.viec.xong and self.canh is None and self.viec.canh is not None and self.hang.empty():
            self.canh = self.viec.canh; self.cap = cv2.VideoCapture(str(self.video)); self.keo.configure(to=self.canh.n - 1, state="normal"); self.nut.configure(state="normal"); self.hien(0); self.bam()
        self.g.after(30, self.nhin)

    def hien(self, i: int, lai: bool = False) -> None:
        if self.canh is None:
            return
        i = min(max(i, 0), self.canh.n - 1)
        if i != self.i + 1 or lai:
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, i)
        co, a = self.cap.read()
        if co:
            self.i = i; self.in_ra(self.canh.ve(a, i, [m for m, v in self.lop.items() if v.get()])); self.keo.set(i)

    def toi(self, x) -> None:
        if int(float(x)) != self.i:
            self.phat = False; self.nut.configure(text="Phát"); self.hien(int(float(x)))

    def bam(self) -> None:
        if self.canh is None:
            return
        self.phat = not self.phat; self.nut.configure(text="Dừng" if self.phat else "Phát")
        if self.phat:
            self.chay_tiep()

    def chay_tiep(self) -> None:
        if self.phat:
            t = time.monotonic(); self.hien(0 if self.i >= self.canh.n - 1 else self.i + 1); self.g.after(max(1, int(33 - 1000 * (time.monotonic() - t))), self.chay_tiep)

    def dong(self) -> None:
        if not self.viec.xong:
            from tkinter import messagebox
            if not messagebox.askyesno("Đang chạy", "Các bước chưa xong. Đóng cửa sổ sẽ bỏ dở lần chạy này. Đóng?"):
                return
        self.phat = False; self.g.destroy()
