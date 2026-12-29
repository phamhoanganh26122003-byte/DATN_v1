"""Xử lý ảnh: từ video viết chữ ra dữ liệu cho tool điều khiển robot. Mọi việc đều chạy từ file này (hoặc bấm đúp CHAY.cmd).

    python chay.py D:\\quay\\A.MP4 A      video mới: 12 bước, vẽ kết quả lên chính video trong lúc chạy
    python chay.py video L              như trên, dùng video gốc của chữ L có trên máy
    python chay.py video T NẶNG         nhiều chữ hoặc cả 34 (video het): chạy lần lượt, không mở cửa sổ
    python chay.py xem L                mở lại video đã xử lý
    python chay.py A Ư HỎI              tính lại bước 4 tới 12 từ số đo đang có, khoảng 5 giây mỗi chữ
    python chay.py het                  như trên, cả 34 chữ và dấu
    python chay.py A --tu 7 --den 9     chỉ chạy lại vài bước
    python chay.py sua K                sửa thứ tự nét bằng chuột, lưu xong tự chạy tiếp bước 7 tới 12
    python chay.py nap                  đưa các chữ ĐẠT vào tool, hỏi lại trước khi ghi
    python chay.py kiem                 xem máy đã đủ thư viện, video, ổ đĩa chưa; không ghi gì

Đầu vào: 0_du_lieu_vao. Kết quả: ket_qua/<chữ>/. Code từng bước: ma_nguon/. Chi tiết: README.md"""
from __future__ import annotations
import argparse
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

os.environ.setdefault("MPLBACKEND", "Agg")
for _k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):       # một luồng: chạy lại trên cùng máy ra đúng từng số
    os.environ.setdefault(_k, "1")
GOC = Path(__file__).resolve().parent
sys.path.insert(0, str(GOC))


def chi_duong_tcl() -> None:
    """Python 3.13.0 trên Windows chạy trong .venv không tìm thấy init.tcl nên không mở được cửa sổ (cpython #125235): chỉ thẳng vào Python gốc."""
    if sys.platform != "win32" or sys.prefix == sys.base_prefix:
        return
    for bien, mau, tep in (("TCL_LIBRARY", "tcl[0-9]*.[0-9]*", "init.tcl"), ("TK_LIBRARY", "tk[0-9]*.[0-9]*", "tk.tcl")):
        if not os.environ.get(bien):
            for d in sorted((Path(sys.base_prefix) / "tcl").glob(mau)):
                if (d / tep).is_file():
                    os.environ[bien] = str(d); break


chi_duong_tcl()
try:
    from ma_nguon.dung_chung import chuoi
    from ma_nguon.dung_chung.chung import CHU, KET_QUA, chuan, doc_csv, doc_json, tam_viec, ten_tep, thu_muc_ra
    from ma_nguon.dung_chung.tim_video import DUOI_VIDEO, liet_ke, tim, tim_het
except ImportError as e:
    raise SystemExit(f"Thiếu thư viện {e.name}. Hãy chạy qua file CHAY.cmd để dùng Python của tool.")

GHI_TAM_MB, GIU_MB, PHUT = 55, 1.8, 5       # một video: ghi tạm rồi xóa, giữ lại, thời gian (đo khi chạy 34 video ngày 26/12/2026, máy 2 nhân)
VIEC = {"video": "video", "xem": "xem", "sua": "sua", "sửa": "sua", "nap": "nap", "nạp": "nap", "kiem": "kiem", "kiểm": "kiem", "mo": "mo", "mở": "mo"}
HET = ("het", "hết")


def hoi(cau: str) -> str:
    try:
        return input(cau).strip() if sys.stdin and sys.stdin.isatty() else ""
    except (EOFError, KeyboardInterrupt):
        return ""


def thuc_don() -> list[str]:
    print("XỬ LÝ ẢNH. Kéo file video thả vào đây rồi nhấn Enter, hoặc gõ một trong các dòng sau:\n"
          "    video L      chạy từ video gốc chữ L, vẽ kết quả lên video, 3 tới 5 phút\n    xem L        mở lại video chữ L đã xử lý\n    A            tính lại chữ A từ số đo đang có, 5 giây   (nhiều chữ: A Ư HỎI ; cả 34: het)\n"
          "    sua K        sửa thứ tự nét chữ K bằng chuột\n    nap          đưa các chữ ĐẠT vào tool\n    kiem         xem máy đã đủ video, thư viện, ổ đĩa chưa")
    x = hoi("> "); f = x.strip('"').strip()
    return [f] if Path(f).suffix.lower() in DUOI_VIDEO else x.split()


def doc_chu(ds: list[str]) -> list[str]:
    ds = CHU if len(ds) == 1 and ds[0].lower() in HET else [chuan(c) for c in ds]; la = [c for c in ds if c not in CHU]
    if la:
        raise SystemExit(f"Không có chữ {', '.join(la)}. Các chữ có: {' '.join(CHU)}")
    return ds


# ---------------------------------------------------------------- kiểm máy
def du_thu_vien() -> None:
    thieu = []
    for t, goi in (("scipy", "scipy"), ("openpyxl", "openpyxl"), ("matplotlib", "matplotlib"), ("PIL", "pillow"), ("av", "av")):
        try:
            __import__(t)
        except ImportError:
            thieu.append(goi)
    if not thieu:
        return
    lenh = [sys.executable, "-m", "pip", "install", *thieu]; print(f"Thiếu thư viện: {', '.join(thieu)} (av dùng để đọc video, khoảng 30 MB). Lệnh cài:\n    " + " ".join(f'"{x}"' if " " in x else x for x in lenh))
    if hoi("Gõ C rồi nhấn Enter để cài ngay, phím khác để thôi: ").upper() != "C" or subprocess.run(lenh).returncode:
        raise SystemExit("Chưa cài đủ thư viện nên chưa chạy.")


def du_dia() -> None:
    trong = shutil.disk_usage(GOC).free / 1e6
    if trong < 2000:
        raise SystemExit(f"Ổ đĩa chỉ còn {trong:.0f} MB. Cần tối thiểu 2000 MB.")


def kiem_may() -> int:
    du_thu_vien(); du_dia(); k = liet_ke(False); print("Đủ thư viện, đủ chỗ trên ổ đĩa. Chưa ghi gì."); return k


# ---------------------------------------------------------------- từ video
def dung_video(v: Path) -> None:
    if not v.is_file():
        raise SystemExit(f"Không thấy video {v}")
    with open(v, "rb") as f:
        if v.suffix.lower() == ".mp4" and b"ftyp" not in f.read(16):
            raise SystemExit(f"{v} không phải video MP4." if not v.is_file() or v.stat().st_size > 1000 else
                             f"{v} mới là địa chỉ của video (Git LFS), chưa phải video: Download ZIP không kèm video. Mở file đó trên trang GitHub rồi bấm Download, hoặc lấy cả repo bằng GitHub Desktop.")


def cho_thay(chu: str, video: Path, dong_y: bool) -> bool:
    """Chữ đang có kết quả của một video khác thì hỏi trước khi thay."""
    f = KET_QUA / ten_tep(chu) / "01_video.json"; cu = doc_json(f)["ten"] if f.is_file() else ""
    if not cu or cu == video.name or dong_y:
        return True
    return hoi(f"Chữ {chu} đang có kết quả từ {cu}. Thay bằng kết quả từ {video.name}? Dữ liệu trong tool chưa đổi. Gõ C để thay: ").upper() == "C"


def mot_video(chu: str, video: Path, a) -> int:
    from ma_nguon.xem_va_kiem.cua_so_video import Chay, CuaSo
    du_thu_vien(); du_dia(); dung_video(video)
    if not cho_thay(chu, video, a.dong_y):
        print("Chưa chạy, giữ kết quả cũ."); return 0
    print(f"Chữ {chu}, video {video.name}. Kết quả: {KET_QUA / ten_tep(chu)}", flush=True)
    if a.khong_cua_so:
        v = Chay(video, chu, lambda x: None, not a.khong_luu_video); v.chay()
    else:
        c = CuaSo(video, chu, not a.khong_luu_video, False); c.g.mainloop(); v = c.viec
    if v.loi or not v.xong:
        return 1
    moi_nap([chu]); return 0


def moi_nap(ds: list[str]) -> None:
    """Xong thì mời đưa luôn vào tool. Chạy từ chương trình khác (không có bàn phím) thì bỏ qua."""
    if ds and sys.stdin and sys.stdin.isatty():
        print(); nap(ds, False)


def nhuong_may() -> None:
    """Chạy ở mức ưu tiên thấp để tool điều khiển robot không bị khựng."""
    try:
        if os.name == "nt":
            import ctypes
            k = ctypes.windll.kernel32; k.GetCurrentProcess.restype = ctypes.c_void_p; k.SetPriorityClass.argtypes = [ctypes.c_void_p, ctypes.c_uint32]; k.SetPriorityClass(k.GetCurrentProcess(), 0x4000)
        else:
            os.nice(5)
    except (OSError, AttributeError):
        pass


def xem(chu: str) -> int:
    from ma_nguon.xem_va_kiem.cua_so_video import CuaSo
    d = KET_QUA / ten_tep(chu)
    if not (d / "06_thu_tu_net.json").is_file():
        raise SystemExit(f"Chữ {chu} chưa có kết quả. Chạy trước:  video {chu}")
    f = d / "01_video.json"; v = Path(__file__).resolve().parents[1] / doc_json(f)["video"] if f.is_file() else Path("-")      # đường dẫn tính từ repo; ghi đủ ổ đĩa thì giữ nguyên
    CuaSo(v if v.is_file() else tim(chu), chu, False, True).g.mainloop(); return 0


def khac_so_do_cu(moi: Path, cu: Path) -> str:
    """Tư thế bút vừa đo so với số đo đang có: khác nhau nhiều nhất bao nhiêu."""
    import numpy as np
    from scipy.spatial.transform import Rotation
    if not (cu / "02_tu_the_but.csv").is_file():
        return ""
    A, B = doc_csv(moi / "02_tu_the_but.csv"), doc_csv(cu / "02_tu_the_but.csv")
    if len(A["khung"]) != len(B["khung"]):
        return "; khác số khung hình so với lần đo trước"
    k = np.flatnonzero((A["do_duoc"] > 0.5) & (B["do_duoc"] > 0.5)); q = lambda P: Rotation.from_quat(np.column_stack([P[x][k] for x in ("qx", "qy", "qz", "qw")]))
    return f"; khác lần đo trước nhiều nhất {max(np.abs(A[x][k] - B[x][k]).max() for x in ('x_mm', 'y_mm', 'z_mm')):.4f} mm, {np.degrees((q(A).inv() * q(B)).magnitude()).max():.4f} độ"


def nhieu_video(ds: list[str], a) -> int:
    """Chạy lần lượt, không mở cửa sổ. Tắt máy giữa chừng thì lần sau gõ lại đúng lệnh cũ: chữ đã xong được bỏ qua."""
    from ma_nguon.xem_va_kiem import gom_excel, ve_tung_buoc
    from ma_nguon.xem_va_kiem.kiem_tam_xoay import kiem
    du_thu_vien(); du_dia(); V = tim_het(); mat = [c for c in ds if V.get(c) is None]
    if mat:
        raise SystemExit(f"Không thấy video gốc của: {' '.join(mat)}. Xem 0_du_lieu_vao/DOC_TRUOC.md.")
    for c in ds:
        dung_video(V[c])
    f = KET_QUA / "_dang_chay_nhieu_video.txt"; xong = set(f.read_text("utf-8").split()) if f.is_file() else set(); con = [c for c in ds if c not in xong] or ds
    print(f"Sẽ chạy {len(con)} chữ" + (f", bỏ qua {len(ds) - len(con)} chữ đã xong ở lần trước" if len(con) < len(ds) else "") + f". Ghi tạm rồi xóa khoảng {GHI_TAM_MB * len(con)} MB, giữ lại khoảng {GIU_MB * len(con):.0f} MB ở {KET_QUA}. Thời gian khoảng {PHUT * len(con)} phút.")
    if not a.dong_y and hoi("Gõ CHAY rồi nhấn Enter để bắt đầu, phím khác để thôi: ").upper() not in ("CHAY", "CHẠY"):
        print("Chưa chạy, chưa ghi gì."); return 0
    loi = []; xong = xong if len(con) < len(ds) else set()
    for i, c in enumerate(con, 1):
        print(f"[{i}/{len(con)}] Chữ {c}  ({V[c].name})", flush=True); t = time.time()
        try:
            d = chuoi.bat_dau(c); kq = chuoi.mot_chu(c, 1, 12, V[c], chuoi.DANG_CHAY, 0, lambda s: print("   " + s[:150], flush=True)); x = kiem(d, V[c]); ve_tung_buoc.ve(d, c)
            from ma_nguon.xem_va_kiem.ve_tren_video import Canh
            Canh(d, c).ghi_diem(d / "05_bon_diem_tren_but.csv"); khac = khac_so_do_cu(d, KET_QUA / ten_tep(c)); chuoi.thay_ket_qua(c); gom_excel.mot_chu(c); xong.add(c); f.write_text(" ".join(sorted(xong)), "utf-8")
            print(f"   {kq['ket_luan']}; trục bút lệch {x.get('goc_truc_do')} độ, {x.get('lech_can_mm')} mm{khac}; {time.time() - t:.0f} giây", flush=True)
            if kq["ket_luan"] != "ĐẠT" or x["ket_luan"] != "ĐẠT":
                loi.append(c)
        except Exception as e:                                                  # noqa: BLE001 - báo từng chữ, chạy tiếp chữ sau
            loi.append(c); print(f"   LỖI: {e}", flush=True); shutil.rmtree(tam_viec(chuoi.DANG_CHAY / ten_tep(c)), ignore_errors=True)
    f.unlink(missing_ok=True) if not loi else None
    print(f"Bảng tổng: {gom_excel.danh_muc()}" + (f"\nCần xem lại: {' '.join(loi)}" if loi else "") + "\nTool chưa đổi gì. Muốn dùng số mới: gõ  nap"); moi_nap([c for c in con if c not in loi]); return 1 if loi else 0


# ---------------------------------------------------------------- từ số đo đang có
def tinh_lai(ds: list[str], tu: int, den: int) -> int:
    from ma_nguon.xem_va_kiem import gom_excel, ve_tung_buoc
    loi, gon = [], len(ds) > 3
    for c in ds:
        print(f"Chữ {c}" + (": " if gon else ""), end="" if gon else "\n", flush=True); t = time.time()
        try:
            if tu <= 4 and not (KET_QUA / ten_tep(c) / "03_giay.png").is_file():
                raise FileNotFoundError(f"chưa có số đo từ video. Chạy trước:  video {c}")
            m = chuoi.dang_mo(KET_QUA / ten_tep(c))
            if m:
                raise PermissionError(f"file {m} đang mở. Hãy đóng Excel rồi chạy lại.")
            k = chuoi.mot_chu(c, tu, den, noi=(lambda *x: None) if gon else print)
            if den == 12:
                ve_tung_buoc.ve(thu_muc_ra(c), c); gom_excel.mot_chu(c)
            if gon:
                print(f"{time.time() - t:4.1f} s  " + (f"{k['ket_luan']}, viết {k['v_viet_trung_vi_mm_s']} mm/s, phủ mực {k['phu_muc_%']} %, tràn {k['tran_%']} %" if "ket_luan" in k else str(k)), flush=True)
            if k.get("ket_luan", "ĐẠT") != "ĐẠT":
                loi.append(c)
        except Exception as e:                                                  # noqa: BLE001 - báo từng chữ, chạy tiếp chữ sau
            loi.append(c); print(f"  LỖI: {e}", flush=True)
    if den == 12:
        gom_excel.danh_muc()
    print(f"Kết quả: {KET_QUA}" + (f"\nChưa đạt: {', '.join(loi)}" if loi else "")); return 1 if loi else 0


def sua_net(chu: str) -> int:
    from ma_nguon.giai_doan_2_tim_net.sua_thu_tu import mo_cua_so
    d = thu_muc_ra(chu); f = d / "06_thu_tu_net.json"
    if not (d / "04_muc.png").is_file():
        chuoi.mot_chu(chu, 4, 6)
    cu = f.stat().st_mtime_ns if f.is_file() else 0; mo_cua_so(d)[0].mainloop()
    if not f.is_file() or f.stat().st_mtime_ns == cu:
        print("Không lưu gì mới, giữ nguyên kết quả cũ."); return 0
    k = tinh_lai([chu], 7, 12)
    if not k:
        moi_nap([chu])
    return k


def nap(ds: list[str], dong_y: bool) -> int:
    """Chỉ nạp chữ qua hết mục kiểm của bước 12 và phép kiểm trục bút. Chữ khác trong tool giữ nguyên."""
    from ma_nguon.giai_doan_4_ra_robot import b10_du_lieu_tool as b10
    dat, chua = {}, []
    for c in ds or CHU:
        d = KET_QUA / ten_tep(c); f = [d / "12_kiem_tra.json", d / "12_truc_but.json"]
        if f[0].is_file():
            if all(doc_json(x)["ket_luan"] == "ĐẠT" for x in f if x.is_file()): dat[c] = d
            else: chua.append(c)
    if not dat:
        print("Chưa có chữ nào ĐẠT để nạp."); return 1
    print(f"Sẽ ghi {len(dat)} chữ vào dữ liệu của tool: {' '.join(dat)}" + (f"\nKhông nạp vì chưa đạt: {' '.join(chua)}" if chua else ""))
    if not dong_y and hoi("Gõ NAP rồi nhấn Enter để ghi, phím khác để thôi: ").upper() not in ("NAP", "NẠP"):
        print("Chưa ghi gì."); return 0
    print(f"Đã ghi {b10.nap_vao_tool(dat)}. Trong tool bấm  Tạo & xem  là dùng chữ mới, không phải mở lại."); return 0


def main() -> int:
    for s in (sys.stdout, sys.stderr):
        if hasattr(s, "reconfigure"):
            s.reconfigure(encoding="utf-8", errors="replace")
    nhuong_may(); p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("viec", nargs="*", metavar="việc, chữ hoặc file video"); p.add_argument("--tu", type=int, default=4, choices=range(4, 13), metavar="4..12", help="bước bắt đầu"); p.add_argument("--den", type=int, default=12, choices=range(4, 13), metavar="4..12", help="bước cuối")
    p.add_argument("--khong-cua-so", action="store_true", help="chạy video mà không mở cửa sổ"); p.add_argument("--khong-luu-video", action="store_true", help="không ghi 00_video_da_xu_ly.mp4"); p.add_argument("--dong-y", action="store_true", help="không hỏi lại")
    a = p.parse_args(); x = a.viec or thuc_don()
    if not x:
        p.print_help(); return 0
    phim = [i for i in x if Path(i).suffix.lower() in DUOI_VIDEO]
    if phim:                                                                    # kéo thả video, hoặc gõ đường dẫn kèm chữ
        chu = [i for i in x if i not in phim]; chu = chu[0] if chu else hoi(f"Video {Path(phim[0]).name} viết chữ gì? ")
        if len(phim) > 1 or not chu:
            raise SystemExit("Mỗi lần một video, kèm chữ viết trong video. Ví dụ:  python chay.py A.MP4 A")
        return mot_video(doc_chu([chu])[0], Path(phim[0]), a)
    viec = VIEC.get(x[0].lower()) if len(x) > 1 or x[0].lower() in ("nap", "nạp", "kiem", "kiểm", "mo", "mở") else None
    if viec is None:
        return tinh_lai(doc_chu(x), a.tu, a.den)
    if viec == "kiem":
        return kiem_may()
    if viec == "mo":
        return liet_ke(True)
    if viec == "nap":
        return nap(doc_chu(x[1:]) if x[1:] else [], a.dong_y)
    ds = doc_chu(x[1:])
    if viec == "video":
        return mot_video(ds[0], tim(ds[0]), a) if len(ds) == 1 else nhieu_video(ds, a)
    return xem(ds[0]) if viec == "xem" else sua_net(ds[0])


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (FileNotFoundError, PermissionError) as e:
        raise SystemExit(str(e))
