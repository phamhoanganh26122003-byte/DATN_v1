"""Chuỗi 12 bước. Mỗi bước là một file, chỉ đọc file của các bước trước và ghi file cho bước sau, tất cả trong ket_qua/<chữ>/.

    mot_chu("A", 4, 12)             tính lại bước 4 tới 12 từ số đo đang có trong ket_qua/A
    mot_chu("A", 1, 12, video, ra)  chạy từ video, ghi vào thư mục khác (dùng cho lần chạy mới, xong mới thay kết quả cũ)"""
import importlib
import os
import shutil
import time
from pathlib import Path
from ma_nguon.dung_chung.chung import KET_QUA, RA, doc_json, ghi_json, tam_viec, ten_tep, thu_muc_ra

BUOC = {1: "giai_doan_1_do_tu_video.b01_khung_hinh", 2: "giai_doan_1_do_tu_video.b02_tu_the_but", 3: "giai_doan_1_do_tu_video.b03_nan_giay",
        4: "giai_doan_2_tim_net.b04_tim_net", 5: "giai_doan_2_tim_net.b05_but_tren_giay", 6: "giai_doan_2_tim_net.b06_thu_tu_net",
        7: "giai_doan_3_don_gian.b07_don_gian_net", 8: "giai_doan_3_don_gian.b08_don_gian_goc", 9: "giai_doan_3_don_gian.b09_luc_an",
        10: "giai_doan_4_ra_robot.b10_du_lieu_tool", 11: "giai_doan_4_ra_robot.b11_quy_dao_robot", 12: "giai_doan_4_ra_robot.b12_kiem_tra"}
TEN = {1: "khung hình", 2: "tư thế bút", 3: "nắn giấy", 4: "mực, tim nét", 5: "bút trên giấy", 6: "thứ tự nét", 7: "đơn giản nét", 8: "đơn giản góc", 9: "lực ấn", 10: "dữ liệu tool", 11: "quỹ đạo robot", 12: "kiểm tra"}
DANG_CHAY = KET_QUA / "_dang_chay"          # lần chạy từ video ghi vào đây, xong bước 12 mới thay kết quả cũ


def mot_chu(chu: str, tu: int, den: int, video: Path | None = None, ra: Path | None = None, moi: int = 30, noi=print) -> dict:
    d = thu_muc_ra(chu, ra); kq = {}
    if tu > 3 and ra is not None and not (d / RA[2][0]).is_file():              # tính thử ở thư mục khác: lấy số đo bước 2 và 3 từ ket_qua
        for f in (*RA[2], *RA[3]):
            shutil.copyfile(KET_QUA / ten_tep(chu) / f, d / f)
    for b in range(tu, den + 1):
        t = time.time(); m = importlib.import_module("ma_nguon." + BUOC[b]); kq = m.chay(d, chu, video=video, moi=moi) if b == 1 else m.chay(d, chu)
        noi(f"  {b:2d}. {TEN[b]:14s} {time.time() - t:6.1f} s  " + ", ".join(f"{k} {v}" for k, v in kq.items()) + f"  → {RA[b][0]}")
        if b == 5 and tam_viec(d).is_dir():
            shutil.rmtree(tam_viec(d))                                          # khoảng 40 MB do bước 2 và 3 tạo ra
    return kq


def dang_mo(d: Path) -> str:
    """Tên file trong thư mục đang bị chương trình khác giữ (thường là Excel), không có thì trả chuỗi rỗng."""
    for x in d.glob("*") if d.is_dir() else ():
        if x.is_file():
            try:
                open(x, "r+b").close()
            except PermissionError:
                return x.name
    return ""


def bat_dau(chu: str) -> Path:
    """Thư mục trống cho một lần chạy từ video, kèm thứ tự nét người dùng đã sửa nếu có."""
    f = dang_mo(KET_QUA / ten_tep(chu))
    if f:
        raise PermissionError(f"File {f} của chữ {chu} đang mở. Hãy đóng Excel rồi chạy lại.")
    d = DANG_CHAY / ten_tep(chu); shutil.rmtree(d, ignore_errors=True); d.mkdir(parents=True); f = KET_QUA / ten_tep(chu) / "06_thu_tu_mau.json"
    if f.is_file():
        shutil.copyfile(f, d / f.name)
    return d


def thay_ket_qua(chu: str) -> Path:
    """Đưa lần chạy mới vào ket_qua/<chữ>. File cũ không có trong lần chạy mới thì bỏ, để thư mục không lẫn hai lần chạy."""
    moi, cu = DANG_CHAY / ten_tep(chu), thu_muc_ra(chu); f = dang_mo(cu)
    if f:
        raise PermissionError(f"File {f} của chữ {chu} đang mở nên chưa thay được kết quả cũ. Kết quả mới nằm ở {moi}. Hãy đóng Excel rồi chạy lại.")
    giu = {x.name for x in moi.iterdir()} | {"06_thu_tu_mau.json"}
    for x in list(cu.iterdir()):
        if x.name not in giu or x.is_dir():
            shutil.rmtree(x) if x.is_dir() else x.unlink()
    for x in moi.iterdir():
        os.replace(x, cu / x.name)
    moi.rmdir(); f = cu / "01_video.json"
    if f.is_file():                                                             # video nằm trong repo thì chỉ ghi đường dẫn tính từ repo, không ghi tên ổ đĩa và thư mục của máy này
        v = doc_json(f); goc = Path(__file__).resolve().parents[3]
        if Path(v["video"]).is_relative_to(goc):
            ghi_json(f, {**v, "video": Path(v["video"]).relative_to(goc).as_posix()})
    if not any(DANG_CHAY.iterdir()):
        DANG_CHAY.rmdir()
    return cu
