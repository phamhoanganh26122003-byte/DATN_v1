"""Tìm 34 video gốc trên máy: đúng dung lượng (byte) ghi trong 0_du_lieu_vao/thong_so_do/video_goc.csv thì nhận, không phụ thuộc tên thư mục.

Nơi tìm: 0_du_lieu_vao/video, 1_xu_ly_anh/du_lieu/data_input, E:/roll_p_y, repo DATN_v1 cạnh thư mục này hoặc trong Documents/GitHub.
Thêm nơi khác: ghi mỗi dòng một đường dẫn vào 0_du_lieu_vao/video/noi_co_video.txt."""
import csv
import os
import sys
from pathlib import Path
from ma_nguon.dung_chung.chung import DU_LIEU, THONG_SO, chuan

CON = Path("1_xu_ly_anh/du_lieu/data_input")
DUOI_VIDEO = (".mp4", ".mov", ".avi", ".mkv", ".m4v")


def danh_sach() -> dict:
    """{chữ: một dòng của video_goc.csv}"""
    return {chuan(r["chu"]): r for r in csv.DictReader(open(THONG_SO / "video_goc.csv", encoding="utf-8-sig"))}


def noi_tim() -> list[Path]:
    o = [DU_LIEU / "video"]; f = DU_LIEU / "video/noi_co_video.txt"
    if f.is_file():
        o += [Path(x.strip().strip('"')) for x in f.read_text("utf-8-sig").splitlines() if x.strip() and not x.lstrip().startswith("#")]
    o += [DU_LIEU.parent / CON, Path("E:/roll_p_y"), *(p / "DATN_v1" / CON for p in DU_LIEU.parents[1:]), Path.home() / "Documents/GitHub/DATN_v1" / CON]
    return [p for i, p in enumerate(o) if p not in o[:i] and p.is_dir()]


def tim_het() -> dict:
    """{chữ: đường dẫn hoặc None}"""
    can = {int(r["dung_luong_byte"]): c for c, r in danh_sach().items()}; ra = dict.fromkeys(can.values())
    for d in noi_tim():
        for f in (*d.glob("*.[mM][pP]4"), *d.glob("*/*.[mM][pP]4")):
            c = can.get(f.stat().st_size)
            if c and ra[c] is None:
                ra[c] = f
        if all(ra.values()):
            break
    return ra


def tim(chu: str) -> Path:
    p = tim_het().get(chuan(chu))
    if p is None:
        raise FileNotFoundError(f"Không thấy video gốc của chữ {chu} trên máy này. Chép video vào 0_du_lieu_vao/video, hoặc ghi thư mục có video vào 0_du_lieu_vao/video/noi_co_video.txt.")
    return p


def liet_ke(mo: bool) -> int:
    """In 34 video đang nằm ở đâu; mo = True thì mở thư mục đó bằng File Explorer."""
    v = tim_het(); co = [p for p in v.values() if p]
    for c, p in v.items():
        print(f"  {c:6s} {p or 'không thấy'}")
    print(f"Thấy {len(co)}/{len(v)} video.")
    if mo and co and sys.platform == "win32":
        os.startfile(co[0].parent)
    return 0 if len(co) == len(v) else 1
