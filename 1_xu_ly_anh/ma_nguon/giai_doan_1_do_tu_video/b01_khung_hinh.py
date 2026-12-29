"""BƯỚC 1: video → khung hình.

VÀO   video viết chữ (.MP4)
RA    01_khung_hinh.csv    khung, t_s, anh      mọi khung hình kèm mốc thời gian gốc của video; cột anh có tên file nếu khung đó được lưu ảnh
      01_khung_hinh/       ảnh .jpg, mỗi giây một ảnh (30 khung) để xem và đối chiếu; các bước sau đọc thẳng video"""
import sys
from pathlib import Path
import cv2
from ma_nguon.dung_chung.chung import ghi_anh, ghi_csv, ghi_json


def chay(d: Path, chu: str = "", video: Path | None = None, moi: int = 30) -> dict:
    if video is None:
        raise ValueError("Bước 1 cần video:  python chay.py duong_dan.MP4 A")
    try:
        from ma_nguon.giai_doan_1_do_tu_video.thu_vien.doc_video.doc_video import VideoLoader
    except ModuleNotFoundError as e:
        raise RuntimeError(f"Thiếu thư viện {e.name} để đọc video (khoảng 30 MB). Cài một lần bằng lệnh:\n    \"{sys.executable}\" -m pip install {e.name}") from e
    khung, t, anh = [], [], []
    for k in VideoLoader(Path(video)).frames():
        if k.image is None:
            raise RuntimeError(f"Video hỏng ở khung hình thứ {len(khung)}: {k.error}")
        ten = f"khung_{k.frame_id:05d}.jpg" if moi and k.frame_id % moi == 0 else ""
        if ten:
            ghi_anh(d / "01_khung_hinh" / ten, k.image, [cv2.IMWRITE_JPEG_QUALITY, 90])
        khung.append(k.frame_id); t.append(k.timestamp_s); anh.append(ten)
    ghi_csv(d / "01_khung_hinh.csv", {"khung": khung, "t_s": t, "anh": anh}, 6)
    ghi_json(d / "01_video.json", {"video": str(Path(video).resolve()), "ten": Path(video).name})
    return {"khung_hinh": len(khung), "anh_luu": sum(bool(a) for a in anh), "dai_s": round(t[-1], 2)}
