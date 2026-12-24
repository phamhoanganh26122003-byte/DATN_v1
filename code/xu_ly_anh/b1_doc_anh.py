"""BƯỚC 1 — Đọc ảnh tờ giấy sau khi viết xong (đã nắn phẳng từ video, nhìn thẳng từ trên xuống), xoay cho chữ đứng đúng chiều đọc."""
import numpy as np
from chung import GIAY_MM, PPM, doc_anh, thu_muc_chu


def doc_anh_giay(chu: str):
    """Trả ảnh xám HxW (uint8). 4 điểm ảnh = 1 mm, gốc ở góc trên trái, x sang phải, y xuống dưới."""
    a = doc_anh(thu_muc_chu(chu) / "sheet_final_topdown_4px_per_mm.png")
    if a.shape != tuple((GIAY_MM[::-1] * PPM).astype(int)):
        raise ValueError(f"Ảnh giấy của {chu} không phải A4 đứng, 4 điểm ảnh = 1 mm")
    a = np.ascontiguousarray(a[::-1, ::-1])
    return a, {"cao_mm": a.shape[0] / PPM, "rong_mm": a.shape[1] / PPM}
