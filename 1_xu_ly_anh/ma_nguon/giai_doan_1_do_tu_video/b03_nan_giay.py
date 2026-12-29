"""BƯỚC 3: tìm tờ giấy A4 trong video, nắn phẳng và xoay cho chữ đứng đúng chiều đọc.

VÀO   video, kết quả bước 2
RA    03_giay.png     ảnh tờ giấy sau khi viết xong, nhìn thẳng từ trên xuống, 4 điểm ảnh = 1 mm (840 × 1188)
      03_giay.json    tâm giấy O và ba trục của HỆ GIẤY viết trong hệ máy quay, để bước 5 đưa bút về hệ giấy

Máy quay đặt đối diện người viết nên ảnh gốc bị ngược: xoay 180 độ."""
import warnings
from pathlib import Path
import numpy as np
from ma_nguon.dung_chung.chung import can, doc_anh, doc_json, ghi_anh, ghi_json, tam_viec


def chay(d: Path, chu: str = "") -> dict:
    can(d, "02_tu_the_but.csv")
    from ma_nguon.giai_doan_1_do_tu_video.thu_vien.to_giay_va_muc.nan_phang_to_giay import reconstruct_strokes
    from ma_nguon.giai_doan_1_do_tu_video.thu_vien.to_giay_va_muc.ngoi_but_cham_giay import analyze_brush_nib_and_contact
    from ma_nguon.giai_doan_1_do_tu_video.thu_vien.to_giay_va_muc.tach_muc_trong_video import extract_ink_and_phases
    video, r = Path(doc_json(d / "01_video.json")["video"]), tam_viec(d) / "chay"
    if not r.is_dir():
        raise FileNotFoundError("Kết quả trung gian của bước 2 đã bị xóa. Hãy chạy lại bước 2.")
    extract_ink_and_phases(r, video_path=video)
    analyze_brush_nib_and_contact(r, video_path=video)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")                              # cảnh báo làm mượt nét của bộ đo: bước 4 và 6 tự tìm nét lại nên không dùng tới
        reconstruct_strokes(r, video_path=video)
    return xuat(r, d)


def xuat(r: Path, d: Path) -> dict:
    a = doc_anh(r / "stroke_reconstruction/sheet_final_topdown_4px_per_mm.png")
    ghi_anh(d / "03_giay.png", np.ascontiguousarray(a[::-1, ::-1]))
    return xuat_he(r, d)


def xuat_he(r: Path, d: Path) -> dict:
    m = doc_json(r / "stroke_reconstruction/stroke_manifest.json"); g = m["paper_plane"]
    T = np.array(g["T_cam_paper"], float); w, h = m["sheet_size_mm_assumed"]
    truc = T[:3, :3] @ np.diag([-1.0, 1.0, -1.0])                    # cột: X, Y, Z của hệ giấy khi đọc chữ
    tam = T[:3, 3] + T[:3, :3] @ np.array([w / 2, h / 2, 0.0])
    ghi_json(d / "03_giay.json", {"kho_giay_mm": [w, h], "diem_anh_moi_mm": 4, "tam_giay_trong_he_may_quay_mm": tam, "truc_X_Y_Z_trong_he_may_quay": truc.T, "chat_luong": g.get("quality")})
    return {"to_giay": g.get("quality"), "cach_may_quay_mm": round(float(np.linalg.norm(tam)))}
