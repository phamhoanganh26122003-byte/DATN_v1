"""BƯỚC 4 — Thứ tự và chiều nét: khung xương không cho biết bút đi từ đâu, nên lấy từ đường tay trong video
(23 chữ và dấu đã đối chiếu tay) hoặc nét mẫu đã khớp lên khung xương bằng Viterbi (các chữ còn lại), rồi kéo từng điểm về đúng tim mực."""
import unicodedata
import cv2
import numpy as np
from scipy.ndimage import gaussian_filter1d, map_coordinates
from scipy.spatial import cKDTree
from chung import DAU, PPM, doc_json, goc_tool, lay_mau_deu, thu_muc_chu, xoay_giay


def net_goc(chu: str, tim_mm: np.ndarray):
    """Trả (danh sách nét theo mm trên giấy, nguồn)."""
    chu = unicodedata.normalize("NFC", chu).upper()
    tay = doc_json(goc_tool() / "xu_ly_anh_v425" / "data" / "net_tay_video.json")
    if DAU.get(chu, chu) in tay:
        return [xoay_giay(s) for s in tay[DAU.get(chu, chu)]["strokes"]], "đường tay trong video"
    f = thu_muc_chu(chu) / "ref_strokes_v39_cache.json"            # nét mẫu đã khớp lên khung xương bằng Viterbi
    if f.is_file():
        khop = list(doc_json(f).values())[-1]["out"]
        return [xoay_giay(k["xy"]) for k in khop], "nét mẫu khớp Viterbi"
    c = tim_mm - tim_mm.mean(0)                                    # dấu nặng: một chấm, đi theo trục dài của vết mực
    t = c @ np.linalg.svd(c, full_matrices=False)[2][0]
    a, b = tim_mm[t.argmin()], tim_mm[t.argmax()]
    return [np.linspace(*((a, b) if a[1] <= b[1] else (b, a)), 20)], "trục vết mực"


def keo_ve_tim(S, tim_mm, muc, vong: int = 4):
    """Kéo nét về đường tim mực (lặp: tìm điểm tim gần nhất → làm mượt).
    Trả [(P, ban_kinh)]; bán kính = khoảng cách từ chính điểm đó tới mép mực."""
    cay, ra = cKDTree(tim_mm), []
    kc_mep = cv2.distanceTransform(muc, cv2.DIST_L2, 5) / PPM
    for s in S:
        P, _ = lay_mau_deu(s, 0.5)
        if len(P) < 3:
            P = np.repeat(P, 2, 0)
        for v in range(vong):
            kc, i = cay.query(P)
            gioi = max(3.0, 12.0 / (v + 1))                         # vòng sau siết khoảng cách kéo
            w = np.where(kc < gioi, 1.0, 0.0)
            D = gaussian_filter1d((tim_mm[i] - P) * w[:, None], max(1.0, 5.0 / (v + 1)), axis=0, mode="nearest")
            P = P + D
        P = gaussian_filter1d(P, 1.2, axis=0, mode="nearest")
        r = map_coordinates(kc_mep, [P[:, 1] * PPM, P[:, 0] * PPM], order=1, mode="nearest")
        ra.append((P, np.maximum(gaussian_filter1d(r, 1.5, mode="nearest"), 0.25)))
    return ra
