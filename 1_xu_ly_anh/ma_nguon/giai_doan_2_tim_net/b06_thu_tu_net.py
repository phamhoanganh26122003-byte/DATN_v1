"""BƯỚC 6: thứ tự và chiều nét. Đường tim nét không cho biết bút đi từ đâu tới đâu, nên phải lấy từ chuyển động của bút.

VÀO   04_muc.png, 04_tim_net.csv, 05_but_tren_giay.csv
      0_du_lieu_vao/thu_tu_net/<chữ>.json nếu có: thứ tự của đúng tờ giấy này, đã đối chiếu bằng mắt với video
RA    06_thu_tu_net.json    nguon; net: danh sách nét theo thứ tự viết, mỗi nét là [x_mm, y_mm, be_rong_mm] cách đều 0,5 mm, hệ giấy
      theo_video_%: phần mỗi nét ghép được với đường bút trong video; 0 là nét giữ theo đường tim (dấu chấm, hoặc video mất đo)

Chữ mới chưa có mẫu: tim_thu_tu.py ghép đường bút với đường tim (Viterbi) rồi tự nói có tin kết quả hay không. Không chắc hoặc thấy sai thì sửa bằng chuột:
    python chay.py sua K
Thứ tự lấy như trên; còn ĐƯỜNG ĐI thì dựng theo tay trong video rồi chỉnh cho khít vết mực (duong_tay.py), và chỉnh bề rộng cho vừa vết mực.
Nét đã sửa bằng chuột thì giữ nguyên đường người sửa."""
from pathlib import Path
import cv2
import numpy as np
from scipy.ndimage import gaussian_filter1d, map_coordinates
from scipy.spatial import cKDTree
from ma_nguon.dung_chung.chung import PPM, anh_sang_giay, can, dai, doc_anh, doc_csv, doc_json, file_thu_tu, ghi_json, giay_sang_anh, lay_mau_deu


KEM_TOI_DA = 6.0            # điểm %: đường theo tay kém khít mực hơn đường tim quá mức này thì coi là hỏng, không dùng


def tu_mau(chu: str, d: Path):
    """Bản người đã sửa tay trong thư mục kết quả được ưu tiên hơn bản có sẵn trong 0_du_lieu_vao."""
    for f in (d / "06_thu_tu_mau.json", file_thu_tu(chu) if chu else None):
        if f is not None and f.is_file():
            j = doc_json(f)
            yield [np.asarray(s, float)[:, :2] for s in j["net"]], j["nguon"]


def mau_dung_to_giay(S, tim: np.ndarray) -> bool:
    """Mẫu chỉ dùng được cho đúng tờ giấy đã đối chiếu: nét mẫu phải nằm trên đường tim và phủ hết đường tim."""
    P = np.vstack([lay_mau_deu(s, 1.0)[1] if len(s) > 1 else s for s in S])
    return bool(np.median(cKDTree(tim).query(P)[0]) < 2.5 and np.percentile(cKDTree(P).query(tim)[0], 95) < 10.0)


def keo_ve_tim(S, tim, muc, vong: int = 4):
    """Kéo nét về đường tim mực (lặp: tìm điểm tim gần nhất → làm mượt). Trả [(P, bán kính)]."""
    cay, ra = cKDTree(tim), []
    mep = cv2.distanceTransform(muc, cv2.DIST_L2, 5) / PPM
    for s in S:
        P = lay_mau_deu(s, 0.5)[1] if len(s) > 1 else np.repeat(s, 8, 0)
        for v in range(vong):
            kc, i = cay.query(P); gioi = max(3.0, 12.0 / (v + 1))    # vòng sau siết khoảng cách kéo
            P = P + gaussian_filter1d((tim[i] - P) * (kc < gioi)[:, None], max(1.0, 5.0 / (v + 1)), axis=0, mode="nearest")
        P = gaussian_filter1d(P, 1.2, axis=0, mode="nearest"); q = giay_sang_anh(P)
        r = map_coordinates(mep, [q[:, 1], q[:, 0]], order=1, mode="nearest")
        ra.append((P, np.maximum(gaussian_filter1d(r, 1.5, mode="nearest"), 0.25)))
    return ra


def to_lai(co, net) -> np.ndarray:
    """Tô chữ bằng các vòng tròn bán kính r dọc đường bút, như ngòi bút đi trên giấy."""
    ve = np.zeros(co, np.uint8)
    for P, r in net:
        for (x, y), b in zip(giay_sang_anh(P), r):
            cv2.circle(ve, (int(round(x)), int(round(y))), max(1, int(round(b * PPM))), 255, -1)
    return ve


def khop_be_rong(net, muc: np.ndarray, vong: int = 12):
    """Chỉnh bề rộng từng điểm để nét tô vừa khít vết mực. Đường đi giữ nguyên; mỗi vòng chỉ nhận nếu độ khớp tăng."""
    m = muc > 0; cat = np.cumsum([len(P) for P, _ in net])[:-1]
    P, r = np.vstack([p for p, _ in net]), np.concatenate([x for _, x in net]); cay = cKDTree(P)
    tach = lambda x: list(zip(np.split(P, cat), np.split(x, cat)))
    mep = cv2.distanceTransform((~m).astype(np.uint8), cv2.DIST_L2, 5) / PPM

    def khop(x):
        ve = to_lai(m.shape, tach(x)) > 0
        return np.count_nonzero(ve & m) / max(1, np.count_nonzero(ve | m)), ve
    diem, ve = khop(r); buoc = 1.0
    for _ in range(vong):
        them = np.zeros(len(P))
        for vung, dau in ((m & ~ve, 1.0), (ve & ~m, -1.0)):
            v, u = np.nonzero(vung)
            if len(u):
                d, i = cay.query(anh_sang_giay(np.column_stack([u, v])))
                l = np.maximum(0.0, d - r[i]) if dau > 0 else np.minimum(mep[v, u], r[i] * 0.5)
                them += dau * np.bincount(i, l, len(P)) / np.maximum(np.bincount(i, minlength=len(P)), 1)
        moi = np.clip(r + buoc * np.concatenate([gaussian_filter1d(x, 2.0, mode="nearest") for x in np.split(them, cat)]), 0.25, None)
        d2, ve2 = khop(moi)
        if d2 > diem + 1e-4:
            r, diem, ve = moi, d2, ve2
        else:
            buoc *= 0.5
            if buoc < 0.1:
                break
    return tach(r)


def chay(d: Path, chu: str = "", tu_video: bool = False) -> dict:
    f1, f2, f3 = can(d, "04_muc.png", "04_tim_net.csv", "05_but_tren_giay.csv")
    muc, T = doc_anh(f1), doc_csv(f2); tim = np.column_stack([T["x_mm"], T["y_mm"]])
    mau = None if tu_video else next((m for m in tu_mau(chu, d) if mau_dung_to_giay(m[0], tim)), None); ly_do = []
    if mau:
        S, nguon = mau
    else:
        from ma_nguon.giai_doan_2_tim_net.tim_thu_tu import tim_thu_tu
        ct = {}; S, _ = tim_thu_tu(tim, doc_csv(f3), muc, chi_tiet=ct); ly_do = ct.get("ly_do", ["không ghép được chuyển động của bút với vết mực"])
        nguon = "tự tìm từ chuyển động của bút, " + ("máy tin kết quả" if not ly_do else "máy KHÔNG CHẮC") + ", chưa đối chiếu bằng mắt"
    if not S:
        raise ValueError("không tìm được nét nào")
    m = muc > 0; net = khop_be_rong(keo_ve_tim(S, tim, muc), muc); ve = to_lai(muc.shape, net) > 0; tay = {"theo_video_%": [0] * len(net)}
    try:
        from ma_nguon.giai_doan_2_tim_net.duong_tay import duong_tay
        N, tt = ([], {"ghi_chu": "nét do người sửa bằng chuột, giữ nguyên"}) if "người sửa tay" in nguon else duong_tay([P for P, _ in net], doc_csv(f3), tim, muc)
    except (ValueError, np.linalg.LinAlgError) as e:                 # quá ít khung hình đo được: giữ đường tim
        N, tt = [], {"ghi_chu": f"không dựng được theo tay ({e}), giữ đường tim"}
    if any(x is not None for x in N):
        moi = khop_be_rong([x if x is not None else y for x, y in zip(N, net)], muc); ve2 = to_lai(muc.shape, moi) > 0; khop = lambda v: 100 * np.count_nonzero(v & m) / np.count_nonzero(v | m)
        if khop(ve2) >= khop(ve) - KEM_TOI_DA:
            net, ve, tay = moi, ve2, tt
        else:
            tt = {"ghi_chu": f"đường theo tay kém khít mực ({khop(ve2):.0f} % so với {khop(ve):.0f} %), giữ đường tim"}
    tay = {**tay, **({"ghi_chu": tt["ghi_chu"]} if "ghi_chu" in tt else {})}
    ghi_json(d / "06_thu_tu_net.json", {"don_vi": "mm, hệ giấy", "nguon": nguon, "ly_do_khong_chac": ly_do, **tay, "cot": ["x_mm", "y_mm", "be_rong_mm"], "net": [np.round(np.column_stack([P, 2 * r]), 3).tolist() for P, r in net]})
    return {"so_net": len(net), "dai_mm": [round(float(dai(P)[-1])) for P, _ in net], "phu_muc_%": round(100 * np.count_nonzero(ve & m) / np.count_nonzero(m), 1), "tran_%": round(100 * np.count_nonzero(ve & ~m) / np.count_nonzero(m), 1), "nguon": nguon.split(" (")[0], **tay, **({"CẦN XEM LẠI": "; ".join(ly_do)} if ly_do else {})}
