"""BƯỚC 5: đưa bút từ hệ máy quay về hệ giấy: X Y Z Roll Pitch Yaw của MŨI BÚT ở từng khung hình.

VÀO   02_tu_the_but.csv, 02_thong_so.json, 03_giay.json, 04_tim_net.csv
RA    05_but_tren_giay.csv
        khung, t_s, do_duoc        1 đo được, 0 nội suy chỗ mất mã ngắn (không quá 5 khung hình); mất lâu hơn thì các cột sau để trống
        cham_giay                  1 khi mũi bút thấp hơn 1 mm và trục bút cắt giấy ở gần nét mực (chữ e: đang viết dở mà mũi nhích lên dưới 3 mm thì vẫn là chạm)
        x_mm, y_mm, z_mm           mũi bút. Z âm là độ ấn (mm) nếu lông bút không cong
        muc_x_mm, muc_y_mm         điểm mực: chỗ trục bút cắt mặt giấy, cũng là TÂM XOAY khi bút nghiêng trên giấy
        roll_do, pitch_do, yaw_do  R = Rz·Ry·Rx, +Z của bút ra mũi, bút đứng thẳng là 180, 0, 0
        nghieng_do, huong_do       góc giữa cán bút và phương thẳng đứng; phía đuôi bút ngả về (0 độ = sang phải, 90 độ = lên trên)
        xoan_do                    góc xoắn quanh thân bút, gốc là trung bình lúc đang viết

Mũi bút nằm trên trục cán, cách đáy khối mã 88 mm. Đổi góc hay xoắn bút quanh mũi không làm X Y Z thay đổi."""
from pathlib import Path
import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp
from ma_nguon.dung_chung.chung import R_sang_rpy, can, doc_csv, doc_json, ghi_csv, phang_sang_R, truc_sang_phang

NOI_TOI_DA = 5          # khung hình
Z_CHAM = 1.0            # mm, sai số Z của phép đo khoảng 1–2 mm
Z_GIU = {"E": 3.0}      # mm, đang viết thì tới mức này vẫn coi là còn chạm. Chỉ chữ e cần: đuôi chữ đo 1,1–2,5 mm mà vẫn ra mực; chữ khác theo Z_CHAM
GAN_MUC = 25.0          # mm, lông bút bị kéo cong nên trục bút cắt giấy cách nét mực tới chừng này
LAT = np.diag([1.0, -1.0, -1.0])                    # +Z khối mã về đuôi bút → +Z của bút ra mũi


def cham_giay(tip, muc, co, tim, z_giu: float = Z_CHAM) -> np.ndarray:
    ok = np.zeros(len(tip), bool); k = np.flatnonzero(co)
    gan = cKDTree(tim).query(muc[k])[0] <= GAN_MUC; ok[k] = (tip[k, 2] <= Z_CHAM) & gan; giu = np.zeros(len(tip), bool); giu[k] = (tip[k, 2] <= z_giu) & gan
    c = np.flatnonzero(np.diff(np.r_[0, giu.astype(int), 0]))
    for a, b in zip(c[::2], c[1::2]):                                        # nối dài tới chỗ nhấc hẳn bút, chỉ khi quãng đó có lúc chạm chắc chắn
        ok[a:b] = ok[a:b].any()
    for gia_tri in (False, True):                                            # lấp chỗ hở rồi bỏ đoạn quá ngắn, dưới 3 khung hình
        c = np.flatnonzero(np.diff(np.r_[0, (ok == gia_tri).astype(int), 0]))
        for a, b in zip(c[::2], c[1::2]):
            if b - a < 3 and a > 0 and b < len(ok):
                ok[a:b] = not gia_tri
    return ok & co


def chay(d: Path, chu: str = "") -> dict:
    f2, f3, f4 = can(d, "02_tu_the_but.csv", "03_giay.json", "04_tim_net.csv")
    H, ts, g, tim = doc_csv(f2), doc_json(d / "02_thong_so.json"), doc_json(f3), doc_csv(f4)
    G, O = np.array(g["truc_X_Y_Z_trong_he_may_quay"], float).T, np.array(g["tam_giay_trong_he_may_quay_mm"], float)
    t, do = H["t_s"], H["do_duoc"] > 0.5; i = np.flatnonzero(do); n = len(t)
    if len(i) < 10:
        raise ValueError("đo được bút ở dưới 10 khung hình")
    co = do.copy()
    for a, b in zip(i[:-1], i[1:]):
        if 1 < b - a <= NOI_TOI_DA + 1:
            co[a + 1:b] = True
    k = np.flatnonzero(co)
    R = Slerp(t[i], Rotation.from_quat(np.column_stack([H[c][i] for c in ("qx", "qy", "qz", "qw")])))(t[k]).as_matrix()     # nội suy trên nhóm quay
    P = PchipInterpolator(t[i], np.column_stack([H[c][i] for c in ("x_mm", "y_mm", "z_mm")]))(t[k])
    tip = np.full((n, 3), np.nan); muc = np.full((n, 2), np.nan); Rb = np.full((n, 3, 3), np.nan); rpy = tip.copy()
    tip[k] = ((R @ np.array(ts["mui_but_trong_khoi_ma_mm"], float) + P) - O) @ G
    Rb[k] = G.T @ R @ LAT; a = Rb[k][:, :, 2]
    muc[k] = (tip[k] - a * (tip[k, 2] / a[:, 2])[:, None])[:, :2]
    cham = cham_giay(tip, muc, co, np.column_stack([tim["x_mm"], tim["y_mm"]]), Z_GIU.get(chu.strip().upper(), Z_CHAM))
    # góc xoắn quanh thân bút = phần còn lại sau khi bỏ phép ngả ngắn nhất
    u = truc_sang_phang(a); Q = np.swapaxes(phang_sang_R(u), 1, 2) @ Rb[k]; xo = np.arctan2(Q[:, 1, 0], Q[:, 0, 0])
    moc = float(np.angle(np.exp(1j * xo[cham[k]] if cham.any() else 1j * xo).mean())); c, s = np.cos(-moc), np.sin(-moc)
    Rb[k] = Rb[k] @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]); rpy[k] = R_sang_rpy(Rb[k])
    xoan = np.full(n, np.nan); xoan[k] = np.degrees(np.unwrap(xo - moc)); xoan[k] -= 360 * round(float(np.median(xoan[cham] if cham.any() else xoan[k])) / 360)
    ng, hu = np.full(n, np.nan), np.full(n, np.nan); ng[k] = np.hypot(u[:, 0], u[:, 1]); hu[k] = np.degrees(np.arctan2(-u[:, 1], -u[:, 0]))
    ghi_csv(d / "05_but_tren_giay.csv", {"khung": H["khung"].astype(int), "t_s": t, "do_duoc": do, "cham_giay": cham, "x_mm": tip[:, 0], "y_mm": tip[:, 1], "z_mm": tip[:, 2], "muc_x_mm": muc[:, 0], "muc_y_mm": muc[:, 1],
                                          "roll_do": rpy[:, 0], "pitch_do": rpy[:, 1], "yaw_do": rpy[:, 2], "nghieng_do": ng, "huong_do": hu, "xoan_do": xoan})
    return {"khung_cham_giay": int(cham.sum()), "nghieng_trung_vi_do": round(float(np.median(ng[cham])), 1) if cham.any() else None, "z_trung_vi_mm": round(float(np.median(tip[cham, 2])), 1) if cham.any() else None}
