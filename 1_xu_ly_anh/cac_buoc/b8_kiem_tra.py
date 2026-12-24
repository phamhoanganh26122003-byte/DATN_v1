"""BƯỚC 8 — Kiểm tra: tô lại chữ theo đường tim + bề rộng, rồi theo đúng chuỗi tọa độ cuối; so với mực thật; đo độ lệch khỏi tim nét."""
import cv2
import numpy as np
from scipy.spatial import cKDTree
from chung import PPM
from b5_goc_but_do_an import be_rong_tu_an


def to_lai(co, net) -> np.ndarray:
    """Tô chữ bằng các vòng tròn bán kính r dọc đường bút (như ngòi bút đi trên giấy)."""
    ve = np.zeros(co, np.uint8)
    for P, r in net:
        for (x, y), b in zip(P, r):
            cv2.circle(ve, (int(round(x * PPM)), int(round(y * PPM))), max(1, int(round(b * PPM))), 255, -1)
    return ve


def kiem_tra(m: np.ndarray, net, tim_mm):
    ve = to_lai(m.shape, net)
    chung = np.count_nonzero((ve > 0) & (m > 0))
    P = np.vstack([p for p, _ in net]); lech = cKDTree(tim_mm).query(P)[0]
    return ve, {"phu_muc_%": 100 * chung / max(1, np.count_nonzero(m)), "tran_ngoai_%": 100 * (np.count_nonzero(ve) - chung) / max(1, np.count_nonzero(m)),
                "lech_tim_TB_mm": float(lech.mean()), "lech_tim_max_mm": float(lech.max())}


def kiem_tra_chuoi(m: np.ndarray, D: np.ndarray, tl: float, k: float, tam):
    """Kiểm đúng thứ robot nhận: phóng chuỗi tọa độ cuối (đã làm tròn, đã lấy mẫu theo thời gian) về cỡ ảnh, tô theo độ ấn rồi so với mực.
    Bề rộng chia lại cho hệ số độ đậm k, nên chỗ lệch còn lại là do làm tròn, lấy mẫu hoặc do ngòi không viết nổi nét hẹp hơn 3 mm / rộng hơn 10 mm."""
    ve, cham = np.zeros(m.shape, np.uint8), D[:, 2] < -1e-6
    P, r = D[:, :2] / [tl, -tl] + tam, be_rong_tu_an(-D[:, 2]) / (2 * k * tl)
    for i in np.flatnonzero(cham):                                      # nối các điểm liền nhau để không hở giữa hai điểm
        j = i + 1 if i + 1 < len(D) and cham[i + 1] else i
        for f in np.linspace(0, 1, max(2, int(np.linalg.norm(P[j] - P[i]) * PPM / 2))):
            x, y = P[i] * (1 - f) + P[j] * f
            cv2.circle(ve, (int(round(x * PPM)), int(round(y * PPM))), max(1, int(round((r[i] * (1 - f) + r[j] * f) * PPM))), 255, -1)
    chung = np.count_nonzero((ve > 0) & (m > 0)); tong = max(1, np.count_nonzero(m))
    return ve, {"chuoi_phu_%": 100 * chung / tong, "chuoi_tran_%": 100 * (np.count_nonzero(ve) - chung) / tong}


def ve_tong_hop(anh, m, xuong, net, ve):
    """4 ô: ảnh giấy | mực tách được | khung xương + thứ tự nét | chữ tô lại chồng lên mực."""
    g = lambda a: cv2.cvtColor(a, cv2.COLOR_GRAY2BGR)
    a3 = g(np.where(m > 0, 205, 255).astype(np.uint8)); a3[cv2.dilate(xuong, np.ones((3, 3), np.uint8)) > 0] = (150, 150, 150)
    mau = [(200, 80, 0), (0, 130, 0), (0, 0, 200), (160, 0, 160)]
    for i, (P, _) in enumerate(net):
        q = np.round(P * PPM).astype(int); c = mau[i % 4]
        cv2.polylines(a3, [q.reshape(-1, 1, 2)], False, c, 5, cv2.LINE_AA)
        for k in np.linspace(0, len(q) - 12, max(2, len(q) // 60)).astype(int):
            if len(q) > 12:
                cv2.arrowedLine(a3, tuple(int(z) for z in q[k]), tuple(int(z) for z in q[k + 11]), c, 4, cv2.LINE_AA, tipLength=0.9)
        cv2.circle(a3, tuple(int(z) for z in q[0]), 11, c, -1, cv2.LINE_AA)
        cv2.putText(a3, str(i + 1), (int(q[0][0]) + 14, int(q[0][1]) - 10), cv2.FONT_HERSHEY_SIMPLEX, 1.6, c, 4, cv2.LINE_AA)
    a4 = np.full(a3.shape, 255, np.uint8); a4[m > 0] = (190, 190, 190); a4[(ve > 0) & (m > 0)] = (120, 170, 90); a4[(ve > 0) & (m == 0)] = (60, 60, 230)
    ds = []
    for t, a in (("1. Anh giay", g(anh)), ("2. Tach muc", g(255 - m)), ("3-4. Tim net + thu tu", a3), ("8. To lai tu chuoi toa do", a4)):
        a = cv2.copyMakeBorder(a, 60, 4, 4, 4, cv2.BORDER_CONSTANT, value=(255, 255, 255))
        cv2.putText(a, t, (12, 42), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (40, 40, 40), 3, cv2.LINE_AA); ds.append(a)
    return cv2.resize(np.hstack(ds), None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
