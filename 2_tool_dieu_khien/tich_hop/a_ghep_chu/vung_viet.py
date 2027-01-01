"""Vùng viết của robot và tự xuống dòng (30/12/2026).

Trước đây mọi chuỗi nằm trên một dòng, miễn là giải được động học. "bách khoa" cỡ 60 mm vì vậy rộng 844 mm: đầu bút ra tới 635 mm,
tay duỗi 89 % chiều dài, khớp 2 còn cách giới hạn 6°. Nay một chuỗi phải thỏa cả ba điều kiện ở MỌI điểm, kể cả lúc nhấc bút:
- đầu bút cách trục khớp 1 từ R_TRONG tới R_NGOAI mm (hai cung tròn vẽ ở tab Ghép chữ);
- tay duỗi không quá DUOI, tính từ khớp vai tới cổ tay so với lúc thẳng hẳn;
- mỗi khớp còn cách giới hạn góc ít nhất DU_KHOP độ.
Không thỏa thì tách ở khoảng trắng thành ít dòng nhất, các dòng dài gần bằng nhau; không bao giờ cắt giữa một tiếng và không tự thu nhỏ chữ."""
from __future__ import annotations

import math
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

R_TRONG, R_NGOAI = 230.0, 600.0
DUOI = 0.85
DU_KHOP = 10.0
HO_DONG_U = 0.3            # khe nhỏ nhất giữa phần thấp nhất dòng trên và phần cao nhất dòng dưới (kể cả dấu)
DONG_U = (5.0, 4.5, 4.0, 3.5, 3.0)


def do_vung(xyz: np.ndarray, q_deg: Optional[np.ndarray], ts: Any) -> Dict[str, Any]:
    """Đo một quỹ đạo so với vùng viết. `ly_do` rỗng là đạt."""
    r = np.hypot(xyz[:, 0], xyz[:, 1])
    kq: Dict[str, Any] = {"r_min_mm": round(float(r.min()), 1), "r_max_mm": round(float(r.max()), 1), "gioi_han_r_mm": [R_TRONG, R_NGOAI]}
    ly = []
    if r.max() > R_NGOAI:
        ly.append(f"đầu bút phải ra xa {math.ceil(r.max())} mm, vùng viết chỉ tới {R_NGOAI:.0f} mm")
    if r.min() < R_TRONG:
        ly.append(f"đầu bút phải vào gần trụ robot {math.floor(r.min())} mm, vùng viết từ {R_TRONG:.0f} mm")
    if q_deg is None:
        ly.append("có điểm robot không với tới")
    else:
        q = np.asarray(q_deg, float); a, d = ts.A_MM, ts.D_MM
        # vai -> cổ tay: hai đoạn a2 và d4, góc giữa chúng do khớp 3
        t3 = np.radians(q[:, 2]); L = np.sqrt(a[1] ** 2 + d[3] ** 2 + 2 * a[1] * d[3] * np.sin(t3))
        duoi = float((L / (a[1] + d[3])).max())
        du = np.minimum(q - np.asarray(ts.Q_MIN_DO, float), np.asarray(ts.Q_MAX_DO, float) - q).min(0)
        kq.update(duoi_tay=round(duoi, 3), du_khop_do=round(float(du.min()), 1))
        if duoi > DUOI:
            ly.append(f"tay duỗi {duoi * 100:.0f} %, cho phép {DUOI * 100:.0f} %")
        if du.min() < DU_KHOP:
            ly.append(f"khớp {int(du.argmin()) + 1} còn cách giới hạn {max(0.0, float(du.min())):.0f}°, cần ít nhất {DU_KHOP:.0f}°")
    kq["ly_do"] = ly
    kq["dat"] = not ly
    return kq


def _chia(rong: Callable[[int, int], float], n: int, so_dong: int) -> List[Tuple[int, int]]:
    """Chia n tiếng liền nhau thành `so_dong` dòng sao cho dòng dài nhất ngắn nhất, rồi các dòng đều nhau nhất."""
    tot: Dict[Tuple[int, int], Tuple[Tuple[float, float], List[Tuple[int, int]]]] = {(0, 0): ((0.0, 0.0), [])}
    for k in range(1, so_dong + 1):
        for j in range(k, n - (so_dong - k) + 1):
            ds = []
            for i in range(k - 1, j):
                if (i, k - 1) in tot:
                    (m, s), ct = tot[(i, k - 1)]; w = rong(i, j)
                    ds.append(((max(m, w), s + w * w), ct + [(i, j)]))
            if ds:
                tot[(j, k)] = min(ds, key=lambda x: x[0])
    return tot[(n, so_dong)][1]


def xep_dong(chuoi: str, u: float, bo_cuc: Callable[[str, float, Optional[float]], Dict[str, Any]], thu: Callable[[Dict[str, Any]], Dict[str, Any]],
             khoang_dong_u: Optional[float]) -> Dict[str, Any]:
    """Tìm cách xếp ít dòng nhất nằm gọn trong vùng viết.
    `bo_cuc(chuoi, u, khoang_dong_u)` xếp chữ, `thu(bo_cuc)` đo bằng `do_vung`. Trả {dat, chuoi, khoang_dong_u, dong, do}."""
    mot = thu(bo_cuc(chuoi, u, khoang_dong_u))
    tieng = [w for w in str(chuoi).split(" ") if w]
    kq = {"dat": mot["dat"], "chuoi": chuoi, "khoang_dong_u": khoang_dong_u, "dong": str(chuoi).split("\n"), "do": mot}
    if mot["dat"] or "\n" in str(chuoi) or len(tieng) < 2:
        return kq
    nho: Dict[Tuple[int, int], Tuple[float, float, float]] = {}

    def khung(i: int, j: int) -> Tuple[float, float, float]:
        if (i, j) not in nho:
            b = bo_cuc(" ".join(tieng[i:j]), u, None); x0, y0, x1, y1 = b["block_box_read_mm"]; chan = b["baselines_read_y_mm"][0]
            nho[(i, j)] = (x1 - x0, chan - y0, y1 - chan)          # rộng, cao trên chân chữ, sâu dưới chân chữ
        return nho[(i, j)]

    for so in range(2, len(tieng) + 1):
        cat = _chia(lambda i, j: khung(i, j)[0], len(tieng), so)
        if max(khung(*c)[0] for c in cat) > 2 * R_NGOAI:
            continue
        khit = max(khung(*a)[2] + khung(*b)[1] for a, b in zip(cat, cat[1:])) / u + HO_DONG_U
        khit = math.ceil(khit * 10 - 1e-6) / 10
        for kd in ([khoang_dong_u] if khoang_dong_u is not None else [x for x in DONG_U if x > khit] + [khit]):
            c = "\n".join(" ".join(tieng[i:j]) for i, j in cat)
            d = thu(bo_cuc(c, u, kd))
            if d["dat"]:
                return {"dat": True, "chuoi": c, "khoang_dong_u": kd, "dong": c.split("\n"), "do": d}
    return kq


def co_lon_nhat(u: float, dat: Callable[[float], bool]) -> float:
    """Cỡ chữ nguyên mm lớn nhất còn xếp vừa vùng viết, 0 nếu dưới 10 mm vẫn không vừa. Chỉ để báo người dùng."""
    lo, hi = 10, int(math.ceil(u))
    if not dat(float(lo)):
        return 0.0
    while hi - lo > 1:
        g = (lo + hi) // 2
        if dat(float(g)):
            lo = g
        else:
            hi = g
    return float(lo)
