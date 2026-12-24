"""C55 (23/12/2026): cả chuỗi chữ viết ra có độ đậm nét như cùng một cây bút.

Lỗi trước đây: độ ấn Z của mỗi chữ và mỗi dấu được tính lúc CHỮ ĐÓ đang ở một cỡ riêng, rồi khi ghép chỉ phóng to thu nhỏ X, Y, còn Z giữ
nguyên. Kết quả ở cỡ 40 mm: dấu sắc, huyền, hỏi, ngã nhỏ 17–20 mm mà ấn hết 8 mm, nét rộng 10 mm thành một cục; trong khi B, D, I, K, Q, Y
chỉ chạm giấy, nét 3 mm. Chữ cỡ 20 mm thì nét vẫn rộng như chữ 40 mm.

Cách làm, riêng từng chữ và từng dấu: nhân bề rộng nét với một hệ số để bề rộng trung bình (theo chiều dài nét) bằng `be_rong_u` × u (mặc định
0,14u, tức 5,6 mm ở cỡ 40 mm, bằng các chữ a, o, e, c sẵn có), rồi đổi ngược ra độ ấn. Chỗ thanh chỗ đậm trong chữ giữ nguyên tỉ lệ. Giới hạn vẫn là của ngòi:
rộng 3–10 mm, ấn không quá 8 mm. Điểm mực trên giấy và góc bút không đổi, chỉ đầu bút dịch dọc theo thân bút.

Tắt: trong configs/ti_le_chu_viet.json đặt "do_dam_net": {"bat": false}.
"""
from __future__ import annotations

from typing import Any, Dict, List, Sequence, Tuple

import numpy as np

from .goc_but import _tach
from ..dung_chung.he_truc import giay_sang_base, rpy_deg_sang_R

BE_RONG_U = 0.14
AN_NHE_MM, AN_MAX_MM = 1.0, 7.95        # dưới 1 mm nét đã hẹp nhất (3 mm); trần an toàn của tool là 8 mm, chừa 0,05 mm cho bộ lọc quỹ đạo (C56)


def _bang_ngoi() -> Tuple[np.ndarray, np.ndarray]:
    from .ghep_chu import _load_xu_ly_anh_modules
    import sys
    _load_xu_ly_anh_modules("V42.5")
    m = sys.modules.get("core.ghep_va_sua_net.expressive_path")
    if m is None:
        import importlib
        m = importlib.import_module("core.ghep_va_sua_net.expressive_path")
    an = np.linspace(AN_NHE_MM, AN_MAX_MM, 141)
    return an, np.maximum.accumulate(np.asarray(m.width_from_press(an), float) + 1e-9 * np.arange(len(an)))


def _doi_an(p: np.ndarray, k: float, an: np.ndarray, rong: np.ndarray) -> np.ndarray:
    """Độ ấn p (mm) → độ ấn mới để bề rộng nét gấp k lần. Liên tục, tăng dần, 0 → 0."""
    f = lambda x: np.interp(np.interp(x, an, rong) * k, rong, an)
    nhe = float(f(np.array([AN_NHE_MM]))[0])
    return np.where(p < AN_NHE_MM, p * nhe / AN_NHE_MM, f(np.maximum(p, AN_NHE_MM)))


def ap_dung(xyz_mm: np.ndarray, rpy_deg: np.ndarray, cfg: Dict[str, Any], u_mm: float, khoang: Sequence[Tuple[str, int, int]],
            tuy_chon: Dict[str, Any] | None = None) -> Tuple[np.ndarray, Dict[str, Any]]:
    """`khoang`: [(tên, chỉ số đầu, chỉ số cuối)] của từng chữ / dấu. Trả (xyz mới trong hệ robot, thông tin)."""
    tc = tuy_chon or {}
    if not tc.get("bat", True):
        return xyz_mm, {"bat": False}
    dich = float(tc.get("be_rong_u", BE_RONG_U)) * float(u_mm)
    Rg, goc = giay_sang_base(cfg)
    goc = np.asarray(goc, float) + [0.0, 0.0, float(cfg.get("z_offset_mm", 0.0) or 0.0)]
    p = (np.asarray(xyz_mm, float) - goc) @ Rg
    muc, a = _tach(p, np.einsum("ji,njk->nik", Rg, rpy_deg_sang_R(np.asarray(rpy_deg, float))))
    an, rong = _bang_ngoi()
    z, moi = p[:, 2].copy(), p[:, 2].copy()
    ds: List[Dict[str, Any]] = []
    for ten, i0, i1 in khoang:
        i = np.arange(int(i0), min(int(i1), len(z)))
        i = i[z[i] < 0.0]
        if len(i) < 2:
            continue
        w = np.interp(-z[i], an, rong)
        dai = np.r_[np.where(np.diff(i) == 1, np.linalg.norm(np.diff(muc[i], axis=0), axis=1), 0.0), 0.0] + 1e-6
        tv = float((w * dai).sum() / dai.sum())
        k = float(np.clip(dich, rong[0], rong[-1])) / tv
        moi[i] = -_doi_an(-z[i], k, an, rong)
        ds.append({"ten": ten, "truoc_mm": round(tv, 2), "he_so": round(k, 3), "an_max_mm": round(float(-moi[i].min()), 2)})
    p2 = np.column_stack([muc, np.zeros(len(muc))]) + a * (moi / a[:, 2])[:, None]
    p2[:, 2] = moi
    doi = moi != z
    ra = np.asarray(xyz_mm, float).copy()
    ra[doi] = p2[doi] @ Rg.T + goc
    return ra, {"bat": True, "be_rong_dich_mm": round(dich, 2), "chu": ds}
