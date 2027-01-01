"""C55 (23/12/2026): cả chuỗi chữ viết ra có độ đậm nét như cùng một cây bút.

Lỗi trước đây: độ ấn Z của mỗi chữ và mỗi dấu được tính lúc CHỮ ĐÓ đang ở một cỡ riêng, rồi khi ghép chỉ phóng to thu nhỏ X, Y, còn Z giữ
nguyên. Kết quả ở cỡ 40 mm: dấu sắc, huyền, hỏi, ngã nhỏ 17–20 mm mà ấn hết 8 mm, nét rộng 10 mm thành một cục; trong khi B, D, I, K, Q, Y
chỉ chạm giấy, nét 3 mm. Chữ cỡ 20 mm thì nét vẫn rộng như chữ 40 mm.

Cách làm, riêng từng chữ và từng dấu: nhân bề rộng nét với một hệ số để bề rộng trung bình (theo chiều dài nét) bằng `be_rong_u` × u (từ
31/12 suy ra từ số đo mực trong video, xem chuan_xu_ly_anh.py), rồi đổi ngược ra độ ấn. Chỗ thanh chỗ đậm trong chữ giữ nguyên tỉ lệ. Giới hạn vẫn là của ngòi:
rộng 3–10 mm, ấn không quá 8 mm. Điểm mực trên giấy và góc bút không đổi, chỉ đầu bút dịch dọc theo thân bút.

31/12/2026, 15 giờ: đổi bề rộng ra độ ấn bằng số đo của cây bút thật (ngoi_that.py). Bảng cũ là số gộp từ 27 video tay viết, cho nét 5 mm ở chỗ bút thật in ra 13 mm, nên chữ nhỏ
bị ấn quá sâu và bịt lòng. Bảng cũ nay chỉ còn dùng để đọc bề rộng nét ghi trong dữ liệu chữ.
Đường bút X, Y giữ nguyên, chỉ Z đổi theo cỡ chữ. Muốn dời cả đường bút để bù chỗ mực chạy sau cán thì đặt "bu_keo_le" trong mục "ngoi_that" (chữ viết lâu hơn khoảng 6–14 %).

Tắt: trong configs/ti_le_chu_viet.json đặt "do_dam_net": {"bat": false}.
"""
from __future__ import annotations

from typing import Any, Dict, List, Sequence, Tuple

import numpy as np

from . import ngoi_that
from .goc_but import _dat_goc, _phang, _tach
from ..dung_chung.he_truc import R_sang_rpy_deg_lien_tuc, giay_sang_base, rpy_deg_sang_R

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


def be_rong_chung_u(tc: Dict[str, Any] | None) -> float:
    """Bề rộng nét chung theo u. "theo_xu_ly_anh": suy từ số đo mực trong video; không thì lấy `be_rong_u` (bước 9 xử lý ảnh vẫn đọc số này để giữ nguyên cách làm của nó)."""
    from . import chuan_xu_ly_anh
    r = chuan_xu_ly_anh.rong_theo_u() if (tc or {}).get("theo_xu_ly_anh") else None
    return r or float((tc or {}).get("be_rong_u", BE_RONG_U))


def bang_de_an() -> Tuple[np.ndarray, np.ndarray]:
    """Bảng độ ấn → bề rộng nét dùng khi chọn độ ấn cho robot: số đo bút thật, hoặc bảng cũ nếu đã tắt."""
    t = ngoi_that.thong_so()
    return ngoi_that.bang(t) if t["bat"] else _bang_ngoi()


def ap_dung(xyz_mm: np.ndarray, rpy_deg: np.ndarray, cfg: Dict[str, Any], u_mm: float, khoang: Sequence[Tuple[str, int, int]],
            tuy_chon: Dict[str, Any] | None = None, ngoi: Dict[str, Any] | None = None) -> Tuple[np.ndarray, np.ndarray, Dict[str, Any]]:
    """`khoang`: [(tên, chỉ số đầu, chỉ số cuối)] của từng chữ / dấu. Trả (xyz, rpy mới trong hệ robot, thông tin)."""
    tc = tuy_chon or {}; t = ngoi_that.thong_so() if ngoi is None else {**ngoi_that.MAC_DINH, **ngoi}
    if not tc.get("bat", True):
        return xyz_mm, rpy_deg, {"bat": False}
    chung = be_rong_chung_u(tc); rieng = {str(k).upper(): float(v) for k, v in (tc.get("be_rong_u_rieng") or {}).items()} if not tc.get("theo_xu_ly_anh") else {}
    Rg, goc = giay_sang_base(cfg)
    goc = np.asarray(goc, float) + [0.0, 0.0, float(cfg.get("z_offset_mm", 0.0) or 0.0)]
    p = (np.asarray(xyz_mm, float) - goc) @ Rg; rpy = np.asarray(rpy_deg, float)
    muc, a = _tach(p, np.einsum("ji,njk->nik", Rg, rpy_deg_sang_R(rpy)))
    an, rong = _bang_ngoi(); an2, rong2 = ngoi_that.bang(t) if t["bat"] else (an, rong); u = _phang(a); keo = bool(t["bat"]) and float(t["bu_keo_le"]) > 0
    z, moi, muc2, in_ra = p[:, 2].copy(), p[:, 2].copy(), muc.copy(), muc.copy()
    ds: List[Dict[str, Any]] = []
    for ten, i0, i1 in khoang:
        i = np.arange(int(i0), min(int(i1), len(z)))
        i = i[z[i] < 0.0]
        if len(i) < 2:
            continue
        w = np.interp(-z[i], an, rong)
        dai = np.r_[np.where(np.diff(i) == 1, np.linalg.norm(np.diff(muc[i], axis=0), axis=1), 0.0), 0.0] + 1e-6
        tv = float((w * dai).sum() / dai.sum()); dich = rieng.get(str(ten).upper(), chung) * float(u_mm)
        if t["bat"]:                                          # bề rộng muốn có → độ ấn của bút thật; hẹp quá mức bút làm được thì ấn nhẹ nhất
            k = dich / tv
            for _ in range(8):                                # chỗ nào chạm hai đầu bảng thì bù vào chỗ còn lại để bề rộng trung bình vẫn đúng
                w2 = np.clip(w * k, rong2[0], rong2[-1]); k *= dich / float((w2 * dai).sum() / dai.sum())
            w2 = np.clip(w * min(k, 3 * dich / tv), rong2[0], rong2[-1]); moi[i] = -np.interp(w2, rong2, an2)
        else:
            k = float(np.clip(dich, rong[0], rong[-1])) / tv; moi[i] = -_doi_an(-z[i], k, an, rong); w2 = np.interp(-moi[i], an, rong)
        for j in np.split(i, np.flatnonzero(np.diff(i) > 1) + 1) if t["bat"] else ():
            if len(j) < 6 or max(np.ptp(muc[j], axis=0)) < 0.25 * float(u_mm):               # dấu chấm: bút xoay tại chỗ, không có hướng kéo
                continue
            if keo:
                muc2[j], b, u[j] = ngoi_that.bu(muc[j], -moi[j], u[j], t); moi[j] = -b
            in_ra[j] = ngoi_that.muc_in(muc2[j], -moi[j], t)
        ds.append({"ten": ten, "truoc_mm": round(tv, 2), "he_so": round(float(w2.mean()) / tv, 3), "an_max_mm": round(float(-moi[i].min()), 2), "an_tb_mm": round(float(-moi[i].mean()), 2),
                   "rong_dich_mm": round(dich, 2), "rong_tb_mm": round(float((w2 * dai).sum() / dai.sum()), 2)})
    if keo:                                                   # đoạn nhấc bút: nối hai đầu nét đã dời
        d = muc2 - muc; tren = z < 0.0; j = np.flatnonzero(tren); k = np.arange(len(z))
        if len(j):
            muc2 = np.where(tren[:, None], muc2, muc + np.column_stack([np.interp(k, j, d[j, c]) for c in (0, 1)]))
    p2, R2 = _dat_goc(muc2, moi, u)
    doi = np.abs(moi - z) + np.abs(muc2 - muc).sum(1) > 1e-12
    ra, rpy2 = np.asarray(xyz_mm, float).copy(), rpy.copy()
    if doi.any():
        ra[doi] = p2[doi] @ Rg.T + goc
        if keo:
            rpy2 = R_sang_rpy_deg_lien_tuc(np.einsum("ij,njk->nik", Rg, R2), rpy[0])
    tt = {"bat": True, "be_rong_u": round(chung, 4), "be_rong_dich_mm": round(chung * float(u_mm), 2), "chu": ds}
    if t["bat"]:
        w_in = ngoi_that.rong(np.maximum(-moi, 0.0), t); q = np.column_stack([in_ra, np.zeros(len(in_ra))]) @ Rg.T + goc
        tt["ngoi_that"] = {"bu_keo_le": float(t["bu_keo_le"]), "keo_le_tb_mm": round(float(ngoi_that.keo_le(-moi[moi < 0], t).mean()), 1) if (moi < 0).any() else 0.0,
                           "an_tb_mm": round(float(-moi[moi < 0].mean()), 2) if (moi < 0).any() else 0.0, "rong_tb_mm": round(float(w_in[moi < 0].mean()), 1) if (moi < 0).any() else 0.0,
                           "rong_nho_nhat_mm": round(float(rong2[0]), 1), "muc_xy": q[:, :2], "muc_rong": w_in}
    return ra, rpy2, tt
