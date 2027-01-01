"""C62 (24/12/2026): đường đi liền mạch và tốc độ đều cho cả chuỗi chữ.

Trước đây đầu bút dừng hẳn ở mọi chỗ hạ bút, nhấc bút, và chạy sát trần gia tốc khớp nên tốc độ nhấp nhô (mỗi chữ khoảng 12 lần tụt dưới 60 %).
Cách làm mới, dùng cho lịch "êm":
  1. Nét trên giấy   mỗi nét là một đường cong trơn (spline bậc 5) của ĐIỂM MỰC, góc nghiêng và độ ấn theo quãng đường kéo.
  2. Hạ, nhấc bút    vào nét và ra nét theo đúng hướng nét: vừa chạy vừa ấn dần trong DOC_MM, không đi thẳng đứng rồi mới kéo.
  3. Nhấc sang nét   một đường cong trơn trong không khí, nối đúng vị trí, hướng và độ cong hai đầu. Góc bút đổi dần theo quãng đường này.
  4. Tốc độ          trên giấy giữ V_VIET, chỗ cong hãm trước rồi tăng lại từ từ; trên không đi nhanh hơn (C80). Góc bút là hàm của quãng đường, nên bút không bao giờ dừng để xoay.
  5. Dấu chấm        dấu nặng, chấm chữ i (31/12): hạ thẳng xuống, ấn, xoay một vòng nhỏ, nhấc thẳng lên. Đi theo cách 1, 2 thì đoạn vào nét, ra nét dài hơn cả dấu nên thành cái móc.
Bút quay quanh ĐIỂM MỰC: đổi góc không làm nét chữ và độ ấn thay đổi. Hệ tọa độ, góc: he_truc.py (R = Rz·Ry·Rx, +Z của bút ra mũi).
Mọi cổng kiểm an toàn phía sau (giới hạn khớp, tốc độ, gia tốc, oracle C) giữ nguyên.
"""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
from scipy.interpolate import CubicSpline, make_interp_spline
from scipy.ndimage import gaussian_filter1d, minimum_filter1d

from ..a_ghep_chu.goc_but import _dat_goc, _phang, _tach
from ..dung_chung.he_truc import R_sang_rpy_deg_lien_tuc, giay_sang_base, rpy_deg_sang_R
from ..dung_chung.quy_dao import QuyDao

MAC_DINH: Dict[str, Any] = {
    "bat": True,
    "v_viet_mm_s": 20.0,        # tốc độ kéo bút trên giấy
    "v_nhac_mm_s": 60.0,        # tốc độ khi nhấc bút
    "a_dau_but_mm_s2": 120.0,   # gia tốc đầu bút lớn nhất, dọc nét và vuông góc nét
    "ty_le_gia_toc_khop": 0.6,  # phần của trần gia tốc khớp được dùng
    "t_em_s": 0.20,             # thời gian đổi gia tốc
    "doc_mm": 3.5,              # quãng vừa kéo vừa ấn ở đầu nét, vừa kéo vừa nhấc ở cuối nét
    "cao_nhac_mm": 12.0,        # độ cao nhấc bút giữa hai nét
    # Mức riêng cho lúc bút đã rời giấy quá dem_mm (…_nhac) và sau nét cuối cùng (…_ve). None: như trên giấy, tức là cách cũ. Bộ số đã chọn: CHAM_DOI_CHIEU.
    "a_nhac_mm_s2": None, "ty_le_gia_toc_khop_nhac": None, "v_ve_mm_s": None, "a_ve_mm_s2": None, "ty_le_gia_toc_khop_ve": None, "dem_mm": 5.0,
    # Chỗ khớp đổi chiều: ma sát đảo dấu trong vài chục xung đầu nên tay bị giật, giật càng mạnh khi khớp đảo chiều càng gấp. Trần gia tốc riêng cho từng khớp 1..5 ở đó, là phần của trần gia tốc khớp
    # (15 vòng/s²; 0: không hạn chế), áp dụng trong xung_doi_chieu xung hai bên chỗ đổi chiều. None: tắt.
    # v_doi_chieu_min_mm_s: chậm tới đây là đủ, chậm nữa thì mực loang mà rung không giảm thêm.
    "ty_le_doi_chieu": None, "xung_doi_chieu": 20.0, "v_doi_chieu_min_mm_s": 0.0,
    "ty_le_gia_toc_home": 1.0,  # đường HOME → giấy và giấy → HOME: phần của trần gia tốc khớp được dùng
    "giu_goc": False,           # đi chậm hơn lịch thường ở đâu thì vẫn giữ đúng độ lượn góc của lịch thường ở đó, để nét chữ không đổi
}
# Đi chậm qua chỗ khớp 2 đến 5 đổi chiều (ma sát đảo dấu ở đó: 14 % thời gian nhưng 29 % năng lượng rung), chỗ khác giữ tốc độ cũ, lấy lại thời gian ở chỗ không viết. Số đo: BAO_CAO_6.md.
# Bật, tắt bằng khóa "cham_doi_chieu" trong mục "duong_lien_mach" của configs/ti_le_chu_viet.json (loc_quy_dao.py đọc cùng khóa này).
CHAM_DOI_CHIEU: Dict[str, Any] = {"v_viet_mm_s": 23.0, "ty_le_doi_chieu": [0.0, 0.012, 0.08, 0.08, 0.12], "xung_doi_chieu": 20.0, "v_doi_chieu_min_mm_s": 6.0, "giu_goc": True,
                                  "v_nhac_mm_s": 100.0, "a_nhac_mm_s2": 200.0, "ty_le_gia_toc_khop_nhac": 0.75, "v_ve_mm_s": 150.0, "a_ve_mm_s2": 600.0, "ty_le_gia_toc_khop_ve": 0.93}
# CHẠY ÊM (28/12/2026, mặc định): bút đi chậm hơn một chút nhưng đều, đổi tốc độ từ từ, cả lúc nhấc bút lẫn lúc đi, về HOME. Ở chỗ khớp đổi chiều chỉ chậm lại vừa phải, không tụt xuống 6 mm/s như trên.
# giu_goc tắt: không lượn góc sẵn theo lịch nhanh cũ nữa, đi chậm tới đâu thì nét sát đường chữ tới đó.
# Các số là lựa chọn, dò bằng mô phỏng trên 12 chữ rồi kiểm trên mọi chữ và từ. Trong mục "duong_lien_mach" của
# configs/ti_le_chu_viet.json: "chay_em": {"v_viet_mm_s": 15} đổi tốc độ viết; "chay_em": false thì tắt, dùng bộ số ở trên.
CHAY_EM: Dict[str, Any] = {**CHAM_DOI_CHIEU, "giu_goc": False, "v_viet_mm_s": 15.0, "v_doi_chieu_min_mm_s": 11.0, "a_dau_but_mm_s2": 50.0, "ty_le_gia_toc_khop": 0.35, "t_em_s": 0.30,
                           "v_nhac_mm_s": 70.0, "a_nhac_mm_s2": 120.0, "ty_le_gia_toc_khop_nhac": 0.5, "v_ve_mm_s": 100.0, "a_ve_mm_s2": 250.0, "ty_le_gia_toc_khop_ve": 0.6, "ty_le_gia_toc_home": 0.4}
CAU_HINH = Path(__file__).resolve().parents[2] / "configs" / "ti_le_chu_viet.json"
# Ô "Tốc độ viết" ở Tab 5. Từ 25 mm/s trở lên phải nâng gia tốc đầu bút từ 50 lên 100 mm/s², không thì chữ nhỏ không kịp đạt tốc độ đó. Trần tốc độ, gia tốc động cơ không đổi.
# Mô phỏng mã C, 4 chữ (29/12), 15 → 30 mm/s: thời gian giảm khoảng 30 %, nét lệch lớn nhất 0,07 → 0,12 mm, rung khi chạy LQG 7–9 → 9–12 µm.
MUC_TOC_DO: Dict[int, Dict[str, float]] = {15: {"v_viet_mm_s": 15.0}, 20: {"v_viet_mm_s": 20.0}, 25: {"v_viet_mm_s": 25.0, "a_dau_but_mm_s2": 100.0},
                                           30: {"v_viet_mm_s": 30.0, "a_dau_but_mm_s2": 100.0}, 40: {"v_viet_mm_s": 40.0, "a_dau_but_mm_s2": 100.0}}
_DANG_CHON: Dict[str, float] = {}      # mức đang chọn; rỗng là theo file cấu hình


def chon_toc_do(v_mm_s: Optional[int]) -> None:
    """Chọn tốc độ viết cho các lịch lập sau đó (chỉ trong bộ nhớ). None: theo configs/ti_le_chu_viet.json."""
    moi = {} if v_mm_s is None else MUC_TOC_DO[int(v_mm_s)]; _DANG_CHON.clear(); _DANG_CHON.update(moi)


BUOC_MM = 0.4                   # khoảng cách điểm trên đường đi
KEO_DAI_MM = 1.5


def tuy_chon(ghi_de: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    d = dict(MAC_DINH)
    try:
        d.update(json.loads(CAU_HINH.read_text(encoding="utf-8")).get("duong_lien_mach") or {})
    except (OSError, ValueError):
        pass
    d.update(ghi_de or {})
    if d.get("cham_doi_chieu"):
        em = d.get("chay_em"); d.update({**CHAY_EM, **(em if isinstance(em, dict) else {}), **_DANG_CHON} if em else CHAM_DOI_CHIEU)      # ghi số trong mục "chay_em" thì số đó được ưu tiên
    return d


def cfg_giay_tu_meta(meta: Any) -> Dict[str, Any]:
    """Vị trí tờ giấy trong hệ robot mà tool đã ghi kèm chuỗi ghép chữ."""
    m = meta if isinstance(meta, dict) else {}
    v = (m.get("ti_le_chu_viet") or {}).get("vi_tri_giay") or m.get("vi_tri_giay") or {}
    tam = v.get("tam_xy_mm") or v.get("letter_center_robot_mm") or [400.0, 0.0]
    return {"letter_center_robot_mm": [float(tam[0]), float(tam[1])], "paper_z_robot_mm": float(v.get("paper_z_robot_mm", 0.0) or 0.0),
            "paper_yaw_deg": float(v.get("paper_yaw_deg", 0.0) or 0.0), "z_offset_mm": float(v.get("z_offset_mm", 0.0) or 0.0), "paper_plane": dict(v.get("paper_plane") or {})}


def _dai(P: np.ndarray) -> np.ndarray:
    return np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]


def _muot(s: np.ndarray, Y: np.ndarray, sigma: float, buoc: float = 0.2) -> Tuple[np.ndarray, np.ndarray]:
    """Lấy mẫu lại đều `buoc` rồi làm trơn Gauss, hai đầu đứng yên (phản xạ lẻ). Trả (s_mới, Y_mới)."""
    n = max(6, int(np.ceil(s[-1] / buoc)) + 1)
    g = np.linspace(0.0, s[-1], n)
    Z = np.column_stack([np.interp(g, s, c) for c in Y.T])
    k = min(sigma, s[-1] / 6.0) / g[1]
    if k > 0.3:
        nen = Z[0] + (Z[-1] - Z[0]) * (g / g[-1])[:, None]
        m = min(n - 1, int(4 * k) + 1)
        D = Z - nen
        D = np.vstack([-D[m:0:-1], D, -D[-2:-m - 2:-1]])
        Z = nen + gaussian_filter1d(D, k, axis=0)[m:m + n]
    return g, Z


def _doc_len(x: np.ndarray) -> np.ndarray:
    """0 → 1 trơn tới đạo hàm bậc 2."""
    x = np.clip(x, 0.0, 1.0)
    return x ** 3 * (10.0 - 15.0 * x + 6.0 * x * x)


def _net_tren_giay(M: np.ndarray, z: np.ndarray, u: np.ndarray, doc: float, keo: float = KEO_DAI_MM) -> Optional[np.ndarray]:
    """Một nét: (mực x, mực y, z, nghiêng phẳng ux, uy) cách đều, có dốc vào và dốc ra. None nếu nét là một điểm."""
    s = _dai(M)
    giu = np.r_[True, np.diff(s) > 1e-6]
    if giu.sum() < 2 or s[-1] < 0.3:
        return None
    s, M, z, u = s[giu], M[giu], z[giu], u[giu]
    g, Y = _muot(s, np.column_stack([M, z, u]), 0.6)
    k = min(5, len(g) - 1); n = max(1, int(round(min(keo, 0.15 * g[-1]) / g[1])))      # mực thật phủ quá đầu tim nét nửa bề rộng: kéo dài hai đầu một chút để dốc ấn không làm hụt nét
    t0, t1 = _don_vi(Y[0, :2] - Y[k, :2]), _don_vi(Y[-1, :2] - Y[-1 - k, :2])
    truoc, sau = np.repeat(Y[:1], n, 0), np.repeat(Y[-1:], n, 0); truoc[:, :2] += np.arange(n, 0, -1)[:, None] * g[1] * t0; sau[:, :2] += np.arange(1, n + 1)[:, None] * g[1] * t1
    Y = np.vstack([truoc, Y, sau]); g = np.arange(len(Y)) * g[1]
    L = g[-1]
    d = min(doc, 0.45 * L)
    an = float(np.interp(d, g, Y[:, 2])), float(np.interp(L - d, g, Y[:, 2]))
    # trong đoạn dốc: độ ấn đi từ 0 tới đúng độ ấn của nét ở cuối dốc
    Y[:, 2] = np.where(g < d, np.minimum(Y[:, 2], an[0]), np.where(g > L - d, np.minimum(Y[:, 2], an[1]), Y[:, 2])) * _doc_len(g / d) * _doc_len((L - g) / d)
    return np.column_stack([g, Y])


def _net_dau_cham(tam: np.ndarray, u: np.ndarray, u_mm: float) -> np.ndarray:
    """Dấu chấm tròn: cùng dạng trả về với _net_tren_giay. Mực là hình tròn đường kính `dau_nang_max_u`, nét rộng `be_rong_u`, nên tâm bút đi vòng tròn bán kính bằng nửa phần chênh.
    Nửa vòng đầu vừa ấn xuống vừa ra dần tới vòng tròn, một vòng đều, nửa vòng cuối vào lại tâm và nhấc. Ở hai đầu bút chỉ đi thẳng đứng."""
    from ..a_ghep_chu.do_dam_net import bang_de_an
    from ..a_ghep_chu.ti_le_chu_viet import canh_dau_nang_u, doc_cau_hinh_ti_le_chu_viet

    canh, rong_u = canh_dau_nang_u(doc_cau_hinh_ti_le_chu_viet()); an, rong = bang_de_an(); w = float(np.clip(rong_u * u_mm, rong[0], rong[-1]))
    r = max(0.5 * ((canh + rong_u) * u_mm - w), 0.3); sau = float(np.interp(w, rong, an))
    f = np.linspace(0.0, 4 * np.pi, 801); vao = np.clip(np.minimum(f, 4 * np.pi - f) / np.pi, 0.0, 1.0); ban_kinh = r * _doc_len(vao)
    Y = np.column_stack([tam[0] + ban_kinh * np.cos(f), tam[1] + ban_kinh * np.sin(f), -sau * np.sin(0.5 * np.pi * vao), np.repeat(u[None], len(f), 0)])
    return np.column_stack([_dai(Y[:, :3]), Y])


def _cau_nhac(A: np.ndarray, B: np.ndarray, ta: np.ndarray, tb: np.ndarray, cao: float, buoc: float) -> np.ndarray:
    """Đường nhấc bút từ A tới B (x, y, z) với hướng vào ta, hướng ra tb: trơn tới bậc 2 ở hai đầu, đỉnh cao `cao` trên giấy."""
    kc = float(np.linalg.norm(B[:2] - A[:2]))
    d = 0.9 * (kc + 1.1 * cao)
    # Hermite bậc 5: vị trí, đạo hàm bậc 1 theo hướng nét, đạo hàm bậc 2 bằng 0
    n = max(40, int(np.ceil((kc + 2.6 * cao) / buoc)))
    x = np.linspace(0.0, 1.0, n + 1)
    h0 = 1 - 10 * x**3 + 15 * x**4 - 6 * x**5; h1 = x - 6 * x**3 + 8 * x**4 - 3 * x**5
    k0 = 10 * x**3 - 15 * x**4 + 6 * x**5; k1 = -4 * x**3 + 7 * x**4 - 3 * x**5
    P = h0[:, None] * A + h1[:, None] * (d * ta) + k0[:, None] * B + k1[:, None] * (d * tb)
    dinh = 64.0 * x**3 * (1 - x) ** 3
    P[:, 2] += dinh * max(0.0, cao - float(np.interp(0.5, x, P[:, 2])))
    return P


def dung_duong(qd: QuyDao, cfg_giay: Optional[Dict[str, Any]] = None, tc: Optional[Dict[str, Any]] = None) -> Tuple[np.ndarray, np.ndarray, np.ndarray, Dict[str, Any]]:
    """QuyDao ghép chữ → đường đi liền mạch. Trả (xyz mũi bút hệ robot, R (n,3,3), bút trên giấy, thông tin)."""
    c = tuy_chon(tc)
    cfg = cfg_giay or {"letter_center_robot_mm": [400.0, 0.0], "paper_z_robot_mm": 0.0, "paper_yaw_deg": 0.0}
    Rg, goc = giay_sang_base(cfg)
    goc = np.asarray(goc, float) + [0.0, 0.0, float(cfg.get("z_offset_mm", 0.0) or 0.0)]
    p = (np.asarray(qd.xyz_mm, float) - goc) @ Rg
    muc, truc = _tach(p, np.einsum("ji,njk->nik", Rg, rpy_deg_sang_R(np.asarray(qd.rpy_deg, float))))
    u, z, pd = _phang(truc), np.minimum(p[:, 2], 0.0), np.asarray(qd.but_xuong, bool)
    m = np.diff(np.r_[0, pd.astype(int), 0]); nhom = list(zip(np.flatnonzero(m == 1), np.flatnonzero(m == -1)))
    co = float(np.clip(float((qd.meta or {}).get("co_chu_mm") or 40.0) / 40.0, 0.4, 1.5))          # các quãng vào nét, ra nét tính ở cỡ chữ 40 mm
    net: List[np.ndarray] = []; cham: List[bool] = []; ds_cham = set((qd.meta or {}).get("net_cham") or ()); u_mm = float((qd.meta or {}).get("co_chu_mm") or 40.0)
    for k, (a, b) in enumerate(nhom):
        if k in ds_cham:
            net.append(_net_dau_cham(0.5 * (muc[a:b].min(0) + muc[a:b].max(0)), np.median(u[a:b], axis=0), u_mm)); cham.append(True)
            continue
        y = _net_tren_giay(muc[a:b], z[a:b], u[a:b], float(c["doc_mm"]) * co, KEO_DAI_MM * co) if b - a > 1 else None
        if y is not None:
            net.append(y); cham.append(False)
    if not net:
        raise ValueError("không có nét nào trên giấy")
    cao = float(c["cao_nhac_mm"])
    huong = lambda y, dau: _don_vi(y[min(5, len(y) - 1)] - y[0]) if dau else _don_vi(y[-1] - y[max(-6, -len(y))])
    ra, xuong = [], []
    dinh = max(cao, float(p[~pd, 2].max(initial=cao)) if (~pd).any() else cao)

    def them_khong(P, u0, u1):
        s = _dai(P); f = _doc_len(s / max(s[-1], 1e-9))
        # P đang là quỹ đạo điểm mực kéo dài + độ cao; góc đổi dần theo quãng đường
        ra.append(np.column_stack([P, u0 + f[:, None] * (u1 - u0)])); xuong.append(np.zeros(len(P), bool))

    vao = lambda i: np.array([0.0, 0.0, -1.0]) if cham[i] else np.r_[huong(net[i][:, 1:3], True), 0.0]       # hướng đi lúc chạm giấy và lúc rời giấy
    roi = lambda i: np.array([0.0, 0.0, 1.0]) if cham[i] else np.r_[huong(net[i][:, 1:3], False), 0.0]
    ta = vao(0)
    A0 = np.r_[net[0][0, 1:3] - 6.0 * ta[:2], dinh]                      # điểm bắt đầu: phía sau đầu nét, trên cao
    them_khong(_xuong_net(A0, np.r_[net[0][0, 1:3], 0.0], ta), net[0][0, 4:6], net[0][0, 4:6])
    for i, y in enumerate(net):
        Q = np.column_stack([y[:, 1:4], y[:, 4:6]])
        ra.append(Q); xuong.append(np.ones(len(Q), bool))
        t1 = roi(i)
        if i + 1 < len(net):
            w = net[i + 1]; t0 = vao(i + 1)
            them_khong(_cau_nhac(np.r_[y[-1, 1:3], 0.0], np.r_[w[0, 1:3], 0.0], t1, t0, cao, BUOC_MM), y[-1, 4:6], w[0, 4:6])
        else:
            B0 = np.r_[y[-1, 1:3] + 6.0 * t1[:2], dinh]
            them_khong(_xuong_net(B0, np.r_[y[-1, 1:3], 0.0], -t1)[::-1], y[-1, 4:6], y[-1, 4:6])
    X = np.vstack([ra[0]] + [k[1:] for k in ra[1:]]); tren = np.concatenate([xuong[0]] + [k[1:] for k in xuong[1:]])
    # lấy mẫu lại đều theo quãng đường của mũi bút
    tip, _ = _dat_goc(X[:, :2], X[:, 2], X[:, 3:5])
    s = _dai(tip); giu = np.r_[True, np.diff(s) > 1e-7]; s, X, tren = s[giu], X[giu], tren[giu]
    n = max(8, int(np.ceil(s[-1] / BUOC_MM))); g = np.linspace(0.0, s[-1], n + 1)
    Y = np.column_stack([np.interp(g, s, k) for k in X.T]); Y = np.column_stack([_tron_nhe(k) for k in Y.T])
    tr = np.interp(g, s, tren.astype(float)) > 0.5
    Y[:, 2] = np.where(tr, np.minimum(Y[:, 2], 0.0), np.maximum(Y[:, 2], 0.0))
    tip, R = _dat_goc(Y[:, :2], Y[:, 2], Y[:, 3:5])
    return tip @ Rg.T + goc, np.einsum("ij,njk->nik", Rg, R), tr, {"bat": True, "so_net": len(net), "dai_mm": round(float(s[-1]), 1), "thong_so": c}


def _don_vi(v: np.ndarray) -> np.ndarray:
    return v / max(float(np.linalg.norm(v)), 1e-9)


def _tron_nhe(y: np.ndarray, k: float = 1.2) -> np.ndarray:
    m = 8
    e = np.r_[2 * y[0] - y[m:0:-1], y, 2 * y[-1] - y[-2:-m - 2:-1]]
    return gaussian_filter1d(e, k)[m:-m]


def _xuong_net(A: np.ndarray, B: np.ndarray, tb: np.ndarray, n: int = 60) -> np.ndarray:
    """Từ trên cao (đứng yên) xuống đầu nét B, tới nơi thì đang đi theo hướng tb."""
    d = float(np.linalg.norm(B - A))
    x = np.linspace(0.0, 1.0, n + 1)
    k0 = 10 * x**3 - 15 * x**4 + 6 * x**5; k1 = -4 * x**3 + 7 * x**4 - 3 * x**5
    h1 = x - 6 * x**3 + 8 * x**4 - 3 * x**5
    return A + k0[:, None] * (B - A) + k1[:, None] * (0.8 * d * tb) + h1[:, None] * np.array([0.0, 0.0, -0.8 * d])


def giai_khop(xyz: np.ndarray, R: np.ndarray, q0_do: np.ndarray, q_min_do=None, q_max_do=None) -> np.ndarray:
    """IK lần lượt từng điểm, giữ một nhánh khớp từ đầu tới cuối. Trả góc khớp (độ)."""
    from ..a_ghep_chu.lam_min_quy_dao import ik_newton
    q = np.empty((len(xyz), 6)); t = np.radians(np.asarray(q0_do, float)); truoc = None
    for i in range(len(xyz)):
        d = t if truoc is None else 2 * t - truoc
        k, ok = ik_newton(xyz[i], R[i], d)
        if not ok or np.abs(k - t).max() > np.radians(8.0 if i else 60.0):
            raise ValueError(f"IK không giải được ở điểm {i}")
        truoc, t = (t if i else k), k
        q[i] = np.degrees(k)
    if q_min_do is not None and (np.any(q < np.asarray(q_min_do) - 1e-9) or np.any(q > np.asarray(q_max_do) + 1e-9)):
        raise ValueError("vượt giới hạn khớp")
    return q


def dung_lai(qd: QuyDao, *, cfg_giay=None, tc=None, q_min_do=None, q_max_do=None) -> Tuple[QuyDao, Dict[str, Any]]:
    """QuyDao ghép chữ → QuyDao liền mạch, điểm cách đều BUOC_MM. Lỗi thì ném ValueError để nơi gọi dùng cách cũ."""
    xyz, R, tr, info = dung_duong(qd, cfg_giay, tc)
    i0 = int(np.flatnonzero(np.asarray(qd.but_xuong, bool))[0])
    j0 = int(np.flatnonzero(tr)[0])
    # giải từ đầu nét đầu tiên ra hai phía, bắt đầu bằng góc khớp tool đã giải
    q1 = giai_khop(xyz[j0:], R[j0:], np.asarray(qd.q_deg, float)[i0], q_min_do, q_max_do)
    q2 = giai_khop(xyz[:j0 + 1][::-1], R[:j0 + 1][::-1], q1[0], q_min_do, q_max_do)[::-1]
    q = np.vstack([q2[:-1], q1])
    rpy = R_sang_rpy_deg_lien_tuc(R, np.asarray(qd.rpy_deg, float)[0])
    s = _dai(xyz); t = s / float(info["thong_so"]["v_viet_mm_s"]) + 1e-6 * np.arange(len(s))
    moi = QuyDao(t_s=t, xyz_mm=xyz, rpy_deg=(rpy + 180.0) % 360.0 - 180.0, but_xuong=tr, q_deg=q, meta=dict(qd.meta or {}))
    moi.meta["duong_lien_mach"] = info
    return moi, info


def tran_toc_do(q_do: np.ndarray, xyz: np.ndarray, tren_giay: np.ndarray, toc_do: np.ndarray, gia_toc: np.ndarray, tc: Dict[str, Any], xung_moi_do: Optional[np.ndarray] = None):
    """Tốc độ mũi bút lớn nhất cho phép tại từng điểm, đã san phẳng. toc_do, gia_toc: trần từng khớp (độ/s, độ/s²). Trả (s, v, gia tốc dọc đường, spline góc khớp)."""
    s = _dai(xyz); h = s[-1] / (len(s) - 1); sp = make_interp_spline(s, q_do, k=5); xs = make_interp_spline(s, xyz, k=5)
    q1, q2 = np.abs(sp(s, 1)), np.abs(gaussian_filter1d(sp(s, 2), 1.5, axis=0)); cong = np.linalg.norm(gaussian_filter1d(xs(s, 2), 1.5, axis=0), axis=1)
    i = np.arange(len(s)); g = np.flatnonzero(tren_giay); k = np.clip(np.searchsorted(g, i), 1, max(len(g) - 1, 1)) if len(g) > 1 else None
    xa = np.minimum(np.abs(s - s[g[k - 1]]), np.abs(s - s[g[k]])) if k is not None else np.full(len(s), 1e9)                      # quãng đường tới chỗ bút chạm giấy gần nhất
    r = _doc_len(xa / max(float(tc["dem_mm"]), 1e-6)); sau = (i > g[-1]) if len(g) else np.zeros(len(s), bool)                  # viết xong nét cuối thì không còn gì để rung hỏng: đi nhanh hết mức
    muc = lambda a, *b: float(next((tc[x] for x in b if tc.get(x) is not None), tc[a]))                                             # khóa riêng để trống thì dùng mức chung
    pha = lambda a, b, c: float(tc[a]) + (np.where(sau, muc(a, c, b), muc(a, b)) - float(tc[a])) * r                               # sát giấy theo mức trên giấy, xa dần thì theo mức nhấc bút
    A = 0.7 * gia_toc * pha("ty_le_gia_toc_khop", "ty_le_gia_toc_khop_nhac", "ty_le_gia_toc_khop_ve")[:, None]; an = pha("a_dau_but_mm_s2", "a_nhac_mm_s2", "a_ve_mm_s2")
    v = np.where(tren_giay, float(tc["v_viet_mm_s"]), np.where(sau, muc("v_nhac_mm_s", "v_ve_mm_s"), float(tc["v_nhac_mm_s"])))
    v = np.minimum(v, (0.9 * toc_do / np.maximum(q1, 1e-9)).min(1))         # trần tốc độ khớp
    v = np.minimum(v, np.sqrt((A / np.maximum(q2, 1e-9)).min(1)))           # trần gia tốc khớp ở chỗ đường khớp cong
    v = np.minimum(v, np.sqrt(an / np.maximum(cong, 1e-9)))                 # gia tốc vuông góc nét
    if tc.get("ty_le_doi_chieu") and xung_moi_do is not None:
        d1, W = sp(s, 1), float(tc["xung_doi_chieu"])
        for j, ty in enumerate(tc["ty_le_doi_chieu"]):
            if not ty:
                continue
            x = q_do[:, j] * xung_moi_do[j]; chieu = np.where(d1[:, j] < 0, -1, 1); moc = np.r_[0, np.flatnonzero(np.diff(chieu)) + 1, len(s) - 1]
            for n in range(1, len(moc) - 1):
                i, a, b = moc[n], moc[n], moc[n]
                if r[i] > 0.5 or min(abs(x[i] - x[moc[n - 1]]), abs(x[i] - x[moc[n + 1]])) < 6.0:      # bút đang ở cao, hoặc chỉ rung rinh vài xung: ma sát chưa kịp đảo hẳn
                    continue
                while a > moc[n - 1] and abs(x[a] - x[i]) < W:
                    a -= 1
                while b < moc[n + 1] and abs(x[b] - x[i]) < W:
                    b += 1
                v[a:b + 1] = np.minimum(v[a:b + 1], max(float(tc["v_doi_chieu_min_mm_s"]), float(np.sqrt(float(ty) * gia_toc[j] / max(q2[a:b + 1, j].max(), 1e-9)))))
    w = max(3, int(round(2.0 / h)) | 1)                                     # lấy mức thấp nhất trong lân cận rồi trung bình: hãm trước chỗ cong, tăng lại từ từ
    v = gaussian_filter1d(minimum_filter1d(v, w, mode="nearest"), w / 4.0, mode="nearest")
    return s, v, np.minimum(an, (A / np.maximum(q1, 1e-9)).min(1)), sp


def _toc_do(ds: np.ndarray, tran: np.ndarray, at: np.ndarray) -> np.ndarray:
    """Tốc độ tại từng điểm: không vượt trần, tăng tốc và hãm không quá at, đứng yên ở hai đầu."""
    v2 = tran ** 2; v2[0] = v2[-1] = 0.0
    for i in range(1, len(v2)):
        v2[i] = min(v2[i], v2[i - 1] + 2 * at[i - 1] * ds[i - 1])
    for i in range(len(v2) - 2, -1, -1):
        v2[i] = min(v2[i], v2[i + 1] + 2 * at[i + 1] * ds[i])
    return np.sqrt(v2)


def _tron_truoc(q: np.ndarray, xyz: np.ndarray, tr: np.ndarray, V: np.ndarray, A: np.ndarray, c: Dict[str, Any], sc: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Bộ lọc theo thời gian ở bước sau (loc_quy_dao.py) lượn tròn góc nhiều hay ít tùy tốc độ tới đó. Chỗ nào đi chậm hơn lịch thường thì lượn trước đúng phần còn thiếu, nên nét chữ giữ nguyên như lịch thường."""
    from .loc_quy_dao import tuy_chon as loc_tc

    s, t0, a0, sp = tran_toc_do(q, xyz, tr, V, A, tuy_chon({"cham_doi_chieu": False}), sc); _, t1, a1, _ = tran_toc_do(q, xyz, tr, V, A, c, sc); ds = np.diff(s); xs = make_interp_spline(s, xyz, k=5)
    sg = np.sqrt(np.maximum(_toc_do(ds, t0, a0) ** 2 - _toc_do(ds, t1, a1) ** 2, 0.0) * sum((w * 1e-3) ** 2 for w in loc_tc()["cua_so_ms"]) / 12); sg = gaussian_filter1d(sg, 1.0, mode="nearest")
    q2, x2 = np.zeros_like(q), np.zeros_like(xyz)
    for u, w in ((0.0, 8 / 15), (1.355626, 0.2220759), (-1.355626, 0.2220759), (2.856970, 0.0112574), (-2.856970, 0.0112574)):       # trung bình có trọng số Gauss, tính bằng 5 điểm
        z = np.clip(s + u * sg, 0.0, s[-1]); q2 += w * sp(z); x2 += w * xs(z)
    q2[[0, -1]], x2[[0, -1]] = q[[0, -1]], xyz[[0, -1]]; return q2, x2


def lap_lich(qd: QuyDao, scales: Sequence[float], max_rate: Sequence[float], max_accel: Sequence[float], *, interval_us: int = 20000, tc: Optional[Dict[str, Any]] = None):
    """QuyDao liền mạch → (điểm [t, 6 góc] cách đều, bút trên giấy, thông tin). Cùng dạng trả về với lap_lich_d2_khong_deu."""
    c = tuy_chon(tc); sc = np.asarray(scales, float); V, A = np.asarray(max_rate, float) / sc, np.asarray(max_accel, float) / sc
    q, xyz, tr = np.asarray(qd.q_deg, float), np.asarray(qd.xyz_mm, float), np.asarray(qd.but_xuong, bool); dt = interval_us * 1e-6
    if c.get("giu_goc"):
        q, xyz = _tron_truoc(q, xyz, tr, V, A, c, sc)
    At = A * np.array([0.93 / 0.97, 1, 1, 1, 1, 1])                         # khớp 1: 6 vòng/s² = 9,6 xung mỗi nút 20 ms, nên đoạn dài trên 9 xung (5,63 vòng/s²) không làm tròn ra số nguyên được mà vẫn dưới trần
    s, tran, at, sp = tran_toc_do(q, xyz, tr, V, A, c, sc); ds = np.diff(s); ham = np.ones(len(s)); f = 0.002; m = max(1, int(round(float(c["t_em_s"]) / f))); so_vong = 0
    while True:
        v = _toc_do(ds, tran * ham, at); t = np.r_[0.0, np.cumsum(2 * ds / np.maximum(v[1:] + v[:-1], 1e-6))]
        st = np.interp(np.arange(0.0, t[-1] + f, f), t, s)
        for k in (m, max(1, m // 2)):                                       # đổi gia tốc từ từ: trung bình trượt hai lần theo thời gian
            st = np.convolve(np.r_[np.zeros(k - 1), st, np.full(k - 1, s[-1])], np.ones(k) / k, "valid")
        T = (len(st) - 1) * f; n = max(2, int(np.ceil(T / dt))); x = np.arange(n + 1) * dt
        so = np.clip(np.interp(x * (T / x[-1]), np.arange(len(st)) * f, st), 0.0, s[-1]); so[0], so[-1] = 0.0, s[-1]
        Q = sp(so); Q[0], Q[-1] = q[0], q[-1]; D = np.diff(Q, axis=0)
        r = np.maximum((np.abs(np.diff(D, axis=0)) / dt ** 2 / At).max(1), ((np.abs(D) / dt / V).max(1)[:-1]) ** 2)
        if r.max() <= 0.97:
            break
        so_vong += 1
        if so_vong > 200:
            raise RuntimeError("không hạ được gia tốc khớp vào giới hạn")
        hs = np.ones(len(s))                                                # các nút vượt trần sát nhau: lấy mức hãm mạnh nhất. Trước đây nhân dồn từng nút nên chữ 10 mm có khi bị hãm tới gần đứng yên (PHƯỢNG: 732 giây)
        for i in np.flatnonzero(r > 0.97):                                  # chỉ hãm thêm ngay quanh chỗ vượt trần
            g = so[i + 1]; w = max(1.5, 0.25 * (so[min(i + 6, n)] - so[max(i - 4, 0)]) / dt / 10.0 * 2.0); k = np.clip(1 - np.abs(s - g) / w, 0, 1); k = k * k * (3 - 2 * k)
            hs = np.minimum(hs, 1 - (1 - max(0.8, min(0.98, 0.97 / r[i]))) * k)
        ham = ham * hs
    pd = np.interp(so, s, tr.astype(float)) > 0.5
    return np.column_stack([x, Q]), pd, {"so_nut_goc": len(q), "so_nut_nen": len(q), "dt_us": int(interval_us), "kieu": "lien_mach", "so_vong_ham": so_vong, "gia_toc_so_voi_tran": round(float(r.max()), 3),
                                         "max_dz_but_xuong_mm": 0.0, "max_dxy_but_xuong_mm": 0.0}
