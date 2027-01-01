"""BƯỚC 9: lực ấn bút. Robot không đo lực: bút ấn xuống càng sâu thì nét càng rộng, nên lực được điều khiển bằng ĐỘ ẤN Z (mm).

VÀO   06_thu_tu_net.json (bề rộng mực), 07_net_don_gian.json
RA    09_luc_an.csv    net, s_mm, be_rong_muc_mm (bề rộng mực đo được, thu về cỡ viết), be_rong_viet_mm (bề rộng robot sẽ viết), an_mm (độ ấn, dương = xuống)

  1. Bề rộng đổi êm dọc nét: dao động ngắn hơn BUOC_SONG_MM bị san phẳng, giữ chỗ thanh chỗ đậm.
  2. Nhân một hệ số chung cho cả chữ để bề rộng trung bình bằng 0,14 lần cỡ chữ (chữ nào cũng đậm như nhau; riêng e lấy đúng độ đậm trong video).
  3. Đổi bề rộng ra độ ấn theo bảng ngòi bút, trong khoảng 0,3–7,9 mm, đổi không quá 0,35 mm mỗi mm kéo. Dốc ấn xuống ở đầu nét và nhấc lên ở cuối nét do tool thêm lúc lập lịch."""
from pathlib import Path
import numpy as np
from scipy.ndimage import median_filter
from scipy.sparse import diags
from scipy.sparse.linalg import splu
from ma_nguon.dung_chung.chung import AN_TOI_DA_MM, bang_ti_le, can, doc_json, ghi_csv
from ma_nguon.giai_doan_3_don_gian.b07_don_gian_net import gia_tri

BUOC_SONG_MM = 40.0         # 20 → 40: quãng bút lên xuống giảm 24 %, phủ mực giảm 0,7 điểm %, vẫn giữ nét thanh nét đậm
AN_NHO_NHAT_MM = 0.3
DOC_AN = 0.35               # mm ấn thêm cho mỗi mm kéo
BE_RONG_RIENG = {"E": 0.108}   # chữ e: bề rộng nét đo trong video chia cỡ chữ; đậm 0,14 thì bịt lòng chữ
NGOI_AN_MM = [1.0, 7.1, 11.0, 13.1, 15.0]                    # bảng của tool: ấn sâu bao nhiêu thì nét rộng bấy nhiêu
NGOI_RONG_MM = [3.0, 9.6, 11.2, 13.2, 17.2]


def be_rong_tu_an(z):
    return np.interp(z, NGOI_AN_MM, NGOI_RONG_MM)


def an_tu_be_rong(b):
    z = np.linspace(NGOI_AN_MM[0], AN_TOI_DA_MM, 141); return np.interp(b, be_rong_tu_an(z), z)


def tron_be_rong(s, b, L):
    n = len(s); h = s[1] - s[0]; T = diags([1.0, -2.0, 1.0], [0, 1, 2], shape=(n - 2, n)) / h ** 2; L = min(L, s[-1])
    return splu((diags(np.ones(n)) + (L / (2 * np.pi)) ** 4 * (T.T @ T)).tocsc()).solve(b)


def chay(d: Path, chu: str = "") -> dict:
    f1, f2 = can(d, "06_thu_tu_net.json", "07_net_don_gian.json"); G, N = doc_json(f1), doc_json(f2); tl = N["ti_le"]; so, ss, muc, tr = [], [], [], []
    for i, (x, n) in enumerate(zip(G["net"], N["net"])):
        x = np.asarray(x, float); s, P = gia_tri(n); Q = (x[:, :2] - N["tam_mm"]) * tl; f = np.linspace(0, 1, len(P)); t = np.linspace(0, 1, len(Q))
        # điểm gốc gần nhất, ưu tiên cùng tiến độ để chỗ nét cắt nhau không lấy nhầm bề rộng
        e = ((P[:, None] - Q[None]) ** 2).sum(2) + (60.0 * (f[:, None] - t[None])) ** 2; b = median_filter(x[e.argmin(1), 2] * tl, size=9, mode="nearest")          # bỏ gai do ghép nhầm
        so.append(np.full(len(s), i + 1)); ss.append(s); muc.append(b); tr.append(np.maximum(tron_be_rong(s, b, BUOC_SONG_MM), 0.2))
    w = np.concatenate(tr); bdd = bang_ti_le()["do_dam_net"]; dich = 40.0 * BE_RONG_RIENG.get(chu.strip().upper(), bdd["be_rong_u"]); lo, hi = NGOI_RONG_MM[0], float(be_rong_tu_an(AN_TOI_DA_MM)); a, c = 1e-3, 1e3
    for _ in range(60):                                             # tìm hệ số độ đậm sau khi đã kẹp trong khả năng của ngòi
        k = (a * c) ** 0.5; a, c = (k, c) if np.clip(w * k, lo, hi).mean() < dich else (a, k)
    z = np.maximum(an_tu_be_rong(np.clip(w * k, lo, hi)), AN_NHO_NHAT_MM); cat = np.cumsum([len(s) for s in ss])[:-1]; em = []
    for s, x in zip(ss, np.split(z, cat)):                           # độ ấn cũng đổi êm: không dốc quá DOC_AN
        L = 8.0; y = x
        while len(s) > 3 and np.abs(np.diff(y)).max() > DOC_AN * s[1] and L < 200:
            y, L = tron_be_rong(s, x, L), L * 1.25
        if np.abs(np.diff(y)).max() > DOC_AN * s[1] * 1.05:           # nét quá ngắn (dấu chấm): giữ một độ ấn
            y = np.full(len(s), float(x.mean()))
        em.append(np.clip(y, AN_NHO_NHAT_MM, AN_TOI_DA_MM))
    z = np.concatenate(em); b = be_rong_tu_an(z)
    ghi_csv(d / "09_luc_an.csv", {"net": np.concatenate(so), "s_mm": np.concatenate(ss), "be_rong_muc_mm": np.concatenate(muc), "be_rong_viet_mm": b, "an_mm": z}, 3)
    dz = np.concatenate([np.abs(np.diff(q)) for q in np.split(z, cat)])
    return {"an_mm": [round(float(x), 1) for x in np.percentile(z, [0, 50, 100])], "be_rong_viet_mm": [round(float(x), 1) for x in np.percentile(b, [0, 50, 100])], "he_so_do_dam": round(float(k), 2), "doc_lon_nhat_mm_mm": round(float(dz.max() / 0.5), 2)}
