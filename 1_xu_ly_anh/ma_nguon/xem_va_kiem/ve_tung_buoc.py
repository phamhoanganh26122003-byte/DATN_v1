"""Một hình 12 ô: ô số mấy vẽ đúng file mà bước số đó ghi ra. Dùng để xem nhanh và đưa vào thuyết minh.

VÀO   các file 01_… tới 12_… của một chữ
RA    00_12_buoc.png"""
from pathlib import Path
from unicodedata import normalize
import cv2
import numpy as np
from ma_nguon.dung_chung.chung import DU_LIEU, GIAY_MM, doc_anh, doc_csv, doc_json, ten_tep
from ma_nguon.dung_chung.tim_video import danh_sach
from ma_nguon.giai_doan_3_don_gian.b07_don_gian_net import gia_tri

XANH, CAM, LUC, XAM = "#1F5A94", "#C46A1B", "#2E7D5B", "#9A9A9A"
MAU = (XANH, CAM, LUC, "#8A4F9E")


def so(x: float) -> str:
    return f"{x:.1f}".replace(".", ",")


def anh_video(d: Path, chu: str, K, t_but, cham) -> np.ndarray:
    """Hai khung hình của video đầu vào: đang viết và cuối video. Vừa chạy từ video thì lấy ảnh ở 01_khung_hinh/; không có
    thì lấy ảnh cắt sẵn ở 0_du_lieu_vao/anh_tu_video (ba khung 640 × 360 xếp ngang, cách nhau 6 điểm ảnh, dòng chữ cao 32)."""
    luu = [i for i, a in enumerate(K["anh"]) if isinstance(a, str) and a and (d / "01_khung_hinh" / a).is_file()]
    if luu:
        giua = np.median(t_but[cham]) if cham.any() else K["t_s"][-1] / 2
        hai = [cv2.resize(doc_anh(d / "01_khung_hinh" / K["anh"][i], cv2.IMREAD_COLOR), (640, 360), interpolation=cv2.INTER_AREA) for i in (min(luu, key=lambda i: abs(K["t_s"][i] - giua)), luu[-1])]
    else:
        f = DU_LIEU / "anh_tu_video" / f"{ten_tep(chu)}.jpg"; dung = f.is_file() and normalize("NFC", doc_json(d / "01_video.json")["ten"]) == normalize("NFC", danh_sach()[chu]["ten_file"])
        hai = [doc_anh(f, cv2.IMREAD_COLOR)[32:392, x:x + 640] for x in (646, 1292)] if dung else [np.full((360, 640, 3), 235, np.uint8)] * 2
    return np.vstack([hai[0], np.full((12, 640, 3), 255, np.uint8), hai[1]])


def ve(d: Path, chu: str = "") -> Path:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 8, "axes.titlesize": 9, "axes.titlelocation": "left", "axes.labelsize": 8, "xtick.labelsize": 8, "ytick.labelsize": 8, "legend.fontsize": 8, "legend.frameon": False, "axes.spines.top": False, "axes.spines.right": False})
    fig, ax = plt.subplots(3, 4, figsize=(12, 9), layout="constrained"); ax = ax.ravel(); kiem = doc_json(d / "12_kiem_tra.json")
    B, muc, tim, net = doc_csv(d / "05_but_tren_giay.csv"), doc_anh(d / "04_muc.png") > 0, doc_csv(d / "04_tim_net.csv"), [np.array(n) for n in doc_json(d / "06_thu_tu_net.json")["net"]]
    N, G, A, T, Q = doc_json(d / "07_net_don_gian.json"), doc_csv(d / "08_goc_but.csv"), doc_csv(d / "09_luc_an.csv"), np.load(d / "10_du_lieu_tool.npz"), doc_csv(d / "11_quy_dao_robot.csv")
    r, c = np.nonzero(muc); w, h = GIAY_MM / 2; le = 12.0; x0, x1, y0, y1 = c.min() / 4 - w - le, c.max() / 4 - w + le, h - r.max() / 4 - le, h - r.min() / 4 + le

    def tren_giay(a, ten, nen=True):
        if nen:
            a.imshow(np.where(muc, 222, 255).astype(np.uint8), cmap="gray", vmin=0, vmax=255, extent=(-w, w, -h, h))
        a.set(xlim=(x0, x1), ylim=(y0, y1), aspect="equal", title=ten); a.set_xlabel("X giấy (mm)"); a.set_ylabel("Y giấy (mm)")

    cham = B["cham_giay"] > .5; K = doc_csv(d / "01_khung_hinh.csv"); ax[0].imshow(cv2.cvtColor(anh_video(d, chu, K, B["t_s"], cham), cv2.COLOR_BGR2RGB)); ax[0].set_title(f"1. Video: {len(K['t_s'])} khung hình, {so(K['t_s'][-1])} s")
    ax[0].axis("off")
    P = doc_csv(d / "02_tu_the_but.csv"); do = P["do_duoc"] > .5
    for k, m, g in zip("xyz", MAU, ("-", "--", ":")):
        ax[1].plot(P["t_s"], np.where(do, P[f"{k}_mm"], np.nan), g, color=m, lw=1.3, label=k)
    ax[1].legend(ncols=3, loc="lower center", bbox_to_anchor=(.5, .4)); ax[1].set(title="2. Khối mã trên bút, hệ máy quay", xlabel="Thời gian (s)", ylabel="Vị trí (mm)")
    ax[2].imshow(doc_anh(d / "03_giay.png"), cmap="gray", extent=(-w, w, -h, h)); ax[2].set(title="3. Tờ giấy đã nắn phẳng", xlabel="X giấy (mm)", ylabel="Y giấy (mm)")
    tren_giay(ax[3], "4. Vết mực và đường tim nét"); ax[3].plot(tim["x_mm"], tim["y_mm"], ".", color=XANH, ms=1.2)
    tren_giay(ax[4], "5. Mũi bút và phía đuôi bút ngả về"); X = np.column_stack([B["x_mm"], B["y_mm"]]); X[~cham] = np.nan; ax[4].plot(*X.T, color=XANH, lw=1.3)
    i = np.flatnonzero(cham)[::max(1, cham.sum() // 28)]; g = np.radians(B["huong_do"][i]); n = B["nghieng_do"][i] * .8; mx, my = B["muc_x_mm"][i], B["muc_y_mm"][i]
    ax[4].plot([mx, mx + n * np.cos(g)], [my, my + n * np.sin(g)], color=CAM, lw=.9); ax[4].plot(mx, my, ".", color=CAM, ms=4)
    tren_giay(ax[5], f"6. Thứ tự nét: {len(net)} nét"); tren = ax[5]
    for k, q in enumerate(net):
        m = MAU[k % 4]; tren.plot(q[:, 0], q[:, 1], color=m, lw=1.6); tren.plot(*q[0, :2], "o", color=m, ms=5); a, b = (0, 0) if len(q) < 4 else (len(q) // 2, min(len(q) - 1, len(q) // 2 + 3))
        tren.annotate(str(k + 1), q[0, :2], xytext=(5, 5), textcoords="offset points", weight="bold", fontsize=9)
        if b > a:
            tren.annotate("", q[b, :2], q[a, :2], arrowprops={"arrowstyle": "-|>", "color": m, "lw": 1.6, "mutation_scale": 13})
    s, tl, tam = 0, N["ti_le"], np.array(N["tam_mm"]); dk = [np.array(n["diem_dieu_khien"]) for n in N["net"]]
    for q in net:
        ax[6].plot(*((q[:, :2] - tam) * tl).T, color="#C9C9C9", lw=4, label="bước 6" if not s else None); s = 1
    for k, n in enumerate(N["net"]):
        ax[6].plot(*gia_tri(n, .25)[1].T, color=XANH, lw=1.3, label=None if k else "nét trơn"); ax[6].plot(*dk[k].T, "s", color=CAM, ms=3, label=None if k else "điểm điều khiển")
    ax[6].set(title=f"7. Nét đơn giản: {sum(len(q) for q in dk)} điểm điều khiển", aspect="equal", xlabel="X cỡ viết (mm)", ylabel="Y cỡ viết (mm)"); ax[6].margins(.06)
    dau = np.r_[0, np.cumsum([G["s_mm"][G["net"] == k].max() + 6 for k in np.unique(G["net"])])]; sg = G["s_mm"] + dau[G["net"].astype(int) - 1]
    for k in np.unique(G["net"]):
        o = G["net"] == k; ax[7].plot(sg[o], G["nghieng_do"][o], color=XANH, lw=1.6, label="đã đơn giản" if k == 1 else None); ax[8].plot(sg[o], A["be_rong_viet_mm"][o], "--", color=CAM, lw=1.3, label="bề rộng nét" if k == 1 else None); ax[8].plot(sg[o], A["an_mm"][o], color=XANH, lw=1.6, label="độ ấn Z" if k == 1 else None)
    ax[7].plot(sg, G["nghieng_video_do"], ".", color=CAM, ms=2.5, label="đo trong video"); ax[7].set(title="8. Góc nghiêng cán bút", xlabel="Quãng đường kéo (mm)", ylabel="Độ", ylim=(0, max(10., 1.32 * np.nanmax(np.r_[G["nghieng_do"], G["nghieng_video_do"]])))); ax[7].legend(ncols=2, loc="upper center")
    ax[8].set(title="9. Lực ấn: đổi qua độ ấn Z", xlabel="Quãng đường kéo (mm)", ylabel="mm", ylim=(0, 1.32 * A["be_rong_viet_mm"].max())); ax[8].legend(ncols=2, loc="upper center")
    R = T["rpy_deg"]; x = np.arange(len(R)); tr = T["but_xuong"].astype(bool)
    for k, (y, ten) in enumerate(((R[:, 0] - 180, "Roll − 180"), (R[:, 1], "Pitch"), (R[:, 2], "Yaw"))):
        ax[9].plot(x, (y + 180) % 360 - 180, ("-", "--", ":")[k], color=MAU[k], lw=1.4, label=ten)
    lo, hi = ax[9].get_ylim(); ax[9].set(title=f"10. Dữ liệu tool: góc ở {len(R)} điểm", xlabel="Số thứ tự điểm", ylabel="Độ, hệ robot", ylim=(lo, hi + .25 * (hi - lo))); ax[9].legend(ncols=3, loc="upper center", columnspacing=1, handlelength=1.6); ax[9].fill_between(x, 0, 1, where=tr, transform=ax[9].get_xaxis_transform(), color="#EAF0F6", lw=0, zorder=0)
    for j in range(6):
        ax[10].plot(Q["t (s)"], Q[f"J{j + 1} (do)"], ("-", "--")[j // 3], color=MAU[j % 3], lw=1.4, label=f"J{j + 1}")
    lo, hi = ax[10].get_ylim(); ax[10].set(title=f"11. Sáu góc khớp, chạy {so(Q['t (s)'][-1])} s", xlabel="Thời gian (s)", ylabel="Độ", ylim=(lo, hi + .3 * (hi - lo))); ax[10].legend(ncols=3, loc="upper center")
    ax[11].imshow(cv2.cvtColor(doc_anh(d / "12_chu_robot_viet.png", cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB)); ax[11].axis("off"); ax[11].set_title(f"12. Robot viết: {kiem['ket_luan']}\nxanh đúng mực, xám thiếu, đỏ tràn", loc="center")
    fig.suptitle(f"Chữ {chu}: đầu ra của từng bước" if chu else "Đầu ra của từng bước", x=.01, ha="left", fontsize=11, weight="bold")
    p = d / "00_12_buoc.png"; fig.savefig(p, dpi=130); plt.close(fig)
    return p
