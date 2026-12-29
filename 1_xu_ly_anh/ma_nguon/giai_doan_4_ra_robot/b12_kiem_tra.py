"""BƯỚC 12: kiểm đúng chuỗi robot sẽ chạy, so ngược về tờ giấy thật và số đo trong video.

VÀO   04_muc.png, 07_net_don_gian.json, 08_goc_but.csv, 11_quy_dao_robot.csv
RA    12_kiem_tra.json    từng mục: giá trị, yêu cầu, ĐẠT hay KHÔNG ĐẠT
      12_kiem_tra.png     chữ robot viết đè lên mực thật; tốc độ, độ ấn, góc nghiêng theo thời gian
      12_chu_robot_viet.png    riêng phần chữ: xanh đúng mực, xám thiếu, đỏ tràn, đường đen là mũi bút robot

  Đồng bộ với robot   góc khớp J1..J6 tính ngược ra X Y Z Roll Pitch Yaw phải trùng; chữ không bị xoay hay lật; hướng nghiêng của bút trùng hướng trong video
  Tâm xoay            điểm mực của robot phải nằm đúng trên nét, dù bút đang nghiêng thế nào
  Chạy êm             không dừng giữa nét, không xoay khi đứng yên, tốc độ đều
  Hình chữ            phủ đúng mực, tràn ra ngoài"""
from pathlib import Path
import cv2
import numpy as np
from ma_nguon.dung_chung.chung import NGHIENG_TOI_DA_DO, PPM, can, doc_anh, doc_csv, doc_json, ghi_anh, ghi_json, giay_sang_anh, tool, phang_sang_R
from ma_nguon.giai_doan_3_don_gian.b08_don_gian_goc import ghep_khung, phang_tu
from ma_nguon.giai_doan_3_don_gian.b09_luc_an import be_rong_tu_an


def _goc(a, b):
    return np.degrees(np.arccos(np.clip((a * b).sum(-1), -1, 1)))


def ve_muc(co, uv, r) -> np.ndarray:
    ve = np.zeros(co, np.uint8)
    for (a, b), (c, d), x, y in zip(uv[:-1], uv[1:], r[:-1], r[1:]):
        for f in np.linspace(0, 1, max(2, int(np.hypot(c - a, d - b) / 2) + 1)):
            cv2.circle(ve, (int(round(a + f * (c - a))), int(round(b + f * (d - b)))), max(1, int(round(x + f * (y - x)))), 255, -1)
    return ve


def chay(d: Path, chu: str = "") -> dict:
    fm, f7, f8, f11 = can(d, "04_muc.png", "07_net_don_gian.json", "08_goc_but.csv", "11_quy_dao_robot.csv")
    muc, N, G, Q = doc_anh(fm) > 0, doc_json(f7), doc_csv(f8), doc_csv(f11); t = Q["t (s)"]; X = np.column_stack([Q[k] for k in ("X (mm)", "Y (mm)", "Z (mm)")]); but = Q["but"] > .5
    R = tool("dung_chung.he_truc").rpy_deg_sang_R(np.column_stack([Q[k] for k in ("Roll (do)", "Pitch (do)", "Yaw (do)")])); Rf, xf = tool("dung_chung.chuan_he_truc").fk_dau_but(np.radians(np.column_stack([Q[f"J{j} (do)"] for j in range(1, 7)])))
    a = R[:, :, 2]; tam = np.array(((doc_json(d / "11_ke_hoach.json").get("vi_tri_giay") or {}).get("letter_center_robot_mm") or [400.0, 0.0])[:2], float)
    M = X[:, :2] - a[:, :2] * (X[:, 2] / a[:, 2])[:, None] - tam; W = np.column_stack([-M[:, 1], M[:, 0]])                     # điểm mực, đổi về hướng tờ giấy (X phải, Y lên)
    P0 = np.column_stack([G["x_mm"], G["y_mm"]]); P, o = [], []                                                                    # nét ở bước 8, kéo dài hai đầu như tool (vào nét, ra nét)
    for n in np.unique(G["net"]):
        q = np.flatnonzero(G["net"] == n); k = min(3, len(q) - 1); e = np.arange(0.25, 1.76, 0.25)[:, None]; t0, t1 = (z / max(np.linalg.norm(z), 1e-9) for z in (P0[q[0]] - P0[q[k]], P0[q[-1]] - P0[q[-1 - k]]))
        P += [P0[q[0]] + e[::-1] * t0, P0[q], P0[q[-1]] + e * t1]; o += [np.repeat(q[0], len(e)), q, np.repeat(q[-1], len(e))]
    P, o = np.vstack(P), np.concatenate(o); i = np.flatnonzero(but); s = float(np.ptp(W[i], axis=0).max() / np.ptp(P, axis=0).max()); dc = (W[i].min(0) + W[i].max(0)) / 2 - s * (P.min(0) + P.max(0)) / 2
    for _ in range(6):                                              # tìm tỉ lệ, vị trí chữ trên giấy; góc xoay để kiểm phải bằng 0
        j = ghep_khung((W[i] - dc) / s, P, 3.0); A, B = P[j] - P[j].mean(0), W[i] - W[i].mean(0); s = float((A * B).sum() / (A * A).sum()); dc = W[i].mean(0) - s * P[j].mean(0)
    xoay = float(np.degrees(np.arctan2((A[:, 0] * B[:, 1] - A[:, 1] * B[:, 0]).sum(), (A * B).sum()))) if len(P) > 20 else 0.0
    V = (W - dc) / s; lech = np.linalg.norm(V[i] - P[j], axis=1) * s; j = o[j]
    ag = np.column_stack([-a[:, 1], a[:, 0], a[:, 2]])               # trục bút robot, đổi về hướng tờ giấy
    b8 = phang_sang_R(phang_tu(G["nghieng_do"], G["huong_do"]))[:, :, 2]; co = np.isfinite(G["nghieng_video_do"][j]); bv = phang_sang_R(phang_tu(G["nghieng_video_do"][j][co], G["huong_video_do"][j][co]))[:, :, 2]; ar = ag[i][co]
    huong = float(np.degrees(np.angle(((ar[:, 0] + 1j * ar[:, 1]) * np.conj(bv[:, 0] + 1j * bv[:, 1])).sum()))) if co.any() else 0.0
    dt = float(np.median(np.diff(t))); v = np.linalg.norm(np.gradient(X, t, axis=0), axis=1); w = _goc(a[1:], a[:-1]) / np.diff(t); cat = np.flatnonzero(np.diff(np.r_[0, but.astype(int), 0])); net = list(zip(cat[::2], cat[1::2]))
    trong = [v[x + int(.16 / dt):y - int(.16 / dt)] for x, y in net if y - x > .6 / dt]; vg = np.concatenate(trong) if trong else v[but]; dung = sum(int(((g[1:-1] < 2.0) & (g[1:-1] <= g[:-2]) & (g[1:-1] < g[2:])).sum()) for g in trong)
    vm = 0.5 * (v[1:] + v[:-1]); dung_xoay = float((w * np.diff(t))[(vm < 2.0) & (w > 2.0)].sum()); nghieng = np.degrees(np.arccos(np.clip(-a[:, 2], -1, 1)))
    # tô lại chữ từ đúng chuỗi robot, phóng về cỡ trên giấy rồi so với mực thật
    uv = giay_sang_anh(V / N["ti_le"] + N["tam_mm"]); A9 = doc_csv(can(d, "09_luc_an.csv")[0]); x9, y9 = A9["be_rong_muc_mm"], A9["be_rong_viet_mm"]; o9 = (y9 > 3.3) & (y9 < 9.3); he = float(np.median(x9[o9] / y9[o9])) if o9.sum() > 3 else float(np.median(x9) / max(np.median(y9), 1e-6)); ve = np.zeros(muc.shape, np.uint8)
    for x, y in net:
        ve |= ve_muc(muc.shape, uv[x:y], be_rong_tu_an(np.maximum(-X[x:y, 2], 0)) * he / 2 / N["ti_le"] * PPM * np.clip(-X[x:y, 2] / 0.3, 0, 1))
    m = ve > 0; phu, tran = (100 * float(np.count_nonzero(z)) / np.count_nonzero(muc) for z in (m & muc, m & ~muc))
    muc_kiem = [("Góc khớp tính ngược ra X Y Z (mm)", float(np.linalg.norm(xf - X, axis=1).max()), 0.01), ("Góc khớp tính ngược ra Roll Pitch Yaw (độ)", float(_goc(np.swapaxes(Rf, 1, 2), np.swapaxes(R, 1, 2)).max()), 0.02),
                ("Chữ bị xoay so với tờ giấy (độ)", abs(xoay), 1.0), ("Hướng nghiêng bút lệch so với video (độ)", abs(huong), 15.0 if nghieng[but].max() > 10 else 180.0), ("Góc bút lệch bước 8 (độ), lớn nhất", float(_goc(ag[i], b8[j]).max()), 2.0),
                ("Điểm mực (tâm xoay) lệch nét (mm), lớn nhất", float(lech.max()), 0.8), ("Số lần dừng giữa nét", dung, 0), ("Tổng góc xoay khi bút đứng yên (độ)", dung_xoay, 0.5), ("Độ ấn lớn nhất (mm)", float(-X[:, 2].min()), 8.0), ("Nghiêng lớn nhất (độ)", float(nghieng.max()), NGHIENG_TOI_DA_DO + 0.1)]
    tin = {"thoi_gian_s": float(t[-1]), "v_viet_trung_vi_mm_s": float(np.median(vg)), "v_viet_thap_nhat_mm_s": float(vg.min()), "toc_do_khong_deu_%": float(100 * vg.std() / vg.mean()), "xoay_nhanh_nhat_do_moi_mm": float((w[but[1:] & but[:-1]] / np.maximum(vm[but[1:] & but[:-1]], 1.0)).max()),
           "goc_but_lech_video_trung_vi_do": float(np.median(_goc(ar, bv))) if co.any() else None, "phu_muc_%": phu, "tran_%": tran, "so_net": len(net)}
    bang = [{"kiem": a, "gia_tri": round(float(b), 3), "yeu_cau": f"không quá {c}", "ket_qua": "ĐẠT" if b <= c else "KHÔNG ĐẠT"} for a, b, c in muc_kiem]; dat = all(x["ket_qua"] == "ĐẠT" for x in bang)
    ghi_json(d / "12_kiem_tra.json", {"ket_luan": "ĐẠT" if dat else "KHÔNG ĐẠT", "kiem": bang, "thong_tin": {k: (round(v, 2) if isinstance(v, float) else v) for k, v in tin.items()}})
    ghi_anh(d / "12_chu_robot_viet.png", anh_de(muc, m, uv, net))
    ve_hinh(d / "12_kiem_tra.png", muc, m, uv, net, t, v, X, nghieng, but, G, i, j)
    return {"ket_luan": "ĐẠT" if dat else "KHÔNG ĐẠT: " + "; ".join(f"{x['kiem']} = {x['gia_tri']}" for x in bang if x["ket_qua"] != "ĐẠT"), **{k: (round(v, 2) if isinstance(v, float) else v) for k, v in tin.items()}, "lech_tam_xoay_mm": round(float(lech.max()), 2), "xoay_chu_do": round(xoay, 2), "huong_nghieng_lech_do": round(huong, 1)}


def anh_de(muc, ve, uv, net) -> np.ndarray:
    """Ảnh màu (BGR): chữ robot viết đè lên mực thật, cắt sát chữ."""
    a = np.full((*muc.shape, 3), 255, np.uint8); a[muc & ~ve] = (170, 170, 170); a[muc & ve] = (150, 200, 150); a[ve & ~muc] = (140, 150, 240)
    for b, e in net:
        cv2.polylines(a, [np.round(uv[b:e] * 8).astype(np.int32)], False, (0, 0, 0), 3, cv2.LINE_AA, 3); cv2.circle(a, tuple(int(round(x)) for x in uv[b]), 7, (0, 0, 0), -1, cv2.LINE_AA)
    y, x = np.nonzero(muc | ve)
    return a[max(0, y.min() - 12):y.max() + 12, max(0, x.min() - 12):x.max() + 12]


def ve_hinh(p: Path, muc, ve, uv, net, t, v, X, nghieng, but, G, i, j) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(11, 5.4), gridspec_kw={"width_ratios": [1, 1.7]}, layout="constrained")
    y, x = np.nonzero(muc | ve); o = slice(max(0, y.min() - 30), y.max() + 30), slice(max(0, x.min() - 30), x.max() + 30); a = np.full((*muc.shape, 3), 255, np.uint8)
    a[muc & ~ve] = (170, 170, 170); a[muc & ve] = (150, 200, 150); a[ve & ~muc] = (240, 150, 140); ax[0].imshow(a[o]); ax[0].axis("off")
    for n, (b, e) in enumerate(net, 1):
        q = uv[b:e] - [o[1].start, o[0].start]; ax[0].plot(*q.T, "k", lw=1.2); ax[0].plot(*q[0], "o", color="k", ms=5); ax[0].annotate(str(n), q[0], xytext=(6, 6), textcoords="offset points", fontsize=11, weight="bold")
    ax[0].set_title("Xanh: đúng mực. Xám: thiếu. Đỏ: tràn.\nĐường đen: mũi bút robot, chấm là đầu nét", fontsize=10, loc="left"); ax[1].axis("off")
    for k, (y_, ten) in enumerate(((v, "Tốc độ mũi bút (mm/s), cắt ở 75: lúc đi từ HOME tới giấy nhanh hơn"), (np.maximum(-X[:, 2], 0), "Độ ấn (mm)"), (nghieng, "Góc nghiêng cán bút (độ)"))):
        b = ax[1].inset_axes([0.07, 0.72 - 0.34 * k, 0.92, 0.22])
        for c, e in net:
            b.axvspan(t[c], t[e - 1], color="#EAF0F6", lw=0)
        b.plot(t, y_, color="#1F5A94", lw=1.4, label="robot"); b.set_title(ten, fontsize=10, loc="left"); b.set_ylim(0, 75.0 if k == 0 else max(1.0, float(y_.max()) * 1.12)); b.set_xlim(t[0], t[-1]); b.spines[["top", "right"]].set_visible(False); b.tick_params(labelsize=9)
        if k == 2:
            z = G["nghieng_video_do"][j]; b.plot(t[i], z, ".", color="#C46A1B", ms=3, label="tay người trong video"); b.set_ylim(0, max(5.0, float(np.nanmax(np.r_[z, nghieng])) * 1.12)); b.legend(fontsize=9, frameon=False, ncols=2, loc="lower center", bbox_to_anchor=(0.72, 0.98)); b.set_xlabel("Thời gian (s). Nền xanh nhạt: bút đang trên giấy", fontsize=10)
    fig.savefig(p, dpi=130); plt.close(fig)
