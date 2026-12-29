"""BƯỚC 2: khung hình → tư thế khối mã gắn trên cán bút, trong hệ máy quay.

VÀO   video (đường dẫn ghi ở bước 1)
RA    02_tu_the_but.csv    khung, t_s, do_duoc, x_mm, y_mm, z_mm, qx, qy, qz, qw, so_ma, sai_so_px      gốc khối mã và hướng khối mã nhìn từ máy quay
      02_thong_so.json     ma trận máy quay, méo ống kính, vị trí mũi bút và cổ bút so với khối mã, khối mã trượt dọc cán bao nhiêu

Cách tính: tìm mã ArUco trên khối 24 mặt → giải PnP với mọi góc mã thấy được → làm mượt trên nhóm SE(3) (không trung bình riêng từng góc).
Khối mã dùng chung cho mọi video: 0_du_lieu_vao/thong_so_do/khoi_ma_24_mat.json, trục Z trùng trục cán bút, hiệu chuẩn trên 26 video.
Khối mã kẹp trên cán nên có thể trượt dọc cán giữa hai buổi quay (đo được 5,9 mm giữa ngày 4 và 7/12). Vì vậy mỗi video tự dò vòng gờ trên cán để biết khối đang kẹp ở đâu."""
import shutil
from datetime import date
from pathlib import Path
import cv2
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation
from ma_nguon.dung_chung.chung import can, doc_json, ghi_csv, ghi_json, tam_viec


MUI_MM, CO_MM = 88.0, 54.0            # mũi và cổ bút dưới đáy khối, lúc khối kẹp ở vị trí ngày 3 và 4/12
GO_Z = np.arange(-30.0, -9.9)         # bề rộng cán quanh vòng gờ (mm) theo độ sâu dưới đáy khối, trung vị 13 video ngày 3 và 4/12
GO_RONG = np.array([10.38, 10.22, 10.06, 9.9, 9.72, 9.58, 9.42, 9.65, 10.3, 10.66, 10.69, 10.35, 9.81, 9.25, 8.83, 8.49, 8.26, 8.21, 8.21, 8.26, 8.38])


def do_truot(video: Path, d: Path, so_anh: int = 40) -> tuple[float, float]:
    """Khối mã trượt về phía mũi bao nhiêu mm so với mốc, và độ khớp 0..1. Kéo thẳng ảnh cán bút theo trục của khối mã, lấy trung vị qua nhiều khung hình rồi dò vòng gờ."""
    from ma_nguon.dung_chung.chung import doc_csv
    P = doc_csv(d / "02_tu_the_but.csv"); m = doc_json(d / "02_thong_so.json")["may_quay"]; K, meo = np.array(m["K"], float), np.array(m["meo"], float).ravel()
    p = np.column_stack([P[k] for k in ("x_mm", "y_mm", "z_mm")]); v = np.r_[9.0, np.linalg.norm(np.diff(p, axis=0), axis=1)]; tot = np.flatnonzero((P["do_duoc"] > .5) & (P["so_ma"] >= 5) & np.isfinite(v))
    if len(tot) < 15:
        return 0.0, 0.0
    tot = tot[v[tot] <= np.percentile(v[tot], 60)]; chon = {int(P["khung"][i]): i for i in tot[np.linspace(0, len(tot) - 1, min(so_anh, len(tot))).astype(int)]}      # khung hình bút đi chậm, ít nhòe
    z, u = np.arange(-42.0, -7.9, .25), np.arange(-14.0, 14.1, .25); S = []; cap = cv2.VideoCapture(str(video))
    for k in range(max(chon) + 1):
        if k not in chon:
            cap.grab(); continue
        co, anh = cap.read()
        if not co:
            break
        t = p[chon[k]]; a = Rotation.from_quat([P[q][chon[k]] for q in ("qx", "qy", "qz", "qw")]).as_matrix()[:, 2]; n = np.cross(a, t); n /= np.linalg.norm(n); W = t + z[:, None, None] * a + u[None, :, None] * n
        uv = cv2.projectPoints(W.reshape(-1, 3), np.zeros(3), np.zeros(3), K, meo)[0].reshape(len(z), len(u), 2).astype(np.float32); S.append(cv2.remap(cv2.cvtColor(anh, cv2.COLOR_BGR2GRAY), uv[..., 0], uv[..., 1], cv2.INTER_LINEAR, borderValue=255))
    cap.release(); A = gaussian_filter1d(np.median(S, 0), 1.0, axis=1); g = len(u) // 2; rong = np.full(len(z), np.nan)
    for i, h in enumerate(A):                                       # cán tối trên giấy sáng: hai mép ở nửa mức sáng
        k = g - 8 + int(np.argmin(h[g - 8:g + 9])); nua = (h[max(0, k - 4):k + 5].min() + np.percentile(np.r_[h[:12], h[-12:]], 60)) / 2; b = np.flatnonzero(h[:k] > nua); c = np.flatnonzero(h[k:] > nua)
        if len(b) and len(c):
            b, c = b[-1], k + c[0]; rong[i] = (u[c - 1] + .25 * (nua - h[c - 1]) / (h[c] - h[c - 1])) - (u[b] + .25 * (h[b] - nua) / (h[b] - h[b + 1]))
    rong = gaussian_filter1d(np.where(np.isfinite(rong), rong, np.nanmedian(rong)), 2); tot = (0.0, 0.0)
    for x in np.arange(-11.0, 11.01, .25):
        o = (GO_Z + x < -9) & (GO_Z + x > -41)
        if o.sum() >= 11:
            q, w = np.interp(GO_Z[o] + x, z, rong), GO_RONG[o]; q, w = q - q.mean(), w - w.mean(); r = float((q * w).sum() / max(np.sqrt((q * q).sum() * (w * w).sum()), 1e-9)); tot = max(tot, (r, float(x)))
    return tot[1], tot[0]


def ghi_kep(d: Path, truot: float, khop: float, nguon: str = "") -> None:
    j = doc_json(d / "02_thong_so.json"); tin = khop >= 0.9; x = truot if tin else 0.0
    j.update({"nguon_goc_but": nguon} if nguon else {}); j.update(mui_but_trong_khoi_ma_mm=[0, 0, round(x - MUI_MM, 2)], co_but_trong_khoi_ma_mm=[0, 0, round(x - CO_MM, 2)], khoi_ma_truot_mm=round(x, 2), do_khop_vong_go=round(khop, 3), nguon_vi_tri_kep="dò vòng gờ trên cán" if tin else "KHÔNG dò được vòng gờ, dùng vị trí mốc"); ghi_json(d / "02_thong_so.json", j)


def chay(d: Path, chu: str = "") -> dict:
    can(d, "01_khung_hinh.csv")
    video = Path(doc_json(d / "01_video.json")["video"])
    if not video.is_file():
        raise FileNotFoundError(f"Không thấy video {video}")
    from ma_nguon.giai_doan_1_do_tu_video.thu_vien.tu_the_but.do_the_but import run_video
    from ma_nguon.giai_doan_1_do_tu_video.thu_vien.tu_the_but.lam_muot_rts_se3 import refine_run_se3_rts
    tam = tam_viec(d)
    if tam.exists():
        shutil.rmtree(tam)                                                  # thư mục tạm do chính bước này tạo ra ở lần chạy trước
    r = run_video(video, output_root=tam, render=False, run_dir_name="chay", layout_selfcal=False, progress=lambda e: None)
    refine_run_se3_rts(r, video_path=video)
    kq = xuat(Path(r), d); ghi_kep(d, *do_truot(video, d), f"đo từ video {video.name}, ngày {date.today():%d/%m/%Y}"); j = doc_json(d / "02_thong_so.json")
    return {**kq, "khoi_ma_truot_mm": j["khoi_ma_truot_mm"], "do_khop_vong_go": j["do_khop_vong_go"]}


def xuat(r: Path, d: Path) -> dict:
    """Thư mục kết quả của bộ đo → hai file đầu ra gọn."""
    from ma_nguon.dung_chung.chung import doc_csv
    H = doc_csv(r / "se3_refined/trajectory_se3_rts.csv")
    so = lambda k: np.array([float(x) if str(x) not in ("", "nan", "None") else np.nan for x in H[k]])
    q = [so(k) for k in ("qx", "qy", "qz", "qw")]; p = [so(k) for k in ("x_mm", "y_mm", "z_mm")]
    do = np.array([str(x) == "True" for x in H["accepted_intrinsic"]]) & np.isfinite(q).all(0) & np.isfinite(p).all(0)
    ma = [len([m for m in str(x).split(";") if m.strip().replace(".0", "").isdigit()]) for x in H.get("used_marker_ids", [""] * len(do))]
    ghi_csv(d / "02_tu_the_but.csv", {"khung": H["frame_id"].astype(int), "t_s": so("timestamp_s"), "do_duoc": do, "x_mm": p[0], "y_mm": p[1], "z_mm": p[2],
                                       "qx": q[0], "qy": q[1], "qz": q[2], "qw": q[3], "so_ma": ma, "sai_so_px": so("reprojection_error_px")}, 7)
    mech = doc_json(r / "configs/mechanical_geometry.json"); cal = r / "configs/calibration_effective.json"; m = doc_json(r / "manifest.json") if (r / "manifest.json").is_file() else {}
    c = doc_json(cal) if cal.is_file() else {}
    ghi_json(d / "02_thong_so.json", {"may_quay": {"K": c.get("camera_matrix"), "meo": c.get("dist_coeffs")}, "tieu_cu_do_bang_to_a4": (m.get("session_focal") or {}).get("accepted"),
                                      "mui_but_trong_khoi_ma_mm": mech["nominal_tip_offset"], "co_but_trong_khoi_ma_mm": mech["tcp_rigid_offset"], "truc_can_but": "trục Z của khối mã, chiều dương về đuôi bút"})
    return {"khung_do_duoc": int(do.sum()), "tong_khung": len(do), "sai_so_px_trung_vi": round(float(np.nanmedian(so("reprojection_error_px")[do])), 2)}
