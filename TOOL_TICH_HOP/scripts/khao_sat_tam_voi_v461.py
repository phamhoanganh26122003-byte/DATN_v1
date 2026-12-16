"""Khảo sát tầm với robot v461 (d6=258, q2 in [30, 130]°) để chọn vị trí giấy mặc định."""
from __future__ import annotations

from pathlib import Path
import sys
import numpy as np

TOOL_ROOT = Path(__file__).resolve().parents[1]
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from tich_hop.nguon_dong_hoc import kiem_tra_fk_home, lay_thong_so_nguon, nap_modules_nguon
from tich_hop.ghep_chu import tao_quy_dao


CASES_15 = [
    ("A", "A", 40.0),
    ("HOA", "HOA", 40.0),
    ("HOA_QUA", "HOA QUẢ", 40.0),
    ("B1", "ABCDE GYIKL MNOPR", 32.0),
    ("B2", "ĐÔ VUI AN CƠM XIN", 28.0),
    ("B3", "C UB Ă XODT ĐNÔĐƯ", 31.0),
    ("B4", "MAÔS KVĂĐ P TD Ư", 38.0),
    ("B5", "ƯƠĂÂĐ ƯƠĂÂĐ ƯƠĂÂĐ", 31.0),
    ("B6", "ƯƠĂÂĐ ƯƠĂÂĐ ƯƠĂÂĐ", 25.0),
    ("B7", "ƯƠĂÂĐ ƯƠĂÂĐ ƯƠĂÂĐ", 31.0),
    ("B8", "QUÊ HƯƠNG", 40.0),
    ("B9", "HỌC HỎI", 40.0),
    ("B10", "TIẾNG VIỆT", 35.0),
    ("B11", "ĐẸP NGÃ VÀ", 33.0),
    ("B12", "HOA QUẢ", 40.0),
]

CHARS_34 = [
    "A", "Ă", "Â", "B", "C", "D", "Đ", "E", "Ê", "G", "H", "I", "K", "L",
    "M", "N", "O", "Ô", "Ơ", "P", "Q", "R", "S", "T", "U", "Ư", "V", "X", "Y",
    "Á", "À", "Ả", "Ã", "Ạ",
]


def main() -> None:
    fk_v461 = kiem_tra_fk_home("v461")
    spec = lay_thong_so_nguon("v461")
    print("FK HOME v461:", fk_v461)
    if spec.canh_bao_lech_nhan_dh:
        print("CANH BAO NHAN:", spec.canh_bao_lech_nhan_dh)

    mods = nap_modules_nguon("v461")
    ik_mod = mods["dh_nghich"]
    q0_rad = np.radians([float(s) for s in ik_mod.Q0_MAC_DINH.split(",")])

    # Tạo 1 lần tập xyz/rpy gốc tại tâm (400, 0, 0) bằng ghep_chu (rồi dịch tâm sang X,Y,Z ứng viên)
    print("\n--- TẠO QUỸ ĐẠO CHUẨN 34 KÝ TỰ (60 mm) & 15 BÀI ---")
    chars_xyz = []
    for ch in CHARS_34:
        qd = tao_quy_dao(ch, co_chu_mm=60.0, vi_tri_giay=(400.0, 0.0, 0.0), cfg={"phien_ban_xu_ly_anh": "V42.5"})
        chars_xyz.append((ch, qd.xyz_mm - np.array([400.0, 0.0, 0.0]), ik_mod.rpy_sang_R_nhieu(np.radians(qd.rpy_deg))))

    cases_xyz = []
    for name, txt, u in CASES_15:
        qd = tao_quy_dao(txt, co_chu_mm=u, vi_tri_giay=(400.0, 0.0, 0.0), cfg={"phien_ban_xu_ly_anh": "V42.5"})
        cases_xyz.append((name, u, qd.xyz_mm - np.array([400.0, 0.0, 0.0]), ik_mod.rpy_sang_R_nhieu(np.radians(qd.rpy_deg))))

    # Bước 1: Quét lưới XY tại bút thẳng đứng rpy=(180,0,0) ở các cao độ Z để thấy vùng với v461
    print("\n--- BẢN ĐỒ VÙNG VỚI XY BÚT ĐỨNG (rx=180, ry=0, rz=0) ---")
    R_vert = ik_mod.rpy_sang_R(np.pi, 0.0, 0.0)
    for z_p in (-140.0, -120.0, -100.0, -80.0, -50.0, 0.0, 50.0):
        # Đếm số ô trong [-200..200] theo Y và tìm khoảng X cho mỗi dải Y
        x_ok_y0 = []
        for x in range(180, 740, 10):
            sols, _ = ik_mod._ik_8(R_vert, [float(x), 0.0, z_p], q0_rad)
            if sols:
                x_ok_y0.append(x)
        # Kiểm hình chữ nhật đối xứng quanh tâm (xc, 0) bán kính rx_h, ry_h
        best_area = 0
        best_rect = None
        for xc in range(300, 620, 20):
            # Tìm Y max tại xc và +/- 100
            max_y = 0
            for yy in range(0, 320, 20):
                ok_r = True
                for xx in (xc - 90, xc, xc + 90):
                    for sgn in (-1, 1):
                        sols, _ = ik_mod._ik_8(R_vert, [float(xx), float(sgn * yy), z_p], q0_rad)
                        if not sols:
                            ok_r = False
                            break
                    if not ok_r:
                        break
                if ok_r:
                    max_y = yy
                else:
                    break
            if max_y > best_area:
                best_area = max_y
                best_rect = (xc, max_y)
        x_rng = f"{min(x_ok_y0)}..{max(x_ok_y0)}" if x_ok_y0 else "NONE"
        print(f"Z={z_p:6.1f} mm: X_ok(Y=0)=[{x_rng}], best_xc(±90 X)={best_rect}")

    # Bước 2: Thử trực tiếp các ứng viên tâm giấy trên 34 ký tự (60 mm) + 15 bài
    print("\n--- KHẢO SÁT TRỰC TIẾP 34 KÝ TỰ (60 mm) & 15 BÀI ---")
    candidates = []
    for xc in (380.0, 400.0, 420.0, 440.0, 460.0, 480.0, 500.0):
        for zp in (-130.0, -120.0, -110.0, -100.0, -80.0, -50.0, 0.0):
            candidates.append((xc, 0.0, zp))

    results = []
    for xc, yc, zp in candidates:
        shift = np.array([xc, yc, zp], dtype=np.float64)
        ch_ok = 0
        min_sin_q5_ch = 1.0
        q2_lo, q2_hi = 999.0, -999.0
        for ch, dxyz, Rs in chars_xyz:
            pts = dxyz[::4] + shift  # stride 4 để lọc nhanh, các ứng viên top sẽ kiểm full stride 1
            Q_r, loi, _ = ik_mod.ik_lien_tuc(Rs[::4], pts, q0_rad)
            if not loi:
                ch_ok += 1
                qd_d = np.degrees(Q_r)
                q2_lo = min(q2_lo, float(qd_d[:, 1].min()))
                q2_hi = max(q2_hi, float(qd_d[:, 1].max()))
                min_sin_q5_ch = min(min_sin_q5_ch, float(np.min(np.abs(np.sin(Q_r[:, 4])))))
        cs_ok = 0
        ok_names = []
        fail_names = []
        for name, u, dxyz, Rs in cases_xyz:
            pts = dxyz[::4] + shift
            Q_r, loi, _ = ik_mod.ik_lien_tuc(Rs[::4], pts, q0_rad)
            if not loi:
                cs_ok += 1
                ok_names.append(name)
            else:
                fail_names.append(name)
        results.append((ch_ok, cs_ok, min_sin_q5_ch, q2_lo, q2_hi, xc, zp, fail_names))

    results.sort(key=lambda r: (r[0], r[1], r[2]), reverse=True)
    for r in results[:15]:
        ch_ok, cs_ok, sin5, q2l, q2h, xc, zp, fails = r
        print(
            f"center=({xc:.0f},0,{zp:.0f}): 34ch={ch_ok}/34, 15cases={cs_ok}/15, "
            f"q2=[{q2l:.1f},{q2h:.1f}], min|sinq5|={sin5:.4f}, fail={fails}"
        )

    # Kiểm stride=1 cho top 5 ứng viên
    print("\n--- KIỂM CHÍNH XÁC STRIDE=1 CHO TOP 5 ỨNG VIÊN ---")
    for r in results[:5]:
        xc, zp = r[5], r[6]
        shift = np.array([xc, 0.0, zp], dtype=np.float64)
        ch_ok = 0
        ch_fails = []
        q2_lo, q2_hi, sin5_min = 999.0, -999.0, 1.0
        for ch, dxyz, Rs in chars_xyz:
            Q_r, loi, nhay = ik_mod.ik_lien_tuc(Rs, dxyz + shift, q0_rad)
            if not loi and not nhay:
                ch_ok += 1
                qd_d = np.degrees(Q_r)
                q2_lo = min(q2_lo, float(qd_d[:, 1].min()))
                q2_hi = max(q2_hi, float(qd_d[:, 1].max()))
                sin5_min = min(sin5_min, float(np.min(np.abs(np.sin(Q_r[:, 4])))))
            else:
                ch_fails.append(f"{ch}({len(loi)}/{len(nhay)})")
        cs_ok = 0
        cs_fails = []
        for name, u, dxyz, Rs in cases_xyz:
            Q_r, loi, nhay = ik_mod.ik_lien_tuc(Rs, dxyz + shift, q0_rad)
            if not loi and not nhay:
                cs_ok += 1
            else:
                cs_fails.append(f"{name}(u={u:g}: {len(loi)}loi/{len(nhay)}nhay)")
        print(
            f"FULL ({xc:.0f}, 0, {zp:.0f}): 34ch={ch_ok}/34 fail={ch_fails} | "
            f"15cases={cs_ok}/15 fail={cs_fails} | q2=[{q2_lo:.2f},{q2_hi:.2f}] | min|sinq5|={sin5_min:.4f}"
        )


if __name__ == "__main__":
    main()
