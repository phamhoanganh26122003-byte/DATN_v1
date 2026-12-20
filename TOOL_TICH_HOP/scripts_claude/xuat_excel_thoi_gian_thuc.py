"""Kiem tu the dau but + xuat bo 34 Excel toa do/goc xoay theo thoi gian thuc (20/12, Claude).

Dau vao : ket_qua/bang_chu_excel_co60_v461 (hoac thu muc giai nen zip), sheet QUY_DAO 7 cot
          x y z (mm), rx ry rz (do; R = Rz(rz) Ry(ry) Rx(rx), goc ngoai tai XYZ = roll/pitch/yaw), t (s).
Kiem    : (1) IK v461 (dh_nghich.ik_lien_tuc, nhu tool) -> FK v461 (dh_thuan) phai tra lai dung x y z
          va dung ma tran xoay tung dong; (2) truc but +Z6 cua khau cuoi huong xuong giay;
          (3) goc nghieng but = goc giua -Z6 va -Z base; (4) ngoi but khong an qua 8 mm duoi mat giay.
Xuat    : moi chu 1 file .xlsx, sheet QUY_DAO cung 7 cot, lay mau deu 10 ms (dung nhip lenh STM32).
          Gia tri tai moi moc = FK v461 cua quy dao khop noi suy tuyen tinh giua cac diem goc
          (firmware chay MOVE noi suy khop), tuc la dung tu the khau cuoi dau but tai thoi diem do.
          Them sheet KHOP (q1..q6 do) de doi chieu. KHONG ghi de bo cu.
Chay    : python scripts_claude/xuat_excel_thoi_gian_thuc.py <thu_muc_vao> <thu_muc_ra>
"""
import csv, math, os, sys, types, importlib
from pathlib import Path
import numpy as np
import openpyxl

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tich_hop.he_truc import rpy_deg_sang_R, R_sang_rpy_deg_lien_tuc, D6_CHUAN_MM  # noqa: E402

DT = 0.010
AN_TOI_DA_MM = 8.0  # tran an but long (z_press_cap); dung sai so hoc 1e-6 mm nhu phep doc nguoc
GIAY_Z_MM = 0.0


def nap_v461():
    d = ROOT / "nguon_v461" / "python" / "modules"
    pk = types.ModuleType("_v461m"); pk.__path__ = [str(d)]; sys.modules["_v461m"] = pk
    ts = importlib.import_module("_v461m.thong_so_robot")
    fk = importlib.import_module("_v461m.dh_thuan")
    ik = importlib.import_module("_v461m.dh_nghich")
    return ts, fk, ik


def doc(p):
    ws = openpyxl.load_workbook(p, read_only=True, data_only=True)["QUY_DAO"]
    rows = list(ws.iter_rows(values_only=True))
    return rows[0], np.array(rows[1:], float)


def goc_R(Ra, Rb):
    # goc xoay tuong doi, dang arcsin (chinh xac khi goc rat nho, arccos bi tran so ~1.7e-6 do)
    f = np.linalg.norm(np.asarray(Ra) - np.asarray(Rb), axis=(1, 2))
    return np.degrees(2.0 * np.arcsin(np.clip(f / (2.0 * math.sqrt(2.0)), 0, 1)))


def main(vao, ra):
    ts, fk, ik = nap_v461()
    assert abs(float(ts.D6_TCP_OFFSET_MM) - D6_CHUAN_MM) < 1e-9, "d6 v461 khac 258 mm"
    q0 = np.radians([float(s) for s in ik.Q0_MAC_DINH.split(",")])
    vao, ra = Path(vao), Path(ra)
    (ra / "file_excel_bang_chu").mkdir(parents=True, exist_ok=True)
    bao_cao = []
    for p in sorted(vao.glob("*.xlsx")):
        hdr, a = doc(p)
        xyz, rpy, t = a[:, :3], a[:, 3:6], a[:, 6]
        R = rpy_deg_sang_R(rpy)
        Q, loi, nhay = ik.ik_lien_tuc(R, xyz, q0)
        Rf, Pf = fk.fk_tcp_batch(Q, return_rot=True)
        e_p = np.linalg.norm(Pf - xyz, axis=1).max()
        e_r = goc_R(Rf, R).max()
        z6 = Rf[:, :, 2]                      # truc but (+Z6) trong he base
        huong_xuong = bool((z6[:, 2] < 0).all())
        nghieng = np.degrees(np.arccos(np.clip(-z6[:, 2], -1, 1)))
        an = (GIAY_Z_MM - xyz[:, 2]).max()
        # --- thoi gian thuc 10 ms ---
        tg = np.arange(0.0, t[-1] + 1e-12, DT)
        if tg[-1] < t[-1] - 1e-12:
            tg = np.append(tg, t[-1])
        Qg = np.column_stack([np.interp(tg, t, Q[:, j]) for j in range(6)])
        Rg, Pg = fk.fk_tcp_batch(Qg, return_rot=True)
        rpy_g = R_sang_rpy_deg_lien_tuc(np.asarray(Rg), truoc=rpy[0])
        Rchk = rpy_deg_sang_R(rpy_g)
        e_rpy_g = goc_R(Rchk, np.asarray(Rg)).max()       # rpy ghi ra dung tu the FK
        # do lech so voi noi suy thang Descartes giua 2 diem goc (bien dang do noi suy khop)
        lin = np.column_stack([np.interp(tg, t, xyz[:, j]) for j in range(3)])
        lech_duong = np.linalg.norm(np.asarray(Pg) - lin, axis=1).max()
        # tai cac moc goc, ket qua phai trung du lieu goc
        idx = np.searchsorted(tg, t); ok_m = np.isclose(tg[np.clip(idx, 0, len(tg) - 1)], t)
        # ghi file
        wb = openpyxl.Workbook(); ws = wb.active; ws.title = "QUY_DAO"
        ws.append(list(hdr))
        for k in range(len(tg)):
            ws.append([float(Pg[k, 0]), float(Pg[k, 1]), float(Pg[k, 2]),
                       float(rpy_g[k, 0]), float(rpy_g[k, 1]), float(rpy_g[k, 2]), float(tg[k])])
        wk = wb.create_sheet("KHOP")
        wk.append(["t (s)"] + [f"q{j+1} (độ)" for j in range(6)])
        for k in range(len(tg)):
            wk.append([float(tg[k])] + [float(v) for v in np.degrees(Qg[k])])
        wb.save(ra / "file_excel_bang_chu" / p.name)
        dat = (not loi) and (not nhay) and e_p < 1e-6 and e_r < 1e-6 and huong_xuong and an <= AN_TOI_DA_MM + 1e-6 and e_rpy_g < 1e-6
        bao_cao.append(dict(ky_tu=p.stem, so_diem_goc=len(t), so_diem_10ms=len(tg), thoi_gian_s=round(float(t[-1]), 4),
                            ik_loi=len(loi), ik_nhay=len(nhay), fk_lech_vi_tri_mm=f"{e_p:.2e}", fk_lech_huong_do=f"{e_r:.2e}",
                            truc_but_huong_xuong=huong_xuong, nghieng_min_do=round(float(nghieng.min()), 2),
                            nghieng_max_do=round(float(nghieng.max()), 2), an_but_max_mm=round(float(an), 3),
                            rpy_10ms_lech_do=f"{e_rpy_g:.2e}", lech_so_duong_thang_mm=round(float(lech_duong), 4),
                            dat=bool(dat)))
        print(bao_cao[-1], flush=True)
    with open(ra / "BAO_CAO_KIEM_DAU_BUT.csv", "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(bao_cao[0])); w.writeheader(); w.writerows(bao_cao)
    n_ok = sum(b["dat"] for b in bao_cao)
    (ra / "README.txt").write_text(
        "BO EXCEL THOI GIAN THUC 10 ms - 34 KY TU (v461, co 60 mm) - Claude 20/12/2026\n"
        "- Nguon: bo _v461 (file_excel_bang_chu_co60_v461.zip, SHA256 5df10677...2e). Khong ghi de bo cu.\n"
        "- Sheet QUY_DAO: x y z (mm) = ngoi but (TCP = goc DH6, but dong truc +Z6, d6 = 258 mm) trong he base;\n"
        "  rx ry rz (do) = roll pitch yaw cua khau cuoi, R = Rz(rz)*Ry(ry)*Rx(rx); t (s) cach deu 10 ms.\n"
        "- Moi dong = FK v461 cua quy dao khop noi suy tuyen tinh (dung cach firmware chay MOVE), tuc la tu the\n"
        "  khau cuoi dau but that tai thoi diem t. Sheet KHOP: q1..q6 (do) tuong ung.\n"
        f"- Ket qua kiem: {n_ok}/{len(bao_cao)} DAT (BAO_CAO_KIEM_DAU_BUT.csv).\n", encoding="utf-8")
    print(f"DAT {n_ok}/{len(bao_cao)}")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
