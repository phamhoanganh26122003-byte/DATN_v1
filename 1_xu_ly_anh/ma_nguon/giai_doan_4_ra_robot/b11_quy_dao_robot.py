"""BƯỚC 11: chuỗi tọa độ và góc khớp robot sẽ chạy, theo thời gian. Chạy đúng mã của tool. Khi chạy robot, tool còn làm hai việc khác ở đây: đoạn đi vào và về HOME dài 2 giây, và nét ít lượn góc hơn (sát đường chữ hơn khoảng 0,06 mm).

VÀO   10_du_lieu_tool.npz, 10_du_lieu_tool.json
RA    11_quy_dao_robot.csv, 11_quy_dao_robot.xlsx     cách đều 20 ms
        t (s), X (mm), Y (mm), Z (mm)           mũi bút trong hệ robot, giữa giấy ở (400, 0, 0)
        Roll (do), Pitch (do), Yaw (do)         góc bút trong hệ robot, R = Rz·Ry·Rx; Roll ghi liên tục quanh 180 (185 và -175 là một góc)
        J1..J6 (do), but (1 trên giấy), v (mm/s) tốc độ mũi bút

Tool làm ba việc: đường đi liền mạch (vào nét, ra nét, nhấc bút đều cong trơn, không dừng) → giải khớp từng điểm → tốc độ đều, hãm trước chỗ cong."""
from contextlib import contextmanager
from pathlib import Path
import numpy as np
from ma_nguon.dung_chung.chung import CO_CHU_MM, DAU, R_sang_rpy, chuan, ghi_csv, ghi_json, tool, ten_tep
from ma_nguon.giai_doan_3_don_gian.b09_luc_an import BE_RONG_RIENG
from ma_nguon.giai_doan_4_ra_robot import b10_du_lieu_tool as b10


@contextmanager
def theo_video():
    """Lập quỹ đạo đúng như số đo trong video để bước 12 so được với mực thật. Khi viết trên robot, tool tự làm thêm: đổi độ ấn theo bút thật (ngoi_that.py), vẽ dấu chấm tròn, chừa chỗ cho chân chữ m."""
    tl = tool("a_ghep_chu.ti_le_chu_viet"); doc, canh = tl.doc_cau_hinh_ti_le_chu_viet, tl.canh_dau_nang_u

    def doc_video():
        c = doc(); c["ngoi_that"] = {**(c.get("ngoi_that") or {}), "bat": False}; c["do_dam_net"] = {**{k: v for k, v in c["do_dam_net"].items() if k in ("bat", "be_rong_u")}, "be_rong_u_rieng": BE_RONG_RIENG}
        for n in c["nhom_ky_tu"].values():
            if n.get("nhom") == "1u_duoi":
                n["nhom"] = "1u"
        return c

    tl.doc_cau_hinh_ti_le_chu_viet, tl.canh_dau_nang_u = doc_video, lambda c: (float(c["dau_thanh"]["dau_nang_max_u"]), float(c["do_dam_net"]["be_rong_u"]))
    try:
        yield
    finally:
        tl.doc_cau_hinh_ti_le_chu_viet, tl.canh_dau_nang_u = doc, canh


def lap(d: Path, chu: str, co_chu: float = CO_CHU_MM):
    """Trả (quỹ đạo ghép, kế hoạch chạy) của tool cho đúng dữ liệu chữ ở bước 10."""
    cht = tool("a_ghep_chu.chu_hoan_thien"); ten = ten_tep(chu) if chu in DAU else chu
    cht.dung_tam(ten, b10.doc(d))
    try:
        with theo_video():
            q = tool("a_ghep_chu.ti_le_chu_viet").tao_quy_dao_dau_thanh_doc_lap(ten, co_chu_mm=co_chu)[0] if chu in DAU else tool("a_ghep_chu.ghep_chu").tao_quy_dao(chu, co_chu)
            q.meta["net_cham"] = []
            # Ở đây chỉ xét nét chữ. Đoạn đi vào và về HOME để tự tính như lúc lập ket_qua; khi chạy robot, tool đặt cố định 2 giây (loc_quy_dao.D1_D3_S). Lượn góc sẵn (giu_goc) cũng giữ như lúc lập ket_qua.
            loc, dm = tool("b_lap_lich.loc_quy_dao"), tool("b_lap_lich.duong_lien_mach"); cu, loc.D1_D3_S = loc.D1_D3_S, None; cu_goc, dm.CHAY_EM["giu_goc"] = dm.CHAY_EM["giu_goc"], True
            try:
                return q, tool("b_lap_lich.dieu_khien").kiem_tra_quy_dao(q, che_do_lap_lich="em_hon")
            finally:
                loc.D1_D3_S = cu; dm.CHAY_EM["giu_goc"] = cu_goc
    finally:
        cht.dung_tam(ten, None)


def chay(d: Path, chu: str) -> dict:
    chu = chuan(chu); q, k = lap(d, chu)
    if not k.ok:
        raise ValueError(f"tool không nhận quỹ đạo: {k.issues[:3]}")
    P = np.asarray(k.points_goc if k.points_but is None else k.points_but, float); t = P[:, 0] - P[0, 0]; R, x = tool("dung_chung.chuan_he_truc").fk_dau_but(np.radians(P[:, 1:7]))
    rpy = R_sang_rpy(R); v = np.linalg.norm(np.gradient(x, t, axis=0), axis=1); but = np.asarray(k.but_xuong_planned, bool)
    cot = {"t (s)": t, "X (mm)": x[:, 0], "Y (mm)": x[:, 1], "Z (mm)": x[:, 2], "Roll (do)": rpy[:, 0], "Pitch (do)": rpy[:, 1], "Yaw (do)": rpy[:, 2], **{f"J{j + 1} (do)": P[:, j + 1] for j in range(6)}, "but": but, "v (mm/s)": v}
    ghi_csv(d / "11_quy_dao_robot.csv", cot)
    from openpyxl import Workbook
    from openpyxl.styles import Font
    wb = Workbook(); ws = wb.active; ws.title = "quy_dao"; ws.append(list(cot)); ws.freeze_panes = "A2"
    for o in ws[1]:
        o.font = Font(bold=True, name="Arial", size=10)
    for h in np.column_stack([c.astype(float) for c in cot.values()]).round(4).tolist():
        ws.append(h)
    wb.save(d / "11_quy_dao_robot.xlsx")
    n = k.info.get("duong_lien_mach") or {}
    ghi_json(d / "11_ke_hoach.json", {"thoi_gian_s": float(k.duration_s), "lien_mach": bool(n.get("bat")), "canh_bao": list(k.warnings), "so_net": n.get("so_net"), "vi_tri_giay": (q.meta or {}).get("vi_tri_giay"), "ti_le_ghep": None})
    return {"thoi_gian_s": round(float(k.duration_s), 1), "v_viet_trung_vi_mm_s": round(float(np.median(v[but])), 1), "lien_mach": bool(n.get("bat")), "canh_bao": len(k.warnings)}
