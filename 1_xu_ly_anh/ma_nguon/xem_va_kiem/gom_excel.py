"""Ghi số liệu ra Excel cho dễ xem, dễ trích vào thuyết minh.

VÀO   ket_qua/<chữ>/ và 0_du_lieu_vao/thong_so_do/video_goc.csv
RA    ket_qua/<chữ>/00_tat_ca_buoc.xlsx    mọi bước của một chữ, mỗi bước một sheet
      ket_qua/DANH_MUC.xlsx                34 chữ, mỗi chữ một dòng

An toàn: giao diện robot nhận file Excel theo tên cột x, y, z hoặc lấy ba cột số đầu tiên. Vì vậy sheet đầu ở đây chỉ có chữ và tên cột cố ý viết khác, để không file nào bị nạp nhầm xuống robot."""
from pathlib import Path
import numpy as np
from ma_nguon.dung_chung.chung import CHU, KET_QUA, dai, doc_csv, doc_json, ten_tep, thu_muc_ra
from ma_nguon.dung_chung.chuoi import BUOC
from ma_nguon.dung_chung.tim_video import danh_sach

COT = {   # sheet: (file nguồn, [(cột trong file, tên cột trong Excel, số chữ số lẻ, ý nghĩa)])
    "B2 Khoi ma": ("02_tu_the_but.csv", [
        ("khung", "Khung hình", 0, "số thứ tự khung hình trong video, bắt đầu từ 0"), ("t_s", "Thời gian (s)", 4, "tính từ đầu video"), ("do_duoc", "Đo được", 0, "1 = nhìn thấy mã và đo được; 0 = nội suy hoặc trống"),
        ("x_mm", "Khối mã X máy quay (mm)", 3, "vị trí khối mã nhìn từ máy quay: X sang phải ảnh"), ("y_mm", "Khối mã Y máy quay (mm)", 3, "Y xuống dưới ảnh"), ("z_mm", "Khối mã Z máy quay (mm)", 3, "Z ra xa máy quay"),
        ("qx", "qx", 5, "hướng khối mã, quaternion (x, y, z, w)"), ("qy", "qy", 5, ""), ("qz", "qz", 5, ""), ("qw", "qw", 5, ""), ("so_ma", "Số mã thấy", 0, "số mã ArUco nhìn thấy trong khung hình"), ("sai_so_px", "Sai số chiếu lại (px)", 3, "càng nhỏ càng tốt")]),
    "B5 But tren giay": ("05_but_tren_giay.csv", [
        ("khung", "Khung hình", 0, "số thứ tự khung hình trong video"), ("t_s", "Thời gian (s)", 4, "tính từ đầu video"), ("do_duoc", "Đo được", 0, "1 = đo được; 0 = nội suy hoặc trống"), ("cham_giay", "Chạm giấy", 0, "1 = bút đang chạm giấy"),
        ("x_mm", "Mũi bút X trên giấy (mm)", 3, "gốc giữa tờ A4, X sang phải"), ("y_mm", "Mũi bút Y trên giấy (mm)", 3, "Y lên trên"), ("z_mm", "Mũi bút Z trên giấy (mm)", 3, "0 = mặt giấy, âm = đang ấn lông bút"),
        ("muc_x_mm", "Điểm mực X (mm)", 3, "chỗ trục cán bút cắt mặt giấy; đây là tâm xoay"), ("muc_y_mm", "Điểm mực Y (mm)", 3, ""),
        ("roll_do", "Roll tay người (độ)", 3, "hệ giấy, R = Rz·Ry·Rx; bút đứng thẳng: 180, 0, 0"), ("pitch_do", "Pitch tay người (độ)", 3, ""), ("yaw_do", "Yaw tay người (độ)", 3, ""),
        ("nghieng_do", "Góc nghiêng cán (độ)", 3, "0 = đứng thẳng"), ("huong_do", "Hướng nghiêng (độ)", 3, "phía đuôi bút ngả về: 0 = phải, 90 = lên trên"), ("xoan_do", "Xoắn quanh cán (độ)", 3, "robot không dùng")]),
    "B8 Goc but": ("08_goc_but.csv", [
        ("net", "Nét số", 0, "thứ tự nét"), ("s_mm", "Quãng đường kéo (mm)", 3, "tính từ đầu nét, cỡ viết 40 mm"), ("x_mm", "Nét X cỡ viết (mm)", 3, "gốc ở tâm chữ, X phải"), ("y_mm", "Nét Y cỡ viết (mm)", 3, "Y lên"),
        ("nghieng_do", "Góc nghiêng cho robot (độ)", 3, "đã đơn giản hóa, đổi tối đa 0,5 độ mỗi mm"), ("huong_do", "Hướng nghiêng cho robot (độ)", 3, ""), ("roll_do", "Roll cho robot (độ)", 3, "hệ robot"), ("pitch_do", "Pitch cho robot (độ)", 3, ""), ("yaw_do", "Yaw cho robot (độ)", 3, ""),
        ("nghieng_video_do", "Góc nghiêng trong video (độ)", 3, "để so sánh; trống ở chỗ video không đo được"), ("huong_video_do", "Hướng nghiêng trong video (độ)", 3, "")]),
    "B9 Luc an": ("09_luc_an.csv", [
        ("net", "Nét số", 0, "thứ tự nét"), ("s_mm", "Quãng đường kéo (mm)", 3, "tính từ đầu nét, cỡ viết 40 mm"), ("be_rong_muc_mm", "Bề rộng mực đo được (mm)", 3, "đã quy về cỡ viết"), ("be_rong_viet_mm", "Bề rộng robot sẽ viết (mm)", 3, ""), ("an_mm", "Độ ấn (mm)", 3, "ấn sâu dưới mặt giấy; tối đa 8 mm")]),
    "B11 Quy dao robot": ("11_quy_dao_robot.csv", [
        ("t (s)", "Thời gian chạy (s)", 3, "mỗi dòng cách nhau 0,02 s"), ("X (mm)", "Mũi bút X robot (mm)", 4, "hệ trục robot; giữa tờ giấy là 400, 0, 0"), ("Y (mm)", "Mũi bút Y robot (mm)", 4, ""), ("Z (mm)", "Mũi bút Z robot (mm)", 4, "âm = đang ấn, dương = nhấc bút"),
        ("Roll (do)", "Roll robot (độ)", 4, "bút đứng thẳng: 180, 0, 0; ghi liên tục quanh 180"), ("Pitch (do)", "Pitch robot (độ)", 4, ""), ("Yaw (do)", "Yaw robot (độ)", 4, ""),
        *[(f"J{i} (do)", f"Khớp {i} (độ)", 5, "góc khớp gửi robot" if i == 1 else "") for i in range(1, 7)], ("but", "Trên giấy", 0, "1 = trên giấy, 0 = nhấc bút"), ("v (mm/s)", "Tốc độ mũi bút (mm/s)", 3, "")]),
}
NET = {"B6 Thu tu net": [("Nét số", "nét viết trước có số nhỏ hơn"), ("Điểm số", "theo chiều viết"), ("Nét X trên giấy (mm)", "gốc giữa tờ A4"), ("Nét Y trên giấy (mm)", ""), ("Bề rộng nét (mm)", "trên tờ giấy gốc")],
       "B7 Net don gian": [("Nét số", ""), ("Điểm điều khiển số", "điểm điều khiển của đường cong spline bậc 5, không nằm trên nét"), ("Điều khiển X cỡ viết (mm)", "gốc ở tâm chữ, cỡ viết 40 mm"), ("Điều khiển Y cỡ viết (mm)", "")]}
TA = {"B2 Khoi ma": "vị trí, hướng khối mã trên bút, từng khung hình, do máy quay nhìn thấy", "B5 But tren giay": "X Y Z Roll Pitch Yaw của bút tay người, đổi về tờ giấy", "B6 Thu tu net": "nét nào trước, nét nào sau, đi chiều nào", "B7 Net don gian": "nét đã làm trơn, chỉ còn các điểm điều khiển",
      "B8 Goc but": "góc bút cho robot, đặt cạnh góc đo trong video", "B9 Luc an": "bề rộng mực đổi ra độ ấn", "B11 Quy dao robot": "chuỗi robot sẽ chạy: X Y Z, Roll Pitch Yaw, sáu góc khớp"}


def _sheet(wb, ten, dau, hang, rong=None):
    from openpyxl.cell import WriteOnlyCell
    from openpyxl.styles import Alignment, Font, PatternFill
    from openpyxl.utils import get_column_letter
    ws = wb.create_sheet(ten); ws.freeze_panes = "A2"
    for i, t in enumerate(dau):
        ws.column_dimensions[get_column_letter(i + 1)].width = (rong[i] if rong else max(11, min(20, len(t) * .62 + 3)))
    ws.row_dimensions[1].height = 32; o = []
    for t in dau:
        c = WriteOnlyCell(ws, t); c.font = Font(name="Arial", size=10, bold=True, color="FFFFFF"); c.fill = PatternFill("solid", fgColor="1F5A94"); c.alignment = Alignment(wrap_text=True, vertical="center", horizontal="center"); o.append(c)
    ws.append(o)
    for h in hang:
        ws.append(h)
    return ws


def _so(x, le):
    return None if x is None or not np.isfinite(x) else int(round(x)) if le == 0 else round(float(x), le)


def thong_tin(chu: str, d: Path, video: dict) -> dict:
    """Một dòng tóm tắt của một chữ, dùng cho DANH_MUC và sheet đầu."""
    p2, j2, k, n6, n7 = doc_csv(d / "02_tu_the_but.csv"), doc_json(d / "02_thong_so.json"), doc_json(d / "12_kiem_tra.json"), doc_json(d / "06_thu_tu_net.json")["net"], doc_json(d / "07_net_don_gian.json")["net"]; b, v, t = doc_csv(d / "05_but_tren_giay.csv"), video.get(chu, {}), k["thong_tin"]
    c = (b["cham_giay"] > .5) & (b["do_duoc"] > .5); tr = j2.get("khoi_ma_truot_mm"); f = d / "12_truc_but.json"; x = {k_: ("" if v_ is None else v_) for k_, v_ in doc_json(f).items()} if f.is_file() else {}
    return {"Chữ": chu, "Thư mục": ten_tep(chu), "Kết luận": k["ket_luan"], "Video": v.get("ten_file", ""), "Ngày quay": v.get("ngay_quay", ""), "Số khung hình": len(p2["khung"]), "Đo được góc bút (%)": round(100 * float((p2["do_duoc"] > .5).mean()), 1),
            "Nguồn góc bút": j2.get("nguon_goc_but", "đo từ video"), "Khối mã trượt trên cán (mm)": tr if tr is not None else "chưa đo", "Số nét": len(n6), "Dài nét trên giấy (mm)": round(sum(float(dai(np.array(q)[:, :2])[-1]) for q in n6)), "Điểm trước khi đơn giản": sum(len(q) for q in n6), "Điểm điều khiển": sum(len(q["diem_dieu_khien"]) for q in n7),
            "Nghiêng tay người, trung vị (độ)": round(float(np.nanmedian(b["nghieng_do"][c])), 1) if c.any() else "", "Góc robot lệch video, trung vị (độ)": t["goc_but_lech_video_trung_vi_do"] or "", "Robot viết (s)": t["thoi_gian_s"], "Tốc độ kéo, trung vị (mm/s)": t["v_viet_trung_vi_mm_s"], "Phủ đúng mực (%)": t["phu_muc_%"], "Tràn mực (%)": t["tran_%"],
            "Trục bút lệch cán trên ảnh (độ)": x.get("goc_truc_do", ""), "Trục bút lệch cán trên ảnh (mm)": x.get("lech_can_mm", ""), "Vệt mực lệch, tâm ở chỗ trục cắt giấy (mm)": x.get("du_truc_cat_giay_mm", ""), "Vệt mực lệch, tâm có độ trễ (mm)": x.get("du_tam_xoay_mm", "")}


NGHIA = {"Thư mục": "tên thư mục trong ket_qua, viết không dấu", "Kết luận": "ĐẠT khi qua cả 10 mục kiểm ở bước 12", "Đo được góc bút (%)": "số khung hình thấy mã trên tổng số khung hình", "Nguồn góc bút": "đo từ video nào, ngày nào", "Khối mã trượt trên cán (mm)": "khối mã kẹp gần mũi hơn vị trí mốc bao nhiêu; đã bù",
         "Dài nét trên giấy (mm)": "tổng chiều dài các nét trên tờ giấy gốc", "Điểm trước khi đơn giản": "số điểm của nét ở bước 6", "Điểm điều khiển": "số điểm còn lại sau bước 7", "Góc robot lệch video, trung vị (độ)": "góc bút robot dùng so với tay người", "Robot viết (s)": "từ HOME tới khi về HOME, cỡ chữ 40 mm, mô phỏng", "Phủ đúng mực (%)": "phần mực thật được robot tô đúng, mô phỏng", "Tràn mực (%)": "phần robot tô ra ngoài mực, so với diện tích mực, mô phỏng",
         "Trục bút lệch cán trên ảnh (độ)": "trục tính từ khối mã so với cán bút nhìn thấy trên ảnh", "Vệt mực lệch, tâm ở chỗ trục cắt giấy (mm)": "cách khai đang gửi robot; so với vết mực thật, trung vị", "Vệt mực lệch, tâm có độ trễ (mm)": "tâm cách đáy khối mã 72 mm, trễ 18 mm (tam_xoay.py)"}


def mot_chu(chu: str) -> dict:
    """Ghi 00_tat_ca_buoc.xlsx của một chữ. Trả dòng tóm tắt để ghi vào DANH_MUC."""
    from openpyxl import Workbook
    d = thu_muc_ra(chu); tt = thong_tin(chu, d, danh_sach()); k = doc_json(d / "12_kiem_tra.json"); wb = Workbook(write_only=True)
    h = [["Dữ liệu này", "là số đo và tính toán của chữ " + chu, "Không nạp file này vào giao diện robot. Muốn viết chữ, dùng tool."], []]
    h += [[a, str(b).replace(".", ",") if isinstance(b, float) else str(b), NGHIA.get(a, "")] for a, b in tt.items()] + [[], ["MỤC KIỂM (bước 12)", "Giá trị", "Yêu cầu"]]
    h += [[x["kiem"], str(x["gia_tri"]).replace(".", ",") + "  " + x["ket_qua"], x["yeu_cau"].replace(".", ",")] for x in k["kiem"]] + [[], ["CÁC SHEET", "Có gì", "Làm ra bởi"]]
    h += [[s, TA[s], BUOC[int(s.split()[0][1:])].replace(".", "/") + ".py"] for s in TA] + [[], ["Ý NGHĨA TỪNG CỘT", "", ""]] + [[t, y, s] for s, (_, c) in COT.items() for _, t, _, y in c if y] + [[t, y, s] for s, c in NET.items() for t, y in c if y]
    _sheet(wb, "Doc truoc", ["Mục", "Nội dung", "Giải thích"], h, [46, 62, 62])
    for s in TA:
        if s in COT:
            f, c = COT[s]; D = doc_csv(d / f); _sheet(wb, s, [x[1] for x in c], zip(*[[_so(v, x[2]) for v in D[x[0]]] for x in c]))
        elif s == "B6 Thu tu net":
            _sheet(wb, s, [x[0] for x in NET[s]], ([i + 1, j + 1, round(p[0], 3), round(p[1], 3), round(p[2], 3)] for i, q in enumerate(doc_json(d / "06_thu_tu_net.json")["net"]) for j, p in enumerate(q)))
        else:
            _sheet(wb, s, [x[0] for x in NET[s]], ([i + 1, j + 1, round(p[0], 4), round(p[1], 4)] for i, q in enumerate(doc_json(d / "07_net_don_gian.json")["net"]) for j, p in enumerate(q["diem_dieu_khien"])))
    wb.save(d / "00_tat_ca_buoc.xlsx")
    return tt


def danh_muc() -> Path:
    """Ghi lại ket_qua/DANH_MUC.xlsx từ kết quả đang có của mọi chữ."""
    from openpyxl import Workbook
    V = danh_sach(); T = [thong_tin(c, KET_QUA / ten_tep(c), V) for c in CHU if (KET_QUA / ten_tep(c) / "12_kiem_tra.json").is_file()]; wb = Workbook(write_only=True); dat = sum(t["Kết luận"] == "ĐẠT" for t in T)
    h = [["Thư mục này", f"Kết quả của {len(T)} chữ và dấu, từ video tay người viết tới chuỗi robot sẽ chạy. {dat}/{len(T)} ĐẠT.", ""], ["Sheet  34 chu", "mỗi chữ một dòng: video nào, đo được bao nhiêu, bao nhiêu nét, kết quả kiểm", ""],
         ["Sheet  Y nghia cot", "ý nghĩa và đơn vị của mọi cột", ""], ["Mở một chữ", "vào thư mục của chữ, mở 00_12_buoc.png rồi 00_tat_ca_buoc.xlsx", "Tên thư mục viết không dấu, xem cột Thư mục"], ["Video đầu vào", "xem 0_du_lieu_vao/DANH_SACH_VIDEO.xlsx", ""],
         ["Lưu ý", "Không nạp các file Excel ở đây vào giao diện robot. Muốn viết chữ, dùng tool.", "Số của robot trong thư mục này là tính toán, mô phỏng"]]
    _sheet(wb, "Doc truoc", ["Mục", "Nội dung", "Ghi chú"], h, [22, 92, 52]); _sheet(wb, "34 chu", list(T[0]), [list(t.values()) for t in T], [9, 13, 10, 23, 12, 10, 11, 34, 13, 7, 12, 13, 11, 14, 14, 10, 12, 11, 10, 11, 11, 12, 12])
    Y = [["34 chu (DANH_MUC)", a, b] for a, b in NGHIA.items()] + [[s, t, y] for s in TA for t, y in ([(x[1], x[3]) for x in COT[s][1]] if s in COT else NET[s])]
    _sheet(wb, "Y nghia cot", ["Sheet", "Cột", "Ý nghĩa"], Y, [22, 40, 84]); p = KET_QUA / "DANH_MUC.xlsx"; wb.save(p)
    return p
