# LỆNH ANTIGRAVITY 01 — Việc A1 (đợt 1), chuẩn bị A2. Giao bởi Claude, 14/12/2026.

Thư mục làm việc: `E:\GitHub\DATN_v1\TOOL_TICH_HOP` (git repo DATN_v1, nhánh main). Trước khi làm: `git pull --rebase`.
Đọc trước: `TOOL_TICH_HOP/README.md`, `HOP_DONG_DU_LIEU.md`, `KE_HOACH.md`, `GIAO_TIEP/BAN_GIAO.md`.
Nguồn chỉ đọc/import: `xu_ly_anh/GOI_THU_PHAP_V42_4_20261213/HE_THONG` (robot_compose, expressive_path, V42.4 mặc định),
`giao_dien_dieu_khien_stm32/` (realtime.py, modules/dh_nghich.py, trajectory.py, protocol.py, thong_so_robot.py).
CẤM: mở COM, chạy robot, sửa ngoài TOOL_TICH_HOP, đổi tham số xử lý ảnh (V42.4 giữ nguyên), giảm góc (k = 1,0), nới ngưỡng an toàn.

## A1 — QuyDao trong bộ nhớ
1. `tich_hop/quy_dao.py`: dataclass QuyDao đúng HOP_DONG_DU_LIEU.md mục 1 (validate, to_excel_rows, lưu/đọc .npz).
2. `tich_hop/ghep_chu.py`: `tao_quy_dao(chuoi, co_chu_mm, khoang_chu, khoang_dong, vi_tri_giay, cfg=None) -> QuyDao`
   - Gọi đúng hàm ghép của xu_ly_anh (robot_compose.compose_text hoặc hàm bên trong nó) nhưng lấy mảng trong bộ nhớ, KHÔNG cần ghi Excel.
     Nếu hàm gốc chỉ trả file: viết adapter đọc lại kết quả trung gian, không sửa mã gốc.
   - Không giới hạn A4/A3: chỉ kiểm tầm với robot + IK (khổ giấy là tùy chọn).
   - IK bằng `dh_nghich.py` của giao_dien (cùng DH/đơn vị mà bảng điều khiển dùng). Báo điểm IK lỗi.
   - Ghi meta: chuỗi, cỡ, cfg, sha1 mã xu_ly_anh.
3. Kiểm: 12 bài chuẩn (danh sách trong xu_ly_anh: B1..B12, cỡ như bản chạy V42.4) → so điểm XYZ/RPY với Excel tool cũ xuất ra cho cùng
   chuỗi: sai ≤ 1e-6. Bảng thời gian tạo. Lưu `ket_qua/A1_kiem_12_bai.csv`.
4. Đọc kỹ `giao_dien_dieu_khien_stm32/realtime.py`: ghi vào `GIAO_TIEP/A2_PHAN_TICH_GIAO_DIEN.md` chỗ nào nó nạp Excel
   (hàm, dòng), chỗ "kiểm tra khả thi", chỗ lập lịch/gửi MOVE, để A2 gắn QuyDao thẳng vào (không qua Excel). Đề xuất cách nhúng
   (import module, không chép 589 KB vào app.py).

## Báo cáo
Cuối mỗi việc: commit + push, thêm mục `[AG]` vào `GIAO_TIEP/TIEN_DO.md` (đã làm, lệnh kiểm, số đo, việc còn lại).
Sắp hết token: làm theo BAN_GIAO.md mục 1. Câu hỏi cho người dùng: ghi `CAU_HOI:` trong TIEN_DO.md và làm tiếp phần không phụ thuộc.
