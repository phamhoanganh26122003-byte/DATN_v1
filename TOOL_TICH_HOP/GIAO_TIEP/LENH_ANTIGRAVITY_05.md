# LỆNH 05 — C6 GÓC CHUẨN XÁC TỐI ĐA cho 34 ký tự (Claude, 15/12/2026 00:15). Người làm: Antigravity conversation MỚI (Codex hết lượt tới 01:43; khi Codex hồi thì Codex nhận lại).

## Bối cảnh (người dùng 00:00): "34 chữ và dấu tích hợp trong tool phải có roll/pitch/yaw góc chuẩn xác tối đa, lấy từ bản mới nhất."
- Đã kiểm: gói `xu_ly_anh/GOI_THU_PHAP_V42_4_20261213` TRÙNG SHA-1 bản V42.4 mới nhất (v42_noi_thang 4a0f708c, v42_diem_sach 7466cf47, expressive_path 88a9910b, robot_compose 7c91eb67, tool_config 482371e9); có đủ 34 thư mục (29 chữ + 5 dấu). Tool = Excel V42.4 (A1 12/12 khớp 5,7e-14).
- Bảng `ket_qua/K34_goc_V424.csv` (Claude, cỡ 40 mm, script `scripts_claude/kiem34.py`): B3x = góc trục bút tại nút d1 so với góc đã xử lý (k=1,0).
  - Nút KHÔNG bị chỉnh: ≤ 0,06° ở 31/34 (I 2,55°, Ô 1,78°, R 0,54°).
  - Nút bị chỉnh 2a (xoay cổ tay lúc hạ/nhấc bút dời lên không) / 2c (kẹp tốc độ góc cục bộ khi B1 Z > 1,6 mm): lệch tới 18,6° (Á), 15,7° (X), 12,6° (D, Ê), 12,3° (Ơ), 11,5° (S), 11,3° (M, U), 9,9° (Q), 9,0° (Đ).
  - 15/34 KHÔNG đạt mục tiêu V31 (p95 ≤ 1°, max ≤ 3°): D Đ Ê I M Ơ P Q R S U X Á Ạ (+ xem CSV).

## Việc (sửa trong bản sao xu_ly_anh dưới TOOL_TICH_HOP/xu_ly_anh_v425/ — KHÔNG sửa gói gốc; tool trỏ sang bản v425 bằng công tắc, mặc định vẫn V42.4 cho tới khi đạt)
1. Tách 2a và 2c: với từng ký tự đếm nút lệch do 2a, do 2c, và vị trí (cách điểm hạ/nhấc bao nhiêu mm, Z, B1 Z).
2. 2a: mọi xoay cổ tay phải nằm HOÀN TOÀN trên không — nút trên giấy (kể cả nút chạm giấy đầu tiên/cuối cùng) giữ đúng góc đã xử lý (≤ 0,1°). Nếu cần thì kéo dài đoạn tiếp cận/nhấc trên không, không đổi góc trên giấy.
3. 2c: chỉ được kẹp ở nút có B1 Z > 1,6 mm thật; thay vì đổi góc, ưu tiên chèn nút d1 / hạ bước cục bộ (1–2 mm) ở đoạn đó. Chỉ khi không còn cách nào mới đổi góc, và phải báo.
4. I, Ô, R (lệch ở nút không chỉnh): tìm nguyên nhân (gộp đường/điểm sạch V42.4? ánh xạ cung?) và sửa.
5. Mục tiêu: 34/34 B3x max ≤ 1° (p95 ≈ 0), B1 Z ≤ 1,60 mm, IK 0 lỗi, 12 bài chuẩn vẫn đạt mọi cổng robot (D1_KNOTS, TIMER4, ≤ 29.000 đoạn/file), IoU V42.4 không giảm. Bảng trước/sau.
6. Đạt thì bật công tắc dùng v425 trong tool + ghi rõ; chưa đạt thì giữ V42.4 và báo.
Không mở COM/nạp/chạy robot. Commit [AG], push, ghi TIEN_DO.md.
