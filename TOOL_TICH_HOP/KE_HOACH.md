# Kế hoạch & chia việc (Claude điều phối, 14/12/2026)

## Nguyên tắc chung (mọi AI)
- Chỉ sửa trong `TOOL_TICH_HOP/`. Thư mục khác của repo và `E:\datn` chỉ đọc/import.
- KHÔNG mở COM, KHÔNG nạp firmware, KHÔNG chạy robot: người dùng tự làm. Được biên dịch firmware.
- Không nới ngưỡng an toàn (giới hạn khớp, tốc độ/gia tốc, b1_z ≤ 1,60, nghiêng ≤ 45°). Mặc định an toàn: mode 0, quan sát.
- Không bịa số: mọi con số trong báo cáo phải có lệnh tái tạo + file kết quả.
- Git: làm trên nhánh `main`, commit nhỏ, `git pull --rebase` trước mỗi lần `git push`.
  Commit message: `[CODEX] ...`, `[AG] ...`, `[CLAUDE] ...`.
- Mỗi lần dừng (xong việc / sắp hết token / lỗi) PHẢI cập nhật `GIAO_TIEP/TIEN_DO.md` rồi push:
  đã xong gì, đang dở gì (file, dòng), lệnh kiểm tra, bước tiếp theo. Người khác đọc file đó để làm tiếp.
- Hết token: AI còn lại (hoặc Claude) nhận việc theo `GIAO_TIEP/BAN_GIAO.md`.

## Việc
| Mã | Ai | Việc | Phụ thuộc | Tiêu chí đạt |
|---|---|---|---|---|
| C1 | Codex | Firmware: bản sao `firmware/ENCODER` từ `LQR_LQG_Robot_6DOF_v2/stm32/firmware_lqg/ENCODER` (bỏ Debug); chế độ 0/1/2 đổi lúc chạy bằng SET_CTRL_MODE; driver ICM20602 (I2C, chân cấu hình trong `cau_hinh_imu.h`, không chặn ngắt 1 kHz); telemetry kiểu 21 | — | Build 0 lỗi 0 cảnh báo mới; thời gian ngắt TIM6 đo bằng DWT ≤ 50 % chu kỳ 1 ms; test host cho đóng gói/giải mã; mode mặc định 0 |
| C2 | Codex | `tich_hop/lqg/`: đọc `lqg_gains.h`; Kalman+LQR float32 từng bước giống `lqg_ctrl.h`; mô hình khớp tuyến tính từ `controller/linear_plant_v2.m`; mô phỏng 3 chế độ cho q_ref(t) bất kỳ | — | So với MATLAB `results/20261214_102943_866_chu_c` cùng xu hướng; bước Kalman/LQR Python = C (test vector, sai ≤ 1e-5); 72/72 ổn định |
| C3 | Codex | `tich_hop/stm32_link.py`: dùng lại `protocol.py`, thêm SET_CTRL_MODE + giải mã kiểu 21, ghi jsonl | C1 | pytest với luồng byte giả, CRC đúng, tương thích ngược kiểu 20 |
| A1 | Antigravity | `tich_hop/quy_dao.py` + `ghep_chu.py`: chuỗi + cỡ chữ + vị trí → QuyDao trong bộ nhớ (gọi `robot_compose` của xu_ly_anh), IK bằng `dh_nghich.py` | — | 12 bài chuẩn: QuyDao trùng Excel cũ; IK 0 lỗi; thời gian tạo ≤ thời gian tool cũ |
| A2 | Antigravity | `dieu_khien.py` + `app.py`: tab Ghép chữ (nhập chuỗi, cỡ, xem mô phỏng) → nút "Kiểm tra" (khả thi như tool điều khiển) → "Gửi & chạy" thẳng vào planner/protocol của giao_dien; tab LQR/LQG (chọn chế độ, mô phỏng 3 chế độ, đồ thị vào/ra); tab Thực nghiệm (nạp/so sánh run_*.jsonl, IMU) | A1, C2, C3 (dùng stub theo hợp đồng nếu chưa có) | Chạy được không cần COM (chế độ giả lập); không có bước xuất/nạp Excel trong luồng điều khiển; pytest qua |
| A3 | Antigravity | `so_sanh.py` + chạy 12 bài × 3 chế độ mô phỏng; launcher `CHAY_TOOL_TICH_HOP.cmd`; `HUONG_DAN.md` | A2, C2 | Bảng `so_sanh_3_che_do.csv` + hình; hướng dẫn thử thật từng bước an toàn |
| K  | Claude | Hợp đồng, rà code, test tích hợp, kiểm số, quyết định đổi hợp đồng, cập nhật GitHub/Project | — | Mỗi mốc có biên bản kiểm trong TIEN_DO.md |

## Thứ tự
Đợt 1 (song song): C1 + C2 (Codex), A1 (Antigravity). Đợt 2: C3, A2. Đợt 3: A3, kiểm thử tích hợp, hướng dẫn thử thật.
Claude kiểm GitHub khoảng mỗi 45–60 phút.


> **Cập nhật 14/12 21:34 (người dùng): KHÔNG dùng IMU.** Chỉ phản hồi góc + vận tốc từ encoder. Mọi nội dung về ICM20602/IMU ở trên đã hủy — xem mục cuối HOP_DONG_DU_LIEU.md.
