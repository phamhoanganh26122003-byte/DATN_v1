# Hợp đồng dữ liệu (bản 1 — Claude, 14/12/2026). Đổi hợp đồng phải ghi vào GIAO_TIEP/TIEN_DO.md và báo Claude.

## 1. QuyDao (tich_hop/quy_dao.py) — dataclass, numpy, đơn vị SI-mm-độ
| trường | kiểu | ý nghĩa |
|---|---|---|
| t_s | (N,) float64 | thời gian, tăng nghiêm ngặt |
| xyz_mm | (N,3) | đầu bút trong hệ robot (mm) |
| rpy_deg | (N,3) | roll, pitch, yaw của bút, R = Rz·Ry·Rx (giống giao_dien) — KHÔNG được làm mềm/giảm (k = 1,0) |
| but_xuong | (N,) bool | true = bút chạm giấy |
| q_deg | (N,6) hoặc None | góc khớp từ IK của `giao_dien_dieu_khien_stm32/modules/dh_nghich.py` |
| meta | dict | chuỗi chữ, cỡ chữ (mm), vị trí giấy, phiên bản xu_ly_anh, cfg, sha1 |
Hàm bắt buộc: `to_excel_rows()` (để so sánh với đường Excel cũ, KHÔNG dùng để điều khiển), `validate()`.
Tiêu chí: điểm XYZ/RPY của QuyDao trùng điểm trong file Excel mà xu_ly_anh xuất cho cùng chuỗi (sai ≤ 1e-6 mm, ≤ 1e-6°).

## 2. Chế độ điều khiển
`CHE_DO = {0: "KHONG", 1: "LQR", 2: "LQG"}`
- KHONG: chỉ xung kế hoạch, không bù.
- LQR: trạng thái lấy trực tiếp từ encoder (góc + vận tốc hiệu số 1 ms, lọc như firmware), u = −K·x.
- LQG: Kalman 6 trạng thái/khớp ước lượng x̂, u = −K·x̂ (đúng `lqg_ctrl.h` hiện có).
Cùng một bộ K, L lấy từ `lqg_gains.h` (MATLAB sinh, không sửa tay). Python đọc đúng file đó.

## 3. Lệnh mới qua UART (protocol v10 → v11, tương thích ngược)
- `SET_CTRL_MODE` (mã lệnh mới, Codex chọn và ghi vào đây): payload `<B mode><B ap_dung>`; ap_dung = 0 quan sát (tính nhưng không phát xung bù), 1 phát xung bù.
  STM32 chỉ nhận khi KHÔNG đang chạy quỹ đạo; trả ACK/NACK + lý do. Mặc định khi bật nguồn: mode 0, ap_dung 0.
- `APP_VERSION` trả về 462 trở lên khi có tính năng này.

## 4. Telemetry kiểu 21 (thay/bổ sung kiểu 20), 200 Hz
Codex chốt struct và ghi vào đây, tối thiểu gồm: t_us (uint32), seq, mode, ap_dung,
q_ref[6] (xung kế hoạch → rad), q_enc[6], v_enc[6], x_hat (nếu LQG), u[6], xung_bu[6],
acc_xyz (int16 thô + hệ số g/LSB), gyro_xyz (int16 thô + hệ số dps/LSB), imu_ok, imu_t_us.
Python ghi nguyên vào `run_*.jsonl` (giữ quy ước của giao_dien).

## 5. Kết quả so sánh (so_sanh.py) — cùng chỉ số cho mô phỏng và log thật
Mỗi khớp và TCP: sai lệch RMS/max (rad, mm) lúc bút xuống; u RMS/max; xung bù/s;
IMU: gia tốc RMS (bỏ trọng lực), phổ rung (PSD) 1–100 Hz, đỉnh rung; vận tốc góc RMS.
Bảng CSV `so_sanh_3_che_do.csv` + hình `vao_ra_<khop>.png` (VÀO: tham chiếu, encoder, IMU; RA: u, xung bù).
