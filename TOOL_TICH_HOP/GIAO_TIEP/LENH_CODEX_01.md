# LỆNH CODEX 01 — Việc C1 + C2 (cần chính xác cao). Giao bởi Claude, 14/12/2026.

Thư mục làm việc: `E:\GitHub\DATN_v1\TOOL_TICH_HOP` (git repo DATN_v1, nhánh main). Trước khi làm: `git pull --rebase`.
Đọc trước: `TOOL_TICH_HOP/README.md`, `HOP_DONG_DU_LIEU.md`, `KE_HOACH.md`, `GIAO_TIEP/BAN_GIAO.md`.
Nguồn chỉ đọc: `LQR_LQG_Robot_6DOF_v2/` (controller/, stm32/firmware_lqg/, results/), `giao_dien_dieu_khien_stm32/modules/protocol.py`,
`cam_bien_imu/READ_ICM20602/READ_ICM20602.ino` (cấu hình ICM20602 đang dùng: I2C 0x69, ±2 g, ±250 dps).
CẤM: mở COM, nạp firmware, chạy robot, sửa ngoài TOOL_TICH_HOP, nới ngưỡng an toàn.

## C1 — Firmware (TOOL_TICH_HOP/firmware/ENCODER)
1. Sao chép project `LQR_LQG_Robot_6DOF_v2/stm32/firmware_lqg/ENCODER` (bỏ Debug/ và file build) + BUILD_LQG.cmd, cau_hinh_lqg.txt.
   Ghi sha1 nguồn vào `firmware/NGUON_SAO_CHEP.txt`.
2. Chế độ điều khiển lúc chạy: biến `ctrl_mode` (0 KHONG / 1 LQR / 2 LQG) + `ap_dung` (0 quan sát / 1 phát xung bù).
   - LQR: x = [góc encoder, vận tốc encoder hiệu số 1 ms có lọc như hiện tại] − tham chiếu; u = −K·x. LQG: giữ nguyên lqg_ctrl.h.
   - Cùng K, L trong `lqg_gains.h`. Đổi chế độ chỉ khi không đang chạy quỹ đạo; khi đổi thì reset trạng thái Kalman/tích phân.
   - Lệnh UART mới SET_CTRL_MODE (chọn mã lệnh chưa dùng, protocol v11, tương thích ngược v10). ACK/NACK có lý do.
   - Mặc định khi bật nguồn: mode 0, ap_dung 0. APP_VERSION = 462.
3. ICM20602 trên STM32H723: driver I2C (mặc định), chân + bus + địa chỉ trong `Core/Inc/cau_hinh_imu.h`; cấu hình DLPF ~ 92–176 Hz,
   lấy mẫu 1 kHz; đọc KHÔNG chặn ngắt TIM6 (DMA/IT hoặc trong vòng lặp chính có dấu thời gian DWT). Lỗi IMU → imu_ok = 0, không ảnh hưởng điều khiển.
   Có cờ biên dịch `CO_IMU` để tắt hẳn IMU.
4. Telemetry kiểu 21 (200 Hz) theo mục 4 của HOP_DONG_DU_LIEU.md. Chốt struct (thứ tự, kích thước, endian) và GHI VÀO HOP_DONG_DU_LIEU.md mục 4.
   Kiểm băng thông UART 460800 đủ cho 200 Hz (ghi phép tính).
5. Build bằng `BUILD_LQG.cmd` (tự tìm STM32CubeIDE). Báo: 0 lỗi, cảnh báo, kích thước flash/RAM, đo thời gian ISR TIM6 bằng DWT (thêm biến đo, gửi trong telemetry).
6. Test host (`tests/test_fw_dong_goi.py` hoặc C host test): đóng gói/giải mã kiểu 21, SET_CTRL_MODE, CRC.

## C2 — tich_hop/lqg/ (Python)
1. `gains.py`: parse `lqg_gains.h` (đường dẫn mặc định = firmware/ENCODER/Core/Inc/lqg_gains.h) → K, L, A, B, C, Ts, N.
2. `bo_dieu_khien.py`: lớp KHONG / LQR / LQG, hàm `step()` float32 giống hệt C (cùng thứ tự phép tính). Test vector: so với
   chính code C biên dịch bằng gcc host (nếu có) hoặc với số MATLAB; sai ≤ 1e-5.
3. `mo_phong.py`: mô hình khớp tuyến tính từ `controller/linear_plant_v2.m` (+ lượng tử encoder, trễ bù 0,48 ms, nhiễu như MATLAB);
   `mo_phong_3_che_do(q_ref_t, t)` → dict tín hiệu VÀO (q_ref, q_enc có nhiễu) và RA (u, xung bù, sai lệch), mỗi khớp.
4. Kiểm: ổn định 72/72 (như `kiem_tra_python_v2.py`); chữ c: so xu hướng với `results/20261214_102943_866_chu_c/bang_so_sanh.csv`
   (TCP_RMS LQG 0,434 mm, Không bù 0,394 mm) — ghi rõ khác ở đâu và vì sao.
5. pytest trong `TOOL_TICH_HOP/tests/`.

## Báo cáo
Cuối mỗi việc: commit + push, thêm mục `[CODEX]` vào `GIAO_TIEP/TIEN_DO.md` (đã làm, lệnh kiểm, số đo, việc còn lại).
Sắp hết token: làm theo BAN_GIAO.md mục 1.
Có vấn đề cần người dùng quyết định (ví dụ chân IMU): ghi `CAU_HOI:` trong TIEN_DO.md, dùng mặc định an toàn và làm tiếp.
