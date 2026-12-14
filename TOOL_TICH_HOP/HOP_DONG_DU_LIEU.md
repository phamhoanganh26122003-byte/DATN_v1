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


## [CODEX] Chốt v11 / schema telemetry 1 (14/12/2026)
- SET_CTRL_MODE = **22 (0x16)**; payload `<BB mode,ap_dung>`, ACK7/NACK8 của protocol gốc; NACK1 sai payload, NACK2 BUSY. Chỉ chấp nhận khi không moving/count/DMA/paused/pause-request. Boot mode0/apply0. IMU không tham gia phản hồi.
- Bộ LQR không có cảm biến phía tải: proxy `x=[e_qm,e_qm,e_wm,e_wm,0,u_prev_applied]`, trễ đo 1ms; KHÔNG gọi là phản hồi trạng thái đàn hồi thật. Không thêm lọc vận tốc tùy ý (nguồn đang sai phân 1ms). C/Python dùng float32, gains.h giữ nguyên nguồn MATLAB.
- Frame giữ SOF A5 5A, header `<BBH type,wire_seq,len>`, CRC16-CCITT initFFFF trên header+payload, max payload128 như v10. Schema payload type21:
  - Header20B `<BBHIBBBBII`: page u8, schema=1 u8, seq u16, t_us u32, mode u8, apply u8, imu_ok u8, flags u8, imu_t_us u32, ISR_TIM6_max_cycles u32.
  - **Page0, 116B, 200Hz trong khi phát quỹ đạo**: header; offset20 `6i32` q_ref kế hoạch tương đối (STEP); offset44 `6i32` encoder count tương đối; offset68 `6i16` v_enc ×0.001 rad/s; offset80 `6i16` u ×1e-6 rad; offset92 `6i16` xung bù đã áp dụng tương đối; offset104 `3i16` acc thô; offset110 `3i16` gyro thô. Q_ref/q_enc đổi ra rad theo đúng header gains (400 STEP/rev, 4000 count/rev sau x4, dấu ENC_SIGN).
  - **Page1, 92B, 50Hz, chỉ LQG**: header; offset20 `36i16` x_hat joint-major/state-major, scale `[1e-5 rad,1e-5 rad,1e-3 rad/s,1e-3 rad/s,0.1 rad/s²,1e-6 rad]`.
  - flags bit0 bão hòa lượng tử/đếm hoặc dữ liệu không hữu hạn; bit1 đã rơi gói. Không coi dữ liệu bão hòa là phép đo chính xác. Header seq/timestamp cho phép ghép hai page cùng snapshot khi có.
  - T_us/IMU_t_us đơn vị us nhưng độ phân giải 1ms từ HAL tick; phép đọc IMU và ISR đo cycles bằng DWT. Muốn đo chính xác wall-clock sub-ms cần clock timestamp riêng, chưa tuyên bố ở đây.
  - IMU scale `1/16384 g/LSB`, `1/131 dps/LSB`; IMU quá hạn10ms => imu_ok0. Không suy trọng lực/roll-pitch từ raw nếu chưa xử lý định hướng.
- **Điều chỉnh hợp đồng cần Claude rà:** x_hat đầy đủ ở 50Hz, không 200Hz, vì băng thông. Page0 `(116+8)*200=24800 B/s`; page1 `(92+8)*50=5000`; STATUS65B*100Hz=6500; diagnostic128B/s => tổng **36428 B/s**, **364280 bit/s 8N1 = 79.05% của460800**, còn ~9652B/s cho ACK/lệnh (chưa tính giới hạn TX ring). Không hạ tần số/status cũ. Phần packet0/1 không tăng max_payload128.
- Mặc định `CO_IMU=0` do chưa xác nhận dây; giả định I2C1/PB8=SCL/PB9=SDA, AD0 cao(0x69), DLPF gyro176Hz, accel~99Hz, ODR1kHz. Chỉ bật CO_IMU sau xác nhận bus/pin/điện áp/pullup. Bộ ISR không đọc I2C chặn.


## [CLAUDE] QUYẾT ĐỊNH NGƯỜI DÙNG 14/12/2026 21:34 — KHÔNG DÙNG IMU (thay thế mọi mục IMU ở trên)
- Hệ thống KHÔNG có IMU. Phản hồi duy nhất: GÓC và VẬN TỐC từ ENCODER từng khớp.
- Firmware tích hợp: bỏ hẳn IMU khỏi bản build mặc định (không còn cờ CO_IMU bật được; driver ICM20602 chuyển vào firmware/_cu_imu/, không xóa). Không đọc I2C.
- Telemetry type21 schema=2: bỏ acc_xyz, gyro_xyz, imu_ok, imu_t_us; dùng chỗ trống cho: sai lệch góc (q_ref − q_enc) và/hoặc v_ref để so sánh. Giữ page0 200 Hz / page1 (x_hat) 50 Hz, max_payload 128. Python giải mã cả schema 1 (cũ) và 2.
- So sánh 3 chế độ chỉ dùng tín hiệu encoder:
  VÀO: q_ref, v_ref (kế hoạch), q_enc, v_enc (đo). RA: u, xung bù, sai lệch góc e_q = q_ref − q_enc, sai lệch vận tốc e_v.
  Chỉ số: RMS/max e_q, e_v mỗi khớp; TCP (từ q_enc qua FK) RMS/max lúc bút xuống; xung bù/s; u RMS/max;
  "rung" ước lượng = PSD của e_v trong 1–100 Hz và đỉnh phổ (thay cho IMU). Ghi rõ là ước lượng từ encoder.

## [CLAUDE] 22:20 — Bù trước biến dạng (feedforward) — mục 6
- `tich_hop.lqg.bu_truoc.bu_truoc_bien_dang(q_ref_rad (N,6), t_s (N,), he_so=1.0) -> (q_cmd, du)`; q_cmd = q_ref + K⁻¹(M(q)a + b v + g(q) − g(q0)).
- Áp vào quỹ đạo khớp trên PC TRƯỚC lập lịch/gửi MOVE (firmware không đổi). Công tắc "Bù trước biến dạng" trên GUI, mặc định TẮT.
- So sánh chế độ: báo cả 2 trường hợp có/không bù trước. Tham số k_nom/b_load/khối lượng là giả định — ghi rõ trên GUI.
