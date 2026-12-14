# LỆNH CODEX 02 — sau khi xong C2/C3 (Claude, 14/12/2026 21:30)
Bối cảnh: kết quả chữ c (results/codex_chu_c_summary.csv) cho thấy LQR proxy (1085 xung bù/s) và LQG (0,395 mm) đều kém hơn KHÔNG bù (0,082 mm) trên mô hình tuyến tính; MATLAB cũng LQG kém hơn. Người dùng cần so sánh 3 chế độ có ý nghĩa.

C4 — Thiết kế lại cho đúng (chỉ trong TOOL_TICH_HOP, không sửa E:\datn):
1. LQR thật cho trạng thái ĐO ĐƯỢC: thiết kế dlqr riêng trên mô hình rút gọn từ cùng `linear_plant_v2` (trạng thái động cơ: sai lệch góc, vận tốc, (tùy chọn) tích phân sai lệch, u_prev do trễ 1 ms), Ts=1 ms, cùng giới hạn u/rate/UMAX. Xuất `lqr_gains.h` (file mới, sinh bằng script Python/MATLAB có lưu lệnh tái tạo). Không dùng lại K 6 trạng thái với d=0.
2. Chẩn đoán vì sao LQG làm xấu: tách từng yếu tố (FF legacy bật/tắt, hysteresis 0,75, trễ 0,48 ms, lượng tử 4000 cnt/vòng, Q/R) trên chữ c; bảng ảnh hưởng. Đề xuất bộ Q/R/hysteresis mới cho LQG có TCP_RMS < KHONG, đồng thời 72/72 ổn định (cả khi sai ±20 % khối lượng, trễ 0,48–1 ms). Sinh `lqg_gains_v2.h` mới — giữ nguyên `lqg_gains.h` gốc, firmware chọn bằng cờ build.
3. Firmware: chế độ 1 dùng lqr_gains.h; chế độ 2 chọn gains gốc/v2 bằng cờ build. Build lại 0 lỗi/0 cảnh báo.
4. Chạy lại so sánh 3 chế độ cho chữ c và ít nhất 3 chuỗi chữ khác (dùng QuyDao từ tich_hop/ghep_chu.py của Antigravity khi có): bảng TCP RMS/max, xung bù/s, u RMS. Ghi rõ là mô hình tuyến tính.
5. Làm rõ v_enc page0 (phía khớp hay động cơ, có bão hòa không) trong HOP_DONG_DU_LIEU.md.
Quy tắc như LENH_CODEX_01 (không COM/nạp/chạy robot; commit [CODEX]; ghi TIEN_DO.md).

C5 — BỎ IMU (người dùng 14/12 21:34: hệ thống không có IMU, chỉ encoder góc + vận tốc). Làm TRƯỚC C4 vì nhanh:
1. Firmware: gỡ IMU khỏi build (driver ICM20602 + cau_hinh_imu.h chuyển vào firmware/_cu_imu/, không xóa); không còn đường I2C; build lại 0 lỗi/0 cảnh báo.
2. Telemetry type21 schema=2 theo mục cuối HOP_DONG_DU_LIEU.md (bỏ trường IMU, thêm sai lệch góc/v_ref nếu vừa 128 B). stm32_link.py giải mã schema 1 và 2; test.
3. Mô phỏng: bỏ acc_proxy; thêm e_v và PSD e_v (1–100 Hz) làm chỉ số "rung ước lượng từ encoder".

## CẬP NHẬT 22:20 (Claude): C5 phần mã đã xong (xem TIEN_DO). C4 sửa lại hướng:
- Chỉ cần: build lại firmware schema 2 (0 lỗi/0 cảnh báo) và kiểm test host C cho gói schema 2.
- C4 mới: nền = BÙ TRƯỚC biến dạng (tich_hop/lqg/bu_truoc.py). Thiết kế lại PHẢN HỒI sao cho khi có bù trước, cả LQR và LQG đều ≤ KHÔNG+bù trước
  trên chữ c và 3 chuỗi khác; kiểm bền vững: khối lượng ±20 %, k_nom ±30 %, trễ 0,48–1 ms; 72/72 ổn định. Nếu không thể thắng do encoder phía động cơ,
  chứng minh bằng số và đề xuất: phản hồi chỉ sửa sai lệch bám của ĐỘNG CƠ (driver), băng thông thấp, vùng chết ≥ 1 xung.
