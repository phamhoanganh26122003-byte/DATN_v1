# TOOL_TICH_HOP — Ghép chữ + Mô phỏng + Điều khiển cánh tay + LQR/LQG + STM32 (một tool)

Thư mục làm việc DUY NHẤT cho tool tích hợp. Claude (điều phối, kiểm tra), Codex (việc cần chính xác)
và Antigravity (việc tốn thời gian) chỉ thêm/sửa file trong `TOOL_TICH_HOP/`.

## Mục tiêu (yêu cầu người dùng 14/12/2026)
1. Nhập ký tự/chuỗi ký tự, đổi cỡ chữ → ghép chữ + mô phỏng (từ `xu_ly_anh`, mặc định V42.5 đạt C6 34/34; giữ tùy chọn V42.4 gốc trong mục Nâng cao).
2. Quỹ đạo đi THẲNG sang bảng điều khiển cánh tay (giao diện STM32 mới nhất), KHÔNG xuất rồi nạp lại Excel.
   Kiểm tra khả thi như bên tool điều khiển rồi điều khiển luôn.
3. Bộ điều khiển trên STM32 chọn được 3 chế độ: KHÔNG bù / LQR / LQG (Kalman + LQR), đổi khi robot đứng yên.
4. STM32 đọc IMU ICM20602 (gia tốc + vận tốc góc) và gửi về cùng encoder → so sánh 3 chế độ
   bằng tín hiệu VÀO (tham chiếu, encoder, IMU) và RA (lệnh u, xung bù, sai lệch).
5. Có mô phỏng offline 3 chế độ cho cùng chuỗi chữ để so với chạy thật.

## Kiến trúc (xem HOP_DONG_DU_LIEU.md)
```
app.py                      # một lối vào duy nhất (Tk, cùng kiểu realtime.py)
tich_hop/
  quy_dao.py                # QuyDao: t, xyz, rpy, but_xuong, q1..q6 (hợp đồng chung)
  ghep_chu.py               # [Antigravity] xu_ly_anh -> QuyDao trong bộ nhớ (không Excel)
  dieu_khien.py             # [Antigravity] QuyDao -> planner/protocol của giao_dien_dieu_khien_stm32
  lqg/                      # [Codex] đọc lqg_gains.h, Kalman+LQR float32 giống firmware, mô phỏng 3 chế độ
  stm32_link.py             # [Codex] lệnh SET_CTRL_MODE, giải mã telemetry kiểu 21 (IMU)
  so_sanh.py                # [Antigravity] chỉ số + đồ thị vào/ra 3 chế độ (mô phỏng và log thật)
firmware/ENCODER/           # [Codex] bản sao firmware_lqg + chế độ chạy + ICM20602
tests/                      # pytest, không mở COM
GIAO_TIEP/                  # lệnh, tiến độ, bàn giao giữa các AI
```
Mã nguồn gốc ở các thư mục khác của repo (`xu_ly_anh`, `giao_dien_dieu_khien_stm32`,
`LQR_LQG_Robot_6DOF_v2`) chỉ ĐƯỢC IMPORT/ĐỌC, không sửa.


> **Cập nhật 14/12 21:34 (người dùng): KHÔNG dùng IMU.** Chỉ phản hồi góc + vận tốc từ encoder. Mọi nội dung về ICM20602/IMU ở trên đã hủy — xem mục cuối HOP_DONG_DU_LIEU.md.
