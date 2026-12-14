# Đề xuất kiến trúc bù trước & truyền `tau_ff` cho LQG v2 (không sửa protocol)

Tài liệu đối chiếu theo yêu cầu mục `[CLAUDE] 23:00` trong `GIAO_TIEP/TIEN_DO.md`, dựa trên kết quả mô phỏng tuyến tính tại [C4_so_sanh.csv](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/C4_so_sanh.csv) và mã firmware hiện có tại [ctrl_runtime.h](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/firmware/ENCODER/Core/Inc/ctrl_runtime.h).

---

## 1. Trạng thái thật của firmware hiện tại (`LQG_v2_fw(tau=0)+BT`)

- Trong [main.c](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/firmware/ENCODER/Core/Src/main.c), ngắt 1 kHz `lqg_isr` gọi `ctrl_step(&lqg, yq, yw, dqr, ctrl_mode, apply)`, thực chất truyền `tau = NULL` vào `ctrl_step_tau(...)` trong [ctrl_runtime.h](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/firmware/ENCODER/Core/Inc/ctrl_runtime.h).
- Vì vậy, khi bật `-DCTRL_USE_LQG_V2=1`, bộ lọc Kalman trên STM32 hoạt động ở chế độ `tau = 0`: **`LQG_v2_fw(tau=0)+BT`** (không dùng nhãn lý thuyết `LQG_v2_pc(tau)+BT` khi báo cáo khả năng hiện tại của firmware/GUI).
- So sánh định lượng giữa `LQG_v2_fw(tau=0)+BT` và `LQG_v2_pc(tau)+BT` (xung thật 400 STEP/vòng, sau lập lịch `giao_dien`):

| Bài kiểm tra | `KHONG` (không BT) | `KHONG+BT` | `LQR+BT` | `LQG_v2_fw(tau=0)+BT` (thật) | `LQG_v2_pc(tau)+BT` (lý thuyết) | Chênh `fw` vs `pc` |
|---|---:|---:|---:|---:|---:|---:|
| `chu_c` (12.90 s) | 0.08240 mm | 0.03896 mm | 0.03896 mm | **0.03896 mm** | 0.03896 mm | 0.00000 mm |
| `chuoi_A` sau lập lịch (111.12 s) | 0.11151 mm | 0.07165 mm | 0.07158 mm | **0.07163 mm** | 0.07162 mm | +0.00001 mm |
| `chuoi_AN` sau lập lịch (278.94 s) | 0.10708 mm | 0.06436 mm | 0.06436 mm | **0.06432 mm** | 0.06433 mm | -0.00001 mm |
| `chuoi_HOA` sau lập lịch (449.68 s) | 0.11875 mm | 0.06969 mm | 0.06968 mm | **0.06969 mm** | 0.06969 mm | 0.00000 mm |

> **Nhận xét quan trọng**: Ở tốc độ khớp thực tế sau lập lịch `giao_dien_dieu_khien_stm32/modules/trajectory.py` (`max_step_s <= 582 step/s`, `max_step_s2 <= 12,873 step/s²`), `LQG_v2_fw(tau=0)+BT` và `LQG_v2_pc(tau)+BT` cho sai số TCP **gần như đồng nhất** (`<= 0.00001 mm`). Chỉ trên quỹ đạo `raw_video` vượt trần gia tốc firmware (39k–71k step/s²) mới có chênh lệch đáng kể (`0.66781` vs `0.55419 mm` trên `A`).

---

## 2. Hai phương án kiến trúc (đề xuất, chưa sửa protocol)

### Phương án A (Khuyến nghị dùng ngay): PC bù trước `q_cmd`, giữ nguyên protocol v11 (`MOVE` 28 B)
1. **Cách hoạt động**:
   - PC tính sẵn `q_cmd, du = bu_truoc_bien_dang(q_ref, t_s)` bằng [bu_truoc.py](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/tich_hop/lqg/bu_truoc.py) (khi công tắc "Bù trước biến dạng" được bật).
   - PC đưa `q_cmd` qua bộ lập lịch/kiểm tra `giao_dien` và truyền xuống STM32 bằng gói `MOVE` `<I6i>` (28 B/đoạn) hiện có — **0 thay đổi protocol v11, 0 thay đổi hàng đợi DMA STM32**.
   - Firmware giữ nguyên `ctrl_step(..., NULL)` (chạy `LQR_v2` hoặc `LQG_v2_fw(tau=0)`).
2. **Ưu điểm**:
   - An toàn, tương thích ngược 100%, không tăng tải UART hay RAM STM32.
   - Độ chính xác bám quỹ đạo đã lập lịch thực tế tương đương `LQG_v2_pc(tau)+BT` (sai khác `<= 0.00001 mm` ở 400 STEP/vòng).
3. **Giới hạn**:
   - Nếu sau này nâng cấp driver lên vi bước mịn (ví dụ ×16 hoặc ×256) *và* cho chạy ở tốc độ/gia tốc cao hơn nhiều, Kalman không có `tau_ff` sẽ bị trễ pha nhẹ khi biến thiên mô-men tải nhanh.

### Phương án B (Mở rộng tương lai — protocol v12 nếu nâng cấp vi bước + tốc độ cao)
1. **Đề xuất gói lệnh mới `MOVE_TAU` (đề xuất mã lệnh `23 / 0x17`, chỉ dùng khi nâng cấp sau này)**:
   - Payload `40 byte`: `<I interval_us><6i steps><6h tau_ff_0p01Nm>` (`tau_ff` lượng tử hóa `0.01 N·m/LSB`, dải `±327.67 N·m`, đủ lớn cho robot 18 kg).
   - Hàng đợi `QUEUE_CAP = 16` trên STM32 chỉ tốn thêm `16 × 12 = 192 byte` SRAM (nhỏ so với STM32H723), và chiều PC → STM32 tại 50 Hz (chu kỳ segment 20 ms) tăng thêm `12 × 50 = 600 B/s` (`~1.3 %` băng thông UART 460800 baud, hoàn toàn nằm trong vùng an toàn).
   - Giữ gói `MOVE` (mã `4`, 28 B) mặc định `tau_ff = 0` để tương thích ngược tuyệt đối.
2. **Kết luận đề xuất**:
   - Hiện tại với động cơ 400 STEP/vòng và quỹ đạo sau lập lịch `giao_dien`, **Phương án A là tối ưu và đủ dùng ngay**; chỉ triển khai Phương án B nếu thử nghiệm thực tế hoặc nâng cấp vi bước cho thấy cần giảm thêm sai số động lực học khi `tau_ff` biến thiên nhanh.
