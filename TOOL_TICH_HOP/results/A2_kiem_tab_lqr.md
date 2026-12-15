# Kiểm tra & Sửa Tab 3 LQR/LQG (`LENH_08`)

Ngày báo cáo: 16/12/2026  
Phạm vi: Tab `3. LQR/LQG` trong `TOOL_TICH_HOP/app.py`, kiểm thử `TOOL_TICH_HOP/tests/test_a2_tab_lqr.py`, ảnh đối chiếu `TOOL_TICH_HOP/ket_qua/A2_tab_lqr_lqg.png` (trước) -> `TOOL_TICH_HOP/ket_qua/A2_tab_lqr_lqg_v2.png` (sau).  
An toàn: Giữ nguyên mặc định an toàn (`mode = 0 KHÔNG`, `ap_dung = 0 Quan sát`, `Bù trước = TẮT`, `LQG tau_ff = TẮT`, `Nhiễu ĐC thử = 0 mrad`), KHÔNG nới ngưỡng, KHÔNG sửa firmware, KHÔNG mở COM/nạp firmware.

---

## 1. Chẩn đoán gốc L1: Vì sao 3 dòng `KHONG / LQR / LQG` giống hệt nhau trên `A2_tab_lqr_lqg.png`?

Trên ảnh cũ `ket_qua/A2_tab_lqr_lqg.png` (chữ `A`, V42.4, `50/10`, `Bật bù trước = TẮT`, `tau_ff = TẮT`, cửa sổ bảng mẫu `60s / 359,7s`):
- Cả 3 dòng `KHONG`, `LQR`, `LQG_v2_fw(tau=0)` cho cùng `TCP RMS = 0,05066 mm`, `TCP max = 0,12902 mm`, `e_q RMS = 0,601 mrad`, `e_v RMS = 0,1363 rad/s`, `PSD e_v 1–100 Hz = 0,0592`, `Đỉnh PSD = 95,7 Hz`;
- `LQR` có `u RMS max = 0,000 mrad`, `LQG_v2_fw(tau=0)` có `u RMS max = 0,694 mrad`, nhưng **tất cả đều có `Tổng xung_bu/s = 0,00`**.

Kiểm tra 3 giả thuyết (a), (b), (c):

### (a) LQR có thật sự được gọi và nạp đúng gains không?
- **Có — không phải lỗi nạp gains.**
  - `app.py` nạp `self._lqr_v2` từ `firmware/ENCODER/Core/Inc/lqr_gains.h` (SHA256 đầu `77e9775f5fae`) và `self._gains_v2` từ `firmware/ENCODER/Core/Inc/lqg_gains_v2.h` (SHA256 đầu `c263ea3fade4`).
  - `tich_hop/lqg/bo_dieu_khien.py` gọi đúng nhánh `mode == 1` (`LQR`) dùng `LQR_K` (3 hệ số/khớp), `LQR_HYST = 0,75`, `LQR_DEADZONE_STEPS = 1,0`; nhánh `mode == 2` (`LQG`) dùng `LQG_HYST = 0,75` và không có `deadzone`.

### (b) Nguyên nhân gốc: Giới hạn vật lý lượng tử hóa 1 bước động cơ (`DQ_STEP`) & deadzone
Mỗi động cơ bước chạy mặc định `400 step/vòng`, qua hộp số `N_j`, góc 1 bước tại khớp sau hộp số là `DQ_STEP[j] = 2*pi / (400 * N_j)` (encoder `4000 xung/vòng` -> `DELTA_ENC[j] = 0,1 * DQ_STEP[j]`). Theo thuật toán hysteresis trong `bo_dieu_khien.py` (khớp firmware), bộ điều khiển chỉ phát được **±1 xung bù** khi `|u[j] + rem| > 0,75 * DQ_STEP[j]`:

| Khớp | `N` hộp số | `DQ_STEP` (mrad) | `DQ_STEP` (°) | `DELTA_ENC` (mrad) | Ngưỡng phát 1 xung `0,75×DQ_STEP` (mrad) | Deadzone LQR `1,0×DQ_STEP` (mrad) | `LQR u_max` (`A 50/10` 60s, mrad) | `LQG u_max` (`A 50/10` 60s, mrad) | `% u > ngưỡng` (`LQR / LQG`) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| J1 | 18 | 0,87266 | 0,05000 | 0,08727 | 0,65450 | 0,87266 | 0,0000 | 0,0922 | `0,0% / 0,0%` |
| J2 | 70 | 0,22440 | 0,01286 | 0,02244 | 0,16830 | 0,22440 | 0,0000 | 0,0104 | `0,0% / 0,0%` |
| J3 | 100 | 0,15708 | 0,00900 | 0,01571 | 0,11781 | 0,15708 | 0,0000 | 0,0092 | `0,0% / 0,0%` |
| J4 | 33 | 0,47600 | 0,02727 | 0,04760 | 0,35700 | 0,47600 | 0,0000 | 0,0461 | `0,0% / 0,0%` |
| J5 | 21 | 0,74800 | 0,04286 | 0,07480 | 0,56100 | 0,74800 | 0,0000 | 0,0908 | `0,0% / 0,0%` |
| J6 | 1 | 15,70796 | 0,90000 | 1,57080 | 11,78097 | 15,70796 | 0,0000 | 2,7947 | `0,0% / 0,0%` |

- **Trên quỹ đạo êm không nhiễu ngoài (`A V42.4 50/10`, TẮT BT)**:
  - **LQR**: sai lệch khớp `e_q` nằm hoàn toàn trong vùng chết `1,0 * DQ_STEP` (`lqr_pct_eq_over_dz = 0,0%` ở cả 6 khớp) -> `u_LQR = 0,000 mrad`.
  - **LQG**: không có deadzone nên tính ra tín hiệu `u` (`u_RMS_max = 0,694 mrad` trên cửa sổ `60s`, chủ yếu ở `J6` nơi `u_max = 2,7947 mrad` << ngưỡng `11,78097 mrad`), nhưng **`0,0%` số mẫu ở cả 6 khớp vượt ngưỡng phát xung `0,75 * DQ_STEP`**, nên khâu lượng tử bước hấp thụ toàn bộ `u` -> **`Tổng xung_bu/s = 0,00`**.
  - Vì `xung_bu = 0`, 3 chế độ `KHONG / LQR / LQG` cho đầu ra cơ khí giống nhau tuyệt đối.
- **Đối chứng khi bật `+BT` (`A V42.4 50/50 +BT`, 60s)**: `KHONG = 0,07152 mm`, `LQR = 0,07144 mm` (`u_RMS_max = 0,011 mrad`, `xung_bu/s = 2,8/s`), `LQG = 0,07149 mm` (`u_RMS_max = 0,852 mrad`, `xung_bu/s = 0,63/s`).
- **Đối chứng khi có nhiễu bước phía động cơ (`2,0 mrad`, `A 50/10`, 20s pha viết)**:
  - `KHONG`: `TCP RMS = 2,39075 mm` (`max = 2,42222 mm`);
  - `LQR`: **`TCP RMS = 1,61603 mm`** (`max = 1,87552 mm`), `u_RMS_max = 0,846 mrad`, **`Tổng xung_bu/s = 255,45/s`**, tỉ lệ vượt ngưỡng `0,75 * DQ_STEP` đạt `[19,34%, 99,98%, 99,98%, 99,98%, 6,41%, 0,00%]`;
  - `LQG_v2_fw(tau=0)`: `TCP RMS = 2,57201 mm` (`max = 2,60332 mm`), `u_RMS_max = 2,037 mrad`, `xung_bu/s = 0,70/s`.

### (c) Chế độ `0 Quan sát` vs `1 Áp dụng`
- Radio `0 Quan sát / 1 Áp dụng` trên Tab 3 dùng để chuẩn bị gói lệnh `SET_CTRL_MODE (=22)` gửi xuống STM32 khi chạy thật; còn hàm `mo_phong_3_che_do` luôn giả lập với trạng thái áp dụng xung bù (`ap_dung = 1` cho `LQR` và `LQG`) để đánh giá khả năng của bộ điều khiển. Trong giao diện mới đã ghi chú rõ điều này ở khung `Chế độ STM32` và trong dải cảnh báo dưới bảng.

*(Ghi chú chênh lệch số nền giữa 2 ảnh: ảnh cũ `A2_tab_lqr_lqg.png` hiển thị bảng theo cửa sổ mẫu `60s / 359,7s` (`TCP RMS = 0,05066 mm`, `LQG u RMS max = 0,694 mrad`), còn ảnh mới `A2_tab_lqr_lqg_v2.png` dùng cửa sổ `120s / 359,7s` đồng bộ với phần vẽ toàn mẫu `120s` (`TCP RMS = 0,04632 mm`, `LQG u RMS max = 0,741 mrad`), cả 3 chế độ vẫn trùng nhau với `Tổng xung_bu/s = 0,00`.)*

---

## 2. Đối chiếu Trước / Sau (`L2 / L3 / L4`)

| Hạng mục | Trước (`ket_qua/A2_tab_lqr_lqg.png`) | Sau (`ket_qua/A2_tab_lqr_lqg_v2.png`) |
|---|---|---|
| **Bị kẹt 20s đầu** | Chỉ mô phỏng & vẽ `20s` đầu | Mô phỏng & vẽ **toàn bộ pha chọn** (chia khối `<= 25s`, giảm mẫu vẽ ổn định), có ô nhập **`t từ (s)` / `đến:` / `Áp dụng` / `Toàn pha`** + thanh **`NavigationToolbar2Tk`** (pan/zoom/lưu hình) |
| **Tách 3 đường `KHONG / LQR / LQG`** | 3 đường chồng lên nhau (đỏ phủ xanh) | Tách màu/nét/z-order rõ: `KHONG` xám xanh nét liền, `LQR` xanh lam nét đứt-chấm, `LQG` đỏ nét chấm, kèm 3 ô tick ẩn/hiện **`KHÔNG / LQR / LQG`** |
| **Nhiễu răng cưa lượng tử `v`, `e_q`** | Răng cưa encoder dày đặc che xu hướng | Mặc định bật **`Lọc xu hướng (TB trượt)`** (không trễ pha) + ô tick tùy chọn **`Đường gốc (răng cưa)`** |
| **Chọn khớp vẽ** | Chỉ 1 khớp `J1..J6` | Thêm **`Tất cả 6 khớp`** vẽ lưới `2x3` (`e_q` các khớp) ngay trong Tab 3 |
| **Ngưỡng 1 bước & `xung_bu`** | Khó biết vì sao `xung_bu = 0` | Đồ thị `u` vẽ dải **`±ngưỡng 1 bước (0,75×DQ_STEP)`** theo khớp đang chọn + vẽ `xung_bu (step)` trên trục phụ phải |
| **Bảng chỉ số (`L3`)** | Thiếu đánh giá so sánh | Thêm cột **`% cải thiện vs KHÔNG`** và cột **`Kết luận`** tô màu (`Mốc gốc` / `Tốt` / `Không tác động` / `Tác động nhỏ` / `Xấu hơn`) |
| **Cảnh báo & thử nghiệm (`L4`)** | Không có cảnh báo dù `xung_bu = 0` | Hiện dải **`CẢNH BÁO GIỚI HẠN LƯỢNG TỬ BƯỚC`** nêu rõ `u_max`, ngưỡng `0,75×DQ_STEP`, `%` mẫu vượt ngưỡng và gợi ý cho người dùng quyết; thêm ô **`Nhiễu ĐC thử (mrad)`** (mặc định `0`) |

---

## 3. Đề xuất cho người dùng quyết định (KHÔNG tự sửa firmware / KHÔNG nới ngưỡng)

Vì nguyên nhân gốc là **giới hạn vật lý 1 bước động cơ = `0,9°` thô (400 step/vòng)** trong khi bộ điều khiển chỉ tạo `|u| <= ~0,1..2,8 mrad` trên quỹ đạo viết êm, gợi ý các hướng để người dùng cân nhắc trước khi đụng vào firmware/phần cứng thật:
1. **Tăng vi bước trên driver động cơ bước (1/8 hoặc 1/16 thay vì nửa bước 400 step/vòng)**: giảm `DQ_STEP` đi 4–8× (đồng bộ tham số chia bước) để `u` cỡ vài tenths mrad tạo được xung bù mịn mà không gây giật.
2. **Tinh chỉnh bộ gains (`lqr_gains.h` / `lqg_gains_v2.h`) theo cấu hình cơ khí thật** sau khi đo thông số quán tính/độ cứng thật ở Tab 4 (`Thực nghiệm`), kết hợp bật **`+BT`** trên PC khi viết nhanh.
3. **Thử nghiệm trên mô phỏng ngay trong Tab 3**: nhập `Nhiễu ĐC thử = 2` (mrad) để kiểm chứng LQR thật sự phát xung bù (`~255 xung/s`) và kéo giảm sai số TCP khi có nhiễu bước phía động cơ; ngoài chạy thật giữ nguyên `0 Quan sát` trước rồi mới thử `1 Áp dụng` theo quy trình an toàn.

---

## 4. Lệnh tái tạo & kiểm chứng

Chụp lại ảnh Tab 3 (`A2_tab_lqr_lqg_v2.png`) và chạy test `test_a2_tab_lqr.py`:
```powershell
$env:TCL_LIBRARY='C:\Users\ADMIN\AppData\Local\Programs\Python\Python314\tcl\tcl8.6'
$env:TK_LIBRARY='C:\Users\ADMIN\AppData\Local\Programs\Python\Python314\tcl\tk8.6'
$env:OPENBLAS_NUM_THREADS='1'
$env:OMP_NUM_THREADS='1'
$env:MKL_NUM_THREADS='1'
$env:PYTHONDONTWRITEBYTECODE='1'
$env:PYTHONPATH='E:\GitHub\DATN_v1\TOOL_TICH_HOP\results\host_build\deps'
E:\datn\.venv\Scripts\python.exe -m pytest -v --tb=short E:\GitHub\DATN_v1\TOOL_TICH_HOP\tests
```
