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

*(Ghi chú chênh lệch số nền giữa 2 ảnh: ảnh cũ `A2_tab_lqr_lqg.png` hiển thị bảng theo cửa sổ mẫu `60s / 359,7s` (`TCP RMS = 0,05066 mm`, `LQG u RMS max = 0,694 mrad`), còn ảnh mới `A2_tab_lqr_lqg_v2.png` ở bản `LENH_08b` chạy mặc định **TOÀN PHA `359,7s`** (`TCP RMS = 0,10904 mm`, `TCP max = 0,16474 mm`, `LQG u RMS max = 0,587 mrad`, thanh tiến trình `100% (359.7s)`), cả 3 chế độ vẫn trùng nhau với `Tổng xung_bu/s = 0,00`.)*

### 1.4 Giải thích LQG xấu hơn KHÔNG khi có nhiễu động cơ `2 mrad` (`2,57201` vs `2,39075 mm`, `+7,58%`) dù `Tổng xung_bu/s = 0,70`

Kiểm chứng chéo trên pha viết `20s` đầu của chữ `A` (`V42.4`, `50/10`, nhiễu bậc thang phía động cơ `d_motor = +2,0 mrad` ở cả 6 khớp):

1. **Loại trừ `tau_ff = 0` và loại trừ khâu lượng tử bước**:
   - Chạy `Bật +BT` với `tau_ff = 0` (`2,57201 mm`) và `tau_ff != 0` (`use_tau_lqg=True`, `2,57201 mm`) cho kết quả giống hệt nhau;
   - Tắt khâu lượng tử (`quantize=False`) còn xấu hơn: `LQG TCP RMS = 2,65341 mm` (`+10,99%` so với `KHONG = 2,39075 mm`), trong khi `LQR` cải thiện từ `1,61603 mm` xuống `1,55892 mm`.
   -> Nguyên nhân nằm ở **tín hiệu `u` liên tục do Kalman + LQG v2 tạo ra** khi xuất hiện nhiễu phía động cơ, không phải do `tau_ff=0` hay lượng tử bước.
2. **Vì sao `Tổng xung_bu/s` chỉ `0,70/s` mà lại làm `TCP RMS` tăng `+0,181 mm` (`+7,58%`)?**
   - Chỉ số `Tổng xung_bu/s` đếm **số lần nhảy bậc `|Δhold|` mỗi giây**, chứ không phải giá trị giữ nguyên `hold`. Trong `20s`:
     - Khớp `J4` nhảy `hold = 0 -> +1` (`1` bước = `+0,476 mrad`) ngay đầu đoạn và **giữ chốt `hold = +1` suốt ~20s** (`0,05 xung/s`);
     - Khớp `J5` nhảy `hold = 0 -> +1` (`1` bước = `+0,748 mrad`) và **giữ chốt `hold = +1` suốt ~20s** (`0,05 xung/s`);
     - Tổng cộng `14` bước chuyển trên cả `20s` chia cho `20s` = `0,70 xung/s`, nhưng `hold = +1` ở `J4` và `J5` mang **cùng dấu dương (`+`) với nhiễu động cơ `+2,0 mrad`**, tức là **bù ngược chiều — cộng thêm sai lệch**: sai số trung bình góc tải `mean(q_load - q_ref)` tăng từ `2,0029 -> 2,4785 mrad` ở `J4` và từ `1,9795 -> 2,7264 mrad` ở `J5`!
3. **Cơ chế định lượng trong Kalman Observer (`lqg_gains_v2.h`)**:
   - Bộ quan sát 6 trạng thái của `lqg_gains_v2.h` (`[q_m, q_l, w_m, w_l, d_load, u_prev]`) chỉ mô hình hóa **nhiễu tải `d_load`** (với `L_4,0` lớn ở `J4..J6`), **không có trạng thái nhiễu bước phía động cơ `d_motor`**. Khi encoder đo `e0 = y_q - v0` dương đều `~+2,0 mrad` (`w_m = 0`), Kalman kéo lệch vận tốc ước lượng `w_m_hat` về âm sâu (`-248` đến `-393 mrad/s`) và đẩy `d_load_hat` lên rất dương (`+5,27` ở `J4`, `+22,35` ở `J5`):
   - Phân tích từng số hạng `-K[j,c] * mean(x_hat[j,c])` (mrad) trung bình trên `20s`:

| Khớp | `q_m` (`-K₀x̂₀`) | `q_l` (`-K₁x̂₁`) | `w_m` (`-K₂x̂₂`) | `w_l` (`-K₃x̂₃`) | `d_load` (`-K₄x̂₄`) | `u_prev` (`-K₅x̂₅`) | Tổng `u_mean` (mrad) | `hold_end` (step) | Ngưỡng 1 xung (mrad) | Hệ quả với nhiễu `+2 mrad` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| J1 | -0,1808 | -0,2839 | +0,0754 | +0,5544 | -0,0194 | -0,0084 | **+0,1373** | 0 | 0,6545 | Không nhảy xung |
| J2 | -0,6087 | +0,1100 | +0,3312 | +0,1563 | -0,0016 | +0,0009 | **-0,0120** | 0 | 0,1683 | Gần triệt tiêu |
| J3 | -1,0138 | +0,5236 | +0,4804 | +0,0392 | -0,0018 | -0,0023 | **+0,0252** | 0 | 0,1178 | Gần triệt tiêu |
| **J4** | -2,3282 | **+2,4681** | **+0,7947** | +0,0059 | -0,0540 | -0,2051 | **+0,6814** | **+1** | 0,3570 | **Dương ngược chiều -> `+0,476 mrad` vào lỗi!** |
| **J5** | -2,7367 | **+3,1775** | **+0,8605** | -0,0003 | -0,2390 | -0,2402 | **+0,8220** | **+1** | 0,5610 | **Dương ngược chiều -> `+0,748 mrad` vào lỗi!** |
| J6 | -0,1887 | -0,6557 | +0,0011 | +0,1074 | -1,2725 | +0,0411 | **-1,9674** | 0 | 11,7810 | Đúng chiều nhưng `< ngưỡng 11,78` |

   - Trên `J4` (`K = [1,0979, -1,2010, ...]`) và `J5` (`K = [1,1472, -1,2369, ...]`), hệ số vị trí tải `K_1` âm (`K_0 + K_1 < 0`) nên số hạng tải `q_l` và số hạng lệch `w_m` cộng dồn sang dấu **dương**, lấn át phản hồi vị trí động cơ `-K_0 q_m`. Khi tăng vi bước lên `1/8–1/16`, cả `J1`, `J4`, `J5` đều phát xung dương nhiều hơn nên `LQG_v2_fw(tau=0)` vẫn xấu hơn `KHONG` (`-9%..-12%`, xem Mục 5), chứng minh rõ đây là **lệch mô hình nhiễu của Kalman v2 đối với step disturbance phía động cơ**, không phải lỗi code mô phỏng hay do lượng tử bước. (Ở mô hình thực `nhieu_dc = 0` và `+BT`, LQG v2 tập trung chống nhiễu/rung tải và giữ ổn định 216/216 như nghiệm thu C4.)

---

## 2. Đối chiếu Trước / Sau (`L2 / L3 / L4`)

| Hạng mục | Trước (`ket_qua/A2_tab_lqr_lqg.png`) | Sau (`ket_qua/A2_tab_lqr_lqg_v2.png`) |
|---|---|---|
| **Bị kẹt 20s đầu** | Chỉ mô phỏng & vẽ `20s` đầu | Mô phỏng & vẽ **TOÀN PHA mặc định** (chia khối `<= 30s`, giảm mẫu vẽ ổn định + thanh tiến trình `%`), có ô nhập **`t từ (s)` / `đến:` / `Áp dụng` / `Toàn pha`** + thanh **`NavigationToolbar2Tk`** (pan/zoom/lưu hình) |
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

Chạy quét vi bước mô phỏng (`A2_vi_buoc_mo_phong.csv`) và toàn bộ `pytest`:
```powershell
$env:TCL_LIBRARY='C:\Users\ADMIN\AppData\Local\Programs\Python\Python314\tcl\tcl8.6'
$env:TK_LIBRARY='C:\Users\ADMIN\AppData\Local\Programs\Python\Python314\tcl\tk8.6'
$env:OPENBLAS_NUM_THREADS='1'
$env:OMP_NUM_THREADS='1'
$env:MKL_NUM_THREADS='1'
$env:PYTHONDONTWRITEBYTECODE='1'
$env:PYTHONPATH='E:\GitHub\DATN_v1\TOOL_TICH_HOP\results\host_build\deps'
E:\datn\.venv\Scripts\python.exe E:\GitHub\DATN_v1\TOOL_TICH_HOP\scripts\quet_vi_buoc_mo_phong.py
E:\datn\.venv\Scripts\python.exe -m pytest -v --tb=short E:\GitHub\DATN_v1\TOOL_TICH_HOP\tests
```

---

## 5. Khảo sát tham số mô phỏng `vi_buoc` (1, 2, 4, 8, 16) — CHỈ MÔ PHỎNG

Nguồn số liệu: [`results/A2_vi_buoc_mo_phong.csv`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/A2_vi_buoc_mo_phong.csv) (`90` dòng = `2` bài × `5` vi bước × `3` mức nhiễu động cơ × `3` chế độ; chạy ở `50/10`, `V42.4`, `Bù trước = TẮT`, `tau_ff = TẮT`, `quantize = True`, `delay = 0,48 ms`, `c_fast_used = True` khớp Python `< 1e-14`).

> **CẢNH BÁO AN TOÀN QUAN TRỌNG (KHÔNG TỰ ÁP DỤNG RA FIRMWARE/MOVE)**:  
> Mục này chỉ thay đổi `DQ_STEP` bên trong mô phỏng `mo_phong_3_che_do(..., vi_buoc=...)` để người dùng so sánh hiệu quả điều khiển trước khi quyết định phần cứng driver. Nếu đổi driver thật từ cấu hình hiện tại (`400 step/vòng` = `vi_buoc = 2`) sang vi bước **`1/8` (`1600 step/vòng`)** hoặc **`1/16` (`3200 step/vòng`)**, tổng số xung trên giây tăng **4×–8×**: bắt buộc phải đồng bộ quy đổi `MOTOR_STEP_PULSES_PER_REV`, `CAP_MAX_RATE`, `CAP_MAX_ACCEL` và kiểm tra giới hạn chu kỳ **`Timer4` (≤ 29 000)** trên firmware trước khi chạy thật.

### Bảng 5.1 — Bài `A` (`"A"`, `40 mm`, `V42.4`, `50/10`, `dt = 0,02 s`, toàn pha viết `359,72 s`)

| Nhiễu ĐC | `vi_buoc` (`step/vòng`) | `KHONG` RMS (mm) | `LQR` RMS (mm) | `LQR` % cải thiện | `LQR xung/s` (`% > ngưỡng`) | `LQG` RMS (mm) | `LQG` % cải thiện | `LQG xung/s` (`% > ngưỡng`) |
|---:|---|---:|---:|---:|---|---:|---:|---|
| `0 mrad` | `1 (200)` | 0,10904 | 0,10904 | `+0,00%` | `0,00` (`0,0% / max 0,0%`) | 0,10904 | `+0,00%` | `0,00` (`0,0% / max 0,0%`) |
| `0 mrad` | `2 (400)` *(mặc định)* | 0,10904 | 0,10904 | `+0,00%` | `0,00` (`0,0% / max 0,0%`) | 0,10904 | `+0,00%` | `0,00` (`0,0% / max 0,0%`) |
| `0 mrad` | `4 (800)` | 0,10904 | 0,10844 | `+0,56%` | `20,48` (`0,2% / max 1,0%`) | 0,10904 | `+0,00%` | `0,00` (`0,0% / max 0,0%`) |
| `0 mrad` | `8 (1600)` | 0,10904 | 0,10340 | **`+5,17%`** | `487,83` (`5,0% / max 18,3%`) | 0,10904 | `+0,00%` | `0,00` (`0,0% / max 0,0%`) |
| `0 mrad` | `16 (3200)` | 0,10904 | **0,10006** | **`+8,24%`** | `1436,88` (`16,6% / max 53,9%`) | 0,11053 | `-1,36%` | `68,64` (`3,1% / max 15,6%`) |
| `1 mrad` | `1 (200)` | 1,23623 | 1,04926 | `+15,12%` | `102,31` (`17,9% / max 99,9%`) | 1,23623 | `+0,00%` | `0,01` (`0,0% / max 0,0%`) |
| `1 mrad` | `2 (400)` *(mặc định)* | 1,23623 | 0,94996 | `+23,16%` | `351,12` (`35,3% / max 100%`) | 1,30298 | `-5,40%` | `0,01` (`16,7% / max 100%`) |
| `1 mrad` | `4 (800)` | 1,23623 | 0,84215 | `+31,88%` | `510,61` (`55,7% / max 100%`) | 1,33144 | `-7,70%` | `0,04` (`33,3% / max 100%`) |
| `1 mrad` | `8 (1600)` | 1,23623 | 0,78441 | **`+36,55%`** | `937,97` (`83,1% / max 100%`) | 1,34752 | `-9,00%` | `6,61` (`33,7% / max 100%`) |
| `1 mrad` | `16 (3200)` | 1,23623 | **0,77037** | **`+37,68%`** | `2498,06` (`83,3% / max 100%`) | 1,38812 | `-12,29%` | `63,15` (`44,7% / max 100%`) |
| `2 mrad` | `1 (200)` | 2,42416 | 1,86536 | `+23,05%` | `296,69` (`35,2% / max 100%`) | 2,55864 | `-5,55%` | `0,01` (`16,7% / max 100%`) |
| `2 mrad` | `2 (400)` *(mặc định)* | 2,42416 | 1,66122 | `+31,47%` | `204,41` (`54,3% / max 100%`) | 2,61119 | `-7,72%` | `0,04` (`33,3% / max 100%`) |
| `2 mrad` | `4 (800)` | 2,42416 | 1,52384 | `+37,14%` | `292,85` (`83,3% / max 100%`) | 2,70659 | `-11,65%` | `0,12` (`33,3% / max 100%`) |
| `2 mrad` | `8 (1600)` | 2,42416 | 1,49212 | **`+38,45%`** | `1034,63` (`83,3% / max 100%`) | 2,71887 | `-12,16%` | `20,04` (`40,0% / max 100%`) |
| `2 mrad` | `16 (3200)` | 2,42416 | **1,46230** | **`+39,68%`** | `2302,97` (`83,3% / max 100%`) | 2,69691 | `-11,25%` | `129,52` (`74,0% / max 100%`) |

### Bảng 5.2 — Bài `B12` (`"HOA QUẢ"`, `40 mm`, `V42.4`, `50/10`, `dt = 0,03 s`, toàn pha viết `2962,80 s`)

| Nhiễu ĐC | `vi_buoc` (`step/vòng`) | `KHONG` RMS (mm) | `LQR` RMS (mm) | `LQR` % cải thiện | `LQR xung/s` (`% > ngưỡng`) | `LQG` RMS (mm) | `LQG` % cải thiện | `LQG xung/s` (`% > ngưỡng`) |
|---:|---|---:|---:|---:|---|---:|---:|---|
| `0 mrad` | `1 (200)` | 0,12676 | 0,12676 | `+0,00%` | `0,00` (`0,0% / max 0,0%`) | 0,12676 | `+0,00%` | `0,00` (`0,0% / max 0,0%`) |
| `0 mrad` | `2 (400)` *(mặc định)* | 0,12676 | 0,12676 | `+0,00%` | `0,00` (`0,0% / max 0,0%`) | 0,12676 | `+0,00%` | `0,00` (`0,0% / max 0,0%`) |
| `0 mrad` | `4 (800)` | 0,12676 | 0,12471 | `+1,62%` | `22,39` (`0,2% / max 1,2%`) | 0,12676 | `+0,00%` | `0,00` (`0,0% / max 0,0%`) |
| `0 mrad` | `8 (1600)` | 0,12676 | 0,12083 | **`+4,68%`** | `477,67` (`4,9% / max 19,6%`) | 0,12676 | `-0,00%` | `0,00` (`0,0% / max 0,0%`) |
| `0 mrad` | `16 (3200)` | 0,12676 | **0,11560** | **`+8,80%`** | `1279,26` (`18,1% / max 60,4%`) | 0,13226 | `-4,34%` | `77,67` (`4,8% / max 18,0%`) |
| `1 mrad` | `1 (200)` | 1,28456 | 1,09200 | `+14,99%` | `107,46` (`17,9% / max 100%`) | 1,28456 | `+0,00%` | `0,00` (`0,0% / max 0,0%`) |
| `1 mrad` | `2 (400)` *(mặc định)* | 1,28456 | 0,99626 | `+22,44%` | `350,31` (`35,4% / max 100%`) | 1,34205 | `-4,48%` | `0,00` (`16,7% / max 100%`) |
| `1 mrad` | `4 (800)` | 1,28456 | 0,88041 | `+31,46%` | `525,46` (`56,4% / max 100%`) | 1,37919 | `-7,37%` | `0,01` (`33,3% / max 100%`) |
| `1 mrad` | `8 (1600)` | 1,28456 | 0,81933 | **`+36,22%`** | `879,51` (`83,1% / max 100%`) | 1,39975 | `-8,97%` | `5,85` (`33,7% / max 100%`) |
| `1 mrad` | `16 (3200)` | 1,28456 | **0,80370** | **`+37,43%`** | `2050,21` (`83,3% / max 100%`) | 1,43979 | `-12,08%` | `82,18` (`44,2% / max 100%`) |
| `2 mrad` | `1 (200)` | 2,52126 | 1,95439 | `+22,48%` | `304,29` (`35,2% / max 100%`) | 2,63677 | `-4,58%` | `0,00` (`16,7% / max 100%`) |
| `2 mrad` | `2 (400)` *(mặc định)* | 2,52126 | 1,72995 | `+31,39%` | `217,53` (`54,3% / max 100%`) | 2,70715 | `-7,37%` | `0,01` (`33,3% / max 100%`) |
| `2 mrad` | `4 (800)` | 2,52126 | 1,59133 | `+36,88%` | `266,74` (`83,3% / max 100%`) | 2,80185 | `-11,13%` | `0,01` (`33,3% / max 100%`) |
| `2 mrad` | `8 (1600)` | 2,52126 | 1,55746 | **`+38,23%`** | `888,14` (`83,3% / max 100%`) | 2,82168 | `-11,92%` | `14,44` (`39,6% / max 100%`) |
| `2 mrad` | `16 (3200)` | 2,52126 | **1,52799** | **`+39,40%`** | `2024,16` (`83,3% / max 100%`) | 2,79044 | `-10,68%` | `100,47` (`73,9% / max 100%`) |

### Kết luận hỗ trợ quyết định cho người dùng
1. **Đổi driver sang vi bước `1/8` (`1600`) hoặc `1/16` (`3200`) CÓ ích rõ cho `LQR` — điểm ngọt kỹ thuật là `1/8`**:
   - Trên quỹ đạo êm không nhiễu (`0 mrad`), `LQR` bắt đầu vượt vùng chết ở `1/4` (`+0,56..+1,62%`), rõ rệt ở **`1/8`** (`+5,17%` ở `A`, `+4,68%` ở `B12`, `~480 xung/s`, `PSD e_v` giữ nguyên `0,0475 / 0,0330`), lên `1/16` tăng thêm lên `+8,24% / +8,80%` nhưng tần suất bù tăng gần 3× (`1279..1437 xung/s`).
   - Khi có nhiễu động cơ `1–2 mrad`, chuyển từ `1/2 (400)` lên `1/8 (1600)` giúp `LQR` cải thiện từ **`+23% -> +36,5%`** (ở `1 mrad`) và **`+31,4% -> +38,4%`** (ở `2 mrad`); lên `1/16` chỉ lời thêm ~`1%` nữa (`+37,7% / +39,7%`).
2. **Không đổi driver chỉ để cứu `LQG_v2` trước nhiễu bước phía động cơ**: dù tăng lên `1/16`, `LQG_v2_fw(tau=0)` vẫn xấu hơn `KHONG` (`-11%..-12%`) do Kalman không có trạng thái nhiễu động cơ `d_motor` (Mục 1.4). Nếu cần bật phản hồi để chống trượt/lệch bước phía động cơ trên phần cứng hiện tại, **`LQR v2`** là bộ điều khiển phù hợp hơn.

---

## 6. Giới hạn tốc độ khi đổi vi bước & kiểm tra rung LQR ở `800 step/vòng` (`LENH_08c`)

### 6.1 Giới hạn `V_max`, `A_max` và thời gian viết `d2` (`A`, `B12`) theo trần firmware hiện tại
Trần cố định của firmware hiện tại (`dieu_khien.py`, chỉ tính — không sửa FW): `STEP_LIMIT = 50 000 step/s` (`CAP_MAX_RATE`) và `ACCEL_LIMIT = 20 000 step/s²` (`CAP_MAX_ACCEL`). Khi đổi `step/vòng`, giới hạn vận tốc/gia tốc cơ học cho phép (`V_max = 50 000 / step_vòng`, `A_max = 20 000 / step_vòng`) và thời gian pha viết `d2` đo trực tiếp bằng `kiem_tra_quy_dao(..., "fit_timing", ti_le_chu_viet=False)` như sau:

| Vi bước | `step/vòng` | `V_max` (vòng/s) | `A_max` (vòng/s²) | `50/10` bị hãm thành | `A V42.4` `d2` (ở `50/10` hãm \| `50/50` hãm) | `B12 V42.4` `d2` (ở `50/10` hãm \| `50/50` hãm) | `A V42.5` `d2` (ở `50/10` hãm \| `50/50` hãm) | `B12 V42.5` `d2` (ở `50/10` hãm \| `50/50` hãm) |
|---|---:|---:|---:|---|---|---|---|---|
| `1/2` *(mặc định)* | 400 | 125,000 | 50,000 | `50,000 / 10,00` | `359,72 s` (`1,000×`) \| `111,12 s` | `2962,80 s` (`1,000×`, `dt=0,03`) \| `995,86 s` | `1013,44 s` \| `244,74 s` | `2562,88 s` (`dt=0,04`) \| `1128,08 s` |
| `1/4` | 800 | 62,500 | 25,000 | `50,000 / 10,00` | `359,72 s` (`1,000×`) \| `225,04 s` | `2962,80 s` (`1,000×`, `dt=0,03`) \| `1690,48 s` | `1013,44 s` \| `421,66 s` | `2562,88 s` (`dt=0,04`) \| `1539,48 s` |
| `1/8` | 1600 | **31,250** | **12,500** | `31,250 / 10,00` | `359,72 s` (`1,000×`) \| `360,88 s` | `2962,80 s` (`1,000×`, `dt=0,03`) \| `1663,95 s` | `1013,44 s` \| `702,36 s` | `2562,88 s` (`dt=0,04`) \| `2464,38 s` |
| `1/16` | 3200 | **15,625** | **6,250** | **`15,625 / 6,25`** | **`509,02 s` (`1,415×`)** \| `509,02 s` | **`3380,96 s` (`1,141×`, `dt=0,04`)** \| `3380,96 s` | `894,76 s` (`0,883×`) \| `894,76 s` | **`2814,85 s` (`1,098×`, `dt=0,05`)** \| `2814,85 s` |

- **Nhận xét nhanh**:
  - Ở chế độ viết an toàn **`50/10`**: mức `800` và `1600 step/vòng` (`1/8`) **không bị hãm gia tốc** (`A = 10 <= 12,5`) và gần như **không làm chậm thời gian `d2`** (`1,000×` cho cả `A` và `B12`, do đoạn viết thư pháp chủ yếu bị hãm bởi gia tốc `A = 10`, hiếm khi chạm `V > 31,25 vòng/s`); chỉ lên `3200 step/vòng` (`1/16`) mới phải hạ trần xuống `15,625 / 6,25`, khiến `d2` tăng `+10%..+41,5%` ở `V42.4` và `B12 V42.5` (riêng `A V42.5` giảm từ `1013,44 -> 894,76 s` do hàm chia đoạn `fit_timing` theo biên `V_max` khác ngưỡng lượng tử tick).
  - Nếu chạy nhanh **`50/50`**: đổi lên `1/4` (`A_max = 25`), `1/8` (`A_max = 12,5`) hoặc `1/16` (`6,25`) làm `d2` tăng ngay `1,7×..4,6×` (`A V42.4`: `111,12 -> 225,04 -> 360,88 -> 509,02 s`).

### 6.2 Kiểm tra rung `LQR` ở `800` vs `400 step/vòng` (không nhiễu `0 mrad`, `50/10`, `V42.4`)
Đối chiếu trên toàn pha viết `A` (`359,72 s`) và `B12` (`2962,80 s`), `bu_truoc = TẮT`:

| Bài | Chế độ | `TCP_RMS` (mm) | `TCP_max` (mm) | `xung_bu/s` | `PSD e_v max` (`J6`, 1–100 Hz) | `PSD e_v` 6 khớp `[J1, J2, J3, J4, J5, J6]` | Kết luận rung |
|---|---|---:|---:|---:|---:|---|---|
| **A** | `LQR 400` | 0,109044 | 0,164744 | 0,00 | 0,047409 | `[0,00461; 0,00151; 0,00099; 0,00259; 0,00491; 0,04741]` | Mốc gốc (`0` xung) |
| **A** | `LQR 800` | **0,108437** (`-0,557%`) | 0,165550 | 20,48 | **0,047478** (`+0,145%`) | `[0,00461; 0,00187; 0,00100; 0,00260; 0,00491; 0,04748]` | `PSD max` không tăng (`+0,145%`), chỉ `J2` tăng cục bộ `+23,26%` |
| **B12** | `LQR 400` | 0,126762 | 0,258732 | 0,00 | 0,032847 | `[0,00370; 0,00138; 0,00097; 0,00290; 0,00469; 0,03285]` | Mốc gốc (`0` xung) |
| **B12** | `LQR 800` | **0,124709** (`-1,620%`) | **0,238161** | 22,39 | **0,032849** (`+0,005%`) | `[0,00370; 0,00217; 0,00097; 0,00290; 0,00470; 0,03285]` | `PSD max` giữ nguyên (`+0,005%`), `J2` tăng cục bộ `+56,74%` (`0,00138->0,00217`, vẫn nhỏ hơn `15×` so với sàn `J6 = 0,03285`) |

- **Kết luận**: LQR ở `800 step/vòng` **không làm tăng rung tổng thể** (`PSD max` trên `A` chỉ `+0,145%`, trên `B12` `+0,005%`; `TCP RMS` giảm nhẹ `-0,56% / -1,62%`), còn ở khớp `J2` phát xung nhẹ (`~20–22 xung/s`) làm `PSD(J2)` tăng từ `0,00151 -> 0,00187` (`+23,3%`, bài `A`) và `0,00138 -> 0,00217` (`+56,7%`, bài `B12`) nhưng vẫn thấp hơn `15–25×` so với `PSD` nền ở khớp cổ tay `J6` (`0,033–0,047`).
