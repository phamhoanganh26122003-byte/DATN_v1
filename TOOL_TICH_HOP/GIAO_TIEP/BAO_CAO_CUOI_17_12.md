# Báo cáo cuối ngày 17/12/2026 — Đồng bộ `v461`, LQR/LQG 4000 PPR, Firmware chỉ quan sát & Kiểm thử toàn hệ thống

- **Phạm vi thực hiện:** Thư mục `TOOL_TICH_HOP/` (nguồn tham chiếu chỉ-đọc `nguon_v461/`, `ROBOT_APP_VERSION 461u`). Không mở cổng COM, không nạp firmware, không chạy robot thật.
- **Trạng thái chung:** Sẵn sàng bàn giao toàn bộ phần ghép chữ, động học, lập lịch `PVT_Q46`, điều khiển LQR/LQG 4000 PPR, bộ Excel cỡ 60 `_v461`, giao diện `app.py` (chế độ GIẢ LẬP / chỉ quan sát), bản firmware đối chiếu `firmware_v461_lqg/` (**chưa nạp**) và bộ kiểm thử `18/18` tệp (`101 passed, 0 failed`).

---

## 1. Thông số `v461` đã đồng bộ
Nguồn sự thật: [`nguon_v461/`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/nguon_v461/), [`tich_hop/nguon_dong_hoc.py`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/tich_hop/nguon_dong_hoc.py), [`results/A4_dong_bo_v461.md`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/A4_dong_bo_v461.md).

| Hạng mục | `datn_v1` (di sản giữ để đối chiếu) | `v461` (mặc định hiện hành) |
|---|---|---|
| DH `A_MM` / `D_MM` (mm) | `a=(55,330,0,0,0,0)`, `d=(134,0,0,373,0,136)` | `a=(55,330,0,0,0,0)`, `d=(134,0,0,373,0,258)` |
| Hành trình khớp `q2` | `[-20°, 110°]` | `[30°, 130°]` |
| Vi bước & encoder | `400` xung/vòng | `4000` xung/vòng (`1:1` encoder `1000×4`, tỷ số truyền `N=(18,70,100,33,21,1)`) |
| Giới hạn an toàn NEMA23 @ 45V | `50 kHz / 20k step/s²` (`125/50` rps ở 400 ppr) | `V=(4.5, 11.7, 13.9, 11.9, 11.7, 1.5)` vòng/s; `A=(6, 25, 30, 30, 29, 4)` vòng/s² |
| Khung chuyển động & hàng đợi | `MOVE` (36 B), `QUEUE_CAP = 16` | **`PVT_Q46`** (`0x2A`, 132 B, Q17.46, trần FW J1–3 `200 kHz` / J4–6 `50 kHz`) + `MOVE` an toàn, `QUEUE_CAP = 64` |
| UART | `460800 8N1` | `460800 / 921600 / 2000000 8N1` |
| Kiểm chứng `FK(Q_HOME)` | Lệch `496,0 mm` | Khớp **`0,0 mm`** tại `(428, 0, 206) mm` |
| Tâm giấy mặc định | `(400, 0, 0) mm` | `(400, 0, 0) mm` (giữ chuẩn C6 V42.5 + IK `v461`) |

- **Oracle C `v461`:** [`results/host_build/v461_oracle.dll`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/host_build/v461_oracle.c) (`219 136 B`, SHA256 `7bffbb17ff6563f2bddbe23c305db6caa7332d0d91b7e8a5f09c4f99a62df43d`) kiểm khớp `ROBOT_MOVE` và `pvt_prepare_q46_segment`.
- **Quét 54 ca (`34` ký tự + `5` dấu cỡ 60 mm + `15` bài chuẩn):** [`results/A4_dong_bo_v461.csv`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/A4_dong_bo_v461.csv) đạt **54/54** ở IK, C6 V42.5 (`B1 Z <= 0,1694 mm`, `B3x = 0,0°`), `PVT_Q46` (`orc = 0`, kẹp gia tốc PC `0` lỗi, `|dZ_s| <= 0,01963 mm`, `|dXY_s| <= 0,04961 mm`), `em_hon` và `MOVE` an toàn.
- **Bộ Excel cỡ 60 `_v461`:** **34/34 ĐẠT** (`tot_d2_pvt_s = 405,35 s`, `struct=True` khớp mẫu `E:\file_excel_bang_chu.zip`, đọc ngược `<= 1e-6`), lưu tại [`ket_qua/file_excel_bang_chu_co60_v461.zip`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/ket_qua/file_excel_bang_chu_co60_v461.zip) và bản sao `E:\file_excel_bang_chu_co60_v461.zip` (`1 375 261 B`, SHA256 `5df10677a13ffd20ab30a16c4a4b6ca27210a252f579231ce944e71ae73cb62e`).

---

## 2. Thời gian viết 15 bài chuẩn trên 2 lịch `PVT_Q46` (trích [`results/A4_dong_bo_v461.csv`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/A4_dong_bo_v461.csv))
- **Đã xử lý triệt để lệch `HOA_QUA` (LỆNH 16):** Trước đó `scripts/danh_gia_lqr_lqg_v461.py` ghi nhầm chuỗi thiếu dấu `"HOA QUA"` (`78,31 / 109,22 s`) trong khi `scripts/kiem_lenh13_dong_bo_v461.py` dùng đúng `"HOA QUẢ"` (`84,60 / 118,72 s`). Đã sửa về `"HOA QUẢ"`, chạy lại ca `HOA_QUA` và kiểm chứng 2 CSV khớp **`0,0000 s`** (`<= 0,01 s`) trên toàn bộ 5 bài chung (`test_06_khop_thoi_gian_hai_csv_v461`).

| Bài | Cỡ (mm) | `pvt_nhanh_nhat` d2 / tổng (s) | `em_pvt` tổng (s) | `MOVE` an toàn tổng (s) | `B1 Z` max (mm) | `PVT \|dZ\|` (mm) | `PVT \|dXY\|` (mm) | Oracle C lỗi |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `A` | 40 | 14,67 / **16,61** | **22,58** | 37,21 | 0,0920 | 0,01371 | 0,04020 | 0 |
| `HOA` | 40 | 37,72 / **39,82** | **55,72** | 89,14 | 0,1088 | 0,01490 | 0,03957 | 0 |
| `HOA_QUA` | 40 | 82,58 / **84,60** | **118,72** | 188,89 | 0,1000 | 0,01797 | 0,04201 | 0 |
| `B1` | 32 | 174,46 / **177,06** | **293,86** | 397,20 | 0,1285 | 0,01963 | 0,04382 | 0 |
| `B2` | 28 | 170,20 / **172,60** | **275,32** | 383,49 | 0,1011 | 0,01839 | 0,04455 | 0 |
| `B3` | 31 | 193,47 / **195,93** | **306,64** | 417,52 | 0,1612 | 0,01875 | 0,04399 | 0 |
| `B4` | 38 | 179,43 / **182,21** | **298,60** | 406,82 | 0,1491 | 0,01927 | 0,04961 | 0 |
| `B5` | 31 | 264,42 / **267,02** | **485,12** | 594,33 | 0,1373 | 0,01951 | 0,04098 | 0 |
| `B6` | 25 | 258,89 / **261,28** | **474,38** | 581,04 | 0,1230 | 0,01894 | 0,03582 | 0 |
| `B7` | 31 | 264,42 / **267,02** | **485,12** | 594,33 | 0,1373 | 0,01951 | 0,04098 | 0 |
| `B8` | 40 | 114,95 / **117,24** | **174,08** | 259,39 | 0,1089 | 0,01921 | 0,04048 | 0 |
| `B9` | 40 | 73,28 / **75,50** | **104,36** | 165,22 | 0,0986 | 0,01908 | 0,04360 | 0 |
| `B10` | 35 | 116,74 / **118,71** | **190,84** | 259,35 | 0,1056 | 0,01950 | 0,04883 | 0 |
| `B11` | 33 | 129,13 / **131,26** | **200,90** | 292,46 | 0,1049 | 0,01946 | 0,04173 | 0 |
| `B12` | 40 | 82,58 / **84,60** | **118,72** | 188,89 | 0,1000 | 0,01797 | 0,04201 | 0 |

---

## 3. Kết quả LQR/LQG `v461` & kiểm toán ổn định
Nguồn số liệu: [`results/A4_lqr_lqg_v461.csv`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/A4_lqr_lqg_v461.csv) (90 dòng sau đồng bộ `HOA_QUA`), [`results/A4_lqr_lqg_v461.md`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/A4_lqr_lqg_v461.md), [`results/A4_audit72_v461.json`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/A4_audit72_v461.json).

- **Hệ số đóng gói:**
  - `LQR v461`: [`results/lqr_gains_v461.h`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/lqr_gains_v461.h) (SHA256 `0c0a96369256ebf10ac3de222d97151227b0e01192e2106a04fbab21d089a1c7`, `DEADZONE_STEPS = 4,0`, `HYST = 1,05`).
  - `LQG v461`: [`results/lqg_gains_v461.h`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/lqg_gains_v461.h) (SHA256 `e5c4fd296d7d4968a1deb956dda8b513a35e911aa673864fa7536a0355fef45f`, `DEADZONE_STEPS = 2,0`, `HYST = 1,05`).
- **Kiểm toán tuyến tính 216 ca mỗi bộ** (`6 tư thế × 3 khối lượng × k_scale ∈ {0,7; 1,0; 1,3}`):
  - Vòng hở tại $T_s = 1\text{ ms}$ (cộng hưởng hộp số hài $16,60\text{ Hz}, \zeta = 0,035$): `max ρ = 0,996380 .. 0,996995`.
  - **LQR `v461`**: `72/72` mỗi mức (`max ρ = 0,996929 .. 0,997421`), biên khuếch đại xấu nhất (`delay = 3 ms`) **`7,849×` (`17,90 dB`)**, trễ cảm biến cho phép **`>= 30 ms`**.
  - **LQG `v461`**: `72/72` mỗi mức (`max ρ = 0,997004 .. 0,997672`), biên khuếch đại xấu nhất (`delay = 3 ms`) **`5,342×` (`14,55 dB`)**, trễ cảm biến cho phép **`>= 30 ms`**.
- **Mô phỏng 90 dòng (`5 bài × 2 lịch × 3 mức nhiễu × 3 chế độ` dùng C DLL `sim_fast_v461.dll`, `90/90 ĐẠT`, `0/90` chu kỳ giới hạn, `0/90` ca âm `TCP_max`):**
  - Nhiễu `0 mrad`: `LQR` cải thiện RMS `+0,00% .. +0,56%`, max `+0,00% .. +0,51%`; `LQG` cải thiện RMS **`+2,04% .. +15,20%`**, max **`+4,57% .. +14,23%`**, tăng PSD `e_v` tối đa **`+0,76%`** (`cai_thien_psd_pct = -0,76% .. -0,59%`).
  - Nhiễu `1 mrad`: `LQR` RMS `+3,09% .. +3,81%`, max `+0,52% .. +2,91%`; `LQG` RMS **`+68,12% .. +81,40%`**, max **`+10,68% .. +71,04%`**.
  - Nhiễu `2 mrad`: `LQR` RMS `+5,12% .. +5,48%`, max `+2,48% .. +4,93%`; `LQG` RMS **`+82,18% .. +88,22%`**, max **`+11,34% .. +81,07%`**.

---

## 4. Bản firmware `firmware_v461_lqg/` & giao diện điều khiển
Nguồn: [`firmware_v461_lqg/README_LENH15.md`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/firmware_v461_lqg/README_LENH15.md), [`tich_hop/stm32_link.py`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/tich_hop/stm32_link.py), [`tich_hop/dieu_khien.py`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/tich_hop/dieu_khien.py), [`app.py`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/app.py).

- **Nhúng 1 kHz chỉ quan sát trong TIM6:** mã điều khiển `ctrl_step_tau_dqstep` từ `_sim_fast.c` (`CTRL_USE_V461`), thêm lệnh `0x30 ROBOT_CTRL_MODE` (`apply=1` luôn NACK mã `3`, đang chạy NACK mã `4`) và `0x31 ROBOT_CTRL_STATUS` trả khung `0x96` (`70 B LE`: `mode, apply, tick, max_cycles, u[6], hold[6], e_q[6]`). Không ghi vào đường phát xung (`commanded`, DMA, `pulse_direction`).
- **Kiểm chứng firmware (đã chạy trước đó trong `README_LENH15.md`):** `ROBOT_CTRL_V461=0` cho mã máy giống hệt `v461` gốc; biên dịch `arm-none-eabi-gcc 13.2.1` `rc=0, 0 cảnh báo` (`text = 68 796 B`, bản đối chiếu `build/ENCODER_LENH15_KHONG_NAP.bin` **CHƯA NẠP**); so khớp C x86 vs Python (18 ca × 20 000 bước) `max|Δu| = 0, lệch xung = 0`; ARM vs x86 (12 ca × 50 000 bước) khớp từng bit.
- **Host & GUI:** đóng gói/giải mã khứ hồi `0x30/0x31/0x96` trong `stm32_link.py` & `dieu_khien.py`; Tab 3 GUI khóa radiobutton `1 Áp dụng (khóa)` và chặn cứng `apply=1`, hiển thị nhãn `"Firmware v461+LENH15: chỉ quan sát"` và nút `"Đọc trạng thái LQG"` (chế độ GIẢ LẬP dùng dữ liệu mô phỏng).

---

## 5. Kết quả kiểm thử tự động (`pytest`)
Nguồn: [`results/A6_test_toan_bo_lenh16_AG.txt`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/A6_test_toan_bo_lenh16_AG.txt), cấu hình dùng chung 1 `tk.Tk` root & `sys.path` tại [`tests/conftest.py`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/tests/conftest.py).

- **Toàn bộ 18/18 tệp `tests/test_*.py` (`rc=0` 18/18, mỗi tệp 1 subprocess timeout `300s`, `MPLBACKEND=Agg`):** **`101 passed, 0 failed, 1 skipped, 71 subtests passed`** (`663,98 s`).
- **Kiểm gộp multi-Tk trong cùng 1 tiến trình** (`test_a2_tab_lqr.py` + `test_a4_dong_bo_v461.py::test_05` + `test_a5_lenh15_giao_thuc_va_gui.py`): **`8 passed, 0 failed, 1 skipped`** (`39,56 s`, `0 TclError`).
- **Riêng [`tests/test_a4_lqr_lqg_v461.py`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/tests/test_a4_lqr_lqg_v461.py):** **`6/6 passed`** (`6,64 s`), đã bao gồm `test_06_khop_thoi_gian_hai_csv_v461` khẳng định `HOA_QUA` = `"HOA QUẢ"` và `t_tong_s` 2 CSV khớp `<= 0,01 s` ở cả 5 bài chung.
- **1 mục skipped duy nhất:** `test_a5_lenh15_giao_thuc_va_gui.py::test_05_so_khop_python_c_host_windows` — **bỏ qua** do máy Windows không cài `gcc` của MSYS hoặc STM32CubeIDE (đã có kết quả kiểm ARM/x86 tương đương từ container trong `firmware_v461_lqg/host_test/ket_qua_so_khop.json`).

---

## 6. Những việc chờ người dùng quyết định trước khi chạy robot thật
1. **Phát xung bù vòng kín (`apply=1`):** Hiện chỉ ở chế độ quan sát (`apply=0`). Để bật vòng kín cần sửa bộ sinh DMA/PVT trên firmware và có phiên chạy thử được giám sát.
2. **Vá an toàn firmware:** Dừng khi ALARM, watchdog `IWDG`, giảm tốc dừng an toàn khi mất kết nối UART (chưa đưa vào bản `firmware_v461_lqg/`).
3. **Đo `max_cycles` CPU thực tế trên board STM32H723** qua khung `0x31 → 0x96` (chỉ thực hiện được sau khi người dùng quyết định nạp firmware).
4. **DH — ĐÃ CHỐT (17/12 21:02):** Người dùng chốt dùng đúng giá trị số trong code: `A_MM=(55,330,0,0,0,0)`, `D_MM=(134,0,0,373,0,258)` (nhãn cũ 131/365/258.6148 bỏ qua). Tool ghim bộ số này trong `tich_hop/nguon_dong_hoc.py` (`DH_V461_CHOT_*`), bỏ cảnh báo nhãn, và chỉ báo lỗi nếu nguồn v461 đổi giá trị số; `test_a4_dong_bo_v461.py::test_01` đã cập nhật.
5. **GitHub DATN (kiểm 17/12 21:05):** `phamhoanganh26122003-byte/datn` vẫn ở commit `5261938` (28/11, v460), không có nhánh/commit mới; nguồn mới nhất vẫn là STM32.rar (v461) đã vendored ở `nguon_v461/`.
