# Báo cáo LENH_ANTIGRAVITY_10 — Bỏ giới hạn 29 000 & Chế độ "Viết nhanh nhất"

Ngày lập: 16/12/2026  
Tài liệu nguồn: `TOOL_TICH_HOP/results/A2_viet_nhanh_nhat.csv`, `TOOL_TICH_HOP/firmware/ENCODER/Core/Src/main.c`, `TOOL_TICH_HOP/firmware/ENCODER/Core/Inc/telemetry21.h`, `giao_dien_dieu_khien_stm32/modules/protocol.py`

---

## 1. Kiểm chứng Firmware & Băng thông UART 460 800 baud / Hàng đợi 16 ô

### 1.1. Bằng chứng Firmware STM32H723 không có giới hạn 29 000 đoạn
Đọc trực tiếp `TOOL_TICH_HOP/firmware/ENCODER/Core/Src/main.c`:
- **Hàng đợi vòng truyền dòng chảy (`QUEUE_CAP = 16`, dòng 518 & 2180–2215)**: mỗi lệnh `MOVE` hợp lệ được đưa vào hàng đợi vòng 16 phần tử (`q[head] = s; head = (head + 1) & (QUEUE_CAP - 1); count++`) và tiêu thụ liên tục qua DMA (`dma_start()`). Firmware **không có** biến hay giới hạn tổng số đoạn `29 000` trên một chu trình/file.
- **Các giới hạn thật được firmware cưỡng bức**:
  - `dt` mỗi đoạn `MOVE`: `2 000 <= us <= 60 000 µs` và `us % 10 == 0` (`TICK_US = 10`, NACK `reason = 3`, dòng 2167).
  - Bước dịch tối đa: `|Δstep| <= floor(STEP_LIMIT_HZ * us / 1e6)` với `STEP_LIMIT_HZ = 50 000 step/s` = `125 vòng/s` tại `400 step/vòng` (NACK `reason = 5`, dòng 2169, 2199).
  - Độ đổi vận tốc step: `|Δrate| <= floor(ACCEL_LIMIT_HZ_S * us / 1e6) + floor(1e6 / us)` với `ACCEL_LIMIT_HZ_S = 20 000 step/s²` = `50 vòng/s²`, `prev_rate = 0` tại đoạn đầu (NACK `reason = 7`, dòng 2170, 2195, 2204).
  - Tràn hàng đợi (`count >= QUEUE_CAP || move_queue_full_latched`): NACK `reason = 4` (dòng 2184–2186), yêu cầu PC gửi điều tiết theo cửa sổ hàng đợi.

**Cập nhật trong tool**: đổi `MAX_SEGMENTS_TIMER4` thành cờ di sản **`GIOI_HAN_DOAN_CU = False` (mặc định TẮT)** trong `tich_hop/lap_lich_khong_deu.py` & `tich_hop/dieu_khien.py`; giữ toàn bộ các cổng kiểm an toàn thật (Python 2a, oracle C `move_oracle.dll`, IK, giới hạn khớp, góc nghiêng `tilt <= 45°`, cổng cung `s <= 0,020 / 0,050 mm`, B1 Z `<= 1,60 mm`, C6).

### 1.2. Công thức băng thông UART `460 800 baud 8N1` & Hàng đợi 16 ô
Từ cấu trúc đóng gói nhị phân trong `protocol.py` (`SOF 2B + kind 1B + seq 1B + len 2B + payload + CRC16 2B = 8 + N` byte) và `telemetry21.h` / `main.c`:
- **Thông lượng dây lý thuyết mỗi chiều (8N1 = 10 bit/byte)**:
  $$B_{\text{wire}} = \frac{460\,800}{10} = 46\,080\ \text{B/s}, \quad \text{ngưỡng an toàn } 80\% = 36\,864\ \text{B/s}.$$
- **Kích thước thực tế từng gói**:
  - `MOVE` (`PC -> STM32`): `8 + 28 = 36 B/khung`.
  - `ACK` (`STM32 -> PC`): `8 + 0 = 8 B/khung` (`reply()`, `main.c` dòng 1304).
  - `CTRL_TELEM` type 21 schema 2 (`STM32 -> PC`): `8 + 116 = 124 B/khung`, phát page 0 ở `200 Hz` (`24 800 B/s`) + page 1 ở `50 Hz` khi `mode = 2` (`6 200 B/s`, tổng worst-case `31 000 B/s`).
  - `ROBOT_STATUS` (`STM32 -> PC`): `8 + 57 = 65 B/khung` @ `20 Hz` = `1 300 B/s`.
  - Tổng tải nền chiều về (`B_rx_bg`): `31 000 + 1 300 = 32 300 B/s`.
- **Giá trị `dt_min` an toàn**:
  - Full-duplex 80%: chiều TX cho tối đa `floor(36 864 / 36) = 1 024 MOVE/s`; chiều RX worst-case (`mode = 2`) còn trống `36 864 - 32 300 = 4 564 B/s` cho ACK → tối đa `570,5 MOVE/s` → **`dt_min_full_duplex = 2 000 µs` (`2 ms`, trùng sàn firmware)**.
  - Cộng gộp bảo thủ tổng 2 chiều `<= 80%` (`(36 + 8)/dt + 32 300 <= 36 864`): `1/dt <= 103,7 MOVE/s` → **`dt_min_an_toan = 10 000 µs` (`10 ms`, `100 MOVE/s`)**:
    - Tại `dt = 10 ms`: TX = **`7,81%`** (`3 600 B/s`), RX (mode=2) = **`71,83%`** (`33 100 B/s`).
    - Tại `dt = 20 ms`: TX = **`3,91%`** (`1 800 B/s`), RX (mode=2) = **`70,96%`** (`32 700 B/s`).
- **Kiểm soát hàng đợi 16 ô (`DieuKhienSTM32.gui_va_chay`)**: cả nhánh `gia_lap=True` và nhánh COM thật (`gia_lap=False`) đều dùng `compute_lookahead_queue_pacing_batch(low_watermark=6, high_watermark=14, max_batch=8, queue_cap=16)` để không xả dồn quá 16 ô. Kiểm mô phỏng trên toàn bộ 15 bài đạt **`q16_underrun = 0`**, **`q16_overflow = 0`**.

---

## 2. Kết quả quét ứng viên trên `'A'`, `'HOA'`, `'HOA QUẢ'` (V42.5, tỉ lệ chữ QĐ 31/2002)

Toàn bộ dòng dưới đây chạy mô phỏng **toàn pha (`full`)** theo mô hình tuyến tính sai lệch đàn hồi chỉ encoder (trừ baseline `fit_timing_50_10` của `HOA QUẢ` dài `5 265,44 s` dùng cửa sổ đại diện `180 s`).

| Bài | Ứng viên | `dt` (ms) | Số MOVE | `d2` (s) | Tổng (s) | Nhanh `d2` (`×`) | `v_giấy` p95/max (mm/s) | Lỗi Py / Oracle C | `max \|dZ\| / \|dXY\|` (mm) | `TCP_RMS` KHÔNG+BT (mm) | `TCP_RMS` LQG+BT (mm) | `PSD e_v` LQG+BT | Tăng RMS / PSD vs fit |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `A` | `fit_timing_50_10` | 20 | 57 735 | 1 150,74 | 1 154,70 | 1,00× | 0,69 / 1,33 | 0 / 0 | 0,0020 / 0,0045 | 0,03392 | 0,03392 | 0,04541 | 0% / 0% |
| `A` | **`TOPP_dt10_max`** | **10** | **1 097** | **9,31** | **10,97** | **123,60×** | 55,71 / 82,20 | **0 / 0** | 0,0089 / 0,0271 | 0,31748 | 0,28396 | 0,11420 | +737,1% / +151,5% |
| `A` | `TOPP_dt20_max` | 20 | 611 | 10,56 | 12,22 | 108,97× | 50,49 / 66,30 | 0 / 0 | 0,0156 / 0,0400 | 0,25734 | 0,22063 | 0,11027 | +550,4% / +142,8% |
| `A` | **`TOPP_SC01_dt20`** | **20** | **1 042** | **19,18** | **20,84** | **60,00×** | 23,53 / 33,89 | **0 / 0** | 0,0139 / 0,0433 | 0,08332 | 0,08314 | 0,10049 | **+145,1% / +121,3%** |
| `A` | `TOPP_SC02_dt20` | 20 | 1 556 | 29,46 | 31,12 | 39,06× | 16,05 / 32,08 | 0 / 0 | 0,0153 / 0,0369 | 0,06955 | 0,06955 | 0,10362 | +105,0% / +128,2% |
| `A` | `TOPP_SC05_dt20` | 20 | 2 164 | 41,62 | 43,28 | 27,65× | 14,38 / 22,62 | 0 / 0 | 0,0152 / 0,0392 | 0,06721 | 0,06715 | 0,10326 | +98,0% / +127,4% |
| `A` | `TOPP_v60_dt20` | 20 | 619 | 10,72 | 12,38 | 107,35× | 47,40 / 56,27 | 0 / 0 | 0,0140 / 0,0406 | 0,28268 | 0,23253 | 0,11532 | +585,5% / +153,9% |
| `A` | `TOPP_v40_dt20` | 20 | 655 | 11,44 | 13,10 | 100,59× | 37,46 / 37,55 | 0 / 0 | 0,0139 / 0,0435 | 0,21892 | 0,18612 | 0,11029 | +448,7% / +142,9% |
| `A` | `TOPP_v20_dt20` | 20 | 837 | 15,08 | 16,74 | 76,31× | 18,78 / 18,84 | 0 / 0 | 0,0144 / 0,0391 | 0,15258 | 0,15234 | 0,09898 | +349,1% / +117,9% |
| `HOA` | `fit_timing_50_10` | 20 | 134 811 | 2 691,92 | 2 696,22 | 1,00× | 0,90 / 2,48 | 0 / 0 | 0,0068 / 0,0076 | 0,04580 | 0,04580 | 0,05173 | 0% / 0% |
| `HOA` | **`TOPP_dt10_max`** | **10** | **2 565** | **23,91** | **25,65** | **112,59×** | 76,92 / 159,82 | **0 / 0** | 0,0169 / 0,0322 | 0,47206 | 0,33815 | 0,14123 | +638,3% / +173,0% |
| `HOA` | `TOPP_dt20_max` | 20 | 1 504 | 28,32 | 30,08 | 95,05× | 67,96 / 123,76 | 0 / 0 | 0,0146 / 0,0413 | 0,33819 | 0,25951 | 0,12865 | +466,6% / +148,7% |
| `HOA` | **`TOPP_SC01_dt20`** | **20** | **2 442** | **47,08** | **48,84** | **57,18×** | 40,58 / 73,49 | **0 / 0** | 0,0160 / 0,0436 | 0,10442 | 0,10478 | 0,10444 | **+128,8% / +101,9%** |
| `HOA` | `TOPP_SC02_dt20` | 20 | 3 406 | 66,36 | 68,12 | 40,57× | 27,34 / 46,54 | 0 / 0 | 0,0135 / 0,0421 | 0,08538 | 0,08540 | 0,11137 | +86,5% / +115,3% |
| `HOA` | `TOPP_SC05_dt20` | 20 | 4 999 | 98,22 | 99,98 | 27,41× | 18,05 / 35,22 | 0 / 0 | 0,0155 / 0,0436 | 0,07667 | 0,07671 | 0,10445 | +67,5% / +101,9% |
| `HOA` | `TOPP_v60_dt20` | 20 | 1 535 | 28,94 | 30,70 | 93,02× | 56,24 / 56,36 | 0 / 0 | 0,0167 / 0,0426 | 0,29376 | 0,23702 | 0,12529 | +417,5% / +142,2% |
| `HOA` | `TOPP_v40_dt20` | 20 | 1 733 | 32,90 | 34,66 | 81,82× | 37,57 / 37,74 | 0 / 0 | 0,0167 / 0,0403 | 0,16587 | 0,15949 | 0,11147 | +248,2% / +115,5% |
| `HOA` | `TOPP_v20_dt20` | 20 | 2 411 | 46,46 | 48,22 | 57,94× | 18,80 / 23,21 | 0 / 0 | 0,0165 / 0,0389 | 0,12890 | 0,12914 | 0,10151 | +182,0% / +96,2% |
| `HOA QUẢ` | `fit_timing_50_10` | 20 | 263 473 | 5 265,44 | 5 269,46 | 1,00× | 1,09 / 3,71 | 0 / 0 | 0,0079 / 0,0108 | 0,02184 | 0,02184 | 0,06816 | 0% / 0% *(w180s)* |
| `HOA QUẢ` | **`TOPP_dt10_max`** | **10** | **5 340** | **51,70** | **53,40** | **101,85×** | 71,54 / 145,47 | **0 / 0** | 0,0127 / 0,0406 | 0,41000 | 0,32381 | 0,13605 | +1382,7% / +99,6% |
| `HOA QUẢ` | `TOPP_dt20_max` | 20 | 3 190 | 62,10 | 63,80 | 84,79× | 61,02 / 112,70 | 0 / 0 | 0,0157 / 0,0437 | 0,29779 | 0,25489 | 0,12578 | +1067,2% / +84,5% |
| `HOA QUẢ` | **`TOPP_SC01_dt20`** | **20** | **5 369** | **105,68** | **107,38** | **49,82×** | 33,47 / 71,49 | **0 / 0** | 0,0165 / 0,0428 | 0,08707 | 0,08735 | 0,11138 | **+300,0% / +63,4%** |
| `HOA QUẢ` | `TOPP_SC02_dt20` | 20 | 7 148 | 141,26 | 142,96 | 37,27× | 24,97 / 52,45 | 0 / 0 | 0,0144 / 0,0417 | 0,07186 | 0,07183 | 0,10825 | +228,9% / +58,8% |
| `HOA QUẢ` | `TOPP_SC05_dt20` | 20 | 10 513 | 208,56 | 210,26 | 25,25× | 16,66 / 40,52 | 0 / 0 | 0,0159 / 0,0430 | 0,07188 | 0,07185 | 0,11449 | +229,0% / +68,0% |
| `HOA QUẢ` | `TOPP_v60_dt20` | 20 | 3 276 | 63,82 | 65,52 | 82,50× | 53,98 / 56,46 | 0 / 0 | 0,0159 / 0,0427 | 0,25537 | 0,22493 | 0,12220 | +930,0% / +79,3% |
| `HOA QUẢ` | `TOPP_v40_dt20` | 20 | 3 441 | 67,12 | 68,82 | 78,45× | 37,57 / 37,74 | 0 / 0 | 0,0168 / 0,0423 | 0,21447 | 0,20251 | 0,12294 | +827,3% / +80,4% |
| `HOA QUẢ` | `TOPP_v20_dt20` | 20 | 4 708 | 92,46 | 94,16 | 56,95× | 18,80 / 22,87 | 0 / 0 | 0,0168 / 0,0405 | 0,14169 | 0,14134 | 0,12670 | +547,2% / +85,9% |

*(Lưu ý: với `HOA` ở `GIOI_HAN_DOAN_CU = False`, `fit_timing 50/10` tạo `134 811` MOVE / `2 691,92 s` vì chạy ở `dt = 20 ms`; khi bị giới hạn 29 000 cũ trước đây cần tăng `dt` lên `25 ms` cho 1 phần. Cả hai đều chậm hơn `TOPP_dt10_max` `67,7×–112,6×`.)*

---

## 3. Bảng tổng hợp 15 bài chuẩn (`A`, `HOA`, `HOA QUẢ`, `B1..B12`)

So sánh đối chứng `fit_timing_50_10` vs **`TOPP_dt10_max` ("Viết nhanh nhất")** vs **`TOPP_SC01_dt20` ("Êm hơn")** (cả hai ứng viên TOPP mô phỏng rung **toàn pha `full`**; baseline `fit_timing_50_10` trên `B1..B11` mô phỏng cửa sổ `120 s` từ nét bút xuống đầu tiên, riêng `B10` cửa sổ `120 s` đầu có độ lệch tĩnh cực nhỏ `0,0003 mm` nên tỉ lệ `%` tham chiếu tăng cao — cần đọc kèm trị số tuyệt đối `TCP_RMS_mm`).

| Bài (`u` mm) | `fit_timing 50/10` Tổng (s) | Nhanh nhất `TOPP_dt10_max` Tổng (s) | Nhanh `d2` / Tổng | Êm hơn `TOPP_SC01` Tổng (s) | Nhanh nhất vs Êm | Lỗi Py/C (`dt10` & `SC01`) | `dt10` `\|dZ\|/\|dXY\|` (mm) | B1 Z (mm) | Tilt max (°) | `dt10` `TCP_RMS` (noBT / +BT) | `dt10` `PSD e_v` (+BT) | `SC01` `TCP_RMS` (+BT) | `SC01` `PSD` (+BT) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `A` (40) | 1 154,70 | **10,97** | **123,6× / 105,3×** | 20,84 | ×1,90 | 0 / 0 | 0,0089 / 0,0271 | 0,4121 | 38,43 | 0,3576 / 0,2840 | 0,11420 | 0,08314 | 0,10049 |
| `HOA` (40) | 2 696,22 | **25,65** | **112,6× / 105,1×** | 48,84 | ×1,90 | 0 / 0 | 0,0169 / 0,0322 | 0,3897 | 40,73 | 0,4313 / 0,3382 | 0,14123 | 0,10478 | 0,10444 |
| `HOA_QUA` (40) | 5 269,46 | **53,40** | **101,9× / 98,7×** | 107,38 | ×2,01 | 0 / 0 | 0,0127 / 0,0406 | 0,4582 | 41,19 | 0,4405 / 0,3238 | 0,13605 | 0,08735 | 0,11138 |
| `B1` (32) | 10 900,40 | **114,08** | **97,2× / 95,6×** | 221,98 | ×1,95 | 0 / 0 | 0,0164 / 0,0402 | 0,6892 | 42,70 | 0,5705 / 0,4275 | 0,13816 | 0,12493 | 0,10995 |
| `B2` (28) | 10 374,46 | **108,57** | **97,0× / 95,6×** | 208,54 | ×1,92 | 0 / 0 | 0,0168 / 0,0396 | *1,9243* | 41,18 | 0,4425 / 0,3462 | 0,12506 | 0,09467 | 0,11002 |
| `B3` (31) | 11 815,68 | **116,90** | **102,5× / 101,1×** | 220,32 | ×1,88 | 0 / 0 | 0,0165 / 0,0418 | *2,1452* | 41,19 | 0,4768 / 0,3604 | 0,13028 | 0,11399 | 0,11192 |
| `B4` (38) | 11 316,74 | **116,95** | **98,3× / 96,8×** | 225,14 | ×1,93 | 0 / 0 | 0,0136 / 0,0428 | 1,0602 | 38,42 | 0,5665 / 0,4393 | 0,13217 | 0,11342 | 0,10669 |
| `B5` (31) | 14 176,74 | **169,97** | **84,3× / 83,4×** | 332,92 | ×1,96 | 0 / 0 | 0,0164 / 0,0402 | 1,2567 | 35,36 | 0,4736 / 0,3705 | 0,13250 | 0,10352 | 0,11297 |
| `B6` (25) | 14 086,32 | **164,38** | **86,6× / 85,7×** | 329,44 | ×2,00 | 0 / 0 | 0,0170 / 0,0411 | 1,2567 | 35,41 | 0,4167 / 0,3248 | 0,12661 | 0,09818 | 0,11510 |
| `B7` (31) | 14 176,74 | **169,97** | **84,3× / 83,4×** | 332,92 | ×1,96 | 0 / 0 | 0,0164 / 0,0402 | 1,2567 | 35,36 | 0,4736 / 0,3705 | 0,13250 | 0,10352 | 0,11297 |
| `B8` (40) | 7 495,24 | **74,22** | **103,1× / 101,0×** | 142,16 | ×1,92 | 0 / 0 | 0,0115 / 0,0438 | *1,7943* | 42,84 | 0,4969 / 0,3902 | 0,13497 | 0,10698 | 0,10936 |
| `B9` (40) | 5 090,38 | **48,92** | **107,5× / 104,1×** | 91,90 | ×1,88 | 0 / 0 | 0,0161 / 0,0371 | 0,4337 | 40,72 | 0,4282 / 0,3057 | 0,13071 | 0,10673 | 0,10903 |
| `B10` (35) | 8 132,22 | **75,76** | **109,6× / 107,3×** | 138,46 | ×1,83 | 0 / 0 | 0,0163 / 0,0427 | *3,9759* | 42,85 | 0,4697 / 0,3660 | 0,12545 | 0,11359 | 0,10896 |
| `B11` (33) | 7 207,80 | **83,84** | **87,7× / 86,0×** | 157,00 | ×1,87 | 0 / 0 | 0,0144 / 0,0343 | 0,4749 | 42,69 | 0,4616 / 0,3543 | 0,13544 | 0,10389 | 0,10774 |
| `B12` (40) | 5 269,46 | **53,40** | **101,9× / 98,7×** | 107,38 | ×2,01 | 0 / 0 | 0,0127 / 0,0406 | 0,4582 | 41,19 | 0,4405 / 0,3238 | 0,13605 | 0,08735 | 0,11138 |

*Ghi chú*: Các giá trị `B1 Z > 1,60 mm` ở `B2, B3, B8, B10` xuất phát từ xử lý ảnh V42.5 theo từng chữ/câu (đã ghi nhận tại `A3_kiem_lenh09c_cung_s.csv`), không thay đổi bởi bộ lập lịch. Trên mọi bài (`15/15`), `TOPP_dt10_max`, `TOPP_dt20_max` và `TOPP_SC01_dt20` đều đạt **15/15** đủ 5 cổng lập lịch/điều khiển (`fw_py_loi = 0`, `fw_oracle_c_loi = 0`, `dat_cung_s = True`, `bang_thong_ok = True`, `ik_loi = 0`, `tilt_max_deg <= 42,85°`). Ngoài ra `TOPP_SC02_dt20` và `TOPP_v40_dt20` đạt `14/15` (không hội tụ ở `dt = 20 ms` cố định trên `B4`).

---

## 4. Kết luận chọn mặc định & Thay đổi giao diện

1. **Mặc định mới — `Viết nhanh nhất (TOPP — mặc định)`** (`che_do_lap_lich = "viet_nhanh_nhat"`):
   - Cấu hình: **TOPP theo trần thật STM32** (`125 vòng/s = 50 000 step/s`, `50 vòng/s² = 20 000 step/s²`), `dt = 10 ms` (tự động nâng sang `20..60 ms` nếu gặp quỹ đạo cần hội tụ), `auto_nang_dt = True`, không giới hạn 29 000 đoạn.
   - Hiệu năng: đạt **15/15 bài**, nhanh hơn **`84,3× – 123,6×`** ở pha viết (`83,4× – 107,3×` tổng thời gian) so với `fit_timing 50/10`, và nhanh hơn **`×1,83 – ×2,01`** so với lựa chọn thứ 2 êm hơn.
   - Đánh đổi rung cơ khí (cảnh báo rõ, không chặn): `TCP_load_RMS` tăng lên khoảng `0,28–0,44 mm` (có bù trước) và `PSD e_v` đạt `0,114–0,141` (`+100%..+296%` PSD so với `fit_timing`, ngoại lệ `B10` cửa sổ tĩnh thấp).
2. **Lựa chọn thứ 2 — `Êm hơn (TOPP + S-curve)`** (`che_do_lap_lich = "em_hon"`):
   - Cấu hình: **TOPP + giới hạn giật S-curve `T_J = 0,1 s`, `dt = 20 ms`**.
   - Hiệu năng: đạt **15/15 bài**, nhanh hơn **`42,8× – 60,0×`** so với `fit_timing 50/10`, đồng thời **giảm ~69%–73% `TCP_load_RMS`** (`0,083–0,125 mm` có `+BT`) và giảm rõ rệt rung `PSD e_v` (`0,100–0,115`) so với `TOPP_dt10_max`.
3. **Giao diện Tab 1 & Nâng cao (`app.py`, `HUONG_DAN.md`)**:
   - Đã bỏ cảnh báo/chặn `29 000` Timer4, hiển thị thông tin UART `460 800 baud` + hàng đợi `16 ô`, oracle C `move_oracle.dll`.
   - Tab 1 hiển thị thời gian dự kiến + `"nhanh hơn ×N so với chế độ êm"` trên banner và khung Kết luận (ví dụ `'HOA'`: `2 565 MOVE, viết 20,0s / dự kiến 25,6s — nhanh hơn ×1,90 so với chế độ êm (48,8s)`).
   - Mọi mặc định an toàn không đổi: `GIẢ LẬP = BẬT`, `mode = 0 (KHONG)`, `ap_dung = 0`, `bu_truoc = TẮT` trên robot thật.
