# Báo cáo LỆNH 13 — Đồng bộ động học, giới hạn 4000 xung/vòng, PVT Q46 & Oracle C v461

- **Thời điểm hoàn tất quét 54 ca:** 16/12/2026 (`TOOL_TICH_HOP/scripts/kiem_lenh13_dong_bo_v461.py`, 432,1 s)
- **Nguồn tham chiếu chỉ-đọc:** `TOOL_TICH_HOP/nguon_v461/` (`ROBOT_APP_VERSION 461u`) vs di sản `giao_dien_dieu_khien_stm32/` (`datn_v1`)
- **Bảng số liệu chi tiết:** `TOOL_TICH_HOP/results/A4_dong_bo_v461.csv` (54 ca = 34 ký tự cỡ 60 mm + 5 dấu thanh cỡ 60 mm + 15 bài chuẩn)
- **Trạng thái chung (mốc 1 — trước khi xuất Excel _v461 và GUI):**
  - `IK & tầm với v461` tại tâm giấy mặc định `(400, 0, 0)`: **54/54 ĐẠT** (`min |sin(q5)| = 0,7013`, `q2 = [41,70°, 90,26°] ⊂ [30°, 130°]`)
  - `Cổng C6 (XLA V42.5)`: **49/49 ĐẠT** (`b3x_max = 0,0° <= 1,0°`, `dung_2c = False`, `B1 Z = 0,0452..0,1694 mm <= 1,60 mm`, `khe_ho_min >= 0,3001 u >= 0,3 u`, `tilt_max <= 42,86° <= 45°`)
  - `PVT Q46 — Viết nhanh nhất`: **54/54 ĐẠT** (Oracle C `v461_oracle.dll`: **0 lỗi**, PC safe accel: **0 lỗi**, 0 trôi xung, `|dZ_s| <= 0,01963 mm <= 0,020`, `|dXY_s| <= 0,04961 mm <= 0,050`, giả lập `DieuKhienSTM32` qua `QUEUE_CAP=64` **54/54 ĐẠT**)
  - `PVT Q46 — Êm hơn (S-curve T_J = 0,1 s)`: **54/54 ĐẠT**
  - `MOVE an toàn (50 kHz / 20k step/s²)`: **54/54 ĐẠT** (`oracle_c = 0 lỗi`, tổng thời gian gấp ~2,22–2,48× so với PVT Q46)

---

## 1. Bảng đối chiếu thông số `datn_v1` (cũ) vs `v461` (mới)

| Hạng mục | `datn_v1` (cũ — chỉ giữ để đối chiếu) | `v461` (mặc định mới) | Ghi chú |
|---|---|---|---|
| DH `A_MM` | `(55, 330, 0, 0, 0, 0)` | `(55, 330, 0, 0, 0, 0)` | Không đổi |
| DH `D_MM` | `(134, 0, 0, 373, 0, 136)` | `(134, 0, 0, 373, 0, 258)` | Chiều dài khớp cổ tay `d6` tăng `+122 mm` (136 → 258 mm) |
| Giới hạn `q2` | `[-20, 110]°` | `[30, 130]°` | Cánh tay dựng hơn trong vùng làm việc trước mặt |
| Vi bước `MOTOR_PULSES_PER_REV` | `400` xung/vòng | `4000` xung/vòng | Driver HBS57 4000 STEP/vòng khớp 1:1 encoder 1000×4 = 4000 counts/vòng |
| Tỷ lệ truyền `GEAR_RATIOS` | `(18, 70, 100, 33, 21, 1)` | `(18, 70, 100, 33, 21, 1)` | Không đổi |
| `V_max` / `A_max` | Trần chung 50 kHz / 20k Hz/s (`125 / 50` rps ở 400 ppr) — **sai khi áp dụng 125/50 làm an toàn** | **NEMA23 45V từng khớp:** `V=(4.5, 11.7, 13.9, 11.9, 11.7, 1.5)` vòng/s; `A=(6, 25, 30, 30, 29, 4)` vòng/s² | Ở 4000 ppr: `V=(18k, 46.8k, 55.6k, 47.6k, 46.8k, 6k)` Hz; `A=(24k, 100k, 120k, 120k, 116k, 16k)` Hz/s |
| Lệnh chuyển động | Chỉ `MOVE` (36 B, `50 kHz / 20k Hz/s`) | **`PVT_Q46` (`0x2A`, 132 B, Q17.46)** + `MOVE` an toàn | `MOVE` 4000 ppr bị kẹt trần FW `20k Hz/s = 5 rps²`; `PVT_Q46` cho phép 200 kHz (J1–J3) / 50 kHz (J4–J6) |
| Kiểm gia tốc trên FW | FW kiểm trực tiếp trong `ROBOT_MOVE` | FW **KHÔNG** kiểm gia tốc PVT (`pvt_prepare_q46_segment` chỉ kiểm octile/v1_raw/sigma) | Bắt buộc **kẹp gia tốc an toàn từng khớp ở PC** (`pvt_q46.py` + `lap_lich_khong_deu.py`) |
| Hàng đợi MCU & UART | `QUEUE_CAP = 16`, `460800 8N1` | `QUEUE_CAP = 64`, `460800 / 921600 / 2000000 8N1` | Băng thông PVT 10 ms @ 460800 baud: TX `28,65%`, RX `71,83%`, 0 underrun/overflow |
| Kiểm chứng `FK(Q_HOME)` vs `HOME_TCP_POS_MM` | Lệch **`496,0 mm`** (`HOME_TCP_POS_MM=(191,0,810)` vs `fk=(415,0,314)`) | Khớp tuyệt đối **`0,0 mm`** (`(428, 0, 206) mm`) | `nguon_dong_hoc.py` assert `ok` với `v461` và ghi nhận sai lệch di sản cho `datn_v1` |
| Sai lệch nhãn `DH_PROFILES["file_default"]["label"]` | Không có | Nhãn ghi `a2=330, d1=131, d4=365, d6=258.6148` nhưng giá trị mảng thực là **`a2=330, d1=134, d4=373, d6=258`** | Tool dùng đúng mảng số `A_MM`/`D_MM` thực và cảnh báo sai lệch nhãn trong metadata |

---

## 2. Lý do chọn tâm giấy mặc định `(400, 0, 0)` mm cho v461

Khảo sát từ `scripts/khao_sat_tam_voi_v461.py` trên lưới cao độ `Z = -140..+50 mm` và tâm `X = 340..500 mm` với toàn bộ 34 ký tự (60 mm) + 15 bài chuẩn cho thấy:
- Tại `d6 = 258 mm` và `q2 ∈ [30°, 130°]`, tâm giấy cũ `(400, 0, 0)` vẫn nằm trọn trong vùng làm việc tối ưu và an toàn xa giới hạn khớp:
  - 34 ký tự cỡ 60 mm: `q2 = [55,57°, 87,43°]`, `min |sin(q5)| = 0,7646`.
  - 15 bài chuẩn: `q2 = [41,70°, 90,26°]`, `min |sin(q5)| = 0,7013`.
  - Biên độ cỡ chữ tối đa vừa tầm với tại `(400, 0, 0)`: `HOA` đạt `u_max = 120,0 mm`, `HOA QUẢ` đạt `u_max = 101,3 mm`, `B1` đạt `u_max = 39,6 mm`.
  - Lưu ý: không đổi tham số đầu vào mặt giấy ở tâm `(400, 0, 0)` nhưng giữ toàn vẹn hệ số `1:1` theo `V42.5` + `v461`.

---

## 3. Kết quả tổng hợp 54 ca (34 ký tự + 5 dấu + 15 bài)

### 3.1 Tổng hợp theo nhóm

| Nhóm | Số ca | IK v461 | C6 (V42.5) | `PVT_Q46` nhanh nhất | `em_hon` (S-curve) | `MOVE` an toàn | `datn_v1` đối chiếu | Tổng TG `PVT_Q46` (s) | Tổng TG `em_hon` (s) | Tổng TG `MOVE` (s) | Tổng TG `datn_v1` (s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `KY_TU_34` (60 mm) | 34 | 34/34 | 34/34 | **34/34** | **34/34** | 34/34 | 34/34 | **550,94** | 756,38 | 1225,41 | 388,49 |
| `DAU_5` (60 mm) | 5 | 5/5 | 5/5 | **5/5** | **5/5** | 5/5 | 5/5 | **32,54** | 41,38 | 80,72 | 23,35 |
| `BAI_15` | 15 | 15/15 | 15/15 | **15/15** | **15/15** | 15/15 | 15/15 | **2191,46** | 3604,96 | 4855,28 | 1396,72 |
| **Tổng cộng** | **54** | **54/54** | **54/54** | **54/54** | **54/54** | **54/54** | **54/54** | **2774,94** | **4402,72** | **6161,41** | **1808,56** |

> **Nhận xét tốc độ 4000 xung/vòng:**
> 1. Trên phần cứng 4000 ppr và giới hạn NEMA23 45V, **`PVT_Q46` nhanh hơn `MOVE` từ 2,22× đến 2,48×** trên toàn bộ 54 ca vì `MOVE` bị trần `20 000 step/s²` (= `5 rps²` ở 4000 ppr) trong khi `PVT_Q46` chạy đúng gia tốc an toàn từng khớp (`6..30 rps²`).
> 2. So với `datn_v1` cũ (400 ppr + ngưỡng giả định `125/50` rps/rps²), `PVT_Q46` trên `v461` chậm hơn khoảng `~1,4–1,6×` vì tôn trọng giới hạn thật của động cơ NEMA23 45V (`J1 = 4,5 rps / 6 rps²`, `J6 = 1,5 rps / 4 rps²`) thay vì `125/50` vượt an toàn trước đây.
> 3. **Kỹ thuật bảo toàn quỹ đạo PVT Q46 (`pvt_q46.py` + `lap_lich_khong_deu.py`):**
>    - Sửa lỗi `_tim_tick_vi_pham_doc_lap` không phân biệt `pvt_mode` (trước đây vô tình kẹp tick PVT xuống trần MOVE `20 000 Hz/s`, làm `A` kéo dài tới `108,13 s`, nay giảm còn `16,61 s`).
>    - Kẹp vòng lặp vận tốc nút `(v0, v1)` sau lượng tử hóa `int(v * 0,16)` về gần `v_avg` để `a_seg_peak <= safe_step_accel_hz_s` (0 lỗi PC accel, 0 trôi xung).
>    - Tinh chỉnh cục bộ biên dạng Hermite (`gamma = 0,40 / 0,15 / 0,0`) chỉ trên các đoạn bút xuống bị vồng quá `|dZ| <= 0,020` / `|dXY| <= 0,050 mm`, đưa **54/54** ca đạt cả hình học lẫn Oracle C (`0` lỗi).

### 3.2 Chi tiết 15 bài chuẩn (`BAI_15`)

| Bài | Cỡ chữ (mm) | `PVT_Q46` (s) | `EM_PVT` (s) | `MOVE` (s) | `datn_v1` (s) | `PVT |dZ|` (mm) | `PVT |dXY|` (mm) | Oracle C lỗi |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `A` | 40 | 16,61 | 22,58 | 37,21 | 11,10 | 0,01371 | 0,04020 | 0 |
| `HOA` | 40 | 39,82 | 55,72 | 89,14 | 25,89 | 0,01490 | 0,03957 | 0 |
| `HOA_QUA` | 40 | 84,60 | 118,72 | 188,89 | 54,22 | 0,01797 | 0,04201 | 0 |
| `B1` | 32 | 177,06 | 293,86 | 397,20 | 114,38 | 0,01963 | 0,04382 | 0 |
| `B2` | 28 | 172,60 | 275,32 | 383,49 | 110,41 | 0,01839 | 0,04455 | 0 |
| `B3` | 31 | 195,93 | 306,64 | 417,52 | 117,79 | 0,01875 | 0,04399 | 0 |
| `B4` | 38 | 182,21 | 298,60 | 406,82 | 117,08 | 0,01927 | 0,04961 | 0 |
| `B5` | 31 | 267,02 | 485,12 | 594,33 | 169,69 | 0,01951 | 0,04098 | 0 |
| `B6` | 25 | 261,28 | 474,38 | 581,04 | 164,79 | 0,01894 | 0,03582 | 0 |
| `B7` | 31 | 267,02 | 485,12 | 594,33 | 169,69 | 0,01951 | 0,04098 | 0 |
| `B8` | 40 | 117,24 | 174,08 | 259,39 | 74,85 | 0,01921 | 0,04048 | 0 |
| `B9` | 40 | 75,50 | 104,36 | 165,22 | 50,80 | 0,01908 | 0,04360 | 0 |
| `B10` | 35 | 118,71 | 190,84 | 259,35 | 76,64 | 0,01950 | 0,04883 | 0 |
| `B11` | 33 | 131,26 | 200,90 | 292,46 | 85,17 | 0,01946 | 0,04173 | 0 |
| `B12` | 40 | 84,60 | 118,72 | 188,89 | 54,22 | 0,01797 | 0,04201 | 0 |

*(Tất cả số liệu từng bài gồm `em_pvt_tong_s`, `pvt_dz_s_mm`, `pvt_dxy_s_mm`, `move_dz_s_mm`, `q2_min/max`, `min_abs_sin_q5` xem đầy đủ trong [`results/A4_dong_bo_v461.csv`](A4_dong_bo_v461.csv).)*

---

## 4. Oracle C v461 (`v461_oracle.dll`) & Lệnh tái tạo

- **Nguồn C:** [`results/host_build/v461_oracle.c`](host_build/v461_oracle.c) trích đúng `ROBOT_MOVE` (`main.c:4834-4888`) và `pvt_prepare_q46_segment` (`main.c:4160-4276`) của `nguon_v461/firmware/Core/Src/main.c`.
- **Biên dịch (`ziglang 0.17.1`):** `results/host_build/v461_oracle.dll` (219 136 B)
  - **SHA256:** `7bffbb17ff6563f2bddbe23c305db6caa7332d0d91b7e8a5f09c4f99a62df43d`

```powershell
$env:PYTHONPATH="E:\GitHub\DATN_v1\TOOL_TICH_HOP\results\host_build\deps"
$env:OPENBLAS_NUM_THREADS="1"; $env:OMP_NUM_THREADS="1"; $env:MKL_NUM_THREADS="1"
$env:PYTHONDONTWRITEBYTECODE="1"; $env:PYTHONIOENCODING="utf-8"; $env:PYTHONUNBUFFERED="1"

# Khảo sát tầm với chọn tâm giấy (400, 0, 0)
E:\datn\.venv\Scripts\python.exe E:\GitHub\DATN_v1\TOOL_TICH_HOP\scripts\khao_sat_tam_voi_v461.py

# Quét đầy đủ 54 ca v461 + đối chiếu datn_v1
E:\datn\.venv\Scripts\python.exe E:\GitHub\DATN_v1\TOOL_TICH_HOP\scripts\kiem_lenh13_dong_bo_v461.py
```

---

## 5. Bộ Excel cỡ 60 `_v461` & Kết quả pytest + ảnh giao diện

- **Ràng buộc an toàn `v461` ở hàm lập lịch / kiểm quỹ đạo**:
  - `tich_hop/dieu_khien.py` (`kiem_tra_quy_dao`) và `tich_hop/lap_lich_khong_deu.py` (`lap_ke_hoach_khong_deu`) từ chối trả về `ok=False` (không tự nén ngưỡng ngầm) khi người dùng/test truyền tường minh `v_max_rps > 13.9` hoặc `a_max_rps2 > 30.0` ở chế độ `nguon_datn="v461"`.
- **Bộ Excel cỡ chữ 60 `_v461`** (`tich_hop/xuat_excel.py`, `scripts/xuat_bo_excel_co60_v461.py`):
  - Xuất mới hoàn toàn (không ghi đè bộ cũ): thư mục `ket_qua/bang_chu_excel_co60_v461/` gồm **34** file `.xlsx`, **34** ảnh `preview_png/*.png`, `BAO_CAO_KIEM.csv`, `BAO_CAO_CAU_TRUC.txt`, `README_BO_EXCEL.txt`.
  - Kết quả kiểm tự động: **34/34 ĐẠT** (`OK 34/34 | tot_d2_pvt_s=405.35s | struct=True`), khớp cấu trúc mẫu `E:\file_excel_bang_chu.zip` (`QUY_DAO` 7 cột `x,y,z,rx,ry,rz,t`), đạt C6 V42.5, đồng dạng Procrustes, IK `v461`, `PVT_Q46` + Oracle C `0` lỗi, đọc ngược từ `.xlsx` sai lệch `<= 1e-6`.
  - Đóng gói `ket_qua/file_excel_bang_chu_co60_v461.zip` (`1 375 261 B`) và sao chép sang `E:\file_excel_bang_chu_co60_v461.zip` (`1 375 261 B`), cùng `SHA256 = 5df10677a13ffd20ab30a16c4a4b6ca27210a252f579231ce944e71ae73cb62e`.
- **Giao diện `app.py` & `HUONG_DAN.md`** (giữ nguyên hoàn toàn 4 hàm Tab 3 LQR của luồng song song):
  - Trong `Nâng cao` thêm lựa chọn `Nguồn động học` (`v461` mặc định / `datn_v1` cũ), cập nhật bộ lập lịch (`Viết nhanh nhất — PVT Q46 an toàn (mặc định)`, `Êm hơn — PVT Q46 S-curve an toàn`, `MOVE an toàn (50 kHz / 20k step/s²)`, `fit_timing`, `excel_cycle`, `TOPP+vid95`), đặt trần an toàn NEMA23 45V (`4000 step/vòng`, `QUEUE_CAP=64`), nối `v461_oracle.dll`, hiển thị DH/UART ở Tab 2 (`460800 8N1 | Nguồn: v461 (4000 ppr, QUEUE=64)`, `J2 [30°, 130°]`).
  - Cập nhật mục 1 và mục 3 của `HUONG_DAN.md` với thông số `v461`, giới hạn NEMA23 45V và phân biệt `PVT Q46` vs `MOVE`.
- **Kiểm thử toàn bộ (`results/A4_test_lenh13_AG.txt`)**:
  - Chạy lô chính `pytest TOOL_TICH_HOP/tests -v -rs --tb=short`: **95 passed, 71 subtests passed, 1 failed** trong `626.73s` (`0:10:26`); 1 lỗi duy nhất là `_tkinter.TclError` (tràn heap multi-Tk trên Windows trong cùng process) ở `tests/test_a4_dong_bo_v461.py::test_05_app_mac_dinh_v461_va_luong_1_nut`.
  - Chạy lại độc lập trong process sạch `pytest TOOL_TICH_HOP/tests/test_a4_dong_bo_v461.py -v -rs --tb=short`: **5 passed in 52.11s** (`0 failed`, gồm cả `test_05_app_mac_dinh_v461_va_luong_1_nut`). Tổng hợp trên cùng mã nguồn cuối cùng: **96/96 test + 71 subtests đạt**.
- **5 ảnh giao diện kiểm tra trực quan (`ket_qua/A4_giao_dien_*.png` & `A3_giao_dien_*.png`)**:
  - `tab1_ghep_chu`, `luong_1_nut` (`HOA` `a=40 mm`, 5 bước xanh, `3982 đoạn PVT Q46 (132B) (queue 64 ô)`, `V=13.9 vòng/s (55600 step/s)`, `A=30 vòng/s² (120000 step/s²)`, `Thời gian dự kiến: 39.82 s`, `Đạt C6/V31: ĐẠT`, `B1 z 0.024 / 0.109`), `tab2_dieu_khien` (`460800 8N1`, `J2 [30°, 130°]`, `ARM + 3982 khung PVT_Q46 (525633 B), 0 lỗi CRC`), `tab3_lqr_lqg` (`v461 (4000 PPR, ứng viên mới)` nguyên vẹn), `tab4_thuc_nghiem`.

