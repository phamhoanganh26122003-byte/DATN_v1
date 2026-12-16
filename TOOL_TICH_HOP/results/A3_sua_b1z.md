# BÁO CÁO CHẨN ĐOÁN & SỬA TẬN GỐC `B1 Z > 1,60 mm` + KIỂM ĐẦU-CUỐI + EXCEL `_nhanh` (`LENH 12`)

- **Ngày thực hiện**: `16/12/2026`
- **Phạm vi**: Chẩn đoán & sửa tận gốc `B1 Z > 1,60 mm` trên `B2, B3, B8, B10` ở `V42.5` + tỉ lệ chữ Việt QĐ 31/2002 (không nới ngưỡng), kiểm lại `34` ký tự C6 + `5` dấu thanh + `15` bài, kiểm đầu-cuối (E2E) trên giao diện mặc định (`Viết nhanh nhất`), bổ sung tùy chọn xuất cột `t` Excel theo bộ lập lịch và tạo bộ Excel cỡ `60 mm` bản `_nhanh`.

---

## 1. Chẩn đoán gốc `B1 Z > 1,60 mm` ở `B2`, `B3`, `B8`, `B10`

### 1.1. Khoanh vùng chính xác ký tự, nút và dạng lỗi
Truy vết tọa độ `worst_z`, `worst_xy`, `worst_axis` trong `evaluate_b1_spline_accuracy` đối chiếu ngược về từng bản ghi ký tự (`char_records`) và bảng `d1`:

| Bài | Chuỗi | `u` (mm) | `B1 Z` cũ (mm) | `B1 XY` cũ (mm) | `B1 trục` cũ (°) | Ký tự / nút gây lỗi (`scale`) | Hiện tượng vật lý tại góc lỗi |
|---|---|---:|---:|---:|---:|---|---|
| `B2` | `ĐÔ VUI AN CƠM XIN` | 28.0 | **1.9243** | 2.3472 | 22.830 | `U` (`scale=0,666`, `idx=350`) | Quay đầu `142°/164°`, `d1_step_mm=2,0 mm` tái duyệt cắt qua cụm nút trộn `0,5–0,8 mm` và nhảy Roll `15,8°` trong `1,5 mm` |
| `B3` | `C UB Ă XODT ĐNÔĐƯ` | 31.0 | **2.1452** | 1.4320 | 18.261 | `X` (`scale=0,732`, `idx=505`) | Quay đầu `162°`, vùng `z = -1,00 mm` phẳng nhưng nhảy Roll `-180,2° -> -160,9°` (`19,3°`) trong `ds=1,10 mm` làm spline bậc 5 kéo TCP lệch Z thành `-3,15 mm` |
| `B8` | `QUÊ HƯƠNG` | 40.0 | **1.7943** | 1.3862 | 16.163 | `Ơ` (`scale=0,901`, `idx=635`) | Quay đầu `146°`, bước vi phân `ds=0,11 mm` đi kèm nhảy Roll `-145,2° -> -157,9°` (`12,7°`) khi tái lấy mẫu `d1_step_mm=2,0 mm` |
| `B10` | `TIẾNG VIỆT` | 35.0 | **3.9759** | 3.0268 | 12.517 | `Ê` trong `Ế` (`scale=0,834`, `idx=205`) | Quay đầu `171°`, bước `ds=0,16 mm` kèm nhảy Roll `10,7°` và đổi sâu `dz=+1,62 mm` |

### 1.2. So sánh với bộ Excel cỡ `60` (`34/34` đạt `≤ 1,47 mm`) & Phụ thuộc cỡ chữ
- **Khẳng định gốc**: Lỗi nằm ở **khâu ghép chữ + tái lấy mẫu `d1` khi co giãn cỡ chữ**, KHÔNG phải lỗi hình học ký tự gốc:
  1. **Lệch cấu hình `d1_step_mm` khi đánh giá `B1` (`dieu_khien.py:tao_quy_dao_kem_hien_thi`)**: Cả 4 chữ gây lỗi (`U`, `X`, `Ơ`, `Ê`) thuộc đúng nhóm 6 chữ `{D, Ê, Ơ, S, U, X}` sử dụng **nút trộn (`d1_step_mm = 0,0`, `mixed_d1_used = True`)** trong `V42.5` (nếu viết đơn lẻ với cấu hình đúng `d1_step=0,0`, cả 34 ký tự ở cỡ 60 đều đạt `≤ 1,4718 mm`). Tuy nhiên `tao_quy_dao_kem_hien_thi` chưa truyền `d1_step_mm = 0,0` vào `real_preview`/`real_b1`, khiến `d1_preview` mặc định lấy `step = 2,0 mm`, duyệt lại hình cầu `2 mm` lên các nút trộn đã co `XY` (trong khi giữ nguyên chiều sâu ép bút `Z` và góc bút `RPY`), làm spline khớp bậc 5 `v2_1` dao động mạnh.
  2. **Thử nghiệm đơn ký tự theo cỡ (`u = 20 / u_bài / 40 / 60 mm`)**: Ở `step = 2,0 mm`, `U` đạt `0,385 mm` tại `60 mm` nhưng vọt lên **`6,475 mm`** tại `28 mm`; `X` đạt `0,552 mm` tại `60 mm` nhưng lên **`1,993 mm`** tại `31 mm`; `Ế` đạt `0,695 mm` tại `60 mm` nhưng lên **`4,029 mm`** tại `20 mm`. Ở `step = 0,0 mm` trên chính các ký tự đơn lẻ đó thì tất cả các cỡ đều `≤ 1,4766 mm`.
  3. **Khoảng bước thô khi ghép nhiều cỡ (`H`, `M`, `DAU_NANG`) ngay cả ở `step = 0,0`**: Khi ép `d1_step_mm = 0,0` lên chuỗi cũ chưa chia mịn nút, `B2` vẫn còn `1,7970 mm` (tại nút `M` nhảy `drpy = 14,7°`), `B8` còn `2,0647 mm` (chữ `H` phóng `2,5×` làm khoảng cách nút giãn tới `ds = 7,49 mm`), và `B10` còn `1,9892 mm` (do `lay_dau_thanh_chuan` từng chốt `DAU_NANG` tối đa `n_pd_keep = 4` điểm với bước `ds = 7,54 mm`).
  4. **Trần `30.000` đoạn trong `robot_curve`**: `B5, B6, B7` (`15` chữ) trước đây chạm trần `30.000` đoạn đơn khối của `v2_1` nên không đánh giá được `B1` spline.

---

## 2. Sửa tận gốc (không nới ngưỡng) & Đối chiếu TRƯỚC / SAU (`results/A3_sua_b1z.csv`)

### 2.1. Các sửa đổi kỹ thuật đã thực hiện
1. **`TOOL_TICH_HOP/tich_hop/ti_le_chu_viet.py`** (`_GLYPH_CACHE_VERSION = "TL31_V3"`, chỉ áp dụng cho `V42.5`, giữ nguyên `V42.4` và không sửa firmware/ngưỡng):
   - Bổ sung `_lam_min_nut_cung_an_toan(...)`: **chia mịn tuyến tính thuần túy dọc đúng các đoạn thẳng đa giác nút gốc** khi bước `ds`, `|dZ|` hoặc `|dRPY|` lớn (gần/trên mặt giấy `|dRPY| <= 4,0°`, `|dZ| <= 0,6 mm`, và `ds <= 0,7 mm` cho nhóm cao `2,5u`, `<= 1,0 mm` cho `>= 1,5u`, `<= 1,2 mm` cho `1u`; trên không `ds <= 4,0 mm`, `|dRPY| <= 10,0°`). Phương pháp bảo toàn 100% hình học XY/Z, góc RPY và thứ tự/chiều nét (`Procrustes <= 1,3e-5 mm`, `dZ = 0`, `dRPY = 0`, `B3x` không đổi).
   - Bỏ nút nghẽn `n_pd_keep = 4` ở `DAU_NANG` trong `lay_dau_thanh_chuan` (tăng lên `24` kết hợp `_lam_min_nut_cung_an_toan`) và kiểm soát mật độ nút cầu nối trên không trong `_cau_noi_nhac_but`.
2. **`TOOL_TICH_HOP/tich_hop/dieu_khien.py` & `tich_hop/xuat_excel.py`**:
   - Khi kiểm toán `B1` dưới `V42.5` + tỉ lệ chữ (`tao_quy_dao_kem_hien_thi`, `_measure_scaled_b1`), truyền `d1_step_mm = 0,0` (giữ nguyên bộ nút mịn đồng dạng của từng chữ) và nâng `firmware_max_segments = 300000` để đánh giá đủ cả `B5, B6, B7`.

### 2.2. Đối chiếu `34` ký tự C6 + `5` dấu thanh độc lập (`V42.5`, TOPP `viet_nhanh_nhat`)
- **34/34 ký tự C6** (`A..Y, Ă, Â, Đ, Ê, Ô, Ơ, Ư, Á, À, Ả, Ã, Ạ` ở `40 mm`): **34/34 ĐẠT mọi cổng** — `B1 Z` sau sửa đạt **`0,0421–0,1644 mm`** (giảm mạnh từ `0,4158–1,4718 mm`, thấp hơn ngưỡng `1,60 mm` trên `9,7×`), `B1 XY <= 0,2426 mm`, `B3x <= 0,825°`, `dung_2c = False`, `IK_OK`, `MOVE 0 lỗi` (cả Python và `move_oracle.dll`), sai số cung `s` đạt `|dZ_s| <= 0,016987 mm <= 0,020`, `|dXY_s| <= 0,043803 mm <= 0,050`.
- **5/5 dấu thanh độc lập ở cỡ `60 mm`** (`DAU_HOI`, `DAU_HUYEN`, `DAU_NANG`, `DAU_NGA`, `DAU_SAC`): **5/5 ĐẠT** — `B1 Z` đạt `0,0949–0,2620 mm`, `B1 XY <= 0,2348 mm`, `B3x = 0,000°`, `MOVE = 0 lỗi`.

### 2.3. Bảng đối chiếu TRƯỚC vs SAU cho `15` bài (`A`, `HOA`, `HOA QUẢ`, `B1..B12`)

| Bài | Chuỗi | `u` (mm) | Trước: `B1 Z` (mm) | Trước: `B1 XY` (mm) | Trước: `B1 trục` (°) | Trước: `Đạt C6` | Sau: `n` nút | Sau: `B1 Z` (mm) | Sau: `B1 XY` (mm) | Sau: `B1 trục` (°) | `B3x` (°) | `TOPP d2 / tổng` (s) | `MOVE` | FW Py/C | `dz_s / dxy_s` (mm) | Sau: Đạt |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| `A` | `A` | 40.0 | 0.4121 | 0.5201 | 2.818 | True | 270 | **0.0920** | 0.0760 | 0.347 | 0.002 | 9.44 / 11.10 | 1,110 | 0 / 0 | 0.0125 / 0.0345 | **ĐẠT** |
| `HOA` | `HOA` | 40.0 | 0.3897 | 0.5065 | 1.960 | True | 747 | **0.1088** | 0.1587 | 0.345 | 0.009 | 24.15 / 25.89 | 2,589 | 0 / 0 | 0.0159 / 0.0404 | **ĐẠT** |
| `HOA_QUA` | `HOA QUẢ` | 40.0 | 0.4582 | 0.6690 | 3.165 | True | 1,749 | **0.1000** | 0.1472 | 0.452 | 0.016 | 52.52 / 54.22 | 5,422 | 0 / 0 | 0.0163 / 0.0417 | **ĐẠT** |
| `B1` | `ABCDE GYIKL MNOPR` | 32.0 | 0.6892 | 0.6344 | 7.682 | True | 3,639 | **0.1285** | 0.1224 | 1.874 | 0.015 | 112.45 / 114.38 | 11,438 | 0 / 0 | 0.0155 / 0.0403 | **ĐẠT** |
| `B2` | `ĐÔ VUI AN CƠM XIN` | 28.0 | **1.9243** | 2.3472 | 22.830 | **False** | 3,216 | **0.1011** | 0.1667 | 4.925 | 0.825 | 108.75 / 110.41 | 11,041 | 0 / 0 | 0.0164 / 0.0366 | **ĐẠT** |
| `B3` | `C UB Ă XODT ĐNÔĐƯ` | 31.0 | **2.1452** | 1.4320 | 18.261 | **False** | 3,459 | **0.1612** | 0.1892 | 1.870 | 0.015 | 116.12 / 117.79 | 11,779 | 0 / 0 | 0.0167 / 0.0388 | **ĐẠT** |
| `B4` | `MAÔS KVĂĐ P TD Ư` | 38.0 | 1.0602 | 0.9786 | 5.478 | True | 3,300 | **0.1491** | 0.2301 | 1.869 | 0.006 | 115.21 / 117.08 | 11,708 | 0 / 0 | 0.0157 / 0.0431 | **ĐẠT** |
| `B5` | `ƯƠĂÂĐ ƯƠĂÂĐ ƯƠĂÂĐ` | 31.0 | 1.2567* | - | - | *(thiếu)* | 4,792 | **0.1373** | 0.1905 | 7.453 | 0.825 | 167.81 / 169.69 | 16,969 | 0 / 0 | 0.0166 / 0.0422 | **ĐẠT** |
| `B6` | `ƯƠĂÂĐ ƯƠĂÂĐ ƯƠĂÂĐ` | 25.0 | 1.2567* | - | - | *(thiếu)* | 4,748 | **0.1230** | 0.1529 | 10.066 | 0.825 | 163.05 / 164.79 | 16,479 | 0 / 0 | 0.0169 / 0.0398 | **ĐẠT** |
| `B7` | `ƯƠĂÂĐ ƯƠĂÂĐ ƯƠĂÂĐ` | 31.0 | 1.2567* | - | - | *(thiếu)* | 4,792 | **0.1373** | 0.1905 | 7.453 | 0.825 | 167.81 / 169.69 | 16,969 | 0 / 0 | 0.0166 / 0.0422 | **ĐẠT** |
| `B8` | `QUÊ HƯƠNG` | 40.0 | **1.7943** | 1.3862 | 16.163 | **False** | 2,243 | **0.1089** | 0.1517 | 4.924 | 0.825 | 73.30 / 74.85 | 7,485 | 0 / 0 | 0.0167 / 0.0415 | **ĐẠT** |
| `B9` | `HỌC HỎI` | 40.0 | 0.4337 | 0.5117 | 0.885 | True | 1,664 | **0.0986** | 0.1474 | 0.379 | 0.009 | 49.17 / 50.80 | 5,080 | 0 / 0 | 0.0142 / 0.0411 | **ĐẠT** |
| `B10` | `TIẾNG VIỆT` | 35.0 | **3.9759** | 3.0268 | 12.517 | **False** | 2,470 | **0.1056** | 0.1477 | 2.447 | 0.084 | 75.03 / 76.64 | 7,664 | 0 / 0 | 0.0160 / 0.0413 | **ĐẠT** |
| `B11` | `ĐẸP NGÃ VÀ` | 33.0 | 0.4749 | 0.5586 | 1.997 | True | 2,745 | **0.1049** | 0.2005 | 0.505 | 0.016 | 83.48 / 85.17 | 8,517 | 0 / 0 | 0.0168 / 0.0334 | **ĐẠT** |
| `B12` | `HOA QUẢ` | 40.0 | 0.4582 | 0.6690 | 3.165 | True | 1,749 | **0.1000** | 0.1472 | 0.452 | 0.016 | 52.52 / 54.22 | 5,422 | 0 / 0 | 0.0163 / 0.0417 | **ĐẠT** |

*\*Ghi chú: `B5/B6/B7` trước đây dùng giá trị fallback `compose_b1_z` (`1,2567 mm`) do chạm trần `30.000` đoạn; nay đã đánh giá spline đầy đủ xuống còn `0,1230–0,1373 mm`.*

---

## 3. Kiểm đầu-cuối (E2E) trên giao diện mặc định (`results/A3_lenh12_e2e_gui.csv`)

Mở sạch `AppTichHop` (chế độ mặc định **`Viết nhanh nhất (TOPP — mặc định)`**, `V42.5`, `GIẢ LẬP=BẬT`, `bù trước=TẮT`), gọi tự động `on_chay_kiem_tra_day_du()` (`scripts/kiem_lenh12_e2e_gui.py`): **18/18 ca đạt đúng kỳ vọng**.

| Ca | Loại | Chuỗi / Tham số | Đèn Bước 1→4 | Bước lỗi | Dự kiến / MOVE | `B1 Z` (mm) | `Đạt C6/V31` | `TCP RMS` `KHÔNG / LQG` (mm) | Lý do & Cách sửa (với ca đỏ) |
|---|---|---|---:|---:|---:|---:|:---:|---|---|
| `A` | Chuẩn | `A` (`40`) | `ok, ok, ok, ok` | — | `11.10 s` / `1,110` | `0.0920` | ĐẠT | `0.4246 / 0.3603` | — |
| `HOA` | Chuẩn | `HOA` (`40`) | `ok, ok, ok, ok` | — | `25.89 s` / `2,589` | `0.1088` | ĐẠT | `0.5913 / 0.4333` | — |
| `HOA_QUA` | Chuẩn | `HOA QUẢ` (`40`) | `ok, ok, ok, ok` | — | `54.22 s` / `5,422` | `0.1000` | ĐẠT | `0.5377 / 0.4409` | — |
| `B1` | Chuẩn | `ABCDE GYIKL MNOPR` (`32`) | `ok, ok, ok, ok` | — | `114.38 s` / `11,438` | `0.1285` | ĐẠT | `0.6365 / 0.5691` | — |
| `B2` | Chuẩn | `ĐÔ VUI AN CƠM XIN` (`28`) | `ok, ok, ok, ok` | — | `110.41 s` / `11,041` | `0.1011` | ĐẠT | `0.5002 / 0.4563` | — |
| `B3` | Chuẩn | `C UB Ă XODT ĐNÔĐƯ` (`31`) | `ok, ok, ok, ok` | — | `117.79 s` / `11,779` | `0.1612` | ĐẠT | `0.5766 / 0.5218` | — |
| `B4` | Chuẩn | `MAÔS KVĂĐ P TD Ư` (`38`) | `ok, ok, ok, ok` | — | `117.08 s` / `11,708` | `0.1491` | ĐẠT | `0.7105 / 0.6505` | — |
| `B5` | Chuẩn | `ƯƠĂÂĐ ƯƠĂÂĐ ƯƠĂÂĐ` (`31`) | `ok, ok, ok, ok` | — | `169.69 s` / `16,969` | `0.1373` | ĐẠT | `0.6426 / 0.5959` | — |
| `B6` | Chuẩn | `ƯƠĂÂĐ ƯƠĂÂĐ ƯƠĂÂĐ` (`25`) | `ok, ok, ok, ok` | — | `164.79 s` / `16,479` | `0.1230` | ĐẠT | `0.5381 / 0.4943` | — |
| `B7` | Chuẩn | `ƯƠĂÂĐ ƯƠĂÂĐ ƯƠĂÂĐ` (`31`) | `ok, ok, ok, ok` | — | `169.69 s` / `16,969` | `0.1373` | ĐẠT | `0.6426 / 0.5959` | — |
| `B8` | Chuẩn | `QUÊ HƯƠNG` (`40`) | `ok, ok, ok, ok` | — | `74.85 s` / `7,485` | `0.1089` | ĐẠT | `0.6251 / 0.4848` | — |
| `B9` | Chuẩn | `HỌC HỎI` (`40`) | `ok, ok, ok, ok` | — | `50.80 s` / `5,080` | `0.0986` | ĐẠT | `0.5228 / 0.4152` | — |
| `B10` | Chuẩn | `TIẾNG VIỆT` (`35`) | `ok, ok, ok, ok` | — | `76.64 s` / `7,664` | `0.1056` | ĐẠT | `0.6361 / 0.5280` | — |
| `B11` | Chuẩn | `ĐẸP NGÃ VÀ` (`33`) | `ok, ok, ok, ok` | — | `85.17 s` / `8,517` | `0.1049` | ĐẠT | `0.6177 / 0.5046` | — |
| `B12` | Chuẩn | `HOA QUẢ` (`40`) | `ok, ok, ok, ok` | — | `54.22 s` / `5,422` | `0.1000` | ĐẠT | `0.5377 / 0.4409` | — |
| `ERR_RONG` | Lỗi chủ động | `""` (`40`) | `fail, idle, idle, idle` | `1` | — | — | — | — | `Chưa nhập chuỗi ký tự` + `Cách sửa: Nhập ít nhất 1 chữ cái tiếng Việt...` |
| `ERR_KY_TU_LA` | Lỗi chủ động | `"A@1"` (`40`) | `fail, idle, idle, idle` | `1` | — | — | — | — | `Ký tự chưa hỗ trợ: '@', '1'` + `Cách sửa: Chỉ dùng chữ cái tiếng Việt A..Y...` |
| `ERR_TAM_VOI` | Lỗi chủ động | `"HOA QUẢ"` (`120`, `x=620`) | `ok, fail, idle, idle` | `2` | — | — | — | — | `Vượt tầm với robot (tối đa 28,4 mm); IK lỗi 913 điểm` + `Cách sửa: Giảm Chiều cao chữ <= 28 mm hoặc đưa Tâm giấy về gần (400,0)...` |

*(Ngoài ra trong `tests/test_a3_giao_dien_nguoi_moi.py`, cổng từ chối `dat_c6_v31 == False` khi `B1 Z > 1,60 mm` cũng được khóa trực tiếp ở Bước 2 với lý do + `"Cách sửa:"`.)*

---

## 4. Tùy chọn cột `t` Excel theo bộ lập lịch & Bộ Excel cỡ 60 bản `_nhanh`

- **Tính năng mới (`tich_hop/xuat_excel.py` & `app.py`)**:
  - Thêm `gan_cot_t_theo_lap_lich()` ánh xạ đơn điệu thời gian pha viết của bộ lập lịch (`viet_nhanh_nhat`, `em_hon`, `fit_timing`, `excel_cycle`, `topp_thu_nghiem`) theo chiều dài cung khớp lên cột 7 (`t`) của `QuyDao` mà không làm thay đổi XYZ/RPY/chiều nét/thứ tự nét.
  - Trên Tab 1 (`Nâng cao`), thêm ô tick **`Xuất cột t Excel theo bộ lập lịch đang chọn`** (mặc định BẬT); cả xuất 1 chuỗi lẫn xuất cả bộ 34 ký tự đều gán cột `t` theo bộ lập lịch đang chọn và kiểm đọc ngược `<= 1e-6`.
- **Bộ Excel mới `file_excel_bang_chu_co60_nhanh.zip`** (`scripts/xuat_bo_excel_co60_nhanh.py`, giữ nguyên bản cũ `file_excel_bang_chu_co60.zip` và `E:\file_excel_bang_chu.zip`):
  - Kết quả kiểm từ `TOOL_TICH_HOP/ket_qua/bang_chu_excel_co60_nhanh/BAO_CAO_KIEM.csv` và `BAO_CAO_CAU_TRUC.txt`:
    - **`34/34` ký tự ĐẠT tất cả cổng**: `C6 B1 Z <= 0,2620 mm`, `B3x <= 0,825°`, `dung_2c = False`, `Procrustes <= 1,3e-5 mm`, `dZ = 0`, `dRPY = 0`, `IK_OK`, `khe_ho >= 0,3001u`, `fw_move_ok = True` (`0` lỗi MOVE), `dz_s <= 0,016814 mm`, `dxy_s <= 0,042799 mm`.
    - **Cấu trúc khớp tuyệt đối mẫu `E:\file_excel_bang_chu.zip`**: `names_match_sample = True`, `all_struct_ok = True` (sheet `QUY_DAO`, `7` cột `x,y,z,rx,ry,rz,t`, định dạng `0.000000`, `34` tên file trùng khớp), sai lệch đọc ngược `max_xyz <= 5,68e-14 mm`, `max_t <= 5,33e-15 s`.
    - **Tổng thời gian `34` file**: bản cỡ `60` cũ = **`889,06 s`** → bản `_nhanh` (`viet_nhanh_nhat`) = **`274,48 s`** (**nhanh hơn `3,24×`** toàn bộ; riêng `T`: `71,03 -> 6,43 s` `11,05×`, `DAU_NANG`: `16,89 -> 2,10 s` `8,04×`, `L`: `37,04 -> 4,74 s` `7,81×`, `K`: `63,59 -> 11,15 s` `5,70×`).
  - **Vị trí & SHA256 hai bản zip (`815.871 bytes`, trùng nhau tuyệt đối)**:
    - `TOOL_TICH_HOP/ket_qua/file_excel_bang_chu_co60_nhanh.zip`: `5cc808fe52259cff3f06d3ae3cbb63448d39eb3bedd4406fa43469f96b9a98ff`
    - `E:\file_excel_bang_chu_co60_nhanh.zip`: `5cc808fe52259cff3f06d3ae3cbb63448d39eb3bedd4406fa43469f96b9a98ff`

---

## 5. Kiểm thử, ảnh giao diện & Lệnh tái tạo

- **Chụp lại 5 ảnh giao diện (`exit code 0`)**:
  - `TOOL_TICH_HOP/ket_qua/A3_giao_dien_tab1_ghep_chu.png`
  - `TOOL_TICH_HOP/ket_qua/A3_giao_dien_luong_1_nut.png` (trên `'HOA'` 40 mm mặc định: `5` bước xanh, `747` nút, `2589 MOVE`, `25.9 s`, `B1 Z = 0.024 / 0.109 mm`, `B1 trục = 0.105 / 0.345°`, `Đạt C6/V31 = ĐẠT`, nút `Xuất Excel...` gắn nhãn xuất cột `t` theo `'viet_nhanh_nhat'`)
  - `TOOL_TICH_HOP/ket_qua/A3_giao_dien_tab2_dieu_khien.png`
  - `TOOL_TICH_HOP/ket_qua/A3_giao_dien_tab3_lqr_lqg.png`
  - `TOOL_TICH_HOP/ket_qua/A3_giao_dien_tab4_thuc_nghiem.png`
- **Toàn bộ `pytest` (`TOOL_TICH_HOP/results/A3_test_lenh12_AG.txt`)**:
  - Lần chạy toàn bộ 1 process: **`85 passed, 1 skipped, 71 subtests passed in 845.61s (0:14:05)`**, `0 failed`, `exit code 0` (duy nhất `test_ti_le_chu_dong_dang.py::TestTiLeChuDongDang::test_gui_mac_dinh_hoa_40_he_so_rong_va_topp` bị skip do Tcl/Tk khi khởi tạo nhiều cửa sổ `tk.Tk()` trong cùng 1 process Windows).
  - Chạy lại độc lập đúng test bị skip trên cùng mã không đổi: **`1 passed in 29.65s`**, `exit code 0` → đủ **86/86 test đạt, 0 failed**.
- **Lệnh tái tạo**:
  - Sửa & quét `34 + 5 + 15`: `E:\datn\.venv\Scripts\python.exe E:\GitHub\DATN_v1\TOOL_TICH_HOP\scripts\kiem_lenh12_sua_b1z.py`
  - Kiểm đầu-cuối giao diện `18/18`: `E:\datn\.venv\Scripts\python.exe E:\GitHub\DATN_v1\TOOL_TICH_HOP\scripts\kiem_lenh12_e2e_gui.py`
  - Xuất bộ Excel `co60_nhanh`: `E:\datn\.venv\Scripts\python.exe E:\GitHub\DATN_v1\TOOL_TICH_HOP\scripts\xuat_bo_excel_co60_nhanh.py`
  - Chụp ảnh UI: `E:\datn\.venv\Scripts\python.exe E:\GitHub\DATN_v1\TOOL_TICH_HOP\app.py --capture-a3-ui E:\GitHub\DATN_v1\TOOL_TICH_HOP\ket_qua`
  - Kiểm thử toàn bộ: `E:\datn\.venv\Scripts\python.exe -m pytest E:\GitHub\DATN_v1\TOOL_TICH_HOP\tests -v -rs --tb=short`

