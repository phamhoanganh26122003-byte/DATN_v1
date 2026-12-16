# HƯỚNG DẪN SỬ DỤNG TOOL_TICH_HOP & QUY TRÌNH THỬ THẬT AN TOÀN

Tài liệu này hướng dẫn sử dụng **`TOOL_TICH_HOP`** (ghép chữ trong RAM — mặc định V42.5 đạt C6 34/34, giữ tùy chọn V42.4 gốc trong mục Nâng cao → kiểm tra khả thi & lập lịch `giao_dien` → mô phỏng & điều khiển bù đàn hồi LQR/LQG → phân tích log thực nghiệm) và **quy trình thử nghiệm trên robot thật theo từng bước an toàn**.

> **Lưu ý cảm biến & mô hình:**
> - Toàn bộ pipeline mới **CHỈ sử dụng encoder (KHÔNG dùng IMU)**. Mọi chỉ số rung được tính bằng PSD của sai lệch vận tốc khớp `e_v` trong dải 1–100 Hz (**"rung ước lượng từ encoder"**).
> - Kết quả mô phỏng offline (`chay_so_sanh_12_bai.py`, tab LQR/LQG) dựa trên **mô hình tuyến tính, tham số `k_nom`/khối lượng giả định**; cần đối chứng trên robot thật bằng telemetry trước khi dùng lâu dài.

---

## 1. Khởi chạy chương trình

### Mở giao diện đồ họa (4 tab)
Nhấp đúp hoặc chạy từ terminal:
```bat
E:\GitHub\DATN_v1\TOOL_TICH_HOP\CHAY_TOOL_TICH_HOP.cmd
```
Script tự đặt `OPENBLAS_NUM_THREADS=1`, `OMP_NUM_THREADS=1`, `MKL_NUM_THREADS=1` để tránh lỗi cấp phát bộ nhớ OpenBLAS trên Windows và chọn đúng môi trường Python phù hợp để chạy `app.py`.

Nếu cần chụp nhanh ảnh 4 tab ở chế độ giả lập (không mở COM):
```powershell
$env:OPENBLAS_NUM_THREADS="1"; $env:OMP_NUM_THREADS="1"; $env:MKL_NUM_THREADS="1"
E:\datn\.venv\Scripts\python.exe E:\GitHub\DATN_v1\TOOL_TICH_HOP\app.py --capture-screenshots E:\GitHub\DATN_v1\TOOL_TICH_HOP\ket_qua
```

### Tóm tắt 4 tab trên giao diện
1. **Tab 1 — Ghép chữ & Xem trước**: mặc định cố định **bật tỉ lệ chữ tiếng Việt (QĐ 31/2002)** với khổ giấy **FREE**, xử lý ảnh **V42.5** (đạt C6 34/34) và động học **DATN v461** (`a2=330, d1=134, d4=373, d6=258 mm`, `q2 ∈ [30°, 130°]`, tâm giấy mặc định `(400, 0, 0) mm`; vượt tầm với sẽ cảnh báo đỏ + gợi ý `u_max` và số dòng, **không tự thu nhỏ**). Người dùng đặt **Chiều cao chữ (`a/o = 1u`, mm)**, **Chiều rộng chữ (hệ số ngang, trống = `1,0`)**, **Khoảng cách chữ (`0,3u`)**, **Khoảng cách từ (`1u`)**, **Khoảng cách dòng (`5u`)**, tâm/mặt giấy. Mọi dữ liệu nằm hoàn toàn trong RAM (`QuyDao`), không ghi Excel trung gian.
2. **Tab 2 — Điều khiển & Khả thi**: mặc định dùng nguồn **`v461` (4000 xung/vòng)** và bộ lập lịch **`Viết nhanh nhất — PVT Q46 an toàn (mặc định)`** (lệnh **`PVT_Q46` 0x2A, khung 132 B, hàng đợi `QUEUE_CAP = 64`**, truyền theo giới hạn an toàn động cơ NEMA23 45V từng khớp `V=(4.5, 11.7, 13.9, 11.9, 11.7, 1.5) vòng/s`, `A=(6, 25, 30, 30, 29, 4) vòng/s²`, **kẹp gia tốc & độ vồng Hermite chặt ở PC** + kiểm oracle C `v461_oracle.dll` và `|dZ_s| <= 0,020` / `|dXY_s| <= 0,050 mm`). Lựa chọn thứ 2 **`Êm hơn — PVT Q46 S-curve an toàn`** giảm giật cơ khí; lựa chọn **`MOVE an toàn`** xuất lệnh MOVE 36 B kẹp đúng trần `50 000 STEP/s / 20 000 STEP/s²` (`= 5 rps²` ở 4000 ppr); vẫn giữ `fit_timing`, `excel_cycle` và nguồn `datn_v1` (`400 ppr, d6=136`) trong mục **Nâng cao** để đối chiếu. UART mặc định **`460800 8N1`** (hỗ trợ `460800 / 921600 / 2000000`), mặc định mở ở **chế độ GIẢ LẬP (không mở cổng COM)**, `mode = 0 (KHONG)`, `ap_dung = 0`, `bu_truoc = TẮT`.
3. **Tab 3 — LQR / LQG & Bù trước**: chạy mô phỏng 3 chế độ `KHONG`, `LQR (v2)`, `LQG_v2_fw(tau=0)` (có/không `bu_truoc`) trên chính quỹ đạo đã lập lịch, hiển thị `TCP_load` và `TCP_enc`.
4. **Tab 4 — Thực nghiệm & So sánh**: nạp nhiều file `run_*.jsonl` (type 21 schema 1/2 hoặc type 20 cũ, không IMU) để đối chứng các lần chạy bằng cùng bộ chỉ số với mô phỏng.

---

## Tỉ lệ chữ tiếng Việt (QĐ 31/2002/QĐ-BGDĐT)

- **Mặc định cố định trên giao diện**: chiều cao chữ nhập trên tool là `1 u` (= chiều cao nhóm `a, ă, â, c, e, ê, i, m, n, o, ô, ơ, u, ư, v, x`). Các chữ còn lại tự nhân theo bảng `TOOL_TICH_HOP/configs/ti_le_chu_viet.json`:
  - `r, s`: `1,25 u` | `t`: `1,5 u` | `d, đ`: `2 u` | `p, q`: `2 u` (trên `1 u`, xuống `1 u`).
  - `b, h, k, l`: cao theo tham số `he_so_chu_cao_u` trong JSON (mặc định **`2,5 u`**; có thể chỉnh thành `2,17 u` trong JSON nếu cần).
  - `g, y`: tổng cao `he_so_chu_cao_u` (trên `1 u`, xuống `he_so_chu_cao_u - 1 u`, mặc định xuống `1,5 u`).
  - Dấu thanh: đặt trong ô `0,5 u × 0,5 u` (dấu nặng `≤ 0,22 u`).
- **Lưới ô li & đồ thị**: 1 ô li = `0,5 u`, vẽ đường kẻ chân `0 (chân)`, dòng `1u`, đường `he_so_chu_cao_u` (mặc định `2,5u`) trên đồ thị Tab 1.
- **Chiều rộng chữ & khoảng cách**:
  - `Chiều rộng chữ` để trống = `1,0` (co giãn **đồng dạng** XY, giữ nguyên độ sâu Z, RPY và thứ tự/chiều nét). Đặt giá trị khác `1,0` sẽ co giãn riêng trục **X trong mặt giấy** (không đồng dạng) và vẫn giữ nguyên Z, RPY, thứ tự/chiều nét, qua kiểm tra IK.
  - `Khoảng cách chữ`, `Khoảng cách từ`, `Khoảng cách dòng` để trống sẽ tự tính lần lượt là **`0,3 u`**, **`1 u`**, **`5 u`**.
- **Khổ giấy mặc định `FREE`**: không ép thu nhỏ theo A4/A3; kiểm tra tầm với robot + IK `dh_nghich.py`, nếu vượt sẽ tô đỏ cảnh báo và gợi ý `u_max` cùng số dòng.
- *(Ghi chú kỹ thuật CLI/test)*: mặc định xử lý ảnh là **`V42.5`** (đạt C6 `34/34`); khi cần đối chiếu các mốc cũ có thể chọn `V42.4` trong mục **Nâng cao** trên giao diện, truyền `cfg={"phien_ban_xu_ly_anh": "V42.4"}` / `cfg={"ti_le_chu_viet": False}` hoặc đặt biến môi trường `TOOL_TICH_HOP_XLA_VERSION=V42.4`, `TOOL_TICH_HOP_TI_LE_CHU_VIET=0`.

---

## 2. Các công cụ dòng lệnh (CLI)

### Chạy đối chứng 12 bài chuẩn (offline sau lập lịch)
```powershell
$env:OPENBLAS_NUM_THREADS="1"; $env:OMP_NUM_THREADS="1"; $env:MKL_NUM_THREADS="1"
E:\datn\.venv\Scripts\python.exe E:\GitHub\DATN_v1\TOOL_TICH_HOP\scripts\chay_so_sanh_12_bai.py
```
Kết quả xuất tại `TOOL_TICH_HOP/results/`:
- `A3_so_sanh_12_bai.csv`: bảng 12 bài × 6 cấu hình (`KHONG`, `LQR v2`, `LQG_v2_fw(tau=0)`, có/không bù trước).
- `A3_so_sanh_12_bai_chi_tiet.csv`: bảng 72 dòng đầy đủ chỉ số từng khớp J1..J6 (từ `tich_hop/so_sanh.py`).
- `A3_so_sanh_12_bai.png` & `A3_vao_ra_B12.png`: biểu đồ tổng hợp và tín hiệu vào/ra theo từng khớp.

### Dùng `tich_hop/so_sanh.py` trực tiếp từ Python
```python
from tich_hop.so_sanh import doc_log_jsonl, tu_mo_phong, bang_so_sanh, ve_vao_ra_theo_khop

lan_1 = doc_log_jsonl("run_mode0_khong.jsonl", nhan="Thật MODE 0 (KHONG)")
lan_2 = doc_log_jsonl("run_mode2_ap1.jsonl", nhan="Thật MODE 2 (LQG ap_dung=1)")
df = bang_so_sanh([lan_1, lan_2], xuat_csv="so_sanh_thuc_nghiem.csv")
ve_vao_ra_theo_khop([lan_1, lan_2], "vao_ra_thuc_nghiem.png")
```

### Đọc bảng chỉ số thống nhất (mô phỏng & log thật dùng chung)
- **`TCP_enc_RMS_mm`, `TCP_enc_max_mm`**: sai số đầu bút tính qua động học thuận `dh_thuan` từ góc **encoder đo được (`q_enc`)** so với `q_ref` trong lúc bút xuống (có ở cả mô phỏng và log thật).
- **`TCP_load_RMS_mm`, `TCP_load_max_mm`**: sai số đầu bút của **tải đàn hồi mô phỏng (`q_load_sim`)** so với `q_ref` (chỉ có trong mô phỏng vì robot thật chưa có cảm biến phía tải; giá trị phản ánh mô hình tuyến tính, tham số `k_nom`/khối lượng giả định).
- **`e_q_RMS_*`, `e_q_max_*` [mrad]** và **`e_v_RMS_*`, `e_v_max_*` [rad/s]**: sai lệch vị trí/vận tốc khớp theo encoder.
- **`u_RMS_*`, `u_max_*` [mrad]** và **`xung_bu_s_*` [STEP/s]**: biên độ lệnh bù điều khiển và tần suất nhảy xung bù gửi xuống motor.
- **`rung_enc_peak_hz_*`, `rung_enc_band_rms_*`**: **"rung ước lượng từ encoder"** từ PSD của `e_v` trong dải **1–100 Hz** (thay thế hoàn toàn IMU).

---

## 3. QUY TRÌNH THỬ THẬT AN TOÀN TỪNG BƯỚC (CHO NGƯỜI DÙNG)

> **CẢNH BÁO AN TOÀN CỐT LÕI:**
> - **Mọi giới hạn an toàn giữ nguyên**: không vượt giới hạn hành trình khớp `Q_MIN_DO`/`Q_MAX_DO` (`q2 ∈ [30°, 130°]` ở `v461`), giới hạn an toàn động cơ NEMA23 45V (`V=(4.5, 11.7, 13.9, 11.9, 11.7, 1.5) rps`, `A=(6, 25, 30, 30, 29, 4) rps²` @ `4000` xung/vòng — không dùng `125/50`), trần MOVE firmware (`50 000` STEP/s, `20 000` STEP/s²), kẹp gia tốc PVT ở PC, giới hạn bù firmware (`U_LIMIT`, `DU_LIMIT`), và không tắt kiểm tra `preflight_check_batch` / oracle C.
> - Luôn giữ nút **E-Stop** trong tầm tay và bảo đảm vùng quét robot hoàn toàn trống trước khi cấp nguồn driver.
> - Tuyệt đối **KHÔNG** hạ bút viết xuống giấy khi chưa hoàn tất chạy khô an toàn ở các bước dưới.

### Bước 0 — Chuẩn bị cơ khí & phần mềm
1. Kiểm tra nguồn driver, dây encoder 6 trục, cáp USB-UART tới STM32.
2. Nâng bề mặt hoặc cấu hình/gá bút cao khỏi mặt bàn (**chế độ chạy khô, bút nhấc cao**) để đầu bút không chạm bàn ngay cả ở điểm Z thấp nhất của quỹ đạo.
3. Chọn bài thử ngắn trước (ví dụ chữ đơn `"A"` hoặc `"C"`, cỡ 40 mm).

### Bước 1 — Người dùng tự nạp firmware v462 (có Verify)
1. Kiểm tra mã nguồn firmware tích hợp mới tại `TOOL_TICH_HOP/firmware/` đã build sạch bằng `tools/build_integrated.py`:
   - `ENCODER_v2.elf` (khuyến nghị, dùng bộ quan sát/gain `lqg_gains_v2.h` đã qua rà soát C4 đợt 2) hoặc `ENCODER.elf`.
2. **Người dùng tự mở STM32CubeProgrammer** (công cụ AI không tự nạp/không mở COM), chọn file `.elf` hoặc `.bin` của **firmware v462 schema 2 không IMU**, tích chọn **Verify after programming**, sau đó nạp và reset MCU.

### Bước 2 — Kết nối & kiểm tra `APP_VERSION = 462`
1. Mở `CHAY_TOOL_TICH_HOP.cmd`.
2. Ở Tab 2 (**Điều khiển**), chuyển từ *Giả lập* sang *COM thật*, chọn đúng cổng COM và tốc độ baud **460800** (`8N1`).
3. Bấm kết nối và kiểm tra phản hồi thiết bị:
   - Phải đọc được **`APP_VERSION = 462`** (ngắt ngay nếu phiên bản khác 462).
   - Xác nhận gói telemetry là **type 21, schema 2** (chỉ có `q_ref`, `q_enc`, `v_enc`, `v_ref`, `u`, `xung_bu`; không IMU).
   - Bảo đảm trạng thái ban đầu là `mode = 0 (KHONG)`, `ap_dung = 0`, `bu_truoc = TẮT`.

### Bước 3 — Chạy khô (bút nhấc cao) ở `mode = 0 (KHONG)`
1. Tạo quỹ đạo chữ ngắn (`"C"` hoặc `"A"`), chạy **Kiểm tra khả thi** (`preflight_ok = True`).
2. Giữ nguyên `mode = 0 (KHONG)`, `ap_dung = 0`, `bu_truoc = TẮT`.
3. Cho robot chạy khô toàn bộ quỹ đạo và lưu log `run_buoc3_mode0.jsonl`.
4. Kiểm tra bằng mắt + log: chuyển động êm, không rung giật bất thường, không có cảnh báo `sample_dropped` hay bão hòa bước.

### Bước 4 — Chạy khô ở `mode = 1 (LQR)` và `mode = 2 (LQG)` với `ap_dung = 0` (chỉ quan sát)
1. Đặt **`ap_dung = 0`** (firmware vẫn tính `u` nội bộ và ghi ra telemetry để quan sát nhưng **KHÔNG cộng xung bù vào motor**).
2. Lần lượt chạy khô quỹ đạo ngắn ở `mode = 1 (LQR)` → lưu `run_buoc4_mode1_ap0.jsonl`, rồi `mode = 2 (LQG)` → lưu `run_buoc4_mode2_ap0.jsonl`.
3. Mở `so_sanh.py` (hoặc Tab 4) so sánh với Bước 3 và kiểm tra **BẮT BUỘC** các điều kiện sau trước khi sang Bước 5:
   - **Tương quan encoder đúng**: dấu `q_enc` và `v_enc` khớp chiều `q_ref` và `v_ref` trên đủ cả 6 khớp J1..J6 (không bị ngược dấu `ENC_SIGN`, không trễ bất thường).
   - **Tín hiệu quan sát `u` hợp lý**: không dao động tự kích, không chạm ngưỡng bão hòa liên tục (`quantization_saturated` thấp/không tăng bất thường).
   - **Chu kỳ ngắt an toàn**: `isr_max_cycles` nằm trong ngưỡng an toàn của timer và `sample_dropped = False`.
   - Nếu bất kỳ dấu hiệu nào bất thường → **DỪNG NGAY**, không bật `ap_dung = 1`, kiểm tra lại `ENC_SIGN`, tỷ lệ step hoặc wiring encoder.

### Bước 5 — Bật `ap_dung = 1` (vẫn chạy khô bút nhấc cao trước)
1. **Chỉ khi Bước 4 đạt mọi tiêu chí** mới bật **`ap_dung = 1`** trên `mode = 1 (LQR)` trước, chạy khô bài ngắn, lưu `run_buoc5_mode1_ap1.jsonl`.
2. Theo dõi tức thời bằng `so_sanh.py`: `e_q`, `e_v`, `TCP_enc_RMS_mm` và `PSD(e_v)` phải không xấu hơn `mode = 0`, lượng `xung_bu/s` ở mức hợp lý và êm.
3. Tiếp tục thử `mode = 2 (LQG)` với `ap_dung = 1`, chạy khô bài ngắn, lưu `run_buoc5_mode2_ap1.jsonl` và đối chứng tương tự.
4. Sau khi cả 2 chế độ đều ổn định khi chạy khô mới được hạ bút chạm giấy thử nét thực tế trên mẫu ngắn.

### Bước 6 — Bật tùy chọn `bu_truoc` (Bù trước biến dạng)
1. **Chỉ bật `bu_truoc` sau khi Bước 5 đã ổn định hoàn toàn**.
2. Kiểm tra lại khả thi sau khi bật `bu_truoc` để bảo đảm góc `q_cmd` sau bù trước không chạm giới hạn hành trình khớp `Q_MIN_DO`/`Q_MAX_DO` và `Vmax`/`Amax`.
3. Chạy lại từ **chạy khô bút nhấc cao** với `mode = 0 + bu_truoc`, sau đó `mode = 1/2 + bu_truoc`, lưu log và đối chứng với Bước 3 & Bước 5.
4. Vì `bu_truoc` dùng `k_nom` và ma trận khối lượng giả định trong mô hình tuyến tính, nếu thấy sai số encoder hoặc độ rung tăng trên thực tế thì tắt `bu_truoc` và cập nhật lại thông số nhận dạng thực nghiệm trước khi dùng tiếp.

---

## 4. Khắc phục sự cố thường gặp
- **Lỗi `OpenBLAS error: Memory allocation still failed`**: luôn dùng `CHAY_TOOL_TICH_HOP.cmd` hoặc đặt `OPENBLAS_NUM_THREADS=1`, `OMP_NUM_THREADS=1`, `MKL_NUM_THREADS=1`.
- **Không mở được COM thật**: kiểm tra xem đã chạy bằng Python có `pyserial` (như `E:\datn\.venv\Scripts\python.exe`) và kiểm tra Device Manager xem đúng cổng COM, baud `460800`.
- **Lập lịch `fit_timing` báo vượt 100.000 mẫu**: với bài rất dài ở `Amax` thấp (`4000` STEP/s²), hãy tăng `dt_s` (ví dụ `0.03`–`0.05` s), chia bài nhiều phần, hoặc tăng `Amax` lên trong trần firmware (`<= 20000` STEP/s² = `50` vòng/s²) nếu phần cứng driver cho phép.
