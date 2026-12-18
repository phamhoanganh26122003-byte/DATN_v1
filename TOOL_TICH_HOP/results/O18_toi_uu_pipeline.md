# O18 — Tối ưu tốc độ 3 pipeline chính của tool (`LENH 18`)

## 1. Bảng thời gian trước / sau theo từng pipeline (`cProfile`)

| Luồng / phép đo | Trước (s) | Sau (s) | Hệ số tăng tốc | Ghi chú điểm nóng đã tối ưu |
|---|---:|---:|---:|---|
| **Luồng 1:** Ảnh/video → nét chữ (`_load_single_run_entry('A', use_disk_cache=False)`) | `75.443` | **`46.892`** | **`1.61x`** | LỆNH 18b: giữ `heapq` danh sách phẳng trong `_run_box` (khớp từng bit phá hòa với `78de504`, `0.000e+00 mm` trên 49/49 ca tươi); tối ưu `count_tiny_loops_exact`; lọc AABB trong `v42_noi_thang._collapse_loops`; cắt biên foreground trước `zhang_suen_thinning` |
| **Luồng 2a:** Chữ → quỹ đạo → lịch PVT (`HOA` 40 mm, gồm nạp DLL lần đầu ở baseline) | `35.099` | **`0.220`** | — *(DLL warm)* | Baseline gồm `34.863s` `_ctypes.LoadLibrary(v461_oracle.dll)` lần đầu |
| **Luồng 2b:** Chữ → quỹ đạo → lịch PVT (`B1` 32 mm, 17.706 đoạn) | `2.354` | **`1.158`** | **`2.03x`** | Vector hóa nhánh hình thang trong `lap_lich_khong_deu._giai_hinh_thang_topp` (`0.863s -> 0.107s`, **8.1x**); vector hóa kiểm chuỗi MOVE khi 0 lỗi & `chuyen_points_sang_move` trong `kiem_move_firmware.py` (`0.400s -> 0.057s`, **7.0x**) |
| **Luồng 2 (34 ký tự 60 mm → PVT Q46)** | `63.569` | **`1.530`** | **`41.55x`** | Kết hợp nạp DLL ấm + vector hóa `lap_lich_khong_deu` & `kiem_move_firmware` |
| **Luồng 2 (15 bài → PVT Q46)** | `14.940` | **`11.736`** | **`1.27x`** | Tính tuần tự 15 bài lớn (`B1..B12`) đã vector hóa bước kiểm MOVE/TOPP |
| **Luồng 3a:** Mô phỏng LQR/LQG 1 ca `HOA` (`bu_truoc=False`, `luu_lich_su=False`) | `0.381` | **`0.278`** | **`1.37x`** | Gọi 1 lần `scipy.signal.welch(..., axis=0)` cho cả 6 khớp; bỏ nhân ma trận 4×4 trong `tcp_batch_v461` |
| **Luồng 3b:** Mô phỏng LQR/LQG 1 ca `HOA` (`bu_truoc=True`, `luu_lich_su=False`) | `6.418` | **`0.491`** | **`13.07x`** | Vector hóa hoàn toàn động lực học `mg_batch(Q)` (bỏ 102.222 lần `np.cross`) + nội suy lô trong `bu_truoc_bien_dang` (`5.658s -> 0.093s`, **60.8x**); tối ưu `_quantize_hyst` (`0.316s -> 0.117s`) |
| **Luồng 3c:** Bộ điều khiển từng bước (`BoDieuKhien.step` × 20.000 mẫu) | `9.410` | **`1.644`** | **`5.72x`** | Kiểm tra biên `(6,) finite` rồi chạy `_step_fast_inplace` bảo toàn đúng thứ tự cộng `float32` C và `math.tanh` `float64->float32` |

## 2. Bằng chứng kết quả trùng (`<= 1e-9` và khớp từng byte PVT Q46)

Kiểm chứng trực tiếp giữa bản chụp trước tối ưu và bản chạy sau tối ưu trên toàn bộ **34 ký tự (60 mm, V42.5, v461)** và **15 bài (A, HOA, HOA_QUA, B1..B12)**:

- **34 ký tự chuẩn (`A..Ạ`):**
  - Sai lệch lớn nhất trên toàn bộ `QuyDao` (`t_s`, `xyz_mm`, `rpy_deg`, `q_deg`): **`0.0`** (`<= 1e-9`).
  - `but_xuong`: trùng khớp tuyệt đối `34/34` (`np.array_equal == True`).
  - Khung nhị phân **PVT Q46 (`dong_goi_khung_move`)**: lệch SHA-256 = **`0/34`** (khớp từng byte).
- **15 bài kiểm chuẩn (`BAI_15`):**
  - Sai lệch lớn nhất trên toàn bộ `QuyDao` (`t_s`, `xyz_mm`, `rpy_deg`, `q_deg`): **`0.0`** (`<= 1e-9`).
  - `but_xuong`: trùng khớp tuyệt đối `15/15` (`np.array_equal == True`).
  - Khung nhị phân **PVT Q46 (`dong_goi_khung_move`)**: lệch SHA-256 = **`0/15`** (khớp từng byte).
- **Mô phỏng LQR/LQG 3 chế độ (`KHONG / LQR / LQG`, cả `bu_truoc=False` và `bu_truoc=True` trên `HOA` 40 mm):**
  - Sai lệch lớn nhất trên toàn bộ các chỉ số (`TCP_RMS_mm`, `TCP_max_mm`, `e_q_RMS_rad`, `e_v_RMS_rad_s`, `e_v_psd_band_rms`, `u_RMS_rad`, `extra_STEP_per_s`): **`4.13e-14`** (`<< 1e-9`).
- **Luồng 1 chạy tươi không disk-cache (`use_disk_cache=False`, [`results/O18b_kiem_tuoi_luong1.csv`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/results/O18b_kiem_tuoi_luong1.csv) so với `git 78de504`):**
  - Toàn bộ **34 ký tự (60 mm) + 15 bài (`BAI_15`) = 49/49 ca**: `khop_so_diem = True`, `khop_but_xuong = True`, `max |ΔP| = 0.000e+00 mm`, `max |ΔRPY| = 0.000e+00 deg`, `max |Δt| = 0.000e+00 s` (trùng bit-for-bit).
- **Kiểm parity C/Python (`test_codex_host.py`, `test_codex_c4.py`, `test_claude_bu_truoc.py`, `test_a4_lqr_lqg_v461.py`, `test_a9_lenh17b.py`):** **37/37 passed trong `8.95 s`**.

## 3. Các file đã tối ưu (chỉ trong `TOOL_TICH_HOP/`, không sửa `nguon_v461/` hay `firmware_v461_lqg/`)

- [`xu_ly_anh_v425/core/v40_direct_ref.py`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/xu_ly_anh_v425/core/v40_direct_ref.py): `_run_box` dùng `heapq` danh sách phẳng (khớp thứ tự phá hòa gốc); tối ưu `count_tiny_loops_exact`.
- [`xu_ly_anh_v425/core/v42_noi_thang.py`](file:///E:/GitHub\DATN_v1\TOOL_TICH_HOP\xu_ly_anh_v425\core\v42_noi_thang.py): lọc AABB trước `_seg_x` trong `_collapse_loops`.
- [`xu_ly_anh_v425/core/ink_stroke_extractor.py`](file:///E:/GitHub\DATN_v1\TOOL_TICH_HOP\xu_ly_anh_v425\core\ink_stroke_extractor.py): cắt khung bao foreground trước `zhang_suen_thinning`.
- [`tich_hop/lap_lich_khong_deu.py`](file:///E:/GitHub\DATN_v1\TOOL_TICH_HOP\tich_hop\lap_lich_khong_deu.py): vector hóa `_giai_hinh_thang_topp`.
- [`tich_hop/kiem_move_firmware.py`](file:///E:/GitHub\DATN_v1\TOOL_TICH_HOP\tich_hop\kiem_move_firmware.py): nhánh kiểm tra NumPy nhanh khi 0 lỗi cho `kiem_tra_chuoi_move` + tối ưu `chuyen_points_sang_move`.
- [`tich_hop/lqg/mo_hinh.py`](file:///E:/GitHub\DATN_v1\TOOL_TICH_HOP\tich_hop\lqg\mo_hinh.py): `_cross3`, `_cross3_batch`, `mg_batch`, tối ưu `tcp_batch_v461`.
- [`tich_hop/lqg/bu_truoc.py`](file:///E:/GitHub\DATN_v1\TOOL_TICH_HOP\tich_hop\lqg\bu_truoc.py): gọi `mg_batch` + nội suy vector hóa toàn phần.
- [`tich_hop/lqg/mo_phong.py`](file:///E:/GitHub\DATN_v1\TOOL_TICH_HOP\tich_hop\lqg\mo_phong.py): `_psd_ev_metrics` gọi `welch(..., axis=0)` theo lô; tối ưu `_quantize_hyst`.
- [`tich_hop/lqg/bo_dieu_khien.py`](file:///E:/GitHub\DATN_v1\TOOL_TICH_HOP\tich_hop\lqg\bo_dieu_khien.py): `step()` chạy qua `_step_fast_inplace` khớp thứ tự `float32` và `tanh` của C.
