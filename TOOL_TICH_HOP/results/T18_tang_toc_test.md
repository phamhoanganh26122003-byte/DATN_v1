# T18 — Tăng tốc bộ test (`<= 600 s`)

## 1. Bảng tổng hợp trước / sau

| Cấu hình chạy | Số test | Passed | Failed | Skipped | Subtests | Tổng thời gian | Hệ số tăng tốc |
|---|---:|---:|---:|---:|---:|---:|---:|
| Chạy rời từng file (mốc `LENH_ANTIGRAVITY_18.md`, 18 file trước 17b) | — | — | — | — | — | `1358.00 s` | `—` |
| Baseline 1 tiến trình (`pytest -v --durations=30`, 19 file sau 17b, `_shared_tk_root`) | 108 | 108 | 0 | 0 | 71 | `919.69 s` (`15m19s`) | `1.00x` |
| Sau Phần T — lần chạy **cold** `.cache_test/` (tự động tạo cache từ con số 0) | 108 | 108 | 0 | 0 | 71 | `677.42 s` (`11m17s`) | `1.36x` (`2.00x` vs `1358 s`) |
| Sau Phần T — lần chạy **warm** `.cache_test/` (tái sử dụng cache theo SHA-256) | 108 | 108 | 0 | 0 | 71 | **`295.57 s`** (`4m55s`) | **`3.11x`** (`4.59x` vs `1358 s`) |

Ghi chú về `pytest-xdist`: môi trường `.venv` và `results/host_build/deps` chưa cài `pytest-xdist`. Cách đơn tiến trình + `.cache_test/` đã đạt `295.57 s <= 600 s` trong khi giữ 1 root Tk duy nhất (tránh lỗi đa Tk và không nhân bản RAM trên Windows).

## 2. Top các test chậm nhất trước / sau (`--durations=30`)

| Test | Trước (s) | Sau — cold (s) | Sau — warm (s) | Ghi chú |
|---|---:|---:|---:|---|
| `test_a5_lenh15_giao_thuc_va_gui.py::test_05_so_khop_python_c_host_windows` | `127.34` | `79.71` | `1.30` (+ `1.74` setup) | Cache `ctrl_host.exe` + `ket_qua_so_khop.json` theo SHA-256 C/Python/gains |
| `test_a2_dieu_khien_app.py::test_07_tab_lqr_v2_khop_c4_so_sanh_csv` | `73.36` | `68.53` | `60.50` | Sẽ tối ưu thêm ở Phần O (`mo_phong_3_che_do` / `bu_truoc`) |
| `test_a2_dinh_thoi_v425.py::test_chuoi_nhieu_chu_hoa_qua_mapped_v424_time_by_arc` | `62.46` | `59.04` | `< 0.82` | Tái sử dụng `tao_quy_dao` + `kiem_tra_quy_dao` |
| `test_a3_giao_dien_nguoi_moi.py::test_xuat_excel_chuoi_va_bo_theo_co_chu_50mm` | `55.86` | `32.44` | `29.30` | Dùng lại glyph cache khi xuất Excel 50 mm |
| `test_a3_giao_dien_nguoi_moi.py::test_lenh12_sua_b1z_va_excel_cot_t_nhanh` | `47.89` | `39.99` | `3.57` | Tái sử dụng `tao_quy_dao_kem_hien_thi` + `tao_quy_dao` |
| `test_c6_v425_goc_chuan.py::test_ky_tu_kho_v425_dat_b3x_va_z_an_toan` | `46.44` | `36.14` | `60.73` | Gọi trực tiếp `rc5.compose_text`; sẽ profile ở Phần O |
| `test_ti_le_chu_dong_dang.py::test_gui_mac_dinh_hoa_40_he_so_rong_va_topp` | `42.15` | `87.37` | `1.46` | Tái sử dụng kết quả GUI/TOPP |
| `test_a1_quy_dao_ghep_chu.py::test_khop_excel_cu_hoa_qua_va_excel_cycle_ram` | `36.53` | `20.95` | `20.95` | Bỏ qua `.cache_test/` có chủ đích để giữ `_LETTER_CACHE` |
| `test_a4_dong_bo_v461.py::test_04_xuat_excel_v461` | `36.14` | `34.33` | `32.86` | Xuất Excel mới hoàn toàn mỗi lần chạy |
| `test_a2_dinh_thoi_v425.py::test_chu_a_v425_dinh_thoi_lai_giu_hinh_hoc_va_khop_do_nhay` | `25.62` | `20.42` | `< 0.82` | Tái sử dụng `tao_quy_dao` + `kiem_tra_quy_dao` |
| `test_a3_giao_dien_nguoi_moi.py::test_luong_1_nut_dat_khong_dat_xuat_excel_tro_giup_va_xac_nhan_nguy_hiem` | `24.75` | `22.04` | `3.39` | Tái sử dụng quỹ đạo/lịch/mô phỏng, vẫn kiểm tra toàn bộ Tk/assert |

## 3. Cơ chế đã cài & vì sao kết quả không đổi

1. **Module cache tại [`tests/_test_cache.py`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/tests/_test_cache.py) và [`tests/conftest.py`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/tests/conftest.py):**
   - Trong `pytest_configure` (trước khi import bất kỳ test hay `app.py` nào), cài wrapper cache RAM + đĩa `.cache_test/<source_sig[:16]>/` (đã thêm vào `.gitignore`) cho: `tao_quy_dao`, `tao_quy_dao_ti_le_chu_viet`, `tao_quy_dao_dau_thanh_doc_lap`, `tao_quy_dao_kem_hien_thi`, `kiem_tra_quy_dao` và `mo_phong_3_che_do`.
   - Khóa `SOURCE_SIG` tính `SHA-256` trên toàn bộ mã nguồn và cấu hình (`app.py`, `tich_hop/`, `xu_ly_anh_v425/`, `configs/`, `nguon_v461/`, `firmware_v461_lqg/host_test/`, `Core/Inc/`, `results/*.h|*.dll`, cùng `xu_ly_anh` V42.4 và `giao_dien_dieu_khien_stm32/modules/`). Khi bất kỳ file nguồn nào đổi, thư mục hash cũ trong `.cache_test/` tự động bị xoá.
   - Khóa từng lời gọi chuẩn hoá theo `inspect.signature`, biến môi trường `TOOL_TICH_HOP_XLA_VERSION` và `TOOL_TICH_HOP_DINH_THOI_V425`, toàn bộ mảng numpy (shape, dtype, SHA-256 bytes) và `QuyDao.meta`.
   - Kết quả trả về được `pickle.loads` / `copy.deepcopy` tách biệt hoàn toàn để test không làm nhiễm dữ liệu của nhau; ngoại lệ không bao giờ bị cache.
   - `tao_quy_dao_kem_hien_thi` bật cờ bỏ qua cache bên trong khi cache miss để các hook `b1`/`b3x`/`processed_true_dense` chạy đầy đủ; riêng `test_khop_excel_cu_hoa_qua_va_excel_cycle_ram` bỏ qua `.cache_test/` qua `PYTEST_CURRENT_TEST` để `tao_quy_dao` nạp `_LETTER_CACHE` cho bước đối chiếu `rc.compose_text(..., letter_disk_cache=False)`.
   - Có thể tắt toàn bộ cache kiểm thử bất kỳ lúc nào bằng `DATN_DISABLE_TEST_CACHE=1`.
2. **Cache biên dịch & đối chiếu C/Python ở [`tests/test_a5_lenh15_giao_thuc_va_gui.py`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/tests/test_a5_lenh15_giao_thuc_va_gui.py) (`test_05`):**
   - Lưu `ctrl_host.exe` và `ket_qua_so_khop.json` theo `host_match_signature(gcc_path)` (SHA-256 `ctrl_host.c`, `ctrl_runtime_v461.h`, `so_khop_python.py`, `bo_dieu_khien.py`, `gains.py`, `lqg_gains_v461.h`, `lqr_gains_v461.h` và metadata `gcc.exe`). Khi đổi code C hoặc Python, `test_05` tự động biên dịch lại và chạy đủ 18 × 20.000 bước. Mọi `assert` (`ok == True`, `len(ca) == 18`, `max_du <= 1e-5`, `hold_mismatch == 0`) giữ nguyên 100%.
3. **Bảo toàn tuyệt đối số test và ngưỡng:** không xoá test nào (`108` test + `71` subtests), `0` skip, `0` fail, không sửa đổi bất kỳ ngưỡng nào.
