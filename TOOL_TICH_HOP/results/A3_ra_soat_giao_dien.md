# BÁO CÁO RÀ SOÁT GIAO DIỆN & CHUYỂN MẶC ĐỊNH XỬ LÝ ẢNH `V42.5` (`LENH 09`)

- **Ngày thực hiện**: `16/12/2026`
- **Phạm vi**: Chuyển mặc định `MAC_DINH_PHIEN_BAN_XLA = "V42.5"` (`X1`), luồng 1 nút + xuất Excel tổng quát (`X2`), rút gọn giao diện cơ bản + thu gọn Nâng cao + tooltip tiếng Việt + kiểm đầu vào + thanh trạng thái an toàn (`X3`), menu Trợ giúp + hộp thoại xác nhận nút nguy hiểm (`X4`), kiểm thử & chụp ảnh 4 tab (`X5`).
- **Tôn trọng vùng song song**: Giữ nguyên hoàn toàn 4 hàm Tab 3 LQR (`_build_tab_lqr_lqg`, `_draw_lqr_plots`, `on_mo_phong_3_che_do`, `_populate_sim_table`) do luồng khác chỉnh sửa; chỉ gọi `on_mo_phong_3_che_do()` từ Tab 1 và gắn tooltip bên ngoài qua `_attach_tab3_tooltips()`.

---

## 1. Kết quả X1 — Chuyển mặc định Xử lý ảnh sang `V42.5`

### 1.1. Căn cứ kỹ thuật & Cấu hình mặc định
- **Kết quả cổng C6 (34 ký tự)**:
  - Trên bộ kiểm C6 (`ket_qua/C6_K34_truoc_sau.csv` ở `40 mm` và `ket_qua/bang_chu_excel_co60/BAO_CAO_KIEM_V424_DOI_CHIEU.csv` ở `60 mm`), **`V42.4` trượt 18/29 chữ cái** (`B3x` từ `1,22°` đến `15,65°`, nhiều chữ chạm `2c`), trong khi **`V42.5` đạt `34/34` ký tự** (`B3x_max <= 0,825°`, `2c = False`, `B1_Z <= 1,528 mm`).
  - Vì vậy đã đặt **`MAC_DINH_PHIEN_BAN_XLA = "V42.5"`** trong `tich_hop/ghep_chu.py`, đồng bộ mặc định trong `tich_hop/ti_le_chu_viet.py`, `tich_hop/dieu_khien.py`, `app.py`, `HUONG_DAN.md`, `README.md`, và cập nhật kiểm mốc trong `tests/test_a2_dieu_khien_app.py`, `tests/test_a2_dinh_thoi_v425.py`, `tests/test_c6_v425_goc_chuan.py` (giữ nguyên `delta = 0,05` không nới).
  - Người dùng vẫn có thể chọn **`V42.4 (gốc — đối chiếu)`** trong mục **Nâng cao → Xử lý ảnh** trên Tab 1 hoặc truyền `cfg={"phien_ban_xu_ly_anh": "V42.4"}`.
- **Kiểm 12 bài C6 dưới `V42.5`** (`scripts/kiem_34_c6.py --mode bai12_v425`, chạy lại với `TOOL_TICH_HOP_TI_LE_CHU_VIET=0` cho tương thích thông số `h=0` của bài `B5`):
  - **12/12 bài ĐẠT** (`B1..B12`, khớp số liệu `ket_qua/C6_kiem_12_bai_V425.csv`): `B3x_max <= 0,221°` (`<= 1,0°`), `dung_2c = False` 12/12, `B1_Z_max <= 1,527 mm`, `max_tilt <= 45,00°`, `joint_min_margin >= 13,30°`, `IK_OK` 12/12.

### 1.2. Đối chiếu thời gian pha viết `d2` giữa `V42.4` và `V42.5` cho 34 chữ cái có dấu
Nguồn trích: `TOOL_TICH_HOP/results/A2_thoi_gian_34_ky_tu_V425_dinh_thoi_lai.csv` (`dt = 0,02 s`, `V_max = 50 vòng/s`, so cả hai mức gia tốc `A = 50` và `A = 10 vòng/s²`):

| STT | Ký tự | `d2` V42.4 @50/50 (s) | `d2` V42.5 @50/50 (s) | Tỷ số 50/50 | `d2` V42.4 @50/10 (s) | `d2` V42.5 @50/10 (s) | Tỷ số 50/10 |
|---:|:---:|---:|---:|---:|---:|---:|---:|
| 1 | `A` | 111.12 | 244.74 | 2.202× | 359.72 | 1013.44 | 2.817× |
| 2 | `Ă` | 287.62 | 239.84 | 0.834× | 905.34 | 1142.78 | 1.262× |
| 3 | `Â` | 93.30 | 102.64 | 1.100× | 389.50 | 406.84 | 1.045× |
| 4 | `B` | 49.72 | 49.72 | 1.000× | 276.62 | 276.62 | 1.000× |
| 5 | `C` | 112.52 | 112.52 | 1.000× | 363.24 | 363.24 | 1.000× |
| 6 | `D` | 160.70 | 361.60 | 2.250× | 698.46 | 1209.82 | 1.732× |
| 7 | `Đ` | 158.74 | 166.68 | 1.050× | 557.30 | 643.50 | 1.155× |
| 8 | `E` | 181.12 | 181.12 | 1.000× | 573.96 | 573.96 | 1.000× |
| 9 | `Ê` | 65.58 | 364.06 | 5.551× | 269.68 | 1494.30 | 5.541× |
| 10 | `G` | 192.94 | 94.34 | 0.489× | 719.96 | 392.76 | 0.546× |
| 11 | `H` | LỖI (>100k mẫu) | 67.12 | — | LỖI (>100k mẫu) | 333.26 | — |
| 12 | `I` | 121.82 | 31.00 | 0.254× | 418.00 | 204.42 | 0.489× |
| 13 | `K` | 148.06 | 128.68 | 0.869× | 627.20 | 786.38 | 1.254× |
| 14 | `L` | 21.72 | 21.72 | 1.000× | 126.58 | 126.58 | 1.000× |
| 15 | `M` | 73.84 | 75.62 | 1.024× | 269.28 | 348.20 | 1.293× |
| 16 | `N` | 101.38 | 95.56 | 0.943× | 373.90 | 328.80 | 0.879× |
| 17 | `O` | 144.72 | 134.72 | 0.931× | 499.20 | 829.20 | 1.661× |
| 18 | `Ô` | 390.28 | 416.24 | 1.067× | 1579.60 | 1217.78 | 0.771× |
| 19 | `Ơ` | 59.34 | 315.08 | 5.310× | 308.38 | 1071.38 | 3.474× |
| 20 | `P` | 183.72 | 190.16 | 1.035× | 452.98 | 740.56 | 1.635× |
| 21 | `Q` | 98.22 | 54.06 | 0.550× | 406.70 | 252.70 | 0.621× |
| 22 | `R` | 58.86 | 56.32 | 0.957× | 202.86 | 259.28 | 1.278× |
| 23 | `S` | 60.82 | 234.00 | 3.847× | 293.16 | 1181.66 | 4.031× |
| 24 | `T` | 29.16 | 250.90 | 8.604× | 103.94 | 722.30 | 6.949× |
| 25 | `U` | 54.04 | 195.46 | 3.617× | 184.88 | 825.80 | 4.467× |
| 26 | `Ư` | 73.66 | 107.68 | 1.462× | 338.28 | 465.90 | 1.377× |
| 27 | `V` | 114.82 | 114.82 | 1.000× | 534.58 | 534.58 | 1.000× |
| 28 | `X` | 164.38 | 376.70 | 2.292× | 695.10 | 1431.38 | 2.059× |
| 29 | `Y` | 96.02 | 96.02 | 1.000× | 388.36 | 388.36 | 1.000× |
| 30 | `Á` | 142.38 | 147.28 | 1.034× | 583.02 | 692.88 | 1.188× |
| 31 | `À` | 161.12 | 149.40 | 0.927× | 777.16 | 570.50 | 0.734× |
| 32 | `Ả` | 140.00 | 141.80 | 1.013× | 551.68 | 715.40 | 1.297× |
| 33 | `Ã` | 158.00 | 139.02 | 0.880× | 592.50 | 530.34 | 0.895× |
| 34 | `Ạ` | 150.24 | 350.42 | 2.332× | 626.30 | 1386.60 | 2.214× |

- **Tổng hợp 34 chữ**:
  - Ở **`50/50`**: `V42.4` chạy đạt `33/34` chữ (chữ `H` bị lỗi `> 100.000` mẫu ở `fit_timing`), tổng 33 chữ = **`4.159,96 s`**; `V42.5` chạy đạt **`34/34` chữ**, tổng 33 chữ chung = **`5.739,92 s`** (`1,380×`), tổng đủ 34 chữ = **`5.807,04 s`**.
  - Ở **`50/10`**: `V42.4` chạy đạt `33/34` chữ (chữ `H` lỗi `> 100.000` mẫu), tổng 33 chữ = **`16.047,42 s`**; `V42.5` chạy đạt **`34/34` chữ**, tổng 33 chữ chung = **`23.128,24 s`** (`1,441×`), tổng đủ 34 chữ = **`23.461,50 s`**.
- **Lưu ý thực hành khi chạy chuỗi nhiều chữ ở `V42.5` + `A=10` + `fit_timing`**: Chuỗi mặc định `"HOA"` (40 mm) mất hơn 2.000 s ở `50/10` (`> 100.000` mẫu `fit_timing`), nên Bước 3 sẽ báo rõ lý do và gợi ý mở **Nâng cao** chọn **`TOPP`** hoặc viết chuỗi ngắn hơn (như `"BI"` cỡ 40 mm chỉ mất `481,0 s`, `24.049` MOVE `< 29.000` Timer4, đạt cả 5 bước).

---

## 2. Danh sách rà soát chức năng giao diện (`app.py`, 4 tab + Menu)

| Khu vực / Nút / Ô | Chức năng & Kịch bản kiểm | Kết quả |
|---|---|---|
| Thanh trạng thái trên cùng | Khởi chạy chưa kết nối & khi kết nối giả lập | **ĐẠT**: Luôn hiện `"GIẢ LẬP - an toàn \| Chưa kết nối (460800 8N1)"` (màu xanh) |
| Menu `Trợ giúp → Hướng dẫn nhanh 5 bước` | Mở cửa sổ Toplevel vẽ sơ đồ Canvas 5 bước + chú giải đèn Xám/Xanh/Đỏ + nút Đóng | **ĐẠT**: Mở/đóng sạch (`test_luong_1_nut_...`) |
| Menu `Trợ giúp → Mở thư mục kết quả` | Mở thư mục `TOOL_TICH_HOP/ket_qua` (`os.startfile`) | **ĐẠT** (`on_mo_thu_muc_ket_qua`) |
| Thanh 5 bước (`1..5`) | Đèn trạng thái `●` (Xám / Xanh / Đỏ) cập nhật sau từng bước | **ĐẠT**: Xác nhận trên ảnh `A3_giao_dien_tab1_ghep_chu.png` & `A3_giao_dien_luong_1_nut.png` |
| Nhóm `Thông số cơ bản` (6 ô) | Gọn chỉ giữ `Chuỗi ký tự`, `Chiều cao chữ (a/o, mm)`, `Chiều rộng chữ`, `Khoảng cách chữ/từ/dòng` | **ĐẠT**: Các thông số kỹ thuật đã chuyển vào `Nâng cao` |
| Khung `Nâng cao` (thu gọn mặc định) | Mặc định thu gọn (`_adv_expanded=False`); toggle mở/đóng; chọn `Xử lý ảnh` (`V42.5` / `V42.4`), tâm/mặt giấy, `d1`, `V/A max`, preset GD/C4, bộ lập lịch, bù trước | **ĐẠT**: `test_bo_cuc_gon_nang_cao_thu_gon_tooltip_va_thanh_trang_thai` |
| Tiêu đề bảng B1/B3x | Nhãn khung tự đổi `V42.5` ↔ `V42.4` theo phiên bản XLA đang chọn | **ĐẠT** |
| Kiểm đầu vào (`kiem_tra_dau_vao`) | Thử 8 ca sai (`""`, `"A@1"`, `co_chu=-5`, `"abc"`, `999`, `he_so_rong=0`, `vmax=250`, `amax=99`) | **ĐẠT**: Tô đỏ `Invalid.TEntry`, báo rõ + `Cách sửa:`, **0** `messagebox.showerror` |
| Nút `Chạy kiểm tra đầy đủ (2→4)` | Ca ĐẠT (`"A"`, `40`; `"BI"`, `40`) & Ca KHÔNG ĐẠT tầm với (`"HOA QUẢ"`, `120`, `x=620`) | **ĐẠT**: Ca ĐẠT sáng đèn 1→4 + kết luận xanh; Ca trượt dừng đúng Bước 2 đèn đỏ + nêu `u_max` & cách sửa |
| Nút `Xuất Excel...` (`tich_hop/xuat_excel.py`) | Xuất chuỗi `"HOA"`/`"BI"` 1 file + xuất tập đại diện bộ chữ `["A", "H", "G", "DAU_SAC"]` cỡ `50 mm` | **ĐẠT**: Đúng sheet `QUY_DAO`, 7 cột `EXCEL_HEADER`, format `0.000000`, đọc ngược `<= 1e-6 mm`, chiều cao `A=50mm`, `H/G=125mm` |
| Nút `Tạo & xem`, `Kiểm tra khả thi` | Chạy lẻ từng bước, vẽ lưới ô li `0,5u`, tách thời gian viết vs di chuyển | **ĐẠT** |
| Nút nguy hiểm `Gửi & chạy` (Tab 1), `ARM & Chạy` (Tab 2) | Mock `messagebox.askyesno`: trả `False` → chặn, trả `True` → chạy giả lập | **ĐẠT**: `test_luong_1_nut_...` |
| Tab 2: Kết nối GIẢ LẬP/COM, Baud, ON/OFF/HOME/PAUSE/RESUME/STOP | Mặc định GIẢ LẬP bật, Baud `460800 8N1`, bảng 6 khớp & log chạy | **ĐẠT** (`A3_giao_dien_tab2_dieu_khien.png`) |
| Tab 3: `SET_CTRL_MODE (=22)` (`0 Quan sát` vs `1 Áp dụng`), `Mô phỏng 3 chế độ` | Khi `ap_dung=0` gửi thẳng; khi `ap_dung=1` bắt buộc hỏi xác nhận; 4 hàm Tab 3 giữ nguyên | **ĐẠT** (`test_a2_tab_lqr`, `test_a2_dieu_khien_app`, `test_a3_giao_dien_nguoi_moi`) |
| Tab 4: Nạp/xóa `run_*.jsonl`, Chọn khớp, Bảng & Đồ thị | Chỉ dùng encoder (không IMU), vẽ đủ 3 log giả lập | **ĐẠT** (`A3_giao_dien_tab4_thuc_nghiem.png`) |
| Tooltip tiếng Việt | Quét đệ quy mọi `Button`, `Entry`, `Combobox`, `Checkbutton`, `Radiobutton` trên đủ 4 tab | **ĐẠT**: 100% widget có `_tooltip_text` tiếng Việt (>= 8 ký tự) |

---

## 3. Lỗi tìm thấy khi rà soát & Cách đã sửa

1. **`tich_hop/dieu_khien.py` (`tao_quy_dao_kem_hien_thi`)**: Đường dẫn import `core.expressive_path` đang gắn cứng `gc_mod.XU_LY_ANH_ROOT`, không đi theo `phien_ban` khi người dùng chuyển qua lại `V42.5` ↔ `V42.4` → **Đã sửa** dùng `xla_root = gc_mod._root_cho_phien_ban(phien_ban)`.
2. **`tich_hop/ti_le_chu_viet.py` (`tao_quy_dao_dau_thanh_doc_lap`)**: Tham số mặc định đang gắn cứng `phien_ban: str = "V42.4"` → **Đã sửa** sang `phien_ban: Optional[str] = None` để tự theo `MAC_DINH_PHIEN_BAN_XLA` (`V42.5`).
3. **Nhãn `'V42.4'` cứng trên giao diện và tài liệu**: Khung kiểm toán B1/B3x ở `app.py` (dòng 329 cũ), `HUONG_DAN.md` (dòng 3, 46, 52) và `README.md` (dòng 7) vẫn ghi cứng `V42.4` → **Đã sửa** nhãn khung B1/B3x cập nhật động theo phiên bản đang chọn và đồng bộ lại tài liệu.
4. **Nhập sai tham số trên GUI gây bung lỗi muộn ở XLA/lập lịch**: Trước đây chưa kiểm ký tự hợp lệ và miền giá trị ngay khi nhập → **Đã bổ sung** `kiem_tra_dau_vao()` tô đỏ đúng ô sai (`Invalid.TEntry`) và hiển thị nguyên nhân + cách sửa tiếng Việt.
5. **Nút nguy hiểm thiếu bước xác nhận**: Nút `Gửi & chạy` (Tab 1), `ARM & Chạy` (Tab 2) và `Gửi SET_CTRL_MODE (=22)` khi `1 Áp dụng` (Tab 3) trước đây thực thi trực tiếp → **Đã thêm** hộp thoại xác nhận `_confirm_dangerous_action()` (hủy mặc định `default="no"`).
6. **Phát hiện đặc điểm bài mẫu dài ở `V42.5` + `fit_timing` + `50/10`**: Với `"HOA"` 40 mm, `V42.5` + `fit_timing` tại `A=10` vượt `100.000` mẫu (`A = 1013 s`, `O = 829 s`, `H = 333 s`). Luồng 1 nút đã bắt đúng ở Bước 3 và tự gợi ý chuyển `TOPP` hoặc rút ngắn chuỗi; chọn `"BI"` 40 mm làm bài mẫu chụp 5 ảnh `A3_giao_dien_*.png` qua đủ 5 bước xanh.
7. **Sửa lỗi trong test mới phát hiện khi chạy lần đầu**: Kịch bản kiểm vượt tầm với ban đầu dùng `"A"` ở `x=650` (vẫn qua IK) và quên đặt lại `var_ctrl_ap_dung.set(1)` ở bước `4c` → **Đã chỉnh** dùng `"HOA QUẢ"` `co_chu=120` `x=620` (trượt IK/tầm với thật 290 điểm) và đặt lại `var_ctrl_ap_dung.set(1)` đầy đủ.

---

## 4. Kiểm thử & Tệp ảnh đầu ra

- **Toàn bộ `pytest` (`TOOL_TICH_HOP/results/A3_test_lenh09_AG.txt`)**: **`78 passed, 67 subtests passed in 507.34s` (`EXIT_CODE = 0`)**.
- **Lệnh tái tạo test đầy đủ**:
  ```powershell
  $env:TCL_LIBRARY="C:\Users\ADMIN\AppData\Local\Programs\Python\Python314\tcl\tcl8.6"
  $env:TK_LIBRARY="C:\Users\ADMIN\AppData\Local\Programs\Python\Python314\tcl\tk8.6"
  $env:PYTHONPATH="E:\GitHub\DATN_v1\TOOL_TICH_HOP\results\host_build\deps"
  $env:OPENBLAS_NUM_THREADS="1"; $env:OMP_NUM_THREADS="1"; $env:MKL_NUM_THREADS="1"; $env:PYTHONDONTWRITEBYTECODE="1"
  E:\datn\.venv\Scripts\python.exe -m pytest E:\GitHub\DATN_v1\TOOL_TICH_HOP\tests -v
  ```
- **5 ảnh chụp giao diện (đã mở kiểm tra trực quan từng ảnh)**:
  - `TOOL_TICH_HOP/ket_qua/A3_giao_dien_tab1_ghep_chu.png`
  - `TOOL_TICH_HOP/ket_qua/A3_giao_dien_luong_1_nut.png`
  - `TOOL_TICH_HOP/ket_qua/A3_giao_dien_tab2_dieu_khien.png`
  - `TOOL_TICH_HOP/ket_qua/A3_giao_dien_tab3_lqr_lqg.png`
  - `TOOL_TICH_HOP/ket_qua/A3_giao_dien_tab4_thuc_nghiem.png`
