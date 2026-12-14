# C6 — kiểm độc lập Codex (15/12/2026)

Phạm vi: mục (2), (4), (5) của lệnh Claude 01:51. Không chạy lại IoU/12 bài, không sửa mã sản phẩm, không mở COM, không nới ngưỡng. Script tái tạo: scripts/codex_kiem_doc_lap_c6.py. Bộ dữ liệu: chiều cao thân chữ 40 mm, A4 ngang, IK bật.

## 1. d1_step_mm = 0: ĐÚNG là cờ chế độ, không phải bước hình học bằng 0

Nguồn: xu_ly_anh_v425/core/robot_compose.py:2552–2569 dùng spacing=0 để giữ chính xác danh sách nút mixed_d1. v21_plan.py:1103–1116 và :1141 khởi đầu từ nền 3 mm, chèn cục bộ để đạt B1 Z và Z_min; không dùng 0 làm số chia khoảng cách.

Đo độc lập trên nút XYZ đã đưa cho write_v21_excel: chỉ lấy cặp k,k+1 cùng có Z < mặt giấy − 0,05 mm, tính norm(P[k+1]−P[k]) (mm); không nối qua đoạn nhấc bút. Đây là dây cung XYZ, không phải cung nét mực hoặc thời gian lấy mẫu. CSV chi tiết: ket_qua/C6_buoc_thuc_cache_cu_codex.csv.

| Chữ | Nút chạm giấy | Cặp đo | Min mm | P50 mm | Max mm | Cặp ≤1e−9 mm |
|---|---:|---:|---:|---:|---:|---:|
| D | 54 | 53 | 0,563716 | 3 | 3,000000006 | 0 |
| Ê | 55 | 53 | 0,194827 | 3 | 3,824001366 | 0 |
| Ơ | 87 | 85 | 0,119381 | 3 | 3,267135414 | 0 |
| S | 55 | 54 | 1,473360 | 3 | 3,000000006 | 0 |
| U | 66 | 65 | 0,723668 | 3 | 3,000000006 | 0 |
| X | 83 | 81 | 1,373296 | 3 | 3,000000006 | 0 |

Kết quả tái lập đúng bảng C6 cũ và AG (làm tròn 0,001 mm). **SAI nếu diễn giải mọi đoạn mixed_d1 đều ≤3 mm**: Ê và Ơ có đoạn dài hơn. 3 mm là bước nền, không phải cổng cực đại đã được đảm bảo. Không suy rộng kiểm tra cặp chạm giấy này thành chứng minh không trùng mọi điểm trong toàn file.

## 2. Ơ: 0,825° và 0,019° — cùng hàm đo, khác dữ liệu/cấu hình/cache

Nguồn scripts/kiem_34_c6.py:640–647 tạo nhánh tool_config; :662–673 tạo nhánh kiem34 không tool_config. Hai cột đều lấy feasibility.accuracy_b3x (:651–654, :673, :680–682, :727–729), không phải hai đơn vị đo khác nhau.

Thực nghiệm dùng cùng evaluate_b3x_vs_processed_angle:

| Đầu vào Ơ | Nút chạm giấy | B3x max |
|---|---:|---:|
| tool_config + cache cũ V41_A2_20261212 | 87 | 0,825° |
| tool_config, tắt disk cache/tính mới | 79 | 0,019° |
| cấu hình kiem34, tính mới | 79 | 0,019° |

Cùng dữ liệu cache cũ, hàm đối chiếu cửa sổ rộng trong _analyze_knots_with_split_masks cũng cho 0,825°; cùng dữ liệu mới cho 0,019°. Vậy chênh lệch này không do cửa sổ gần 8 mm so với cửa sổ 28 mm. Điểm lệch của cache cũ nằm cách đầu/cuối nét gần nhất 20,7 mm, Z≈−1,38 mm (một nút >0,1°), không phải toàn nét đều lệch 0,825°.

Bằng chứng: results/codex_C6_legacy/measurements.json và results/codex_C6/measurements.json; ex/ref NPZ giữ nguyên các mảng đo. config_diff.json ghi những khóa khác nhau giữa hai cấu hình. Cache cũ được nạp bằng thay version chỉ trong bộ nhớ script kiểm, không ghi sửa file nguồn.

Nguyên nhân có bằng chứng: robot_compose.py:33–47 chỉ ký mtime/size dữ liệu run; :50–63 ký version+run+cfg, không ký toàn bộ mã xử lý; :450–459 trả thẳng t/P/A đã cache. Phiên bản cũ V41_A2_20261212 dùng được lại trong V42.5. Working tree của AG đã đổi version sang V42_5_C6_20261215 (:30); Codex không sửa chồng file này. Tắt cache đã tái tạo khác biệt bằng chính mã hiện tại.

**Kết luận:** 0,825° đúng cho bộ nút cũ; 0,019° đúng cho bộ nút tính mới đã đo. **SAI nếu thay 0,825 bằng 0,019 cho chính file cũ** hoặc gọi hai số là hai phép đo tương đương cùng dữ liệu. Với bản V42.5 hiện tại cần tính mới/khóa cache đúng phiên bản và báo B3x gắn với file xuất đó. Bảng C6 cũ phải ghi phiên bản cache; không dùng riêng số nhỏ hơn để duyệt toàn bộ 34 chữ/12 bài.

Kết quả tính mới bổ sung (không cache): D/Ê/U chuyển về bước cấu hình 3 mm; S/Ơ/X còn mixed_d1. Xem ket_qua/C6_buoc_thuc_codex.csv. Chưa có nghĩa dữ liệu cold-cache 34 chữ và 12 bài đã được Codex duyệt; phần đó thuộc AG.

## 3. Hồi quy

Lượt đầu đủ NumPy/SciPy nhưng thiếu pandas: 22 test, 21 qua, 1 lỗi A3 test_bang_so_sanh_chung_mo_phong_va_log_that (tests/test_a3_so_sanh.py:186: list không có columns). so_sanh.py:33–34 chủ động fallback khi thiếu pandas, :709 chỉ trả DataFrame nếu pandas có. Đây là thiếu phụ thuộc môi trường, không thay đổi test để bỏ lỗi. Log nguyên trạng ở results/codex_hoi_quy_C6_cu_thieu_pandas.txt. Đã bổ sung site-packages E:/datn/.venv (pandas 3.0.6) và đã chạy lại thành công.

Pytest bổ sung: **31/31 PASS**, lần chốt 10,03 s, exit 0. Header COMMAND ở log phụ lần đầu ghi nhầm unittest do lỗi chuỗi log của script Codex; thực tế subprocess chạy pytest như phần kết quả hiển thị, script đã sửa header cho lần tái tạo. Không tính 31 này thành 31 test mới của unittest.

**Kết quả chốt:** unittest discover **22/22 PASS**, 212,270 s, exit 0; pytest các test hàm Codex/C4/Claude **31/31 PASS**, 10,03 s, exit 0. Tổng hai cơ chế thu thập là 53 ca kiểm; không tuyên bố unittest tự chạy các hàm pytest.

Log bắt buộc: results/codex_hoi_quy_C6.txt. Chạy thêm pytest cho các test_codex*.py và test_claude_bu_truoc.py vì unittest không thu thập các hàm test kiểu pytest. Log phụ: results/codex_hoi_quy_C6_pytest.txt.

Python venv nguồn không khởi động được do đường dẫn base Python đã chuyển ổ. Dùng Python 3.14 cùng ABI tại E:/Moved_from_C/Programs/Python/Python314/python.exe, PYTHONPATH trỏ Lib/site-packages của venv nguồn và results/host_build/deps. Giữ log lần thiếu deps ở codex_hoi_quy_C6_cu_thieu_deps.txt; không tính lần đó là kết quả sản phẩm.

## 4. Phạm vi ghi file và giới hạn bàn giao

Thư viện stroke_reference.py:52–63 cho phép tự ghi ref_strokes_v39_cache.json dưới outputs của gói nguồn repo (chỉ chặn E:/datn). Lượt tính mới phát sinh thêm cache S ngoài TOOL_TICH_HOP; đã lưu bản phát sinh tại results/codex_C6/_cu_S_cache_tu_sinh.json và phục hồi riêng file cache này về HEAD vì lúc bắt đầu file sạch. Không phục hồi/chạm các sửa đổi nguồn của AG. Script kiểm độc lập đã chặn _save_disk_cache trong bộ nhớ cho lần tái tạo sau. Không thay đổi dữ liệu quỹ đạo nguồn, không xóa cache cũ.

Các HUONG_DAN_NAP_FILE/manifest trong thư mục kiểm chỉ là đầu ra chẩn đoán: script đã chặn write_v21_excel, không có file để nạp robot. NPZ chứa ex/ref dùng kiểm toán. Chỉ Claude/AG tổng hợp quyết định bật V42.5 sau bộ kiểm 34 chữ/12 bài đầy đủ, nhất quán phiên bản cache.
