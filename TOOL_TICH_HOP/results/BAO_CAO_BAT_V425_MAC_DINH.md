# Cổng bật V42.5 mặc định — Codex, 15/12/2026

**Quyết định: GIỮ V42.4.** Lệnh Claude 10:08 yêu cầu đủ 53/53 test mới đổi mặc định. Lượt kiểm với TOOL_TICH_HOP_XLA_VERSION=V42.5 đạt **50 passed, 3 failed, 0 skipped**, 226,26 s; **EXIT_CODE_ENV=1**. Log đầy đủ: results/test_v425_mac_dinh.txt.

## Việc đã hoàn thành

- Đã commit + push hộ BAN_GIAO_CLAUDE_MOI.md và TIEN_DO.md: a1593de (trước khi chạy test).
- Chạy đúng E:/datn/.venv/Scripts/python.exe -m pytest -v TOOL_TICH_HOP/tests, đặt V42.5 và ba biến BLAS/OMP/MKL bằng 1; PYTHONPATH trỏ tuyệt đối đến TOOL_TICH_HOP/results/host_build/deps (cùng thư mục mà lệnh yêu cầu).
- Venv ban đầu lỗi khởi tạo getpath (OSError 22), trước khi thu thập test. Chỉ đặt PYTHONHOME=E:/Moved_from_C/Programs/Python/Python314 trong tiến trình con để dùng base Python đã di chuyển. Probe xác nhận sys.executable vẫn E:/datn/.venv/Scripts/python.exe và sys.prefix vẫn E:/datn/.venv, không thay interpreter/môi trường package. Không sửa venv. Bằng chứng: v425_default_20261215/python_startup_probe.json.
- Gói V42.4 gốc qua test SHA. Không sửa sản phẩm, test hoặc ngưỡng nào. Không COM/firmware/robot; không tắt máy. Không chạy phần A3 V42.5 của Antigravity.

## Ba lỗi, vị trí và số liệu thực

| Test A2 | Vị trí trong tests/test_a2_dieu_khien_app.py | Kết quả thực | Giá trị kiểm | Nhận xét |
|---|---|---:|---:|---|
| test_01_luong_chuoi_quydao_kiemtra_move_gialap_khong_excel | 113 | phase_durations_s[1] = 244,74 s | 111,12 ± 0,05 s | Tăng 133,62 s (+120,25%) so với hằng kiểm; kh.ok đã qua trước đó. Phải đối chiếu quỹ đạo/lập lịch, không tự ép thời gian hoặc nới delta. |
| test_06_hien_thi_huong_doc_da_xu_ly_day_va_b1_b3x | 291 | sum(adj_mask_nodes) = 0 | >0 | Điều kiện đang bắt buộc có nút chỉnh. V42.5 được thiết kế tránh sửa góc 2a/2c; riêng số 0 chưa chứng minh hỏng hiển thị. Test dừng tại đây nên các assert B1/B3x phía sau trong test này chưa chạy. |
| test_07_tab_lqr_v2_khop_c4_so_sanh_csv | 347 | KHONG TCP_RMS_mm = 0,06503790144180085 | CSV C4: 0,11151 ± 0,0001 | Baseline lấy trực tiếp results/C4_so_sanh.csv: chuoi_A / sau_lap_lich_gd_khong_bt / KHONG. Cần baseline độc lập có gắn phiên bản quỹ đạo; không xem số nhỏ hơn là minh chứng bộ điều khiển cải thiện vì đầu vào có thể khác. |

Test A1: 5/5; A2: 5/8; A3 unit: 6/6; C6: 3/3; nhóm Claude + Codex/C4: 31/31. Tổng 50/53. Không đồng nhất A3 unit với việc chạy đủ 12 bài mô phỏng V42.5 của AG.

## Bước chưa thực hiện theo nhánh điều kiện thất bại

- Không đổi MAC_DINH_PHIEN_BAN_XLA (vẫn V42.4).
- Không đổi khẳng định mặc định V42.4 trong test C6.
- Không chạy lượt thứ hai không env, vì cổng lượt một chưa đạt.
- Không chụp/ghi đè bốn ảnh A2, không di chuyển ảnh cũ vì chưa bật V42.5. SHA-256 hai file mã/test và bốn PNG đều giữ nguyên: v425_default_20261215/unchanged_verification.json.

## Đề nghị Claude giao việc tiếp

1. Đối chiếu lịch của chữ A 40 mm giữa hai phiên bản với cùng tham số 50/50, dt, cache và bảng nút; giải thích 244,74 s so với 111,12 s trước khi chấp nhận thay baseline.
2. Thiết kế kiểm tra adj_mask theo đúng phiên bản: chứng minh góc trên giấy được giữ đúng và khả năng hiển thị cả khi mặt nạ rỗng; không bắt buộc phải sửa góc để test qua.
3. Tạo dữ liệu tham chiếu C4 V42.5 độc lập, lưu SHA quỹ đạo/gains/tham số mô phỏng và so GUI bằng cùng đầu vào. Không ghi đè CSV C4 cũ hoặc thay hằng bằng số vừa quan sát để ép xanh.
4. Khi các lỗi được xử lý/Claude duyệt phạm vi chỉnh test, chạy lại 53 test; chỉ sau đó mới đổi mặc định và chụp ảnh theo lệnh 10:08. Codex chưa tự thực hiện các sửa A2 này.

Tái tạo lượt kiểm: dùng base Python để gọi scripts/codex_bat_v425_mac_dinh.py env; script gọi đúng venv executable nêu trên với env được ghi trong log. Script không tự đổi mã mặc định.
