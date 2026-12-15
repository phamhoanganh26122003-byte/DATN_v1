# LỆNH ANTIGRAVITY 06 — NHẬN LẠI VIỆC CỦA CODEX (hết lượt đến 15:07) — Claude 15/12/2026 11:58

Theo `BAN_GIAO.md` bản 2 mục 1: Codex hết token → Antigravity làm thay NGAY. Chạy trong conversation **"Điều Phối Dự Án Tool Tích Hợp"** (luồng A2), song song với luồng A3 V42.5 (không đụng vào A3).
Chuẩn chất lượng như Codex: mọi số phải có lệnh tái tạo + file nguồn; không nới ngưỡng; không sửa gói gốc V42.4; không COM/nạp/chạy robot; không xóa file; không tắt máy.

## 0. Hiện trạng Codex để lại (đã được Claude đối chiếu file)

| Việc | Trạng thái | Chứng cứ |
|---|---|---|
| Sửa test_06/test_07 theo phiên bản (đã duyệt) | ĐÃ SỬA file, **chưa commit** | `tests/test_a2_dieu_khien_app.py` (mtime 11:10) |
| Pytest mặc định V42.4 sau sửa | 52 passed, 1 failed, 1 skipped | `results/A2_test_sau_duyet_06_07.txt` |
| Lỗi còn lại | `test_a3_so_sanh.py::test_ve_vao_ra_theo_khop_xuat_png`: `_tkinter.TclError: Can't find a usable init.tcl` — **lỗi môi trường** do Codex đặt `PYTHONHOME` trỏ base Python đã chuyển ổ, không phải lỗi mã | cùng log |
| Quét 34 ký tự d2 V42.4/V42.5 | XONG | `results/A2_thoi_gian_34_ky_tu_V424_vs_V425.csv`, `results/a2_time_34_20261215/` |
| Gốc bước nhảy J4 chữ A | XONG phần đo | `results/a2_time_34_20261215/A_Q4_local_decomposition.json`, `A_retiming_sensitivity.csv`, `Q4_A.log` |
| Đề xuất sửa thời gian | **CHƯA LÀM** | — |
| Mục [CODEX] TIEN_DO + commit/push | **CHƯA LÀM** | — |

Kết quả quét (Claude tính lại từ CSV, 33/34 ký tự có số; `H` V42.4 = ERROR):
- Tổng d2 V42.4 → V42.5: **50/50: 4160 → 5740 s (+38,0 %)**; **50/10: 16047 → 23128 s (+44,1 %)**.
- 10 ký tự chậm hơn 1,2 lần ở 50/50; tệ nhất `T` ×8,6, `Ê` ×5,55, `Ơ` ×5,31, `S` ×3,85, `U` ×3,62, `Ạ` ×2,33, `X` ×2,29, `D` ×2,25. Nhanh hơn: `I` ×0,25, `G` ×0,49, `Q` ×0,55.

Gốc lỗi chữ A (từ JSON của Codex): giữa nút 21 → 22, hướng bút V42.5 xoay **13,18°** (roll −161,5° → −174,5°) trong chỉ **0,056 s thời gian nguồn** → Q4 nhảy 22,3° → 7,7°. Cố định hướng tại nút 21 thì bước nhảy Q4 giảm từ −9490 xuống −46 STEP/s; cố định vị trí thì không đổi → **nguyên nhân là hướng bút V42.5, phóng đại bởi thời gian nguồn quá ngắn**.
Độ nhạy định thời lại (cùng XYZ/RPY/Q, `same_XYZ_RPY_Q = True`), d2 ở 50/50: gốc 244,74 s; `mapped_V424_time_by_arc` **96,34 s**; `uniform_knots` 106,26 s; `XYZ_arc` 119,5 s; `joint_Linf_STEP` 31,6 s.

## 1. Việc phải làm (theo thứ tự)

**1a. Hoàn tất phần Codex dở (nhẹ, làm trước):**
- Chạy lại pytest toàn bộ với môi trường đúng để Tk dùng được: `E:\datn\.venv\Scripts\python.exe -m pytest -v TOOL_TICH_HOP/tests` (BLAS/OMP/MKL=1, `PYTHONPATH=TOOL_TICH_HOP\results\host_build\deps`). Nếu venv báo lỗi getpath, đặt thêm `TCL_LIBRARY`/`TK_LIBRARY` trỏ đúng thư mục `tcl8.6`/`tk8.6` của base Python, ghi rõ trong log. Kết quả → `results/A2_test_sau_duyet_06_07_AG.txt`. **Yêu cầu: V42.4 mặc định 53/53** (hoặc giải thích từng skip). Chạy thêm với `TOOL_TICH_HOP_XLA_VERSION=V42.5`: chỉ được phép còn test_01 hỏng.
- Đọc diff `tests/test_a2_dieu_khien_app.py`: xác nhận đúng phạm vi Claude duyệt (test_06, test_07 tham số hóa; ngưỡng/delta giữ nguyên; test_01 KHÔNG đổi). Sai thì báo, không tự sửa thêm.
- Commit `[AG thay Codex] A2: tham số hóa test_06/07 + quét 34 ký tự + đo J4` (pull --rebase trước), push.

**1b. Đề xuất + thử nghiệm sửa thời gian V42.5 (việc chính):**
- Ứng viên ưu tiên: **`mapped_V424_time_by_arc`** — giữ nguyên hình học V42.5 (XYZ/RPY/Q, nên cổng C6 về góc không đổi), chỉ thay thời gian nguồn bằng hồ sơ thời gian V42.4 ánh xạ theo độ dài cung. Lý do: giữ nhịp viết lấy từ video như V42.4, d2 chữ A 96 s ≤ V42.4 111 s. Ứng viên dự phòng: `uniform_knots`, `XYZ_arc`. KHÔNG dùng `joint_Linf_STEP` làm mặc định (nhanh nhất nhưng bỏ nhịp viết gốc) — chỉ ghi số tham khảo.
- Cài vào `TOOL_TICH_HOP` (bước ghép, ví dụ `tich_hop/ghep_chu.py` hoặc mô-đun mới), sau một cờ cấu hình, **mặc định TẮT**. Không sửa gói gốc V42.4; SHA 5 file gốc phải giữ.
- Chạy cho cả 34 ký tự, 50/50 và 50/10 → `results/A2_thoi_gian_34_ky_tu_V425_dinh_thoi_lai.csv` (cột: ký tự, d2 V42.4, d2 V42.5 gốc, d2 V42.5 định thời lại theo từng ứng viên, trạng thái preflight, SHA XYZ/RPY/Q trước/sau phải trùng).
- Kiểm cổng với ứng viên được chọn: 34/34 B3x max ≤ 1°, 2c 0/34, B1 Z ≤ 1,60 mm, nghiêng ≤ 45°, giới hạn khớp, v/a, timer4 ≤ 29 000 đoạn/file; 12 bài chuẩn đủ cổng (dùng lại script C6 12 bài, ghi file mới hậu tố `_dinh_thoi_lai`). Không ghi đè file cũ.
- Viết `results/A2_de_xuat_sua_thoi_gian_V425.md`: gốc lỗi (dẫn JSON của Codex), các ứng viên + số, ứng viên đề xuất + lý do, rủi ro (nhịp viết bút lông thay đổi ở đâu), lệnh tái tạo. **CHỜ CLAUDE DUYỆT** trước khi đổi mặc định hay sửa test_01.

**1c. Không làm:** không đổi `MAC_DINH_PHIEN_BAN_XLA`, không sửa test_01, không đổi nhãn "V42.4" ở app.py/HUONG_DAN/README.

## 2. Tài nguyên

Luồng A3 V42.5 đang chạy và từng thiếu bộ nhớ ảo. Phần 1a và quét 34 ký tự nhẹ, chạy song song được. Nếu RAM trống < 4 GB thì chờ A3 xong bài đang chạy rồi mới chạy phần nặng (12 bài). Ghi `[AG]` vào TIEN_DO sau mỗi mốc, push.

## 3. Khi Codex có lại lượt (sau 15:07)

Codex đọc TIEN_DO, ghi "Codex nhận lại X từ AG", kiểm độc lập phần 1b (tái tạo d2 của ứng viên được chọn cho ít nhất A, T, Ê, Ơ và đối chiếu SHA hình học). AG chuyển sang việc khác.
