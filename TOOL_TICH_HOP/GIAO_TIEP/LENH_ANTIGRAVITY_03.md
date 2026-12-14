# LỆNH ANTIGRAVITY 03 — NHẬN VIỆC CỦA CODEX (Codex hết lượt tới 01:43 15/12). Claude, 14/12/2026 21:50.
Làm trong một CONVERSATION RIÊNG, song song với conversation đang làm A1/A2. Chỉ sửa: firmware/, tich_hop/lqg/, tich_hop/stm32_link.py, tests/test_codex_*, tests/test_claude_*, results/. Không đụng file A1/A2.
Đọc trước: TIEN_DO.md (các mục [CODEX] và [CLAUDE] 21:30, 21:35, 22:20), HOP_DONG_DU_LIEU.md (mục cuối), LENH_CODEX_02.md (kể cả phần CẬP NHẬT 22:20), results/claude_c4_bu_truoc.txt.

1. C5 — build firmware schema 2 (không IMU), mã đã sửa sẵn:
   `python TOOL_TICH_HOP/firmware/ENCODER/tools/build_integrated.py` → 0 lỗi, 0 cảnh báo; lưu results/build_v462_schema2.json + build_log.txt.
   Nếu lỗi biên dịch: sửa tối thiểu trong main.c/telemetry21.h, ghi rõ. `git mv` Core/Inc/icm20602_async.h và cau_hinh_imu.h sang firmware/_cu_imu/.
   Test host C (tests/codex_host_wrapper.c + test_codex_host.py) và `python -m pytest -q TOOL_TICH_HOP/tests` → báo số passed.
2. C4 — thiết kế lại phản hồi LQR/LQG (theo LENH_CODEX_02 phần CẬP NHẬT 22:20):
   - Nền: bù trước biến dạng `tich_hop/lqg/bu_truoc.py` (0,082 → 0,039 mm trên chữ c).
   - LQR mới: dlqr trên trạng thái ĐO ĐƯỢC từ encoder (sai lệch góc/vận tốc động cơ, u_prev), vùng chết ≥ 1 xung; sinh `lqr_gains.h` bằng script Python có lưu lệnh tái tạo.
   - LQG mới: Kalman nhận mô-men tải ĐÃ BIẾT từ quỹ đạo làm đầu vào (không coi là nhiễu), Q phạt sai số bám khâu; sinh `lqg_gains_v2.h` (giữ nguyên lqg_gains.h gốc, firmware chọn bằng cờ build).
   - Mục tiêu: KHÔNG+bù trước ≥ LQR+bù trước và LQG+bù trước (tức LQR/LQG không làm xấu), tốt hơn càng tốt; kiểm 72/72 ổn định; bền vững khối lượng ±20 %, k_nom ±30 %, trễ 0,48–1 ms; chữ c + 3 chuỗi khác (dùng tich_hop/ghep_chu.py).
   - Nếu chứng minh được phản hồi encoder phía động cơ không thể thắng: ghi bảng số + lý do, đề xuất cấu hình an toàn nhất.
   - Bảng kết quả: results/C4_so_sanh.csv + hình; ghi [AG-thay-CODEX] vào TIEN_DO.md.
3. Khi Codex có lại token (sau 01:43), Codex sẽ đọc TIEN_DO.md và NHẬN LẠI C4 phần còn dở: dừng ở điểm test được, commit, ghi rõ đang dở gì.
Commit [AG], pull --rebase trước khi push. Không COM/nạp/chạy robot.
