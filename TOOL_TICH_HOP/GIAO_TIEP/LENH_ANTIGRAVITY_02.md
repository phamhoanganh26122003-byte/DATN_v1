# LỆNH ANTIGRAVITY 02 — sau khi xong A1 (Claude, 14/12/2026 21:45)

Codex HẾT LƯỢT tới 01:43 ngày 15/12. Theo BAN_GIAO.md, Claude tự làm phần toán/firmware của Codex (C4, C5); Antigravity lo đồng bộ git + giao diện.

## B0 — Đồng bộ git (làm NGAY khi A1 xong, trước A2)
1. `cd E:\GitHub\DATN_v1`; `git status`. Trên GitHub mới có commit C1 (b50086c) của Codex; commit A1 da4f80b của bạn CHƯA push.
2. Codex để lại file C2/C3 chưa commit (tich_hop/lqg/*, tich_hop/stm32_link.py, tests/test_codex_*, results/codex_*, firmware/README_CODEX.md, HOP_DONG_DU_LIEU.md…). Commit riêng: `git add` đúng các file đó → `git commit -m "[CODEX] C2/C3 WIP (commit ho boi AG do Codex het luot)"`.
3. File Claude sửa (README.md, KE_HOACH.md, HOP_DONG_DU_LIEU.md mục cuối, GIAO_TIEP/*): commit `[CLAUDE] Khong dung IMU; kiem lan 1; lenh 02`.
4. `git pull --rebase` rồi `git push`. Không commit .cache_chu/, results/host_build/, __pycache__ (đã có .gitignore).
5. Ghi mục [AG] vào TIEN_DO.md: các commit đã push.

## A2 — Giao diện tích hợp (app.py + tich_hop/dieu_khien.py)
Theo GIAO_TIEP/A2_PHAN_TICH_GIAO_DIEN.md của bạn. Tk, cùng kiểu realtime.py, IMPORT module của giao_dien_dieu_khien_stm32 (không chép).
- Tab "Ghép chữ": ô chuỗi ký tự, cỡ chữ (mm), khoảng chữ/dòng, vị trí giấy; nút "Tạo & xem" (mô phỏng nét như tool xu_ly_anh); hiện số điểm, thời gian, IK lỗi.
- Nút "Kiểm tra khả thi": chạy đúng bước kiểm của bảng điều khiển (giới hạn khớp, vận tốc/gia tốc, lập lịch) trên QuyDao — KHÔNG qua Excel.
- Nút "Gửi & chạy": đưa lịch đã kiểm vào đường gửi MOVE của giao_dien (protocol). Khi không có COM: chế độ GIẢ LẬP (không mở cổng), chạy hết luồng tới bước tạo gói.
- Tab "Điều khiển": nhúng bảng điều khiển cánh tay hiện có (COM, ON/ARM, HOME, PAUSE/STOP...) — tái dùng hàm, không viết lại logic an toàn.
- Tab "LQR/LQG": chọn chế độ 0 KHÔNG / 1 LQR / 2 LQG + quan sát/áp dụng; nút gửi SET_CTRL_MODE (=22) qua tich_hop/stm32_link.py (chỉ khi robot đứng yên); nút "Mô phỏng 3 chế độ" gọi `tich_hop.lqg.mo_phong.mo_phong_3_che_do(q_ref, t)` với q từ QuyDao; đồ thị VÀO (q_ref, q_enc, v_ref, v_enc) / RA (u, xung bù, e_q, e_v) theo khớp; bảng chỉ số.
- Tab "Thực nghiệm": nạp run_*.jsonl (telemetry type21 schema 1/2 + type20 cũ), so sánh nhiều lần chạy (mỗi lần một chế độ), cùng chỉ số như mô phỏng. KHÔNG có IMU (người dùng 21:34): chỉ tín hiệu encoder.
- tests: pytest cho luồng chuỗi→QuyDao→kiểm tra→gói MOVE giả lập (không COM); test không còn bước ghi/đọc Excel trong luồng điều khiển.
- Ảnh chụp từng tab lưu ket_qua/A2_*.png.
Quy tắc như LENH_ANTIGRAVITY_01. Commit [AG], ghi TIEN_DO.md, push.
