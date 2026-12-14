# LỆNH ANTIGRAVITY 04 — A3 cho conversation "Điều Phối Tạm Thời Thay Codex" (Claude, 14/12/2026 23:50)
Conversation A1/A2 đang làm app.py/dieu_khien.py — KHÔNG sửa các file đó. Chỉ thêm/sửa: tich_hop/so_sanh.py, scripts/chay_so_sanh_12_bai.py, results/A3_*, CHAY_TOOL_TICH_HOP.cmd, HUONG_DAN.md, tests/test_a3_*.py.

1. `tich_hop/so_sanh.py` — MỘT bộ chỉ số dùng chung cho mô phỏng và log thật (run_*.jsonl type21 schema 1/2, type20 cũ):
   e_q, e_v RMS/max mỗi khớp; TCP (FK từ q_enc) RMS/max lúc bút xuống; xung bù/s; u RMS/max; PSD e_v 1–100 Hz (đỉnh, RMS băng) = "rung ước lượng từ encoder";
   hàm `bang_so_sanh(cac_lan_chay) -> DataFrame/CSV` + hình vào/ra theo khớp. Không IMU.
2. `scripts/chay_so_sanh_12_bai.py`: 12 bài chuẩn → QuyDao (ghep_chu) → LẬP LỊCH giao_dien (đúng như robot chạy) → mô phỏng KHÔNG / LQR v2 / LQG_v2_fw(tau=0), mỗi chế độ có và không bù trước (6 cột) → `results/A3_so_sanh_12_bai.csv` + hình. Ghi rõ "mô hình tuyến tính, tham số k_nom/khối lượng giả định".
3. `CHAY_TOOL_TICH_HOP.cmd` (mở app.py bằng đúng venv; nếu app.py chưa có thì in hướng dẫn) và `HUONG_DAN.md`:
   cách dùng tool; QUY TRÌNH THỬ THẬT AN TOÀN từng bước cho người dùng: nạp firmware v462 (người dùng tự làm, có verify) → kiểm APP_VERSION=462 → chạy khô bút nhấc cao, mode 0 → mode 1/2 ở ap_dung=0 (quan sát) so sánh log → chỉ khi tương quan encoder đúng mới ap_dung=1 → bật bù trước. Mọi giới hạn an toàn giữ nguyên.
4. pytest toàn bộ; commit [AG], push; ghi [AG-thay-CODEX] TIEN_DO.md.
