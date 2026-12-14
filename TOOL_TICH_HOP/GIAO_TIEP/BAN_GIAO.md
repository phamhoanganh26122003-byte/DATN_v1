# Quy tắc bàn giao (bản 2 — người dùng 14/12/2026 21:46: LINH HOẠT, KHÔNG CHỜ HỒI TOKEN)

Ba bên: CLAUDE (điều phối + kiểm tra), CODEX (việc chính xác), ANTIGRAVITY (việc tốn thời gian; dự phòng cho cả hai bên kia).

1. **Codex hết token** → việc dở của Codex giao NGAY cho Antigravity (mở conversation riêng, chạy song song), không chờ Codex hồi.
   Khi Codex có lại token: Codex đọc TIEN_DO.md, NHẬN LẠI phần việc chính xác còn dở (ghi rõ "Codex nhận lại X từ AG"), Antigravity chuyển sang việc khác.
2. **Antigravity hết token** → việc dở giao NGAY cho Codex (nếu còn token) hoặc Claude tự làm. Khi AG có lại token thì nhận lại.
3. **Claude hết token / không còn ghi mục [CLAUDE] trong TIEN_DO.md quá 90 phút** → ANTIGRAVITY NẮM QUYỀN ĐIỀU PHỐI TẠM THỜI:
   - đọc KE_HOACH.md + TIEN_DO.md + các LENH_*; tự giao việc tiếp (ghi `GIAO_TIEP/LENH_<AI>_<so>.md`) cho Codex (nếu còn token) hoặc chính mình;
   - kiểm tra chéo: chạy pytest toàn bộ `TOOL_TICH_HOP/tests`, build firmware, đối chiếu tiêu chí đạt trong KE_HOACH.md; không chấp nhận số không có lệnh tái tạo;
   - mỗi ~45 phút ghi mục `[AG-DIEU-PHOI]` vào TIEN_DO.md và push;
   - giữ mọi cấm đoán (không COM/nạp/chạy robot, chỉ sửa trong TOOL_TICH_HOP, không nới an toàn).
   Khi Claude quay lại: Claude ghi `[CLAUDE] NHẬN LẠI QUYỀN ĐIỀU PHỐI`, AG trở về làm việc được giao.
4. Mỗi AI trước khi dừng (xong / sắp hết token / lỗi): commit `[XX] WIP: ...`, ghi TIEN_DO.md (đang dở gì, file, lệnh kiểm, bước tiếp), push.
5. Không ai xóa việc/kết quả của AI khác; sửa file người khác thì ghi lý do trong TIEN_DO.md.
