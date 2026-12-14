# Quy tắc bàn giao khi hết token
1. AI sắp hết token: dừng ở điểm build/test được, commit `[XX] WIP: ...`, ghi TIEN_DO.md (đang dở gì, bước tiếp), push.
2. Claude thấy một AI dừng > 60 phút hoặc báo hết token: giao phần dở cho AI còn lại bằng file `LENH_<AI>_<so>.md`
   (ưu tiên: việc firmware/toán → Codex; GUI/chạy lô → Antigravity). Nếu cả hai hết token: Claude tự làm.
3. Claude sắp hết token: ghi `GIAO_TIEP/LENH_TU_CLAUDE_<so>.md` với toàn bộ việc còn lại chia cho 2 AI, push, rồi
   hai AI tự đọc TIEN_DO.md + các LENH mới nhất để làm tiếp, tự kiểm chéo nhau (Codex rà code Antigravity và ngược lại).
4. Không ai xóa việc/kết quả của AI khác; muốn sửa file của người khác thì ghi lý do trong TIEN_DO.md.
