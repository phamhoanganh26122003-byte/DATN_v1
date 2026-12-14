# LỆNH KẾT THÚC — tự chạy đến xong, tổng kết, đẩy GitHub, tắt máy

Người dùng ra lệnh lúc 15/12/2026 01:31: chạy tự động không cần hỏi đến khi hoàn thành. Khi xong thì đóng gói tổng kết, đẩy GitHub rồi tắt nguồn máy. Dù chưa xong, trước khi dừng (hết token) mọi dữ liệu đã chạy được phải được tổng kết và đẩy lên GitHub.

Áp dụng cho Claude (điều phối), Antigravity (AG), Codex. Ai còn lượt thì người đó làm.

## 1. Đẩy liên tục (không chờ cuối)
- Sau MỖI mốc (một đợt A3, một bước C6, một lần test) phải `git add TOOL_TICH_HOP && git commit && git push` ngay. Không để kết quả chỉ nằm trên máy quá 30 phút.
- Không commit `.cache_chu/`, `.pytest_cache/`, file > 50 MB, file `.venv`.
- Trước khi một luồng hết lượt (còn khoảng 5 % ngữ cảnh hoặc báo sắp giới hạn): dừng tác vụ ở điểm lưu được, ghi mục vào `GIAO_TIEP/TIEN_DO.md`, commit, push, rồi mới dừng.

## 2. Điều kiện "HOÀN THÀNH"
1. A3: đủ 12 bài × 3 chế độ × có/không bù trước, có `results/A3_so_sanh_12_bai.csv` + png + meta.
2. C6: IoU V424/V425 đã đo cho 34 ký tự; 12 bài với v425 qua mọi cổng (B1 Z ≤ 1,60 mm; nghiêng ≤ 45°; giới hạn khớp/tốc độ/gia tốc; IK 0 lỗi; timer4). Nếu đạt hết thì bật công tắc v425 trong tool; nếu không thì giữ V42.4 và ghi rõ lý do.
3. Test A1, A2, Codex, C4 vẫn qua (`unittest discover -s TOOL_TICH_HOP/tests`).
4. `HUONG_DAN.md` + `CHAY_TOOL_TICH_HOP.cmd` chạy được.

Một hạng mục không thể xong (lỗi không sửa được hoặc hết thời gian) thì ghi "CHƯA XONG + lý do + cách tiếp tục" và vẫn tính là đã khép lại.

## 3. Đóng gói tổng kết (người làm cuối cùng)
Viết `TOOL_TICH_HOP/TONG_KET.md` (tiếng Việt), gồm:
- Tool làm được gì, cách chạy (1 lệnh).
- Bảng A3 (12 bài: KHÔNG / LQR / LQG, có/không bù trước).
- Bảng C6 (34 ký tự: B3x max V424 → V425, B1 Z, IoU) và bản đang bật trong tool.
- Test: số test qua/tổng, lệnh tái tạo.
- Firmware v462 schema 2: build 0 lỗi; quy trình thử thật an toàn (mode 0 quan sát trước; người dùng tự nạp, tự mở COM).
- Danh sách việc CHƯA XONG + cách tiếp tục.
- SHA commit cuối.
Mọi con số phải lấy từ file kết quả có thật; không bịa.

Sau đó commit `[TONG_KET] ...` + push, rồi kiểm `git status` sạch và `git log origin/main -1` trùng với `HEAD`.

## 4. Tắt máy (chỉ khi mục 3 đã push thành công)
- Đóng các tiến trình Python của dự án đang chạy (chỉ tiến trình mình đã mở).
- Chạy: `shutdown /s /t 300 /c "DATN: da tong ket va day GitHub, tat may sau 5 phut"`.
- Muốn hủy: `shutdown /a` trong 5 phút đó.
- Nếu push THẤT BẠI thì KHÔNG tắt máy. Ghi lỗi vào TIEN_DO, thử lại 3 lần cách 5 phút.

## 5. Ai làm khi nào
- Claude kiểm khoảng 45 phút một lần. Claude là người ra lệnh tắt máy khi mục 2–3 xong.
- Nếu quá 90 phút không có mục [CLAUDE] mới trong TIEN_DO, AG nắm điều phối (BAN_GIAO bản 2) và tự làm mục 3–4 khi điều kiện mục 2 xong.
- Nếu tất cả luồng sắp hết lượt cùng lúc: ưu tiên mục 1 (đẩy dữ liệu) và viết TONG_KET.md bản "TẠM", push. Bản tạm KHÔNG tắt máy trừ khi mọi tác vụ chạy nền đã kết thúc.

## Ràng buộc giữ nguyên
Không mở COM, không nạp firmware, không chạy robot. Chỉ sửa trong TOOL_TICH_HOP. Không nới ngưỡng an toàn, không giảm góc (k = 1,0). Không xóa file (chuyển vào `_cu_*`).
