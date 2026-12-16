# LENH_ANTIGRAVITY_10 — BỎ GIỚI HẠN 29 000, VIẾT NHANH NHẤT THEO GIỚI HẠN THẬT CỦA STM32

Người giao: Claude điều phối — 16/12/2026 10:15
Yêu cầu người dùng (10:07): "vì đã chuyển sang stm32 nên tốc độ truyền và xử lý tăng lên k giới hạn ở 29000 nữa hãy làm cách nào để dữ liệu viết nhanh nhất có thể"
Luồng nhận: **"Điều Phối Tạm Thời Thay Codex"** (luồng "Dự Án" đang làm LENH 09c — phối hợp, pull --rebase, không ghi đè).

## 0. Claude đã kiểm firmware (chỉ đọc `firmware/ENCODER/Core/Src/main.c`)
- **Không có giới hạn 29 000 đoạn trong firmware STM32H723.** MOVE được nạp qua hàng đợi vòng `QUEUE_CAP 16` (dòng 518, 2180–2215) → truyền dạng dòng chảy, không giới hạn tổng số đoạn/file.
- Giới hạn thật (dòng 518–528, 2167–2201):
  - dt mỗi MOVE: 2000–60 000 µs, bội số 10 µs (reason 3).
  - |Δstep| ≤ 50 000·dt (STEP_LIMIT_HZ, reason 5).
  - |Δrate| ≤ 20 000·dt + 1e6/dt (ACCEL_LIMIT_HZ_S, reason 7), prev_rate = 0 đầu chuỗi.
  - Hàng đợi đầy → MOVE bị từ chối/latched (dòng 2180–2186) → PC phải gửi theo nhịp, không dồn.
  - USART1 460 800 baud 8N1.
- `MAX_SEGMENTS_TIMER4 = 29 000` chỉ còn trong tool (`tich_hop/dieu_khien.py` dòng 47, 395–715, 833, 963, 1059–1070; `tich_hop/lap_lich_khong_deu.py`) — di sản cũ.

## 1. Bỏ giới hạn 29 000 (giữ mọi giới hạn thật)
- Đổi `MAX_SEGMENTS_TIMER4` thành cờ di sản `GIOI_HAN_DOAN_CU` mặc định **TẮT**; bỏ chia phần chỉ vì số đoạn; quay về dt 20 ms (hoặc nhỏ hơn nếu có lợi) một phần.
- Giữ: kiểm MOVE reason 3/5/7 (Python + oracle C `move_oracle.dll`) 0 lỗi; IK, khớp, tilt ≤ 45°, B1 Z ≤ 1,60 mm, C6.
- **Kiểm băng thông truyền**: đo số byte/khung MOVE thực tế (gói nhị phân hiện dùng) → số MOVE/s tối đa ở 460 800 baud (trừ telemetry 21 về) và so với 1/dt. Nếu dt nhỏ vượt băng thông → dt_min = giá trị an toàn tính ra (ghi rõ công thức). Kiểm hàng đợi 16 không cạn/không tràn trong mô phỏng gửi (bộ gửi app.py/dieu_khien.py: cửa sổ gửi theo ACK/credit?).
- Rà mọi chỗ dùng 29 000 (app.py thông báo, test, HUONG_DAN, Excel) → cập nhật; test cũ về 29 000 sửa theo lý do mới, không xóa test an toàn khác.

## 2. Chế độ "Viết nhanh nhất" (mới, làm mặc định nếu đạt mục 3)
- Lập lịch tối ưu thời gian TOPP (`tich_hop/lap_lich_khong_deu.py`) + giới hạn giật S-curve, với giới hạn = min(firmware STEP 50 000 step/s & ACCEL 20 000 step/s² quy về từng khớp, giới hạn v/a khớp trong cấu hình hiện có). **Không nới giới hạn nào**; không sửa firmware; không đổi vi bước.
- Giữ ràng buộc hình học khi bút xuống theo cùng cung s: |dZ| ≤ 0,02 mm, |dXY| ≤ 0,05 mm; v = 0 tại hạ/nhấc bút.
- Quét để chọn mặc định: (a) TOPP tối đa; (b) TOPP + S-curve T_J 0,1/0,2/0,5 s; (c) + trần tốc độ bút trên giấy 20/40/60 mm/s và không trần.
- Bảng cho 'HOA', 'HOA QUẢ', 'A', 12 bài (V42.5, tỉ lệ chữ bật): d2, tổng thời gian, hệ số nhanh so với fit_timing 50/10 hiện tại (HOA 1702 s), MOVE 0 lỗi (Python + oracle C), max |dZ|/|dXY| cung s, B1 Z, IK, tilt, TCP_load_RMS và PSD e_v (có/không bù trước) → `results/A2_viet_nhanh_nhat.csv` + `results/A2_viet_nhanh_nhat.md`.

## 3. Chọn mặc định
- Mặc định = cấu hình **nhanh nhất** đạt đủ: MOVE 0 lỗi, băng thông đủ, hình học cung s, B1 Z, IK, tilt, khớp. Rung KHÔNG còn là cổng chặn (người dùng ưu tiên tốc độ) nhưng phải ghi rõ % tăng so với fit_timing và đề xuất 1 mức "êm hơn" làm lựa chọn thứ 2 trong ô Bộ lập lịch (Nâng cao).
- Tab 1 hiện thời gian dự kiến + "nhanh hơn ×N so với chế độ êm". Luồng 5 bước vẫn xanh với 'HOA'.

## 4. Kiểm & bàn giao
- pytest toàn bộ xanh; chụp lại `ket_qua/A3_giao_dien_luong_1_nut.png` với 'HOA' ở chế độ mới.
- Ghi [AG] vào TIEN_DO.md (số đều dẫn file), pull --rebase, commit + push.
- **Cấm**: mở COM, nạp firmware, chạy robot, sửa firmware, nới ngưỡng, xóa file (chuyển `_cu_*`), tắt máy. Feedforward TẮT trên robot thật, mode 0 mặc định.
