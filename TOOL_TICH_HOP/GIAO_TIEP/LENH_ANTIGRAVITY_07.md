# LỆNH ANTIGRAVITY 07 — TĂNG TỐC ĐỘ VIẾT (lập lịch không giãn đều) — Claude 15/12/2026 13:25

Người dùng 13:18: chữ viết quá chậm, xem code STM32 để tăng tốc. Chạy trong conversation **"Điều Phối Tạm Thời Thay Codex"** (đang rảnh). Không đụng việc định thời V42.5 của luồng "Điều Phối Dự Án Tool Tích Hợp" (LENH 06).

## 1. Kết luận của Claude sau khi đọc code (có dẫn chứng)

**Firmware STM32 KHÔNG phải nút thắt.** `firmware/ENCODER/Core/Src/main.c`:
- `STEP_LIMIT_HZ 50000` (dòng 520), `ACCEL_LIMIT_HZ_S 20000` (521), `QUEUE_CAP 16`, MOVE nhận `dt` 2–60 ms bội 10 µs (dòng 2167).
- Kiểm mỗi MOVE (dòng 2169–2201): `|Δstep| ≤ 50000·dt` (reason 5) và `|rate_mới − rate_cũ| ≤ 20000·dt + 1/dt` (reason 7).
- Thực đo (`results/A2_thoi_gian_34_ky_tu_V424_vs_V425.csv`, cột `*_sampled_rate_ratio`): 34 ký tự chỉ dùng **≤ 4,5 % (V42.4) / 5,25 % (V42.5) trần tốc độ** ở 50/50, ≤ 1–1,25 % ở 50/10. Motor gần như đứng yên phần lớn thời gian.

**Nút thắt là bộ lập lịch PC** `trajectory.fit_timing` (gọi từ `tich_hop/dieu_khien.py:472–479`):
1. **Giãn ĐỀU toàn pha**: chỉ cần 1 nút gấp (đổi vận tốc khớp lớn) là cả chữ bị kéo chậm theo. Chữ A V42.4: t nguồn 8,33 s → d2 111,12 s ở 50/50 (×13), 359,72 s ở 50/10 (×43) (`results/A2_chan_doan_chu_A_V424_vs_V425.csv`, cột `uniform_stretch` 13,3 / 43,2).
2. **Mặc định gia tốc thấp**: `DEFAULT_AMAX_RPS2 = 10` vòng/s² = 4000 STEP/s² (đọc từ `realtime.py`), trong khi firmware cho 20 000 STEP/s² (= 50 vòng/s² với 400 xung/vòng). A3/C4 đã chạy 50/50.
3. So sánh: planner robot cũ `NON_UNIFORM_V22` cho chữ A **44,1 s** (V42.4) — tức lập lịch không đều đã nhanh hơn `fit_timing` 50/50 khoảng 2,5 lần.

**Không đề xuất nới firmware** (ACCEL/STEP_LIMIT): trái ràng buộc an toàn "không nới ngưỡng"; chỉ người dùng quyết sau khi kiểm motor/driver thật.

## 2. Việc giao (theo thứ tự)

**2a. Bộ kiểm firmware giả lập (làm trước, bắt buộc).** Viết `tich_hop/kiem_move_firmware.py`: nhận chuỗi MOVE (dt_us, target STEP 6 trục) và áp ĐÚNG luật `main.c` dòng 2167–2201 (dt 2000–60000 µs, bội 10; `d ≤ 50000·us/1e6` nguyên; `rate = d·1e6/us` nguyên; `|Δrate| ≤ 20000·us/1e6 + 1e6/us` nguyên; rate trước = 0 ở đầu chuỗi). Test với kế hoạch hiện có (phải 0 lỗi) và với ca cố ý vi phạm (phải bắt được reason 3/5/7). Ghi `results/A2_kiem_move_firmware_tu_kiem.txt`.

**2b. Lập lịch không giãn đều**, sau cờ cấu hình, **mặc định TẮT**, đặt trong `TOOL_TICH_HOP/tich_hop/` (không sửa `giao_dien_dieu_khien_stm32` gốc):
- Giữ nguyên đường đi Q (cùng điểm nút, cùng nội suy hình học) — chỉ đổi phân bố thời gian.
- Thuật toán gợi ý: tham số hóa theo s (cung đường khớp), tính trần vận tốc ṡ_max(s) từ `max_rate` từng khớp, rồi quét tiến (ràng buộc gia tốc) + quét lùi (giảm tốc) kiểu TOPP-RA/time-optimal đơn giản; hoặc giãn **cục bộ** từng khoảng nguồn tới khi đạt luật rồi làm mịn. Phải bảo toàn cổng hiện có (tốc độ/gia tốc PC `max_rate/max_accel`, bút xuống/nhấc, preflight, `≤ 100 000 mẫu`, timer4 ≤ 29 000 đoạn/file).
- **Mọi kế hoạch xuất ra phải qua 2a với 0 lỗi.**

**2c. Đo trên 34 ký tự + 12 bài**, cả V42.4 và V42.5, mức 50/10 và 50/50: d2 `fit_timing` cũ vs mới, số đoạn, tỷ lệ dùng trần tốc độ, kết quả 2a → `results/A2_lap_lich_khong_deu_34_ky_tu.csv` và `results/A2_lap_lich_khong_deu_12_bai.csv`. Hình học (XYZ trên giấy, B1 Z, nghiêng) phải trùng — báo sai số đường đi lớn nhất giữa cũ/mới (mm).

**2d. Mô phỏng rung**: chạy C4/A3 cho chữ A và 2 bài (B1, B12) với lịch mới ở 50/50 → sai số TCP KHONG / có bù trước so với lịch cũ (lịch nhanh hơn có thể rung hơn; phải báo thẳng). File mới, không ghi đè.

**2e. Viết `results/A2_de_xuat_tang_toc.md`**: bảng thời gian trước/sau, khuyến nghị mức A mặc định (10 hay 50 vòng/s²) dựa trên rung mô phỏng, rủi ro, lệnh tái tạo. **CHỜ Claude duyệt** — không đổi mặc định, không đổi GUI.

## 3. Ràng buộc

Không sửa firmware, không nới STEP_LIMIT/ACCEL_LIMIT hay bất kỳ ngưỡng nào; không COM/nạp/chạy robot; không xóa file; không tắt máy. Mọi số có lệnh tái tạo. Nếu RAM trống < 4 GB thì chờ luồng kia xong bài nặng. Ghi `[AG]` vào TIEN_DO sau mỗi mốc, `git pull --rebase`, commit + push. Codex (có lượt lại sau 15:07) sẽ kiểm độc lập 2a và 2c.
