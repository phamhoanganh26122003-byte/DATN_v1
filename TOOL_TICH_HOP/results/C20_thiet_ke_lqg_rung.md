# Thiết kế lại LQG nhắm rung khâu — 20/12/2026 11:45 (Claude, mô phỏng `mo_phong_3_che_do` v461, ảnh B, chữ H)

Chỉ phản hồi (không bù trước). % giảm so với KHÔNG. "rung encoder" = `do_rung_encoder` J1–J5, 5–40 Hz. Không lần tự ngắt nào.

| Cấu hình LQG (cấu trúc firmware, từng khớp) | τ_ref vào Kalman | TCP RMS | Rung TCP > 5 Hz | Rung encoder |
|---|---|---|---|---|
| v461 hiện tại | không | 2,5 % | −4,3 % | −6,2 % |
| v461 hiện tại | có | 0,7 % | 3,6 % | 5,8 % |
| r × 0,01 | có | 6,6 % | 35,9 % | 40,9 % |
| r × 0,01, q_el × 10, k_dm = 0 | không | 6,7 % | 8,3 % | 19,2 % |
| r × 0,01, q_el × 10, k_dm = 0 | có | 15,6 % | 39,1 % | 43,7 % |
| r × 0,001, q_el × 10, k_dm = 0, vùng chết 0 | có | 23,0 % | **41,3 %** | **46,1 %** |
| r × 0,0001, q_el × 10, k_dm = 0 | có | 25,1 % | 39,4 % | 44,1 % |
| q_el × 100 hoặc q_evl × 100 | có | mất ổn định (−150 … −280 %) | | |

- τ_ref = mô-men do quỹ đạo tham chiếu (M·q̈_ref + b·q̇_ref + G·Δq_ref + ma sát), chỉ vào bước dự đoán Kalman qua kênh E (firmware hiện truyền `tau = NULL` trong `ctrl_step` → cần thêm).
- Cấu trúc từng khớp dừng ở khoảng **41–46 %**. Nguyên mẫu LQG ghép 6 khớp (`scripts_claude/nguyen_mau_lqg_luc_tham_chieu.py`) đạt **61–68 %** rung > 5 Hz → phần thiếu là tương tác quán tính giữa các khớp. Muốn > 60 % cần LQG ghép (≈30 trạng thái; ước tính vài chục µs/chu kỳ trên H723, còn trong ngân sách 100 µs — phải đo).
- Mới chỉ chạy chữ H; chưa nghiệm thu 34 chữ, chưa kiểm ±20 %, chưa đủ 5 tiêu chí A9.
