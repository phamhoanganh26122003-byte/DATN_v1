# LQG ghép 6 khớp — giảm rung chỉ bằng phản hồi encoder (20/12/2026, Claude)

**Yêu cầu người dùng (10:38–10:51):** rung là rung thật của robot, thu qua 6 encoder; phần giảm rung phải do LQR/LQG (không bù trước). Kết quả dưới đây là **mô phỏng** (`mo_phong_3_che_do` v461, ảnh B, lượng tử encoder/bước như firmware), chưa có số đo robot thật.

## Bộ điều khiển
- `tich_hop/lqg/lqg_ghep.py`: LQG 30 trạng thái ghép 6 khớp (góc/vận tốc động cơ + khâu cả 6 khớp, có tương tác quán tính/trọng lực, + trễ 0,48 ms). **Chỉ đo 6 encoder động cơ.** Kalman nhận mô-men tham chiếu τ_ref = −(M0·q̈_ref + B·q̇_ref + G0·Δq_ref + Fc·tanh(q̇_ref/0,02)) — **chỉ vào bộ ước lượng, không cộng vào lệnh động cơ** → phần giảm rung là do phản hồi LQG.
- Một bộ hệ số cố định cho mọi chữ (tư thế thiết kế = trung bình 34 chữ: −4,28 / 72,48 / −15,82 / 7,35 / −72,24 / −7,57°), rw = 1,0, HYST = 1,5 (chống dao động ±1 bước), J6 không bù (1 bước = 1,57 mrad, như v461).
- Giữ nguyên mọi ngưỡng an toàn: UMAX, RATE, CAP/ERR_TRIP/TOTAL_MAX ảnh B, v_motor.

## Nghiệm thu 34 chữ × 5 trường hợp (danh nghĩa, m 1,2 / 0,8, k 0,8 / 1,25) — `results/C20_lqg_ghep_34chu.csv`

| Chế độ | Rung đầu bút > 5 Hz | Rung đo bằng encoder (5–40 Hz, J1–J5) | TCP RMS | TCP max | 5 tiêu chí A9 |
|---|---|---|---|---|---|
| LQR v461 (đang nạp) | TB −0,1 % (min −2,7 %) | TB −0,1 % | 0,0 % | −0,1 % | 131/170 |
| LQG v461 (đang nạp) | TB −2,6 % (min −4,9 %) | TB −2,5 % | +2,3 % | −1,2 % | 68/170 |
| **LQG ghép (mới)** | **TB 62,3 % (min 49,4 %)** | **TB 47,0 % (min 15,3 %)** | TB 24,3 % | TB 29,3 % | **170/170** |

(% = mức giảm so với KHÔNG; số âm = rung hơn.)

- Rung đầu bút > 5 Hz ≥ 60 % ở 132/170 ca; yếu nhất: DAU_HUYEN (50–57 %), L (51–58 %), T (55–59 %), DAU_NANG m0,8 (49 %).
- Không tự ngắt, không chu kỳ giới hạn, phần bù cuối = 0, v_motor ≤ 0,57× SAFE ở mọi ca.
- **Encoder đặt phía động cơ** nên "rung đo bằng encoder" là rung phía động cơ. LQG dập rung khâu bằng cách cho động cơ chuyển động bù, nên rung phía động cơ giảm ít hơn (TB 47 %) so với rung đầu bút (TB 62 %). Rung khâu thật chỉ đo trực tiếp được bằng cảm biến phía tải (IMU đầu bút/encoder trục ra).

## Bản C cho STM32 (ỨNG VIÊN — chưa chép vào firmware, chưa nạp)
- `firmware_lqg_ghep/lqg_ghep_v461.c/.h` (header sinh bởi `python -m tich_hop.lqg.xuat_lqg_ghep`).
- **SIL C ↔ Python** (`scripts_claude/sil_lqg_ghep.py`, chữ H, 13 331 bước): xung giữ khác nhau **0**, |u_C − u_Python| ≤ **6,7e-9 rad**.
- Tải tính toán ước tính ~1,5 nghìn phép nhân-cộng float/ms (≈ 5–10 µs trên H723 550 MHz) — phải đo DWT trên board; ngân sách 100 µs.
- Cần thêm vào firmware: tính τ_ref từ PVT (q̇_ref, q̈_ref, Δq_ref) mỗi ms; gọi `lqg_ghep_step` thay `ctrl_step` khi chọn chế độ LQG ghép; truyền `ctrl_inj_taken` làm `inj_applied`.

## Giới hạn
- Mô hình tuyến tính tại một tư thế; chưa có khe hở bánh răng, tiếp xúc bút–giấy. Kết quả robot thật sẽ thấp hơn.
- Cách đo trên robot thật: mỗi chữ chạy KHÔNG / LQR / LQG-ghép cùng quỹ đạo, log telemetry 1 kHz → `python -m tich_hop.do_rung_encoder ra.md quy_dao.npz KHONG=a.csv LQR=b.csv LQG=c.csv`. Cần người giám sát cạnh E-stop.
