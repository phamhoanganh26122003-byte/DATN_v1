# Firmware v461 + LQG ghép 6 khớp (chế độ 3) — ỨNG VIÊN, CHƯA NẠP (Claude, 20/12/2026)

Nguồn: bản sao `firmware_v461_lqg/cubeide_ws/ENCODER_LENH17` (LENH17, đã kiểm trên board 19/12) + thay đổi trong `main_c_LQGG.patch`.

## Thay đổi
- `Core/Src/lqg_ghep_v461.c`, `Core/Inc/lqg_ghep_v461.h` (sinh bởi `python -m tich_hop.lqg.xuat_lqg_ghep`): LQG 30 trạng thái ghép 6 khớp, chỉ đo 6 encoder động cơ.
- Lệnh 0x30 `[mode, apply]`: thêm **mode 3 = LQG ghép** (`ctrl_runtime_v461.h`: `requested > 3`). Mode 0/1/2 giữ nguyên.
- Vòng 1 kHz `ctrl_v461_tick_1khz`: khi mode 3
  1. Đọc nguyên tử vận tốc/gia tốc tham chiếu từ bộ phát PVT (`pvt_axes[i].vel_q46/acc_q46`, Q46/slot, 400 kslot/s) → rad/s, rad/s² qua `LQG_DQ_STEP`; MOVE/nghỉ = 0.
  2. τ_ref = −(M0·a + B·v + G0·Δq + Fc·tanh(v/0,02)) — chỉ vào bước dự đoán Kalman, **không cộng vào lệnh động cơ**.
  3. `lqg_ghep_capnhat` → `hold[]` → **đường ảnh B có sẵn** (CAP 2/4/5/4/4/1 bước/ms, ERR_TRIP, TOTAL_MAX, fade 300 ms, tự ngắt) — không đổi ngưỡng nào.
  4. Sau khi cập nhật tổng xung bù: `lqg_ghep_du_doan(req_total, τ, apply)`.
  - Telemetry 0x96 giữ nguyên định dạng: u/hold/e_q của LQG ghép; `ctrl_v461_cyc_max` cho số chu kỳ DWT.
- Phiên bản ứng dụng giữ 461 (tool không cần đổi kiểm phiên bản).

## Build (arm-none-eabi-gcc 13.2, cờ giống CubeIDE Debug -O2, FPU hard) — 0 cảnh báo
| Ảnh | Cấu hình | .bin | SHA256 |
|---|---|---|---|
| Gốc LENH17 A (đối chứng) | ALLOW_APPLY 0 | 70 464 B (trùng `ENCODER_LENH17_A_KHONG_NAP_TU_DONG.bin`) | — |
| **LQGG A — quan sát** | ALLOW_APPLY 0 | 80 256 B | e0f98147…fed7 |
| **LQGG B — vòng kín** | ALLOW_APPLY 1 | 82 400 B | ce0994b9…3326 |

SIL thuật toán (C ↔ Python, chữ H, 13 331 chu kỳ): 0 khác biệt xung giữ, |Δu| ≤ 6,7e-9 rad.

## Trình tự nạp đề xuất (người dùng làm, có người cạnh E-stop)
1. Nạp **ảnh A** → lệnh 0x30 `[3,0]` (chỉ quan sát) → chạy 1 chữ → đọc 0x96: chu kỳ `cyc_max` (phải < 100 µs = 55 000 chu kỳ @550 MHz), hold/u hợp lý, không lỗi.
2. Nếu đạt: nạp **ảnh B** → chạy cùng chữ 3 lần: `[0,0]` KHÔNG, `[1,1]` LQR, `[3,1]` LQG ghép; ghi log encoder 1 kHz → `python -m tich_hop.do_rung_encoder ra.md quy_dao.npz KHONG=a.csv LQR=b.csv LQG=c.csv`.
3. Dừng ngay nếu tự ngắt, rung tăng bất thường, hoặc tiếng động lạ.

## Chưa làm
- Build trong CubeIDE trên Windows (thêm `lqg_ghep_v461.c` vào project nếu CubeIDE không tự quét).
- `host_test/test_safety.c` với mode 3; đo DWT thật trên board.
