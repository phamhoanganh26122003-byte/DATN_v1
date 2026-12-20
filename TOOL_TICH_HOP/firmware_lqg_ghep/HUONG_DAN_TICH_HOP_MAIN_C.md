# Tích hợp LQG ghép 6 khớp vào firmware v461 (ứng viên — Codex build, KHÔNG nạp)
Claude, 20/12/2026. File: `firmware_lqg_ghep/lqg_ghep_v461.c/.h` (SIL khớp Python: 0 khác biệt xung giữ, |Δu| ≤ 6,7e-9 rad).

## 1. Chế độ mới
- Lệnh 0x30 payload [mode, apply]: thêm **mode = 3 = LQG ghép** (0 KHÔNG, 1 LQR, 2 LQG v461 giữ nguyên). Bộ lọc độ dài khung 0x30/0x31 giữ nguyên (lỗi 19/12 đã sửa).
- Đổi chế độ chỉ khi robot đứng yên (như hiện tại). `ROBOT_CTRL_ALLOW_APPLY` giữ cờ ảnh A/ảnh B như cũ.

## 2. Vòng 1 kHz (`main.c` quanh dòng 2370–2410, hàm chạy `ctrl_step`)
- Giữ nguyên phần tính `yq[i]` (sai số encoder so với xung đã phát, rad) và toàn bộ ảnh B (CAP/ERR_TRIP/TOTAL_MAX, fade 300 ms, tự ngắt).
- Nếu `ctrl_v461_mode == 3`:
  1. Lấy tham chiếu khớp của đoạn PVT đang chạy tại thời điểm hiện tại: `dq_ref[j]` (rad, so với điểm đầu quỹ đạo), `v_ref[j]` (rad/s), `a_ref[j]` (rad/s²) — từ hệ số PVT đang phát (cùng nguồn với `pvt_*` hiện có). MOVE/đứng yên: v = a = 0.
  2. `tau[j] = -( Σ_c LQGG_M0[j][c]*a_ref[c] + LQGG_B[j]*v_ref[j] + Σ_c LQGG_G0[j][c]*dq_ref[c] + LQGG_FC[j]*tanhf(v_ref[j]/0.02f) )`.
  3. `lqg_ghep_step(&lqgg, yq, tau, ctrl_inj_taken, apply_eff, hold)` rồi dùng `hold[]` ở đúng chỗ đang dùng `ctrl_v461.hold[]` (mục tiêu xung bù cho ảnh B).
  4. Khi tự ngắt / fade / rebase: `lqg_ghep_reset(&lqgg)`.
- Đo `DWT->CYCCNT` như LQG hiện tại; ước tính ~1,5 nghìn MAC float/ms (≈ 5–10 µs @550 MHz); ngưỡng 100 µs.

## 3. Telemetry
- 0x96 thêm mã chế độ 3; giữ q_enc/v_enc 1 kHz để `tich_hop/do_rung_encoder.py` đo rung thật (KHÔNG / LQR / LQG ghép cùng chữ).

## 4. Kiểm trước khi đưa người dùng nạp
- Build CubeIDE 0 lỗi 0 cảnh báo mới; `host_test/test_safety.c` vẫn đạt; SIL `scripts_claude/sil_lqg_ghep.py` 0 khác biệt.
- Không đổi ngưỡng ảnh B, UMAX, RATE, SAFE. Không nạp, không mở COM.
