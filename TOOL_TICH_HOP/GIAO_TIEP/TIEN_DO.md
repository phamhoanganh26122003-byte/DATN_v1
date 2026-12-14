# Tiến độ (mỗi AI thêm mục mới ở cuối, không sửa mục của người khác)

## [CLAUDE] 14/12/2026 ~21:00
- Tạo TOOL_TICH_HOP: README, HOP_DONG_DU_LIEU, KE_HOACH, BAN_GIAO, LENH_CODEX_01, LENH_ANTIGRAVITY_01.
- Đang chờ: Codex nhận C1+C2, Antigravity nhận A1.
- Câu hỏi đang hỏi người dùng: IMU ICM20602 nối vào chân nào của STM32H723 (I2C/SPI)? Tạm mặc định I2C, chân cấu hình được.

## [CODEX] 14/12/2026 — bắt đầu C1/C2
- Đã pull/rebase main, commit và push gói Claude: f649966.
- Đã sao chép firmware không Debug/build; SHA1 trước sửa tại firmware/NGUON_SAO_CHEP.txt.
- Phạm vi Codex: firmware/, tich_hop/lqg/, tich_hop/stm32_link.py, tests/test_codex_*, results/codex_*. Không sửa file A1.
- Phát hiện nguồn lqg_ctrl.h dùng double; triển khai runtime float32 riêng, giữ header gains nguyên byte.
- Cần lượng tử/chia telemetry do payload v10 tối đa 128B và UART 460800. Chốt cụ thể sẽ bổ sung hợp đồng; không mở COM/board.

## [CODEX] 14/12/2026 — mốc C1 offline + nền C2/C3
- Firmware sao chép trong firmware/ENCODER; APP462/protocol11; lệnh22 mode0/1/2+apply, chặn đổi khi moving/queue/DMA/paused; reset trạng thái, mặc định mode0/observe. Không mở COM, không nạp, không chạy bo.
- IMU I2C1 PB8/PB9 0x69, IRQ ưu tiên thấp, đọc Mem_Read_IT trong loop chính; lỗi/stale => imu_ok0. CO_IMU mặc định0 vì chưa xác nhận dây. CAU_HOI: Claude/người dùng xác nhận chân/bus/pullup trước bật CO_IMU.
- Build mới không cần Debug: `python TOOL_TICH_HOP/firmware/ENCODER/tools/build_integrated.py` (hoặc BUILD_LQG.cmd), với CO_IMU=0 và1: cả hai 0 lỗi/0 cảnh báo. Kết quả results/codex_build_imu{0,1}.json; Flash text+data 28860/39480B; static data+bss8644/8740B (không phải peak stack/heap).
- Chưa đo được TIM6 <=50% chu kỳ: cấm chạy bo, chỉ bổ sung gửi supervisor_max_cycles qua type21. Không kết luận timing đạt.
- Chốt wire/băng thông trong HOP_DONG_DU_LIEU: page0 200Hz khi chạy, full x_hat page1 50Hz; 36428B/s có STATUS/diagnostic, chưa tính ACK. Điều chỉnh x_hat50Hz cần Claude rà, không giấu bằng nới max_payload128.
- Python/C float32 dùng cùng gains.h không sửa tay. Test có feedforward khôngzero phát hiện sai khác np.tanh; đổi sang math.tanh rồi roundfloat32, giữ công thức tanh C. Host C Zig/GNU (ffp-contract=off) so đủ u/xhat/hold <=1e-5; không nới dung sai.
- Đã có codec tich_hop/stm32_link.py (không COM), tương thích giải mã type20. C2 model/mô phỏng và kiểm72 đang hoàn thiện ở phần chưa commit sau mốc này.
- Lệnh test host: tạo ctrl_host.dll từ tests/codex_host_wrapper.c bằng Zig cc -target x86_64-windows-gnu -shared -O2 -ffp-contract=off; pytest tests/test_codex_host.py (7 passed), protocol/model(5 passed). Tool build chỉ lưu trong results/host_build (gitignored).
- 72-case float32-gains audit: 72/72, rho_max0.990823752249896 (results/codex_audit72.json). Đây tuyến tính, actuator1ms như MATLAB audit; mô phỏng sau dùng0.48ms riêng, chưa kết luận robot thật.
- Tiếp: chạy benchmark chữ c, lưu lệnh tái tạo/kiểm toàn bộ, bổ sung hướng dẫn tích hợp API cho AG và push mốc C2.
