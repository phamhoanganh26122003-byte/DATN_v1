# Rà soát độc lập firmware LỆNH 17 (`R18_ra_soat_firmware.md`)

- **Phạm vi chỉ-đọc:** [`firmware_v461_lqg/Core/Src/main.c`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/firmware_v461_lqg/Core/Src/main.c), [`Core/Inc/safety_v461.h`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/firmware_v461_lqg/Core/Inc/safety_v461.h), [`LENH17_main_c.patch`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/firmware_v461_lqg/LENH17_main_c.patch), [`README_LENH17.md`](file:///E:/GitHub/DATN_v1/TOOL_TICH_HOP/firmware_v461_lqg/README_LENH17.md). **Không sửa bất kỳ file firmware nào.**
- **Tóm tắt mức độ:** **1 nghiêm trọng** · **7 nên sửa** · **4 ghi chú**.

---

## 1. Tranh chấp ngắt (`DMA1_Stream4 = 0`, `TIM6 = 1`, `DMA2 / USART1 = 2`)

1. **[Nghiêm trọng] `TIM6` ghi `pause_accel_limit`, `feed_ramp_axis`, `feed_ramp_remainder`, `pause_requested` dùng chung với `DMA1_Stream4` mà không khóa ngắt và thiếu barrier trước `pause_requested`**
   - **Dòng code:** `main.c:2479-2488` (`TIM6_DAC_IRQHandler`, ưu tiên `1`) vs `main.c:4219`, `2902`, `2952`, `2967-2969` (`DMA1_Stream4_IRQHandler` -> `feed_ramp(32u)`, ưu tiên `0`).
   - **Kịch bản gây lỗi:** Khi kích hoạt giảm tốc mất liên lạc (`COMMLOSS_ACT_START_DECEL`), `TIM6` gán `pause_accel_limit[0..5]` (mảng không `volatile`), `feed_ramp_axis = AXES`, `feed_ramp_remainder = 0`, rồi mới đặt `pause_requested = 1` và gọi `__DMB()` *sau* `L2486`. Không có `__disable_irq()` lẫn `__DMB()` *trước* `pause_requested = 1`. Nếu `DMA1_Stream4` (ưu tiên `0`) ngắt chen vào giữa `L2481-2486`, `feed_ramp()` có thể đọc bộ `pause_accel_limit` nửa cũ/nửa mới, hoặc ghi đè `feed_ramp_axis` / `feed_ramp_remainder` trước khi `TIM6` đặt `pause_requested = 1`.
   - **Đề xuất sửa:** Bọc toàn bộ khối `L2480-2487` bằng `__get_PRIMASK()` / `__disable_irq()` / `__DMB()` (trước khi gán `pause_requested = 1`) / `__set_PRIMASK()` giống `ROBOT_PAUSE` (`main.c:4714-4727`).

2. **[Nên sửa] Cửa sổ `ctrl_stop_evt` có thể tắt nhầm vòng kín nếu `ROBOT_STOP` → `ROBOT_CTRL_MODE(m, 1)` xảy ra trong `< 1 ms`**
   - **Dòng code:** `main.c:1556` (`stop_now`), `main.c:2358-2365` (`ctrl_v461_tick_1khz`), `main.c:5388-5396` (`ROBOT_CTRL_MODE`).
   - **Kịch bản gây lỗi:** `stop_now()` đặt `ctrl_stop_evt = 1u` nhưng **không** gán `ctrl_v461_apply = 0u` ngay tại chỗ, mà chờ tới tick `1 kHz` tiếp theo của `ctrl_v461_tick_1khz()` mới reset. Nếu sau `ROBOT_STOP`, host bật lại `ROBOT_CTRL_MODE(1/2, 1)` trong `< 1 ms` trước lần gọi `ctrl_v461_tick_1khz()` kế tiếp (và `ROBOT_CTRL_MODE` không xóa `ctrl_stop_evt = 0u`), tick `1 kHz` kế tiếp sẽ thấy `ctrl_stop_evt == 1` và xóa `ctrl_v461_apply = 0`, vô hiệu hóa vòng kín vừa bật.
   - **Đề xuất sửa:** Đặt `ctrl_v461_apply = 0u;` ngay trong `stop_now()` (`L1556`) và thêm `ctrl_stop_evt = 0u;` khi `ROBOT_CTRL_MODE` chấp nhận đổi chế độ (`L5388`).

3. **[Nên sửa] Ranh giới kết thúc PVT (`dma_generating = 0`) giữa `TIM6` ghi `ctrl_inj_mailbox` và `DMA1` lấy hộp thư**
   - **Dòng code:** `main.c:2386-2414` (`ctrl_v461_tick_1khz`) vs `main.c:3389-3404`, `3787` (`dma_fill_half_pvt`).
   - **Kịch bản gây lỗi:** `ctrl_v461_tick_1khz()` đọc `gen = (dma_pvt_mode && dma_generating)` tại `L2386` (chưa khóa ngắt), sau đó mới khóa ngắt tại `L2400` để đẩy `d` vào `ctrl_inj_mailbox[i]` và cộng `ctrl_inj_req_total[i]`. Nếu `DMA1_Stream4` chen vào giữa `L2386` và `L2400` và hạ `dma_generating = 0`, hoặc `TIM6` ghi `mailbox` ở nửa buffer cuối khi đoạn sắp hết (`dma_generating` về `0` ở nửa buffer kế tiếp), lần `dma_fill_half_pvt()` sau vào `L3389` thấy `dma_generating == 0` nên **không rút `ctrl_inj_mailbox`**. Khi đó nếu `d` vừa kéo `ctrl_inj_req_total[i]` về `0`, `ctrl_inj_residual` (`L2412`: kiểm `ctrl_inj_req_total[i] != 0`) sẽ báo `0` dù `ctrl_inj_taken[i]` thực tế vẫn còn khác `0` trong động cơ.
   - **Đề xuất sửa:** Kiểm tra lại `dma_generating` ngay trong vùng `__disable_irq()` tại `L2400` trước khi ghi `ctrl_inj_mailbox`/`ctrl_inj_req_total`; đồng thời tính `ctrl_inj_residual` dựa trên `ctrl_inj_taken[i] != 0 || ctrl_inj_mailbox[i] != 0` hoặc cho phép `dma_fill_half_pvt()` rút `mailbox` nếu `dma_pvt_mode && ctrl_v461_apply` khi `mailbox != 0`.

4. **[Ghi chú] `ctrl_inj_mailbox`, snapshot `0x96` và ưu tiên NVIC `USART1/DMA2`**
   - **Dòng code:** `main.c:2398-2406`, `3391-3402`, `5413-5429`, `2057`, `2074`, `2090`, `2157`.
   - `ctrl_inj_mailbox` được bảo vệ đúng bằng `__get_PRIMASK()/__disable_irq()` ở cả `TIM6` lẫn `DMA1`; khung `0x96` đọc đồng bộ toàn bộ mảng dưới `__disable_irq()`. Lưu ý: comment tại `L2157` ghi `USART1/DMA2 (5, comm)` nhưng code khởi tạo thực tế đặt ưu tiên **`2`** (`L2057, L2074, L2090`) — vẫn thấp hơn `DMA1 (0)` và `TIM6 (1)` nhưng không đúng với comment.

---

## 2. Đường giảm tốc khi mất liên lạc

5. **[Nên sửa] Chế độ `ROBOT_MOVE` tốc độ cao (và `PVT` khi `FEED_OVERRIDE > 100%`) vượt quá timeout `1,2 s` của `COMMLOSS_DECEL_MAX_HALF_MS`**
   - **Dòng code:** `main.c:2481-2484` (`pause_accel_limit`), `main.c:964-965`, `1104`, `2958-2970`, `safety_v461.h:23`.
   - **Kịch bản gây lỗi:** Khi chạy `MOVE` (`dma_pvt_mode == 0`), `lim = FEED_RAMP_HZ_S = 20 000 Hz/s` kẹp luôn các trục `J2–J5` xuống `20 000 Hz/s` (thay vì `100k–120k Hz/s`). S-curve raised-cosine trong `feed_ramp()` (`L2965`) có hệ số $\pi/2 \approx 1,5708$, nên ở giới hạn `STEP_LIMIT_HZ = 50 kHz` thời gian giảm tốc là $1,5708 \times 50000 / 20000 \approx \mathbf{3,93\text{ s}} > 1,2\text{ s}$ (mọi `MOVE` `> 15,3 kHz` đều quá `1,2 s`). Hết `1,2 s`, `commloss_step()` kích `COMMLOSS_ACT_STOP` -> `stop_now()` cắt xung đột ngột giữa lúc đang chạy. Ngoài ra với `PVT`, trục `J1` tối đa `18 kHz / 24k` tốn $1,5708 \times 0,75 = \mathbf{1,18\text{ s}}$, sát biên `1,20 s` và sẽ chạm timeout `1,2 s` nếu `FEED_OVERRIDE > 102%` (cho phép tới `150%` → `1,77 s`).
   - **Đề xuất sửa:** Với `MOVE` có thể cho `pause_accel_limit[i]` dùng `commloss_decel_hz_s[i]` nếu `PAUSE` không vượt ràng buộc `TIM8`, hoặc tăng `COMMLOSS_DECEL_MAX_HALF_MS` lên `3000..4000` (`1,5..2,0 s` cho PVT ở `FEED_OVERRIDE` cao; hoặc `8400` nếu cần bao phủ cả `MOVE 50 kHz`).

6. **[Nên sửa] Mất liên lạc đúng lúc đang giảm tốc `ROBOT_PAUSE` của người dùng (`pause_requested == 1 && !paused`) bị cắt ngang `stop_now()`**
   - **Dòng code:** `main.c:2475`, `safety_v461.h:88-95`.
   - **Kịch bản gây lỗi:** `can_decel` đòi `!paused && !pause_requested`. Nếu người dùng vừa bấm `PAUSE` (`pause_requested = 1`, `moving = 1`, robot đang giảm tốc êm) rồi cáp USB tuột quá `200 ms`, `commloss_step()` thấy `can_decel == 0` nên trả `COMMLOSS_ACT_STOP`, gọi `stop_now()` cắt đột ngột thay vì chờ giảm tốc xong.
   - **Đề xuất sửa:** Nếu `pause_requested && !paused && moving && armed && permitted() && !dma_fault`, giữ cho quá trình giảm tốc hoàn tất tới `!moving || paused` rồi mới gọi `stop_now()`.

7. **[Nên sửa] E-STOP xảy ra trong lúc đang giảm tốc sau khi liên lạc UART đã hồi (`wd_any == 0`) khiến `g_commloss.state` còn kẹt ở `COMMLOSS_DECEL`**
   - **Dòng code:** `main.c:2472-2473`, `safety_v461.h:82-104`.
   - **Kịch bản gây lỗi:** Khi `wd_any == 1`, `hard_fault` (gồm E-STOP) đặt `g_commloss.state = COMMLOSS_DONE` và gọi `stop_now()` ngay (đúng thiết kế). Tuy nhiên nếu UART vừa nhận được khung mới (`wd_any == 0`, `safety_v461.h:84` giữ `COMMLOSS_DECEL` để dừng hẳn) rồi mới xảy ra E-STOP, `if(wd_any) g_commloss.state = COMMLOSS_DONE;` không thực thi. Tick sau `!wd_disconnect` thấy `c->state == COMMLOSS_DECEL` và `motion_ended == 1`, trả thêm `COMMLOSS_ACT_STOP` gọi `stop_now()` lần thứ 2 thừa.
   - **Đề xuất sửa:** Khi `hard_fault != 0`, luôn gán `g_commloss.state = COMMLOSS_DONE;` (không điều kiện `if(wd_any)`) và reset `g_commloss.state = COMMLOSS_IDLE;` trong `stop_now()`.

---

## 3. ALARM (`ROBOT_SAFETY_ALARM_STOP`)

8. **[Nên sửa] Cửa sổ ổn định `300 ms` (`on_half_ms`) tính chung cả 6 trục khi `ROBOT_ENABLE` bật dần từng nhóm trục**
   - **Dòng code:** `main.c:4665`, `2462-2463`, `safety_v461.h:34-47`.
   - **Kịch bản gây lỗi:** `driver_mask` khớp chính xác các trục đang bật qua `ROBOT_ENABLE` (`payload[0] & 0x3F`) và `ROBOT_ARM` (`63u` khi `driver_mask == 0`). Tuy nhiên `g_alarm_guard.on_half_ms` chỉ đếm chung theo `(driver_mask != 0)`. Nếu `ENABLE(0x01)` chạy `> 300 ms` rồi mới gửi `ENABLE(0x3F)` để cấp `ENA` cho các trục `J2..J6`, `on_half_ms` đã sẵn `>= 600`, làm trục `J2..J6` mất cửa sổ chống nhiễu `300 ms` lúc mới bật.
   - **Đề xuất sửa:** Lưu thời gian bật riêng theo từng trục hoặc đặt lại `on_half_ms = 0` khi `driver_mask` xuất hiện bit mới (`new_mask & ~old_mask`).

9. **[Nên sửa] Khoảng hở nhỏ (TOCTOU) giữa kiểm `g_alarm_guard.trip_mask` và `__disable_irq()` trong `ROBOT_ARM`**
   - **Dòng code:** `main.c:4842`, `4847`, `4853`.
   - **Kịch bản gây lỗi:** `L4842` chặn `ARM` khi đang chốt (`reason = 2`) nằm ngoài vùng khóa ngắt và không kiểm lại bên trong `__disable_irq()` tại `L4853`. Nếu `TIM6` chốt lỗi ngay giữa hai dòng khi `ENABLE` đã bật sẵn, `ARM` có thể đi qua một nhịp rồi mới bị tick `TIM6` kế tiếp tắt.
   - **Đề xuất sửa:** Kiểm tra thêm `g_alarm_guard.trip_mask != 0u` trong biểu thức `if(ROBOT_UNLIKELY(...))` tại `L4853`.

10. **[Ghi chú] Chốt và xóa chốt `ALARM` qua `ROBOT_STOP`**
    - **Dòng code:** `main.c:4689-4695`, `safety_v461.h:63-69`.
    - `alarm_guard_try_clear(&g_alarm_guard, read_alarm_majority3())` chỉ xóa `trip_mask` khi tất cả các trục đã chốt hiện không còn báo ALM (`alm_now & trip_mask == 0`), nên giữ nguyên hành vi khóa `ARM` nếu driver chưa hết lỗi. Lưu ý `ROBOT_BYPASS` (`bypass_alarm = 1`) không tắt kiểm tra `ALARM` (`L2463` chỉ loại trừ `bench_active`).

---

## 4. Kế toán bù xung (Ảnh B, `ROBOT_CTRL_ALLOW_APPLY = 1`)

11. **[Nên sửa] Độ trễ `1–2` half-buffer (`0,32..0,64 ms+`) giữa `ctrl_inj_taken` và `commanded` trong `e_raw = rel - (commanded - ctrl_inj_taken)` và đọc thiếu khóa ngắt tại `L2376`**
    - **Dòng code:** `main.c:2376`, `3397`, `4217`.
    - **Kịch bản gây lỗi:** `dma_fill_half_pvt()` cộng `take` vào `ctrl_inj_taken[i]` (`L3397`) ngay lúc nạp `pending_pulses` cho nửa buffer *tương lai*, trong khi `commanded[i]` chỉ cộng `dma_half_delta[half][i]` tại `L4217` sau khi DMA phát xong nửa buffer đó. Trong khoảng quá độ này (và kéo dài thêm nếu xung bù bị kẹp `MIN_STEP_GAP`), `commanded[i] - ctrl_inj_taken[i]` bị hụt đi `take` bước trước khi bước đó kịp phát ra động cơ; ngoài ra `L2376` đọc hai biến này trong `TIM6` (ưu tiên `1`) không dưới `__disable_irq()` nên `DMA1` (ưu tiên `0`) có thể cập nhật xen giữa.
    - **Đề xuất sửa:** Đọc cặp `(commanded[i], ctrl_inj_taken[i])` trong `__disable_irq()` cùng `sample_encoders()`, hoặc tách riêng bộ đếm phần bù *đã thực sự đi qua DMA* vào `commanded`.

12. **[Nên sửa] Điều kiện kéo bù `fade = (count == 0u)` ở `L2395` chỉ kéo trong `1` đoạn cuối (`<= 60 ms`), không đủ xả hết nếu tổng bù lớn hoặc nếu `count == 0` thoáng qua giữa chừng**
    - **Dòng code:** `main.c:2351-2354`, `2395`, `2412-2413`, `4474`, `1487-1507`, `1623-1624`.
    - **Kịch bản gây lỗi:**
      - `PVT_DT_SLOTS_MAX = 24000` giới hạn mỗi đoạn PVT tối đa `60 ms`. Vì `fade` chỉ bật khi `count == 0u` (đoạn cuối trong `q[]`), dù host nối 5 đoạn đứng yên `60 ms` (`300 ms` như LỆNH 17b), firmware chỉ kéo `fade = 1` ở **60 ms cuối cùng**, tối đa trả được `CAP × 60 = (120, 240, 300, 240, 240, 60)` bước — nhỏ hơn trần ngắt `CTRL_INJ_TOTAL_MAX = (140, 448, 640, 255, 163, 10)` trên `J1–J4`. Khi nhiễu lớn (`|req_total| > 120..300`), kết thúc quỹ đạo sẽ còn bù dư (`0x96[71]` bit 2) dù mô phỏng 300 ms bằng `gioi_han_anh_b` báo `0` dư. (Ở mức nhiễu `<= 2 mrad` như A9, `|hold|` ~ `10..40` bước nên `60 ms` vẫn đủ xả.)
      - Ngược lại, nếu trong khi truyền liên tục mà hàng đợi UART tạm rỗng xuống `count == 0` giữa đường, `fade` tự kích hoạt kéo về `0` sớm.
    - **Đánh giá `stop_now()`, `dma_producer_pos`, `emitted_in_seg` và tư thế mất kết nối:**
      - `emitted_in_seg` (`L3611`, `L3767-3782`) tách bạch hoàn toàn xung quỹ đạo Q46 khỏi `take`, không làm sai lệch đoạn `dp`.
      - `dma_producer_pos[i]` (`L3621`, `L3841`) và `commanded[i]` (`L4217`) cộng toàn bộ xung vật lý thực phát; khi `stop_now()` xảy ra giữa chừng, `dma_account_partial()` (`L1487-1507`) truy đọc `NDTR` cộng đúng số xung đã phát ra chân STEP trước khi `capture_disconnect_pose_snapshot()` (`L1623-1624`) chốt `disconnect_saved_steps/enc`. Chỉ khi quỹ đạo kết thúc bình thường mà còn `ctrl_inj_residual != 0` (không `stop_now()`), lệnh kế tiếp qua `L4474` sẽ lấy mốc `commanded[i]` đã bao gồm phần dư thay vì tọa độ host thuần.
    - **Đề xuất sửa:** Thêm cờ rõ ràng trong header đoạn `PVT_Q46` đánh dấu *đoạn đứng yên xả bù* (hoặc dùng đủ `300 ms` đầu cuối khi host báo kết thúc bài) để đồng bộ hoàn toàn với mô phỏng `A9`, thay vì phụ thuộc `count == 0u`.

---

## 5. Watchdog phần cứng `IWDG` (`ROBOT_ENABLE_IWDG = 1`, `IWDG_TIMEOUT_MS = 2000u`)

- **[Ghi chú — AN TOÀN]** Đã kiểm tra mọi đường chạy và vòng lặp sau `iwdg1_init()` (`main.c:5570`):
  - Vòng lặp chính `for(;;)` (`L5574-5677`) gọi `iwdg1_refresh()` mỗi vòng (`L5576`) và sau mỗi khối RX `<= 512 B` (`L5582`).
  - `ROBOT_SET_BAUD` (`L5232-5239`) giới hạn chờ TX `25 ms` có gọi `iwdg1_refresh()` trong vòng đợi; vòng chờ tắt DMA giới hạn `20 000` NOP (`< 0,1 ms`).
  - `uart_send()` (`L2788-2819`) giới hạn `20 ms / 4096` vòng và có `iwdg1_refresh()`; `adc3_poll_internal_sensors_1hz()` (`L932-955`) không chặn (`timeout 50 ms` non-blocking); `dma_route_test()` / `dma_engine_test()` giới hạn `< 5 ms`.
  - Đọc OTP Flash (`safe_read_sysflash_u16`, `L1771-1773`) chỉ chạy một lần khi khởi động trước `iwdg1_init()`; không có lệnh xóa/ghi Flash khi đang chạy; `DBGMCU->APB4FZ1_DBG_IWDG1` (`L5523`) và `iwdg1_stretch_if_active_from_warm_reset()` (`L3090-3100`) tránh reset khi nạp/debug qua CubeIDE.
  - **Lưu ý sai số LSI nội:** Giá trị nạp `RLR = 249` tính cho `LSI = 32 kHz` (`2,0 s`); với dải dung sai LSI của STM32H723 (`17..47 kHz`), ngưỡng reset thực tế có thể xuống `~1,36 s` ở `47 kHz`, vẫn an toàn rất xa chu kỳ vòng lặp chính (`<< 10 ms`).
