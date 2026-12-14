# Phân tích `giao_dien_dieu_khien_stm32/realtime.py` để tích hợp A2 (không qua Excel)

Tài liệu đối chiếu mã nguồn trực tiếp từ `giao_dien_dieu_khien_stm32/realtime.py` (11.836 dòng, ~589 KB), `modules/trajectory.py` (2.170 dòng), và `modules/protocol.py` (272 dòng) nhằm gắn `QuyDao` trực tiếp vào bảng điều khiển ở bước A2 mà không xuất/nạp file Excel.

---

## 1. Đường nạp Excel hiện tại trong `realtime.py`

1. **Nút giao diện**:
   - `self.btn_load` (`realtime.py` L2261–2264): nút *"Nhập quỹ đạo"*, gọi `self._load`.
2. **Hàm điều phối nạp file**:
   - `App._load_excel(self, path)` (`realtime.py` L5971–5972): gọi thẳng `self._load(path)`.
   - `App._load(self, path=None)` (`realtime.py` L5974–6132):
     - Kiểm tra robot không đang chạy (`running`, `queue_estimate`, `firmware_moving`) tại L5976–5978.
     - Mở `filedialog.askopenfilename(...)` nếu `path is None` (L5979–5983).
     - Với `.xlsx` / `.xlsm` (L6001–6036):
       - Gọi `self._parse_and_validate_excel_d2(path)` để đọc Excel thành dict `raw` (`raw_d2`).
       - Lưu vào trạng thái: `self.raw_d2 = raw`, `self.raw_d2_points = raw["input_P"]`, `self.raw_d2_rpy = raw["input_RPY"]`, `self.raw_d2_rows = raw["input_rows"]`, `self.raw_d2_info = {"worksheet": ..., "xyz_columns": ...}`, `self.excel_path = path`, `self.load_generation += 1`.
       - Nếu đã nhập đủ `V max`, `A max`, `Bước d1 mm`, tự động đẩy sang luồng nền `self._load_excel_worker(...)` (L6119–6123).
3. **Trình đọc & kiểm tra Excel**:
   - `App._parse_and_validate_excel_d2(cls, path)` (`realtime.py` L5704–5969):
     - Mở workbook bằng `openpyxl.load_workbook(..., read_only=True, data_only=True)` (L5733).
     - Tìm cột `X, Y, Z` và tùy chọn `Rx, Ry, Rz` (mặc định `(180.0, 0.0, 0.0)` nếu thiếu, L5726).
     - Kiểm tra không có ô rỗng/lỗi công thức/NaN/Inf, giới hạn tọa độ, không có 2 điểm XYZ liên tiếp trùng nhau (`step_3d <= 1e-9` báo lỗi trừ khi trùng cả RPY thì gộp dòng), không có bước nhảy quá lớn (L5846–5946).
     - Gọi `modules.trajectory_legacy.tao_d1_di_qua_diem(points, angles, source_rows, None)` (L5960–5961) để dựng dict `raw_d2` chuẩn chứa `input_P`, `input_RPY`, `input_rows`, `removed_duplicate_rows`, `worksheet`, `xyz_columns`, `so_diem`, `chieu_dai_mm`.
   - `App._normalize_raw_d2_in_ram(self, raw_d2)` (`realtime.py` L2981–3040):
     - Chấp nhận `raw_d2` đã có sẵn trong RAM ở dạng `dict` chứa `input_P`, `input_RPY` (hoặc mảng `(N, 3)` / `(N, 6)` / `(N, >=7)`), điền mặc định `worksheet="RAM_D2"`, `xyz_columns=(0, 1, 2)`, `input_rows`, `removed_duplicate_rows`.
4. **Worker chạy sau nạp Excel**:
   - `App._load_excel_worker(...)` (`realtime.py` L6134–6160): gọi `_rt_sym("excel_cycle")(path, spacing, steps_per_degree=scales, info=info, max_rate=rates, max_accel=accelerations, raw_data=d.get("raw_d2"))`, rồi gọi `App._wire_segments(points, scales, rates, accelerations)` và đẩy sự kiện `("trajectory", ...)` về vòng lặp `_poll`.

> **Điểm mấu chốt để bỏ Excel**: `excel_cycle(...)` (`modules/trajectory.py` L605–685) đã có sẵn tham số `raw_data=...` (L633–634). Khi truyền `raw_data = qd.to_raw_d2()`, `excel_cycle` bỏ qua hoàn toàn `doc_d1_realtime_excel(path)` (L639) và không chạm tới bất kỳ file `.xlsx` nào!

---

## 2. Đường "Kiểm tra khả thi" và lập lịch quỹ đạo

1. **Nút & hàm gọi**:
   - `self.btn_validate` (`realtime.py` L2265–2268): nút *"Kiểm tra quỹ đạo"*, gọi `self._validate`.
   - `App._check_trajectory(self)` (`realtime.py` L6191–6192): alias gọi `self._validate()`.
2. **Hàm `App._validate(self)` (`realtime.py` L6194–6433)**:
   - Kiểm tra dữ liệu đầu vào: `raw_d2` (hoặc `excel_path`), `Bước d1 mm` (`timing_entries["Bước d1 mm"]`), `V max` 6 trục (`trajectory_vmax_entries`, mặc định `DEFAULT_TRAJ_VMAX_RPS = (50.0,)*6` ở L426), `A max` 6 trục (`trajectory_amax_entries`, mặc định `DEFAULT_TRAJ_AMAX_RPS2 = (10.0,)*6` ở L427).
   - Chuyển đổi giới hạn motor (vòng/s, vòng/s²) → giới hạn STEP (xung/s, xung/s²) qua `modules.trajectory.motor_limits_to_steps(vm, am)` (L5204, L6347) với `MOTOR_STEP_PULSES_PER_REV = 400`.
   - Tỉ số `scales` (STEP/độ) mặc định ở `realtime.py` L1749–1750: `ratios = (18, 70, 100, 33, 21, 1)`, `scales = [400 * r / 360 for r in ratios]`.
   - Tính digest O(1) qua `_compute_trajectory_digest(...)` (L6162–6188, L6360) để tái sử dụng nếu thông số không đổi.
   - Chạy thread `worker()` (L6378–6425):
     1. `raw_d2_norm = self._normalize_raw_d2_in_ram(raw_d2_ram)` (L6387)
     2. `checked = excel_cycle(excel_path or "chu_x.xlsx", excel_spacing, steps_per_degree=scales, info=info, max_rate=rates, max_accel=accelerations, raw_data=raw_d2_norm)` (L6388–6390):
        - Trong `excel_cycle` (`modules/trajectory.py` L680–681): giải IK toàn bộ điểm gốc qua `old.giai_ik(...)` (`dh_nghich.py` của `giao_dien`), nội suy bước `spacing_mm` cho đoạn viết `d2`, sinh đoạn nối `d1` (Home → điểm đầu) và `d3` (điểm cuối → Home) dạng quintic tối ưu thời gian theo `rates` và `accels`. Kết quả `checked` là danh sách `[t_s, q1_deg..q6_deg]`.
     3. `segments = self._wire_segments(checked, scales, rates, accelerations)` (L6397 → L5234–5235): gọi `modules.trajectory.to_segments(...)` để chuyển `checked` thành các đoạn `(interval_us, (s1..s6))`.
     4. `prepacked = self._prepack_move_payloads(segments)` (L6398 → L5237–5264): đóng gói nhị phân `<I6i` (28 byte/đoạn) qua `modules.protocol.segments_array_to_move_payloads`.
     5. `val_res = preflight_check_batch(checked, scales, max_rate=rates, max_accel=accelerations)` (L6407): kiểm tra giới hạn khớp, vận tốc, gia tốc trên toàn chuỗi.
     6. `adv_res = self._preflight_advanced_safety(checked, scales, rates, accelerations)` (L6410 → L6435–6518):
        - `preflight_jerk_accel_feasibility_check` (`modules.trajectory`, L6439–6448)
        - `check_workspace_and_self_collision_batch` (`modules.dh_thuan`, L6451–6463)
        - `couple_axis_time_scaling_envelope` (`modules.trajectory`, L6466–6479)
        - `nullspace_joint_limit_avoidance_batch` (`modules.dh_nghich`, L6482–6492)
        - `ik_branch_feasibility_and_dwell_margin_batch` + `jacobian_transpose_wrench_batch` (`modules.dh_thuan` & `dh_nghich`, L6495–6516)
     7. Đẩy sự kiện `('validation', generation, checked, segments, factor, None, limits_signature, requested_time, durations, extra_info)` vào hàng đợi `events`.
3. **Nhận kết quả trong `App._poll()` (`realtime.py` L7414–7487)**:
   - Lưu `self.points = points`, `self.segments = segments`, `self.plan = points`, `self.plan_limits`, `self.plan_phase_durations`, `self._prepacked_move_payloads`, `self._last_trajectory_info`, cập nhật badge `"valid"` và log chẩn đoán.

---

## 3. Đường lập lịch, ARM và truyền gói `MOVE` xuống STM32

1. **Khởi chạy (`App._start(self, require_homed=True)`, `realtime.py` L6599–6729)**:
   - Kiểm tra điều kiện an toàn trước khi gửi `ARM` (`L6614–6656`):
     - `app_version >= MIN_PAUSE_APP_VERSION` (29), `firmware_version == FIRMWARE_VERSION` (10; lưu ý từ A2/C1 với `SET_CTRL_MODE` sẽ hỗ trợ bản mới `APP_VERSION >= 462`).
     - `_is_ping_link_active()` (ACK PING trong vòng 0.5 s), `commissioning_locked == False`.
     - `on == True`, `homed == True` (khi `require_homed`), không có fault chặn (`faults`), hàng đợi MCU đang rỗng (`queue_estimate == 0`, `firmware_moving == False`).
   - Xác minh lại `preflight_check_batch` và `verified = self._wire_segments(pts, scales, rates, accelerations) == segs` (L6676–6682).
   - Kiểm tra điểm đầu quỹ đạo `pts[0]` trùng vị trí lệnh hiện tại `commanded` trong sai số ±1 STEP mỗi trục (L6698–6717).
   - Gửi lệnh `ARM` (`kind=2`, payload `b"\x01"`, L6720): `seq = self._send(ARM, b"\x01")`, lưu `self.arm_seq = seq`.
2. **Nhận `ACK(ARM)` và bắt đầu stream (`realtime.py` L7704–7754)**:
   - Khi `_poll()` nhận `ACK` khớp `self.arm_seq`:
     - Đặt `self.running = True`, reset lịch sử plot.
     - Gọi `self._begin_capture()` (L1942–1983) mở file `du_lieu/telemetry/run_YYYYMMDD_HHMMSS_ffffff.jsonl` (`modules.telemetry_capture.Capture`).
     - Gọi `link.start_stream(segs_now, prepacked_payloads=pre_pl)` (`Link.start_stream` L1042–1095): chuẩn bị buffer byte `28B` (hoặc `16B`) cho tất cả `MOVE` segments.
     - Gọi `self._pump()` (L7106–7154).
3. **Vòng bơm gói `MOVE` (`App._pump` L7106–7154 → `Link._service_stream` L1235–1335 → `Link._send_move_burst` L1117–1156)**:
   - `App._pump()` lặp mỗi 10 ms bằng `after(10, self._pump)`, gọi `link._service_stream(time.monotonic())` khi chưa `stream_done`/`stream_paused`.
   - `Link._service_stream` đọc `stream_queued` (từ gói `STATUS` STM32), tính số slot trống trong hàng đợi `QUEUE_CAP = 16` (chừa `safety_margin = 1`), đóng gói burst hoặc từng frame bằng `modules.protocol.pack_frame_into(..., MOVE, seq, payload)` (khung `0xA5 0x5A | kind | seq | len_u16 | payload | crc16_hqx`) và ghi xuống serial (`port.write`).
   - Khi `stream_done == True` (STM32 báo đã thực thi hết và hàng đợi trống), `_pump` kết thúc run, đóng `Capture` (sau 1200 ms) và cập nhật giao diện.

---

## 4. Đề xuất kiến trúc nhúng cho A2 (`tich_hop/dieu_khien.py` + `app.py`)

**Nguyên tắc**: KHÔNG sao chép 589 KB `realtime.py` vào `TOOL_TICH_HOP/app.py`. Thay vào đó, `tich_hop/dieu_khien.py` import trực tiếp các module lõi từ `giao_dien_dieu_khien_stm32/modules/` (với `sys.dont_write_bytecode = True`) và tái sử dụng `tich_hop/stm32_link.py` (Codex).

### Sơ đồ luồng dữ liệu A2 (0 file Excel trung gian)

```text
[Tab Ghép chữ]
   chuỗi, cỡ chữ, khoảng cách, vị trí giấy
        │
        ▼  tich_hop.ghep_chu.tao_quy_dao(...)
     QuyDao  (t_s, xyz_mm, rpy_deg, but_xuong, q_deg, meta)
        │
        ├──► Xem mô phỏng 2D/3D + đường bút + góc khớp (không qua Excel)
        │
        ▼  Nút "Kiểm tra khả thi" → tich_hop.dieu_khien.kiem_tra_quy_dao(qd, params)
   qd.to_raw_d2()  ──►  giao_dien/modules/trajectory.py:
                          excel_cycle(None, spacing_mm, raw_data=raw_d2, ...)
                          → to_segments(...) + preflight_check_batch(...)
                          → kiểm tra nâng cao (jerk, workspace/collision, s_t, kỳ dị)
        │
        ▼  Trả về KeHoachChay (points, segments, prepacked_28b, durations, warnings, ok)
        │
        ├──► [Chế độ Giả lập / Offline (không cần COM)]:
        │      chuyển thẳng points/segments sang tich_hop/lqg mô phỏng 3 chế độ (KHONG/LQR/LQG)
        │
        └──► [Chế độ Robot thật (qua stm32_link.py)]:
               1. Khi đứng yên: gửi SET_CTRL_MODE(mode, ap_dung)
               2. Kiểm tra điều kiện: ON, HOMED, faults==0, điểm đầu == commanded ±1 step
               3. Gửi ARM -> nhận ACK -> mở Capture run_*.jsonl (telemetry kiểu 21 schema 2 — chỉ encoder: q_ref, v_ref, q_enc, v_enc, u, xung bù, e_q, e_v; không dùng IMU)
               4. Stream MOVE burst từ prepacked_28b (không mở Excel, không qua App cũ)
```

### Các lưu ý kỹ thuật quan trọng cần xử lý ngay khi làm A2

1. **Khác biệt tham số DH giữa `xu_ly_anh/ROBOT_V2_2` và `giao_dien_dieu_khien_stm32`**:
   - `ROBOT_V2_2/ho_tro/thong_so_robot.py`: `A_MM = (55, 325, 0, 0, 0, 0)`, `D_MM = (132, 0, 0, 370, 0, 258)` (`d6 = 258 mm` tính cả cán bút dài).
   - `giao_dien_dieu_khien_stm32/modules/thong_so_robot.py`: `A_MM = (55, 320, 0, 0, 0, 0)`, `D_MM = (130, 0, 0, 360, 0, 136)` (`d6 = 136 mm`).
   - Kết quả kiểm 12 bài chuẩn V42.4 tại `ket_qua/A1_kiem_12_bai.csv` xác nhận `12/12` bài đều đạt `IK_OK(0)` dưới DH `giao_dien` (`d6 = 136 mm`). Tuy nhiên vì `d6` ngắn hơn 122 mm làm tâm cổ tay nằm thấp hơn khi bút chạm `z = 0`, vẫn cần lưu ý kiểm tra IK nếu đặt giấy lệch ra biên xa.
2. **Xử lý quỹ đạo dài / nhiều phần (`len(qd.meta["parts"]) > 1`)**:
   - `QuyDao` lưu cả mảng gộp liên tục `xyz_mm, rpy_deg` (`to_raw_d2()`) lẫn danh sách `parts` trong `meta["parts"]`.
   - `tich_hop/dieu_khien.py` cần kiểm tra số đoạn `len(segments)` và `d1` bước để khớp giới hạn bộ đệm `STM32` (và hỗ trợ chạy nối tiếp từng phần nếu người dùng muốn chia file như `B2/B3/B5/B7`, mỗi phần đều từ `QuyDao` trong RAM, không ghi Excel).
3. **Tách biệt lớp giao thức (Headless Controller)**:
   - Không kế thừa `App(tk)` từ `realtime.py` (vì gắn chặt widget `tkinter`, `StringVar`, `after()`).
   - Tách `tich_hop/dieu_khien.py` thành lớp thuần Python/NumPy (`KeHoachChay`, `DieuKhienQuyDao`) gọi thẳng hàm thuần túy trong `modules/trajectory.py`, `modules/dh_nghich.py`, `modules/dh_thuan.py`, `modules/protocol.py`, `modules/telemetry_capture.py`, và bọc `tich_hop/stm32_link.py` (do Codex viết). `app.py` chỉ làm giao diện Tk mỏng gọi `tich_hop.ghep_chu`, `tich_hop.dieu_khien`, `tich_hop.lqg`, `tich_hop.so_sanh`.
4. **Chế độ giả lập (không COM) cho kiểm thử**:
   - `DieuKhienQuyDao` hỗ trợ `gia_lap=True` (mock/virtual transport hoặc offline simulation) để các nút *"Kiểm tra"*, *"Chạy mô phỏng 3 chế độ"*, và *"Gửi & chạy (giả lập)"* test được toàn bộ luồng `QuyDao → excel_cycle → to_segments → preflight → stream MOVE giả lập → run_*.jsonl` trong `pytest`/`unittest` mà tuyệt đối không mở cổng COM.
5. **Lưu ý sàn lượng tử `dt_us = 10000` trong `excel_cycle` (`modules/trajectory.py` L768–774)**:
   - Khi `rates >= 15000` step/s và `accels >= 3000` step/s² (ví dụ mặc định `V max = 50 vòng/s`, `A max = 10 vòng/s²` cho `20000` step/s và `4000` step/s²), `excel_cycle` tự hạ `dt_us = 10000` (10 ms) nếu đường có góc nhọn. Lúc đó sàn lượng tử gia tốc `(1 / 0.01)^2 = 10000 step/s² > 4000 step/s²`, làm `fit_timing` có thể vượt giới hạn `100000` mẫu.
   - Ở A2 (`dieu_khien.py`), cần kiểm soát nhất quán cấu hình `dt_s` / giới hạn `max_rate, max_accel` (ví dụ `max_rate=50000, max_accel=20000` theo chuẩn firmware hoặc giữ `rates < 15000` / `accels >= 10000` khi `dt_us = 10000`) và báo lỗi thân thiện nếu chuỗi dài vượt trần `100000` mẫu.
6. **Không dùng IMU & Bù trước biến dạng (theo `HOP_DONG_DU_LIEU.md` mục 6 và schema 2)**:
   - Tab Thực nghiệm và `so_sanh.py` chỉ dùng tín hiệu encoder (`q_ref`, `v_ref`, `q_enc`, `v_enc`, `u`, xung bù, `e_q`, `e_v`, PSD `e_v` trong 1–100 Hz thay cho IMU).
   - Luồng điều khiển A2 chuẩn bị công tắc **Bù trước biến dạng** gọi `tich_hop.lqg.bu_truoc.bu_truoc_bien_dang(q_ref, t) -> (q_cmd, du)` trên PC trước bước lập lịch/gửi `MOVE`, mặc định **TẮT** cho tới khi người dùng thử thật.


