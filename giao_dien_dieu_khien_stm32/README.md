# STM32 Realtime Python application

> **Yêu cầu mới, chưa xác nhận đã triển khai:** Xem [YEU_CAU_DU_AN.md](../YEU_CAU_DU_AN.md). Các mô tả về khóa/cảnh báo và giới hạn bên dưới phản ánh mã ở thời điểm viết; khi sửa mã, áp dụng yêu cầu mới về nút bỏ qua cảnh báo, xung thật và giới hạn người dùng nhập.


Current commissioning guide: `../STM32/ENCODER/HUONG_DAN_ROBOT.txt`.
Protocol v8 defaults to a motion lock. On connection the application first
asks the STM32 for its running application version; protocol v8 and the
application label (for example, v17) are separate. A missing reply stays
unknown and blocks operation. See `../TIEN_DO.md` and `../BAN_GIAO.md` for
current verified hardware status.

## Run

From `thư mục gốc dự án hiện tại`:

```powershell
python python\realtime.py
```

`realtime.py` is the sole Python entry point at the `python` directory root. It opens the Tk interface; connect to a controller only after confirming the correct firmware, COM port, calibration and safe robot state. The GUI displays the application version returned by the board and separately warns if the PC source label differs; it never substitutes the local `main.c` label for a board response.

## Layout

| Path | Purpose |
|---|---|
| `realtime.py` | GUI and realtime application entry point |
| `modules/` | Protocol, trajectory planning, kinematics, robot configuration and offline views |
| `tests/` | Python tests and pytest import setup |
| `tests/fixtures/` | Workbook and C/HAL test fixtures used by host tests |

## Tests

Current takeover verification (18-11-2026): GUI source v93, firmware source/Debug ELF v32,
protocol v8. Hardware version is unknown until a real board answers the query.
See `../TIEN_DO.md#takeover-20261118-final` for the requirement matrix and fresh evidence.
`python -B tools/audit_offline.py` from `lam_viec` checks the original workbook and
renders six clearly labelled plan-only plots without opening COM.

Run all host tests from `lam_viec`:

```powershell
python -m pytest -q python\tests
```

The host integration tests use simulated MCU registers; they do not open a COM port or verify electrical behavior on a physical robot. The STM32 preflight script `STM32\ENCODER\verify_and_flash.ps1` invokes the test files under `python\tests`.

## Giao diện từ 16-11-2026

Xem [hướng dẫn giao diện](HUONG_DAN_GIAO_DIEN.txt). Cửa sổ tổng hợp có sáu chế độ; nhấp đúp đường/chú giải để ẩn riêng. Log telemetry tự mở trước MOVE và tự đóng sau kết thúc. Mục Hiệu chuẩn và các callback đồ thị kế hoạch/xuất CSV/ghi log thủ công đã được gỡ ở mã cũ; riêng nút chủ động bỏ qua cảnh báo an toàn để phát xung thật đang là Yêu cầu 1 hiện hành chờ AI lập trình triển khai lại trên giao diện. Trạng thái ON chỉ lấy từ STATUS MCU; board có thể từ chối yêu cầu ARM.
