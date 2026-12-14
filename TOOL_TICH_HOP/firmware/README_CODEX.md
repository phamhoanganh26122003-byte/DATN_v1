# Firmware tích hợp — chỉ build offline

Nguồn SHA1 trước sửa: NGUON_SAO_CHEP.txt. Không sửa nguồn bên ngoài TOOL_TICH_HOP.

- `BUILD_LQG.cmd` chỉ build, tuyệt đối không flash/COM. Python3, STM32CubeIDE hoặc ARM_GCC là đường dẫn arm-none-eabi-gcc.
- Firmware v462, protocol11. Boot KHONG/observe. SET_CTRL_MODE22 payload mode/apply; chỉ idle. Mode0 luôn bỏ apply.
- LQR dùng proxy phía motor ql=qm/wl=wm/d=0; không phải đo trạng thái tải thật. LQG sáu trạng thái.
- CO_IMU=0 mặc định. Bật bằng biến môi trường CO_IMU=1 lúc build sau khi xác nhận I2C1 PB8/PB9 (đang giả định). Không dùng IMU để phản hồi điều khiển.
- Tham số cảm biến: ±2g, ±250dps, gyro DLPF176Hz, accel DLPF~99Hz, sample divider0 ở1kHz; tham chiếu [TDK ICM20602 DS-000176](https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/ds-000176-icm-20602-v1.1.pdf).
- ISR time gửi DWT cycles; CHƯA đo trên bo, không được nói đạt50%. Người dùng tự kiểm timing/bus/wiring khi chạy thật theo quy trình riêng.
- Telemetry21 có lượng tử, overflow flag và page chậm. Đọc HOP_DONG_DU_LIEU.md trước khi phân tích dữ liệu.
