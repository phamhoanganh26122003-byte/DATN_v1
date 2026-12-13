# Bộ Excel 34 chữ/dấu — cao 60 mm, d1 = 3 mm

| Thành phần | Nội dung |
|---|---|
| 34_CHU/ | 34 Excel riêng, sheet QUY_DAO; 7 cột x, y, z, rx, ry, rz, t |
| TONG_HOP_34_CHU_H60_D1_3MM.xlsx | Tổng quan, quy ước và 34 sheet có RPY cùng đạo hàm bậc 1–4 |
| KIEM_TRA_DAU_RA.json | Đối chiếu dữ liệu lưu, chiều cao và đồng nhất nút d1 |
| MANIFEST.json | Nguồn, cấu hình và SHA-1 mã dùng để tính |

Chiều cao 60 mm theo hộp thân chữ của bộ xuất hiện tại; dấu phụ của chữ đi cùng tỷ lệ. Các dấu rời được chuẩn hóa riêng theo hộp thân của chính dấu. Bước 3 mm là khoảng cách XYZ giữa các nút d1, có thể có một bước dư hợp lệ dưới 2 mm ở đầu/cuối.

Góc tính bằng độ, R = Rz(yaw) Ry(pitch) Rx(roll), đúng quy ước bộ xuất robot. RPY robot suy từ trục bút theo quy ước minimal rotation; không phải phép đo độc lập góc xoắn quanh cán bút.

Thời gian là thời gian kế hoạch sau co giãn, không phải timestamp video hoặc đo thời gian thực của phần cứng. Chương trình Realtime có thể bỏ qua cột t tùy chế độ đọc Excel.

Đạo hàm bậc 1–4 tính theo thời gian kế hoạch, đơn vị độ/s^k. Đây là đạo hàm các thành phần Euler, không phải vector vận tốc góc của vật rắn. Phép fit cục bộ bậc 6 dùng 21 nút thời gian thực tế; các ô thiếu cửa sổ ở hai đầu được để trống kèm EDGE_WINDOW/INSUFFICIENT_WINDOW. Không thay giá trị thiếu bằng 0.

Nguồn V41_A2 đã tái lập đủ34 chữ theo số IoU/T lưu trước khi co giãn. Tính đúng cấu hình mới bằng scale_trajectory, retime_scaled, to_robot_rows và to_d1_knots hiện tại. Chỉ lấy dependency số học của thuật toán d1, không nhập mô-đun cũ bằng sys.path, không gọi IK/FK, COM hay firmware. Mã nguồn và dữ liệu gốc được giữ nguyên.
