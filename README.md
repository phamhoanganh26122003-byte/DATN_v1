# Robot 6 bậc viết thư pháp chữ Việt

Đồ án sử dụng đầu vào là video viết chữ thư pháp được nhóm viết 34 kí tự ứng với 34 chữ và dấu của bảng chữ cái tiếng việt. Sau khi sử dụng sử lý ảnh để tạo ra chuỗi quỹ đạo của từng kí tự nhóm thực hiện ghép kí tự lại thành các từ có nghĩa. Thiết kế mạch điều khiển sử dụng vi điều khiển STM32 để điều khiển ra lệnh cho robot đúng quỹ đạo mong muốn. Áp dụng bộ điều khiển lqg để giảm rung cho cánh tay 6 bậc.

## Tải về và chạy
1. Bấm **Code → Download ZIP**, giải nén **cả thư mục**.
2. Cài [Python 3.11 trở lên](https://www.python.org/downloads/), nhớ tích **Add python.exe to PATH**.
3. Mở thư mục cần dùng và làm theo bảng.
## Cấu trúc thư mục
DATN_v1/
├── 1_xu_ly_anh/            sử dụng thư viện opencv để xử lý video trích xuất nét để tạo ra quỹ đạo đúng phục vụ cho điều khiển chạy quỹ đạo robot.
│   ├── CHAY_XU_LY_ANH.cmd     tool hỡ trợ tạo quỹ đạo sau khi nạp dữ liệu input là video viết chữ thư pháp vào.
│   ├── cac_buoc/               Code các bước để thực hiện quy trình ra được đầu ra là chuỗi quỹ đạo là tạo độ góc xoáy theo thời gian thực của kí tự được video đưa vào.
│   ├── du_lieu/34_chu/         Bao gôm dữ liệu các kí tự đã được xử lý và video input đầu vào của 34 kí tự.
│   └── anh_minh_hoa/           Kết quả minh họa sau khi chạy ở tool CHAY_XU_LY_ANH.
├── 2_tool_dieu_khien/          Tool tích hợp điều cả ghép kí tự và điều khiển robot.
│   ├── CHAY_TOOL.cmd           Khởi động giao điện của tool.
│   ├── app.py                  giao diện
│   ├── xu_ly_net_chu/          bộ xử lý nét đầy đủ và 34 chữ đã hoàn thiện
│   ├── du_lieu_chu/            danh mục chữ, số đo 5 dấu thanh
│   └── configs/                cỡ chữ, độ đậm nét, lọc êm: đổi ở đây
├── 3_stm32_lqr_lqg/        bộ điều khiển viết bằng C cho STM32H723
│   ├── Core/Inc, Core/Src      hệ số K, L và luật điều khiển
│   └── chay_thu_tren_may_tinh/ chạy thử bằng gcc
├── 4_matlab_lqr_lqg/       thiết kế, mô phỏng LQG trên matlab 
│   ├── CHAY_TAT_CA.m           Sử dụng các khối để mô hình hóa hệ thống của bộ điều khiển trên matlab
│   ├── cac_buoc/               Các bước thực hiện từ xuất file simulink từ file solidwork đến hoàn thiện bộ điều khiển.
│   └── du_lieu/                Dữ liệu các chữ bao sau khi xuất để chạy thử mô phỏng trên hệ thống.
└── 5_tai_lieu/
    ├── NGUYEN_LY_HOAT_DONG.md  nguyên lý từng khối, công thức, file tương ứng
    └── tham_khao/              34 bài báo theo chủ đề, kèm PDF của 8 bài được phép chia sẻ


## Tình trạng (24/12/2026)
- Xử lý ảnh: 34/34 chữ và dấu chạy được. Tô lại từ chuỗi tọa độ cuối phủ đúng mực trung bình 95,2 %.
- Bộ hệ số LQR/LQG đang dùng: `0xDE7C2A6B`. Tool, mã C và MATLAB dùng cùng một bộ.
- Mọi con số giảm rung, sai số trong repo là **mô phỏng**. Số đo trên robot thật sẽ bổ sung sau.

