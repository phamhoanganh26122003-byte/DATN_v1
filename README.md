# Robot 6 bậc viết thư pháp chữ Việt

Đồ án biến ảnh chữ viết tay thành đường đi của bút cho robot 6 bậc, rồi bớt rung khi viết bằng bộ điều khiển LQR/LQG chạy trên STM32. Bộ điều khiển chỉ dùng encoder động cơ, không dùng IMU.

```mermaid
flowchart LR
  A["Ảnh giấy, video<br/>người viết"] --> B["1. Xử lý ảnh<br/>tách mực, tìm nét,<br/>thứ tự nét, góc bút"]
  B --> C["2. Tool điều khiển<br/>ghép chữ, lập lịch,<br/>kiểm an toàn, mô phỏng"]
  M["4. MATLAB<br/>tính K, L"] --> D
  C --> D["3. STM32<br/>phát xung, LQR/LQG<br/>mỗi 1 ms"]
  D --> E["Robot viết"]
  E -. "encoder" .-> D
```

## Tải về và chạy
1. Bấm **Code → Download ZIP**, giải nén **cả thư mục**.
2. Cài [Python 3.11 trở lên](https://www.python.org/downloads/), nhớ tích **Add python.exe to PATH**.
3. Mở thư mục cần dùng và làm theo bảng.

| Muốn làm gì | Làm thế nào | Cần thêm |
|---|---|---|
| Xem ảnh chữ biến thành đường bút | bấm đúp `1_xu_ly_anh\CHAY_XU_LY_ANH.cmd`, gõ `A` | Internet lần đầu |
| Gõ chữ, xem quỹ đạo, mô phỏng KHÔNG / LQR / LQG, xuất Excel | bấm đúp `2_tool_dieu_khien\CHAY_TOOL.cmd` | Internet lần đầu |
| Tính lại K, L và so với hệ số trong STM32 | mở `4_matlab_lqr_lqg\CHAY_TAT_CA.m`, bấm Run | MATLAB R2016b trở lên hoặc GNU Octave, không cần toolbox |
| Chạy thử bộ LQR/LQG bằng C, không cần mạch | xem `3_stm32_lqr_lqg\README.md` | trình biên dịch C (gcc) |

Lần đầu, hai file `.cmd` tự tải thư viện vào thư mục `.venv` ngay bên trong (tool khoảng 120 MB). Xóa `.venv` là gỡ sạch. Máy Linux, macOS: xem lệnh trong README của từng thư mục.

## Có gì trong từng thư mục
```text
DATN_v1/
├── 1_xu_ly_anh/            ảnh chữ → đường đi của bút, 8 bước ngắn để đọc và thuyết minh
│   ├── CHAY_XU_LY_ANH.cmd      bấm đúp để chạy
│   ├── cac_buoc/               b1…b8, mỗi bước một file
│   ├── du_lieu/34_chu/         mỗi chữ một thư mục: ảnh giấy, bút trong video, thứ tự nét
│   └── anh_minh_hoa/           ảnh kết quả từng bước
├── 2_tool_dieu_khien/      phần mềm chính, 5 tab
│   ├── CHAY_TOOL.cmd           bấm đúp để chạy (lần đầu tự gọi CAI_DAT.cmd)
│   ├── app.py                  giao diện
│   ├── tich_hop/               a_ghep_chu → b_lap_lich → c_kiem_an_toan → d_lqr_lqg → e_robot_that
│   ├── xu_ly_net_chu/          bộ xử lý nét đầy đủ và 34 chữ đã hoàn thiện
│   ├── du_lieu_chu/            danh mục chữ, số đo 5 dấu thanh
│   └── configs/                cỡ chữ, độ đậm nét, lọc êm: đổi ở đây
├── 3_stm32_lqr_lqg/        bộ điều khiển viết bằng C cho STM32H723
│   ├── Core/Inc, Core/Src      hệ số K, L và luật điều khiển
│   └── chay_thu_tren_may_tinh/ chạy thử bằng gcc
├── 4_matlab_lqr_lqg/       thiết kế LQR/LQG từ đầu
│   ├── CHAY_TAT_CA.m           chạy hết
│   ├── cac_buoc/               b1…b11, mỗi bước một file
│   └── du_lieu/                quỹ đạo mẫu, xung bù của mã C để so
└── 5_tai_lieu/
    ├── NGUYEN_LY_HOAT_DONG.md  nguyên lý từng khối, công thức, file tương ứng
    └── tham_khao/              34 bài báo theo chủ đề, kèm PDF của 8 bài được phép chia sẻ
```

Đọc lần đầu nên theo thứ tự: file này → [nguyên lý hoạt động](5_tai_lieu/NGUYEN_LY_HOAT_DONG.md) → README của thư mục cần dùng.

## Phần không kèm theo
Tab 5 của tool dùng để nối robot thật. Tab này cần giao diện điều khiển và firmware đầy đủ (phát xung, truyền thông, an toàn) của tác giả [Nvtalibaba](https://github.com/Nvtalibaba/DATN), giấy phép giữ mọi quyền nên repo này không sao chép. Không có phần đó, Tab 1 đến Tab 4 vẫn chạy đủ. Cách gắn vào khi đã được tác giả cho phép: xem `2_tool_dieu_khien/README.md`.

## Tình trạng (24/12/2026)
- Xử lý ảnh: 34/34 chữ và dấu chạy được. Tô lại từ chuỗi tọa độ cuối phủ đúng mực trung bình 95,2 %.
- Bộ hệ số LQR/LQG đang dùng: `0xDE7C2A6B`. Tool, mã C và MATLAB dùng cùng một bộ.
- Mọi con số giảm rung, sai số trong repo là **mô phỏng**. Số đo trên robot thật sẽ bổ sung sau.

