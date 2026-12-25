# Tool điều khiển robot viết thư pháp

Gõ chữ → xem đường bút → kiểm có chạy được không → mô phỏng KHÔNG / LQR / LQG → xuất Excel, hoặc nối robot thật.

## Chạy
**Windows**: bấm đúp `CHAY_TOOL.cmd`. Lần đầu nó gọi `CAI_DAT.cmd`: tạo `.venv`, tải thư viện (khoảng 120 MB, cần Internet) rồi tự kiểm. Cần Python 3.11 trở lên của [python.org](https://www.python.org/downloads/), có sẵn tcl/tk.

**Linux, macOS**: mở cửa sổ lệnh tại thư mục này (Linux cần thêm gói `python3-tk`):
```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python app.py
```

**Tự kiểm** lúc nào cũng được, không cần robot, khoảng nửa phút: `.venv\Scripts\python -m tich_hop.dung_chung.tu_kiem`. Dòng cuối phải là `KẾT QUẢ: ĐẠT`.

## Dùng lần đầu
1. **Tab 1**: gõ chuỗi ở ô *Chuỗi ký tự*, ví dụ `HOA`. Chiều cao chữ là chiều cao chữ a, o, tính bằng mm.
2. Bấm **Tạo & xem**, rồi **Kiểm tra khả thi**. Hoặc bấm **Chạy kiểm tra đầy đủ** để làm một lượt.
3. **Tab 3**: bấm **Mô phỏng KHÔNG / LQR / LQG**. Ba ô trên cùng là kết quả, đồ thị là góc, tốc độ, lệnh bù của khớp đang chọn.
4. Muốn lưu: **Xuất Excel…** ở Tab 1. File vào thư mục `ket_qua/`.

Có 34 chữ và dấu: A Ă Â B C D Đ E Ê G H I K L M N O Ô Ơ P Q R S T U Ư V X Y và năm dấu thanh. Chưa có F, J, W, Z và chữ số.

## Năm tab
| Tab | Để làm gì |
|---|---|
| 1. Ghép chữ | Nhập chữ, xem đường bút và góc bút, xuất Excel |
| 2. Điều khiển | Xem lịch gửi robot, chạy giả lập |
| 3. Mô phỏng LQR/LQG | So ba chế độ; chọn robot đúng mô hình, nặng và mềm hơn, hoặc nhẹ và cứng hơn |
| 4. Thực nghiệm | Mở lại file ghi của lần chạy giả lập hoặc thật |
| 5. Robot thật | Nối STM32, chạy và so ba chế độ trên robot (cần phần không kèm theo, xem dưới) |

## Thư mục
| Thư mục, file | Nội dung |
|---|---|
| `app.py` | Giao diện 5 tab |
| `tich_hop/` | Phần tính toán, chia theo đúng thứ tự làm việc. Mô tả từng file: [`tich_hop/README.md`](tich_hop/README.md) |
| `xu_ly_net_chu/` | Bộ xử lý nét đầy đủ, 34 chữ đã hoàn thiện. Mô tả: [`xu_ly_net_chu/README.md`](xu_ly_net_chu/README.md) |
| `du_lieu_chu/` | Danh mục chữ và số đo gốc của 5 dấu thanh |
| `configs/ti_le_chu_viet.json` | Tỉ lệ cỡ chữ, khoảng cách, độ đậm nét, lọc êm |
| `ket_qua/` | Tool tự tạo khi bạn xuất file |

## Chạy robot thật
Repo không kèm hai phần của tác giả [Nvtalibaba](https://github.com/Nvtalibaba/DATN), vì giấy phép của họ giữ mọi quyền: giao diện điều khiển Python và firmware STM32 đầy đủ. Nếu đã được tác giả cho phép:
1. Đặt thư mục `python` của họ vào `2_tool_dieu_khien/nguon_v461/python` (trong đó có `realtime.py` và `modules/`). Tab 5 sẽ mở được.
2. Thêm hai file `lqg_rung_khau_v461.c/.h` ở `3_stm32_lqr_lqg/Core` vào firmware và gọi mỗi 1 ms. Cách nối: `3_stm32_lqr_lqg/README.md`.

Khi chạy thật phải có người đứng cạnh nút dừng khẩn. Lần đầu hãy chạy chế độ KHÔNG bù, sau đó mới tới LQR, LQG.

## Lỗi thường gặp
| Hiện tượng | Cách xử lý |
|---|---|
| "Không có Python 3.11+ kèm tkinter" | Cài lại Python từ python.org, tích *Add python.exe to PATH* và *tcl/tk*. Bản Python từ Microsoft Store cũng dùng được |
| "pip install thất bại" | Kiểm tra Internet, tường lửa của trường hoặc công ty, rồi chạy lại `CAI_DAT.cmd` |
| "Thiếu file của repo" | Giải nén lại cả file ZIP, đừng kéo riêng thư mục này ra ngoài |
| Đường dẫn quá dài khi giải nén | Giải nén vào chỗ gần gốc ổ, ví dụ `D:\DATN` |
| Tab 5 báo không kèm giao diện robot | Đúng như thiết kế, xem mục trên |

