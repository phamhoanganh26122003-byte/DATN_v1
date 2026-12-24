# TOOL_TICH_HOP — giao diện điều khiển + xử lý (bản mới nhất, C55 23/12/2026)

Một giao diện Python (Tk) cho robot 6 trục viết thư pháp:
**nhập chữ → ghép chữ (xử lý ảnh V42.5) → kiểm khả thi / lập lịch → mô phỏng KHÔNG / LQR / LQG → chạy robot thật qua STM32**.
Code nhúng STM32 tương ứng nằm ở `../../firmware_stm32_lqr_lqg/`.

## Chạy
1. Python 3.11 trở lên (python.org, có tcl/tk). Lần đầu cần Internet.
2. Bấm đúp `CHAY_TOOL_TICH_HOP.cmd`. Lần đầu nó tự chạy `CAI_DAT_MOI_TRUONG.cmd`: tạo `.venv` từ `requirements.txt` rồi tự kiểm.
3. Tự kiểm lúc nào cũng được, không cần robot: `.venv\Scripts\python -m tich_hop.tu_kiem`. Đã chạy đạt trên Windows với Python 3.13.0.

## Nội dung thư mục (chỉ những gì cần để chạy)
| Thư mục / file | Vai trò |
|---|---|
| `app.py` | giao diện chính (5 tab: ghép chữ, điều khiển, mô phỏng LQR/LQG, thực nghiệm, robot thật) |
| `tich_hop/` | lõi: ghép chữ, lập lịch PVT, kiểm firmware, mô phỏng; `tich_hop/lqg/` là LQR/LQG (`lqg_toi_uu.py`); `du_lieu_robot.py` là kênh 0x30/0x31/0x96/0x97 + ghi/so sánh dữ liệu robot thật |
| `xu_ly_anh_v425/` | xử lý ảnh V42.5 (ghép nét, điểm sạch, nối thẳng) |
| `du_lieu_chu/` | dữ liệu 34 chữ (catalog + kết quả trích nét) và bộ lập lịch ROBOT_V2_2, chép từ gói xu_ly_anh |
| `tich_hop/nguon_mo/` | động học, lập lịch tự viết; tool tự dùng khi không có `nguon_v461` (bản tải từ GitHub): đủ cho Tab 1–4, không nối robot thật |
| `nguon_v461/python/` (không kèm trên GitHub) | bảng STM32 v461 (`realtime.py`) và các module động học / giao thức của robot thật |
| `results/lq*_gains_v461.h` | hằng số encoder / bước của v461 |
| `configs/` | cấu hình tỉ lệ chữ Việt, độ đậm nét |
| `results/robot_that/` | log robot thật 1 kHz; `results/sao_luu_firmware/` là firmware đọc từ board ngay trước lần nạp gần nhất |
| `results/so_sanh_rung/` | ảnh và bảng tạo ra khi bấm "Rung từng khớp…" ở Tab 3, mỗi chữ một bộ, lần sau ghi đè |
| `scripts/mo_phong_34_chu.py` | chạy lại bảng giảm rung 34 chữ với bộ hệ số đang dùng |
| `tests/` | kiểm thử: `.venv\Scripts\python -m pytest tests` |

## Chống rung giật (C53, C54)
- **Chuỗi tọa độ êm** là mặc định: `tich_hop/lam_tron_net.py` làm tròn góc gãy giữa các điểm (lệch nét ≤ 0,33 mm), bộ lập lịch "Êm, chống giật" đổi gia tốc từ từ trong 0,14 s, tối đa 15 vòng/s² và 7,8 vòng/s. Từ C54 lịch này đi thẳng tới robot; trước đó giao diện điều khiển tự lập lịch lại nên robot chưa chạy lịch êm. Muốn viết nhanh như trước: Tab 1 → Nâng cao → Bộ lập lịch.
- **Bù trực tiếp mô-men (C54)**: LQR/LQG bù trước phần trọng lực, quán tính của quỹ đạo, K chỉ lo phần rung còn lại.
- **LQG tự về LQR** khi encoder dao động: STM32 đo phần dư encoder mỗi 1 ms, vượt ngưỡng thì tắt phần bù theo encoder trong 50 ms. Bảng So sánh ghi "encoder dao động → tự về LQR".

## Độ đậm nét (C55)
Mọi chữ và dấu trong chuỗi có bề rộng nét trung bình 0,14 lần cỡ chữ (5,6 mm ở cỡ 40 mm), như viết bằng cùng một cây bút; chỗ thanh chỗ đậm trong từng chữ giữ nguyên tỉ lệ. Trước đó dấu thanh ấn hết 8 mm thành một cục, còn B, D, Q, Y mảnh như sợi chỉ. Muốn nét đậm hay mảnh hơn: sửa `be_rong_u` trong `configs/ti_le_chu_viet.json`; muốn như cũ: `"bat": false`. Mã: `tich_hop/do_dam_net.py`.

## Tự dọn bản cũ (C55)
Vài giây sau khi mở, và sau mỗi lần nạp, tool xóa file cũ do chính nó tạo: bộ nhớ đệm chữ, Excel tạm, ảnh so sánh kiểu cũ, sao lưu firmware (giữ bản mới nhất). Không đụng tới log robot thật và file bạn tự đặt vào. Mã: `tich_hop/don_ban_cu.py`.

## Mô phỏng và robot thật
- **Tab 3 "Mô phỏng LQR/LQG"**: chỉ mô phỏng trên máy tính, không gửi gì xuống robot. Mô phỏng trọn đường HOME → viết → HOME.
  - Ô **Robot mô phỏng**: chọn robot đúng mô hình, nặng và mềm hơn, hoặc nhẹ và cứng hơn. Robot đúng mô hình thì LQR và LQG gần trùng nhau là bình thường, vì Kalman không có gì để sửa.
  - Bảng "Rung từng khớp…" có hai loại số: rung **khâu** (cái làm rung đầu bút, cần giảm) và rung **động cơ** (encoder đo được; có thể tăng, vì động cơ cố ý đi lệch để bù cho khâu).
- **Tab 5 "Robot thật"**: nơi duy nhất nạp firmware và điều khiển robot thật. Firmware đi cùng là `../../firmware_stm32_lqr_lqg/` (một bản duy nhất, dùng cùng bộ hệ số với Tab 3).

## Chạy robot thật (người dùng tự làm, có người đứng cạnh nút dừng khẩn)
Mở tool là vào thẳng Tab 5: giao diện điều khiển của `E:\GitHub\DATN_code_goc` (`realtime_gon.py`) nằm ngay trong tab, thêm một dải lệnh ở trên. Tool đọc file đó tại chỗ, không chép vào repo, không sửa; chỉ đổi chữ hiện trên màn hình: STEP → **góc mong muốn**, ENCODER → **góc thực tế**. Dòng chữ cam **Bước tiếp** nhắc việc cần bấm.
1. **Nạp firmware**: cắm ST-LINK → bấm **NẠP LQR/LQG (mới nhất)** → đọc hộp xác nhận (tắt nguồn động lực, đỡ cánh tay) → OK. Tool tự làm phần còn lại:
   - ngắt cổng COM nếu bảng đang nối (robot đang chạy hoặc đang nhả phanh thì từ chối);
   - so mã C với `build/NGUON.txt`; mã đã đổi thì biên dịch lại trước (dùng trình biên dịch của STM32CubeIDE). Biên dịch lỗi thì dừng, không nạp bản cũ;
   - đọc chip, đúng bản mới nhất rồi thì báo và không ghi lại;
   - sao lưu bản cũ vào `results/sao_luu_firmware/`, nạp, kiểm ngược, kiểm mã hệ số.
   Tiến trình nạp hiện ở trang **Nạp firmware, chi tiết**. Khôi phục bản cũ: trang đó → **Chọn file…** → bản sao lưu → nạp. Lần nạp sau tool tự quay về bản mới nhất.
2. **Kết nối**: chọn cổng COM → KẾT NỐI → PHANH → EN1…EN6 → ON → SÉT GỐC.
   - Để ô "Chống rung" và các ô nâng cao ở Tắt: LQR/LQG đã bù rung, bật cả hai là bù chồng, và robot sẽ không chạy lịch êm của tool.
   - Mở riêng `realtime_gon.py` ngoài tool thì nút nạp của nó nạp firmware gốc, mất LQR/LQG.
   - Không có thư mục `DATN_code_goc` thì tool mở `realtime.py` v461 đi kèm ở cửa sổ riêng.
3. **Quỹ đạo**: gõ chữ và cỡ ở **Tab 1**, rồi mở Tab 5; tool tự đưa chữ vào. Dòng dưới phải ghi "chạy bằng lịch của tool".
4. **Chạy**: lần lượt **Chạy KHÔNG bù** → **Chạy LQR** → **Chạy LQG** trên cùng quỹ đạo. LQR/LQG bù xung thật, có hộp xác nhận. Tool tự ghi vào `results/robot_that/`.
5. **So sánh**: **So sánh 3 chế độ** vẽ từng khớp; bảng % ở trang chi tiết. Encoder nằm ở động cơ: khi có bù, động cơ cố ý đi lệch vài chục xung để đầu bút đứng yên, nên số này không phải rung đầu bút.

## Nét chữ đi theo tay người viết
`xu_ly_anh_v425/data/net_tay_video.json` giữ đường đi, chiều và số lần nhấc bút của 22 chữ (A Ă Â B C D Đ E Ê G H I M N O Ơ P Q R U Ư X) và dấu nặng đã đối chiếu với video gốc; 11 chữ và dấu còn lại đi theo nét mẫu vì đã khớp tay. C52 bỏ đoạn chạy lùi, gai và góc nhọn ở C D E Ê H O P X. Mã dùng dữ liệu này: `xu_ly_anh_v425/core/net_tay.py`.

Thử khi robot đứng yên: kết nối COM, để phanh KHÓA và ON TẮT, rồi gửi chế độ (Nâng cao, bỏ tick "Bù xung thật"). Dữ liệu 1 kHz vẫn về, nên kiểm được đường truyền, mã hệ số và nhiễu nền encoder.
