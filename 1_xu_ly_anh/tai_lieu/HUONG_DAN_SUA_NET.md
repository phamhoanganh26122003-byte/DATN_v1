# Sửa thứ tự nét bằng chuột

**Mở.** Bấm đúp `CHAY.cmd`, gõ `sua K` (K là chữ cần sửa). Chữ chưa có thứ tự thì máy tự tìm và nói rõ nó chắc hay không chắc. Máy báo **KHÔNG CHẮC** (thường do mực đứt, bút bị che hoặc nét viết đè nhiều lần) thì phải xem thử bút chạy rồi mới lưu.

**Đọc hình.** Vùng xám là mực. Mỗi nét một màu: số trong vòng tròn là chỗ bắt đầu và thứ tự viết, mũi tên là chiều đi, ô vuông là chỗ kết thúc. Nét được vẽ hơi lệch sang phải chiều đi để thấy cả lượt đi lẫn lượt về; khi lưu nét vẫn nằm giữa mực. Nên bấm **Xem thử bút chạy** trước khi sửa và trước khi lưu.

**Sửa.** Cửa sổ mở ra ở chế độ **Chỉ xem**: bấm lên hình chỉ tô đậm nét, không đổi gì. Muốn sửa thì chọn việc ở cột trái rồi bấm lên hình; dòng vàng phía trên luôn nhắc bước tiếp theo.

| Muốn | Làm |
|---|---|
| Nét đi ngược chiều | **Đổi chiều nét**, bấm vào nét |
| Nét viết sai lượt | **Đánh lại thứ tự**, bấm lần lượt các nét; hoặc chọn nét trong danh sách rồi bấm ▲ ▼ |
| Một nét bị tách làm hai | **Nối hai nét**, bấm nét viết trước rồi nét viết sau |
| Hai nét bị dính làm một | **Cắt một nét**, bấm vào chỗ cần cắt |
| Nét đi nhầm nhánh, thiếu một đoạn | **Vẽ lại một đoạn**: bấm chỗ bắt đầu trên nét, vài điểm phải đi qua, chỗ kết thúc, rồi nhấn Enter. Bấm điểm cuối ra ngoài đầu nét thì nét dài thêm |
| Thiếu hẳn một nét | **Vẽ nét mới**: bấm các điểm theo chiều viết rồi nhấn Enter |

Bấm nhầm thì **Hoàn tác** (Ctrl+Z), bao nhiêu bước cũng được; Esc bỏ các điểm đang bấm dở. Muốn phóng to thì dùng kính lúp ở dưới, xong bấm lại vào kính lúp để tắt rồi mới sửa tiếp. Nét đi rồi về trên cùng một chỗ thì máy hỏi đang nói tới lần thứ mấy.

**Lưu.** Bấm **LƯU** (Ctrl+S). Máy ghi `06_thu_tu_net.json` và `06_thu_tu_mau.json` vào `ket_qua/<chữ>/`; chữ đã có bản đối chiếu thì hỏi trước khi ghi đè. Ghi lỗi giữa chừng (ổ đầy, file đang bị khóa) thì hai file cũ còn nguyên và nét vẫn ở trên màn hình. Không bấm Lưu thì không file nào bị đổi.
