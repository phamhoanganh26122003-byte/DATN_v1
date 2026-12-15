# BÀN GIAO CHO TÀI KHOẢN CLAUDE MỚI — 15/12/2026 10:00

Claude cũ (điều phối từ 14/12 20:34) bàn giao toàn bộ quyền điều phối và kiểm duyệt cho tài khoản Claude mới, theo lệnh của người dùng lúc 15/12 09:57. Người dùng cũng nói **không cần tổng kết nữa**: bỏ bước viết `TONG_KET.md` và bỏ bước tắt máy trong `LENH_KET_THUC.md`, trừ khi người dùng yêu cầu lại.

Ngôn ngữ: báo cáo cho người dùng bằng **tiếng Việt**, ngắn gọn, số liệu phải có file nguồn.

## 1. Bối cảnh trong 5 phút

- **Dự án:** robot 6 bậc viết thư pháp chữ Việt (34 chữ và dấu). Một tool tích hợp gồm: xử lý ảnh → ghép chữ và đổi cỡ → mô phỏng → bảng điều khiển STM32 (không cần nạp Excel) → so sánh KHÔNG / LQR / LQG, có hoặc không có bù trước biến dạng. **Không IMU**, chỉ có phản hồi góc và vận tốc từ encoder.
- **Repo:** `phamhoanganh26122003-byte/DATN_v1` (GitHub, public).
  - Chỉ làm trong `TOOL_TICH_HOP/`.
  - Các thư mục còn lại chỉ đọc hoặc import: `xu_ly_anh/GOI_THU_PHAP_V42_4_20261213`, `giao_dien_dieu_khien_stm32`, `LQR_LQG_Robot_6DOF_v2`.
- **Máy người dùng:** Windows `DESKTOP-9FC3V8M`.
  - Bản clone ở `E:\GitHub\DATN_v1` (có quyền ghi).
  - `E:\datn` chỉ đọc; `.venv` chuẩn là `E:\datn\.venv`.
- **Đọc trước tiên** (`TOOL_TICH_HOP/`): `README.md`, `KE_HOACH.md`, `HOP_DONG_DU_LIEU.md`, `HUONG_DAN.md`, `GIAO_TIEP/BAN_GIAO.md` (bản 2), `GIAO_TIEP/TIEN_DO.md` (đọc từ cuối lên), `GIAO_TIEP/LENH_KET_THUC.md`.
- **Project claude.ai "xử lý ảnh":** có các doc lịch sử V20–V42.4 và `claude/TOOL_TICH_HOP_KE_HOACH_20261214.md`. Nếu tài khoản mới không thấy Project này thì dùng file trong repo là đủ.

## 2. Trạng thái lúc bàn giao (commit mới nhất `f8e5727`)

| Hạng mục | Trạng thái | File chứng cứ |
|---|---|---|
| A1: lõi QuyDao, ghép chữ không Excel | XONG: 12/12 bài khớp Excel cũ (5,7e-14) | `ket_qua/A1_kiem_12_bai.csv` |
| A2: giao diện 4 tab (`app.py`, `tich_hop/dieu_khien.py`) | XONG: hướng đọc, RPY, B1/B3x, gains v2, 460800 | `ket_qua/A2_tab_*.png` |
| A3: so sánh 12 bài × 3 chế độ × có/không bù trước | XONG: KHÔNG TB 0,0955 → bù trước 0,0644 mm (−31 %); LQR/LQG ≈ KHÔNG | `results/A3_*` |
| C1–C5: firmware v462, schema 2 không IMU, `SET_CTRL_MODE=22`, gains | XONG: build 0 lỗi, 216/216 ổn định | `results/build_v462_schema2_v2.json`, `results/C4_*` |
| C6: góc 34 ký tự, bản V42.5 (`xu_ly_anh_v425/`) | XONG kỹ thuật: 34/34 B3x max ≤ 1° (≤ 0,825°), B1 Z ≤ 1,472 mm, IoU B5 0/34 giảm, 12/12 bài đạt cổng | `ket_qua/C6_K34_truoc_sau.csv`, `ket_qua/C6_kiem_12_bai_V425.csv`, `ket_qua/C6_kiem_doc_lap_codex.md` |
| Test toàn bộ | 53/53 PASS (với V42.4 mặc định) | `results/test_toan_bo.txt` |

**Quyết định đang treo:** Claude cũ đã **duyệt** bật V42.5 làm mặc định. Còn thiếu một việc: chạy test A2 với V42.5.

## 3. Việc tiếp theo (theo thứ tự)

1. **Bật V42.5 mặc định.** Giao cho Antigravity hoặc Codex:
   - Đặt `TOOL_TICH_HOP_XLA_VERSION=V42.5`.
   - Chạy `E:\datn\.venv\Scripts\python.exe -m pytest -v TOOL_TICH_HOP/tests` (đặt `OPENBLAS_NUM_THREADS=1`, `OMP_NUM_THREADS=1`, `MKL_NUM_THREADS=1`, `PYTHONPATH=TOOL_TICH_HOP\results\host_build\deps`) và ghi `results/test_v425_mac_dinh.txt`.
   - Nếu **53/53 qua**: sửa `tich_hop/ghep_chu.py` dòng 33 thành `MAC_DINH_PHIEN_BAN_XLA = "V42.5"`, chụp lại 4 ảnh A2 (`app.py --capture-screenshots ...\ket_qua`), commit và push.
   - Nếu có test hỏng: giữ V42.4, ghi lý do vào TIEN_DO.
2. (Nên làm) Chạy lại A3 với V42.5: `scripts/chay_so_sanh_12_bai.py`, ghi ra file mới, không ghi đè file cũ.
3. Sau đó chờ người dùng **tự** thử trên robot thật theo `HUONG_DAN.md` (6 bước, bắt đầu ở mode 0 quan sát). Khi có log thật thì nhận dạng lại tham số k và khối lượng cho C4.

## 4. Quy trình mỗi lần kiểm (bắt buộc)

Chu kỳ khoảng 45 phút, đặt lịch bằng scheduled task (`send_later`) gắn với máy `DESKTOP-9FC3V8M`.

1. Đọc commit mới trên GitHub và `GIAO_TIEP/TIEN_DO.md` trên máy.
2. Chụp nền từng luồng. **Kiểm tiêu đề conversation trước khi gõ.**
   - Antigravity: "Tối Ưu Góc Cho 34 Ký Tự" (C6), "Điều Phối Tạm Thời Thay Codex" (A3), "Điều Phối Dự Án Tool Tích Hợp" (A2). Danh sách sidebar **tự đổi thứ tự**, có thể thu gọn nhóm `datn`.
   - Codex: chỉ dùng chat **`E:\datn`**. **TUYỆT ĐỐI không gõ vào ô "Trò chuyện mới"** (từng ghi đè nháp của người dùng).
3. Đối chiếu số trong báo cáo với file CSV, JSON hoặc log thật. Không nhận số nếu không có lệnh tái tạo.
4. Luồng nào rảnh thì giao việc ngay. Luồng nào hết lượt thì bàn giao theo `BAN_GIAO.md` bản 2: Codex hết lượt thì Antigravity làm; Claude hết lượt thì Antigravity nắm điều phối; quá 90 phút không có mục `[CLAUDE]` thì Antigravity tự điều phối. Linh hoạt, không chờ hồi lượt.
5. Ghi mục `## [CLAUDE] dd/mm hh:mm — ...` vào cuối TIEN_DO:
   - stage file trước để lấy `mtimeMs`;
   - ghi bằng `device_commit_files` với `expectedMtimeMs` (tránh ghi đè mục của Antigravity hoặc Codex).
6. Báo người dùng ngắn gọn bằng tiếng Việt. Hẹn lần kiểm sau.

## 5. Thao tác máy (bài học đã trả giá)

- **Gửi tin cho Antigravity hoặc Codex:**
  - Ô chat của hai app này không nhận gõ nền, nên phải `computer_request_full_control`, rồi click ô nhập, `type`, `Return`, chụp lại xác nhận.
  - Xong thì `computer_release_full_control`.
  - Tin gõ một dòng, không xuống dòng, không dấu cũng được.
  - Khi luồng đang chạy, tin sẽ vào hàng đợi (Queued Messages), không sao.
- **Nếu người dùng đang dùng app:** click nền bị từ chối. Khi đó không giành màn hình, chỉ chụp và thử lại sau.
- **Đưa Codex lên trước:** dùng icon trên taskbar.
- **Claude không push được từ cloud** (403, repo chưa cài Claude GitHub App). Claude đọc GitHub qua MCP, ghi file vào `E:\GitHub\DATN_v1` qua `device_commit_files`, còn **Antigravity hoặc Codex** làm `git commit` và `git push` (`git pull --rebase` trước).
- **File có CRLF:** `firmware/.../main.c`. Giữ nguyên kiểu xuống dòng khi sửa.

## 6. Ràng buộc an toàn (không được nới)

- **Không** mở cổng COM, **không** nạp firmware, **không** chạy robot. Người dùng tự làm.
- Chỉ sửa trong `TOOL_TICH_HOP/`. Không sửa gói gốc V42.4. SHA phải giữ: `v42_noi_thang 4a0f708c`, `v42_diem_sach 7466cf47`, `expressive_path 88a9910b`, `robot_compose 7c91eb67`, `tool_config 482371e9`.
- Không nới ngưỡng: B1 Z ≤ 1,60 mm, nghiêng ≤ 45°, giới hạn khớp, tốc độ, gia tốc, timer4 ≤ 29 000 đoạn/file.
- Không giảm góc (k = 1,0). Robot mặc định mode 0, chỉ quan sát. Bù trước mặc định TẮT trên robot thật.
- Không xóa file; chuyển vào `_cu_*`. Không bịa số; mọi con số phải có lệnh tái tạo.
- Người dùng đã cấp toàn quyền truy cập máy và cho chạy tự động không cần hỏi. Vẫn hỏi trước khi làm việc không đảo ngược ngoài phạm vi trên.

## 7. Đã dọn của Claude cũ

- Không còn scheduled task nào của Claude cũ đang chờ chạy.
- Lệnh tắt máy và tổng kết trong `LENH_KET_THUC.md` đã **hủy** theo lệnh người dùng lúc 09:57.
