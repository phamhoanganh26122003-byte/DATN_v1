# 0. Dữ liệu vào

Đầu vào của cả đồ án là **34 video** nhóm tự quay cảnh viết tay 34 chữ và dấu tiếng Việt, bút có gắn khối mã 24 mặt. Thư mục này giữ danh sách video, thông số đo và thứ tự nét; phần xử lý ảnh đọc từ đây.

![Chữ A: lúc đặt bút, đang viết, cuối video](anh_tu_video/A.jpg)

---

## 1. Cấu trúc thư mục

```text
0_du_lieu_vao/
├── DANH_SACH_VIDEO.xlsx     # 34 video, mỗi video một dòng: ba hình, tên file, ngày quay, số khung hình
├── MO_VIDEO_GOC.cmd         # Mở thư mục có 34 video gốc trên máy
├── anh_tu_video/            # Ba khung hình của từng video, cỡ lớn
├── thong_so_do/             # Máy quay, khối mã, bút, ngưỡng đo
└── thu_tu_net/              # Thứ tự và chiều nét của từng chữ, đã đối chiếu bằng mắt với video
```

### Thông số đo

| File trong `thong_so_do/` | Nội dung |
| :--- | :--- |
| `may_quay.json` | tiêu cự, tâm ảnh, độ méo ống kính (hiệu chuẩn bằng bàn cờ) |
| `khoi_ma_24_mat.json` | vị trí bốn góc của 24 tem trên khối mã, mm |
| `kich_thuoc_but.json` | khoảng cách từ đáy khối mã tới cổ bút, tới mũi bút |
| `nguong_do.json`, `cach_dat_may_quay.json` | khổ giấy, ngưỡng đo, cách đặt máy quay |
| `video_goc.csv` | tên, dung lượng, mã SHA-256 của 34 video, để chương trình nhận đúng video |

---

## 2. Hướng dẫn sử dụng

- **Xem đầu vào:** mở `DANH_SACH_VIDEO.xlsx`, không cần cài gì.
- **Lấy video gốc:** 34 video nặng 2,9 GB, nằm ở [`1_xu_ly_anh/du_lieu/data_input`](../1_xu_ly_anh/du_lieu/data_input/README.md), lưu bằng Git LFS. **Download ZIP không kèm video.** Muốn có video thì lấy repo bằng GitHub Desktop, hoặc mở từng file trên trang GitHub rồi bấm Download.
- **Thêm video mới của bạn:** kéo thả thẳng vào `1_xu_ly_anh/CHAY.cmd`.
- **Video để chỗ khác:** tạo thư mục `video` cạnh file này, trong đó có file `noi_co_video.txt`, mỗi dòng một đường dẫn thư mục. Chương trình tìm ở `video` trước, rồi tới `data_input`, và nhận video theo dung lượng ghi trong `video_goc.csv`.

---

## 3. Tên không dấu của chữ

Tên này dùng cho file và thư mục trong cả repo.

| Chữ | Ă | Â | Đ | Ê | Ô | Ơ | Ư | sắc | huyền | hỏi | ngã | nặng |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Tên | A_TRANG | A_MU | D_GACH | E_MU | O_MU | O_MOC | U_MOC | DAU_SAC | DAU_HUYEN | DAU_HOI | DAU_NGA | DAU_NANG |

Bước tiếp theo: [`1_xu_ly_anh`](../1_xu_ly_anh/README.md).
