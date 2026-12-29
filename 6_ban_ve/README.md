# 6. Bản vẽ

Mô hình 3D, bản vẽ chế tạo, khối lượng cân thật của robot và bản in chữ mẫu.

![Mô hình 3D của robot](robot/anh_mo_hinh_3D_theo_DH.png)

---

## 1. Cấu trúc thư mục

```text
6_ban_ve/
├── robot/
│   ├── canh_tay_robot_6dof.SLDASM   # Bản lắp SolidWorks 2024
│   ├── cac_khau/  dong_co/  hop_so/  phanh_tu/     # Chi tiết của bản lắp
│   ├── ban_ve_2D/                   # Bản vẽ chế tạo
│   ├── KIEM_TRA_TOOL_GA_BUT_10MM/   # Gá bút lỗ 10 mm
│   └── IN_BAMBU_TOOL_GA_BUT/        # Gá bút lỗ 9 mm
└── in_29_chu_A4/                    # Chữ mẫu để in giấy A4
```

---

## 2. Muốn làm gì thì mở file nào

| Muốn | Mở |
| :--- | :--- |
| Xem, sửa bản lắp | `robot/canh_tay_robot_6dof.SLDASM` (SolidWorks 2024 trở lên) |
| Xem, in bản vẽ chế tạo | `robot/ban_ve_2D/PDF/`: CTR-00, CTR-02 đến CTR-17 |
| Sửa bản vẽ chế tạo | `robot/ban_ve_2D/SLDDRW/` |
| Xem khối lượng cân thật từng chi tiết | `robot/Bang_Can_Khoi_Luong_Chi_Tiet_Robot.xlsx` |
| In 3D gá bút lỗ 10 mm | `robot/KIEM_TRA_TOOL_GA_BUT_10MM/`: `Tool_Ga_But_Lo10mm_CoGo_BambuStudio.3mf` hoặc file `.STL` |
| In 3D gá bút lỗ 9 mm | `robot/cac_khau/k_6/khau_6_tool_ga_but_1.3mf`; mô hình ở `robot/IN_BAMBU_TOOL_GA_BUT/` |
| In 29 chữ mẫu đúng cỡ thật | `in_29_chu_A4/29_Chu_Duong_Di_Tong_Hop_A4_1_1.pdf`, 4 trang, 8 chữ mỗi trang |
| In 29 chữ mẫu phóng 3 lần | `in_29_chu_A4/29_Chu_Chi_Tiet_Tung_Trang_A4_1_1.pdf`, mỗi chữ một trang |

---

## 3. Lưu ý

- Khi in chữ mẫu chọn *Actual Size* hoặc 100 %, không chọn *Fit*. Cách in: `in_29_chu_A4/README_HUONG_DAN_IN_A4.txt`.
- Giữ nguyên tên và vị trí các thư mục trong `robot/`: bản lắp tìm chi tiết theo đường dẫn, đổi chỗ thì SolidWorks báo thiếu file.
