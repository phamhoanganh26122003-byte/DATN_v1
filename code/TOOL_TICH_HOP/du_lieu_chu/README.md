# Dữ liệu 34 chữ và dấu

Mỗi chữ là một lần quay người viết tay, đã xử lý xong: ảnh giấy nắn phẳng, mặt nạ mực, đường tim nét và tư thế bút theo thời gian.

```text
du_lieu_chu/
├── CHUONG_TRINH/
│   ├── outputs/<thư mục chữ>/mau_XXX/run_…/     dữ liệu của một chữ (bảng dưới)
│   ├── data/                                     danh mục ký tự, nét bút mẫu, hiệu chuẩn
│   └── configs/                                  camera, khối 24 mặt ArUco, kích thước bút
└── ROBOT_V2_2/                                   bộ lập lịch cũ mà tool còn dùng
```

## Trong thư mục `run_…` của một chữ
| File | Nội dung |
|---|---|
| `stroke_reconstruction/sheet_final_topdown_4px_per_mm.png` | Tờ giấy nhìn thẳng từ trên xuống, 4 điểm ảnh = 1 mm. **Xem file này trước** |
| `stroke_reconstruction/ink_mask_topdown_4px_per_mm.png` | Phần mực đã tách |
| `stroke_reconstruction/ink_centerline_mm.csv` | Đường tim nét (mm) |
| `stroke_reconstruction/pen_trajectory_on_paper.csv` | Đường bút và góc bút đo từ video, theo thời gian |
| `stroke_reconstruction/ref_strokes_v39_cache.json` | Thứ tự nét khớp với nét mẫu |
| `trajectory_final.csv`, `trajectory.xlsx` | Tư thế bút trong không gian |
| `se3_refined/trajectory_se3_rts.csv` | Tư thế bút sau khi làm mượt |
| `manifest.json`, `configs/` | Thông tin lần xử lý |

## Thư mục nào là chữ nào
Chữ có dấu mang mã Unicode, ví dụ `U00C2` là Â.

| Chữ | Thư mục | Mẫu |
|---|---|---|
| A | `A` | `mau_002/run_20261204_114811_1fdd` |
| B | `B` | `mau_001/run_20261204_114647_8d6d` |
| C | `C` | `mau_001/run_20261204_115935_137a` |
| D | `D` | `mau_001/run_20261204_120108_01bb` |
| dấu hỏi | `DAU_HOI` | `mau_001/run_20261207_143823_d222` |
| dấu huyền | `DAU_HUYEN` | `mau_001/run_20261207_143644_83dc` |
| dấu nặng | `DAU_NANG` | `mau_001/run_20261207_143950_5c1f` |
| dấu ngã | `DAU_NGA` | `mau_001/run_20261207_143833_9857` |
| dấu sắc | `DAU_SAC` | `mau_001/run_20261207_143623_9870` |
| E | `E` | `mau_001/run_20261204_111427_7154` |
| G | `G` | `mau_001/run_20261204_111810_663b` |
| H | `H` | `mau_001/run_20261207_143305_447c` |
| I | `I` | `mau_001/run_20261204_120617_058d` |
| K | `K` | `mau_001/run_20261204_112101_e204` |
| L | `L` | `mau_001/run_20261204_112247_1f9b` |
| M | `M` | `mau_001/run_20261204_112358_d04f` |
| N | `N` | `mau_001/run_20261204_112542_786b` |
| O | `O` | `mau_001/run_20261207_142724_9514` |
| P | `P` | `mau_001/run_20261204_113015_660d` |
| Q | `Q` | `mau_001/run_20261207_143313_bdb7` |
| R | `R` | `mau_001/run_20261204_113209_776a` |
| S | `S` | `mau_001/run_20261204_113421_f7ad` |
| T | `T` | `mau_001/run_20261207_142724_7486` |
| U | `U` | `mau_001/run_20261204_113750_ffec` |
| Â | `U00C2_A_93348b` | `mau_001/run_20261207_143007_3d84` |
| Ê | `U00CA_E_745ed5` | `mau_001/run_20261204_120251_e99d` |
| Ô | `U00D4_O_e22a67` | `mau_001/run_20261204_115002_1aef` |
| Ă | `U0102_A_8fe48e` | `mau_001/run_20261204_114458_1f46` |
| Đ | `U0110_D_d190dc` | `mau_001/run_20261204_111231_281d` |
| Ơ | `U01A0_O_0354c2` | `mau_001/run_20261204_112825_16c4` |
| Ư | `U01AF_U_cf88b2` | `mau_001/run_20261207_143007_1160` |
| V | `V` | `mau_001/run_20261204_115152_6708` |
| X | `X` | `mau_001/run_20261204_115417_0c38` |
| Y | `Y` | `mau_001/run_20261204_115737_866a` |
