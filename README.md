# VảiNest: xếp sơ đồ cắt vải (IT Hackathon 2026, Vòng loại)

Solver C++17 (bản **V8**) cho bài toán giác sơ đồ Vòng loại: xếp nhiều **bộ rập hoàn chỉnh** nhất lên tấm vải
`6000 × 1500 mm`, mảnh đa giác lõm (tới 256 đỉnh) hoặc hình tròn, xoay góc liên tục bất kỳ, không lật, khe dao
**≥ 1.0 mm**, giới hạn thời gian tối đa **120 giây/bộ**.

🌐 **Web Demo trực tuyến** (xem bố cục, chuyển đổi trực tiếp **V0 ↔ V8**, soi khe nhỏ nhất & tự chấm trên trình duyệt): **https://vainest-web.vercel.app/**

![Bố cục set_000000: 31 bộ, 86,4% vải](docs/layout_set_000000.svg)

## Kết quả thực nghiệm (V8 vs bản gốc V0)

### 1. Benchmark 40 bộ rập trên tập train (30 giây/bộ, chạy độc lập `--jobs 1`)

Chạy bằng `tools/benchmark.py` trên đúng 40 bộ lấy đều từ 1.000 file train (`set_000000`, `set_000025`, …, `set_000975`),
`--time 30 --jobs 1` (không tranh chấp CPU, phản ánh đúng điều kiện máy chấm thi thật), chấm bằng checker vector độc lập
`checker/check.py` (so sánh `results/benchmark.csv` với `results/benchmark_baseline_v0.csv`):

| Chỉ số (40 bộ, 30s/bộ) | Bản gốc V0 | Bản V8 (`--jobs 1`) | Thay đổi |
|---|---|---|---|
| Lời giải hợp lệ | **40/40** | **40/40** | **100% hợp lệ** |
| Đối đầu trực tiếp 40 bộ | — | **30 thắng / 10 hòa / 0 thua** | **0 ca thua** (`25W/15T/0L` vs V5, `5W/35T/0L` vs V7) |
| Tổng số bộ xếp được (`∑ n`) | 762 / 946 | **802 / 946** | **+40 bộ** (`+25` bộ vs V5, `+5` bộ vs V7) |
| Tỉ lệ sử dụng vải trung bình | 78,03% (70,5%–84,0%) | **82,28%** (74,4%–87,5%) | **+4,25%** (`+2,85%` vs V5) |
| Số bộ đạt `≥ 80%` tỉ lệ dùng vải | 8 / 40 | **32 / 40** | **Gấp 4,0×** |
| Trung bình `n / ⌊L·W/A_bộ⌋` | 80,04% | **84,40%** | **+4,36%** |
| Tổng diện tích phế phẩm (`∑ WA`) | 79.099.201 mm² | **63.793.482 mm²** | **−15.305.719 mm² (−15,31 m²)** |
| Khe nhỏ nhất đo được (`min_gap`) | 1,006 – 1,116 mm | **1,000100 mm** (40/40 bộ) | Sát biên 1 mm |
| Tốc độ đánh giá TB (trong 30s) | 128 lần | **538 lần** | **Nhanh hơn 4,2×** |

Nổi bật: có **2 bộ thắng cách biệt +3 bộ hoàn chỉnh** so với V0 (`set_000000: 28→31/35 = 86,43%`,
`set_000575: 28→31/36 = 84,69%`), **6 bộ thắng cách biệt +2 bộ** (`set_000050: 18→20/23 = 84,93%`,
`set_000075: 27→29/33 = 85,35%`, `set_000475: 30→32/38 = 82,35%`, `set_000700: 27→29/34 = 82,91%`,
`set_000725: 32→34/39 = 85,96%`, `set_000950: 22→24/28 = 83,45%`), đỉnh cao đạt **`87,52%`** (`set_000125: 24/27`)
và **`87,18%`** (`set_000925: 18/20`), đồng thời các bộ ống quần khó nhất đều bứt phá mạnh (`set_000275: 13→14/17 = 81,47%`,
`set_000325: 19→20/23 = 84,14%`, `set_000150: 8→9/10 = 83,31%`, `set_000750: 8→9/11 = 81,74%`, `set_000550: 9→10/12 = 80,09%`,
`set_000525: 12→13/16 = 80,03%`, `set_000200: 19→20/24 = 80,01%`, `set_000025: 13→14/17 = 79,40%`).

### 2. Kiểm thử sức tải ngân sách thi đấu thật (`--time 115`, trần 120s)

Chạy kiểm định 6 bộ (gồm `set_000000` và 5 bộ khó nhất trước đây: `set_000750`, `set_000025`, `set_000525`,
`set_000150`, `set_000550`) bằng `tests/validator.py`: **6/6 hợp lệ 100%**, thời gian thực tế
**`113,69 – 113,88 giây`** (luôn dư `~6,2 giây` dưới trần cứng 120s), đạt **`3.614 – 4.703` lượt đánh giá/bộ**,
`min_gap = 1,000100 mm`, vượt thêm **+6 bộ hoàn chỉnh** so với V6 ngay trên 6 bộ này (`set_000000 = 31/35 = 86,43%`,
`set_000750 = 9/11`, `set_000025 = 14/17`, `set_000525 = 13/16`, `set_000150 = 9/10`, `set_000550 = 10/12`).

### 3. Kết quả 5 bộ mẫu chính thức (độc lập, đồng bộ trong `results/samples/` & `web/examples/`)

| Bộ mẫu | Bản gốc V0 | Bản V8 | Tỉ lệ vải (V8) | `min_gap` |
|---|---|---|---|---|
| `set_000000` | 28/35 (78,1%) | **31/35** (**+3 bộ**) | **86,43%** | 1,000100 mm |
| `set_000001` | 22/28 (78,1%) | **24/28** (**+2 bộ**) | **85,24%** | 1,000100 mm |
| `set_000002` | 27/32 (84,1%) | **28/32** (**+1 bộ**) | **87,24%** | 1,000100 mm |
| `set_000003` | 16/20 (77,9%) | **17/20** (**+1 bộ**) | **82,75%** | 1,000100 mm |
| `set_000004` | 14/17 (80,8%) | **14/17** | **80,79%** | 1,000100 mm |
| **Trung bình 5 bộ mẫu** | 79,80% | **114/132** (**+7 bộ**) | **84,49%** | **5/5 hợp lệ (3 checker)** |

### 4. Bộ kiểm thử tự động E2E (`tests/`)

| Tầng kiểm thử | Kết quả | Điểm nổi bật |
|---|---|---|
| Unit self-test (`--self-test`) | **34/34 OK** | Kiểm thử độc lập checker, fairness auditor, hình học biên |
| Tier 1 — Cơ bản & bất biến (`e2e_tier1.json`) | **26/26 PASS** | Mean util **`75,47%`**; `T1_C3 = 457/515 (88,63%)`; `T1_E4 = 455/515 (88,24%)` tất định 100% |
| Tier 2 — Biên cứng & dị thường (`e2e_tier2.json`) | **26/26 PASS** | Mean util **`66,52%`**; khe sát `1.000000 mm` (`T2_03 = 1/1`, `0,06s`), `T2_19 = 56/61 (90,89%)`, `T2_21 = 87/98 (88,04%)` |
| Tier 3 — Hiệu năng & tất định (`e2e_tier3.json`) | **8/8 PASS** | Mean util **`77,77%`** (`+0,50%` vs V7: `T3_03 = 101/118 = 85,05%`, `T3_07 = 99/118 = 83,36%` tất định 100%, `T3_08 = 36/42`) |
| Tier 4 — Bộ rập thực tế 30s (`e2e_tier4.json`) | **12/12 PASS** | Mean util **`82,41%`** (**+2,52%** vs V6: `set_000000 = 31/35 = 86,43%`, `set_000003 = 17/20 = 82,75%`, `set_000382 = 37/44`, `set_000849 = 16/18 = 87,89%`) |
| **Tổng cộng** | **72/72 PASS + 34/34 OK** | **0 vi phạm hình học, 0 DLL mạng, 0 chuỗi cấm** |

## Cài đặt & Chạy nhanh

### Cách dễ nhất trên Windows: `CHAY_THU.bat` (không cần gõ lệnh)

1. **Kéo thả** một hoặc nhiều file đề bài `.json` vào file `CHAY_THU.bat`
   (hoặc bấm đúp `CHAY_THU.bat`, kéo file `.json` vào cửa sổ rồi bấm Enter).
2. Chương trình tự giải (mặc định 30 giây/đề, sửa dòng `set "SEC=30"` nếu muốn), chấm bằng `checker/check.py`
   và mở hình bố cục SVG trên trình duyệt.
3. Kết quả nằm trong thư mục `ket_qua/` (`<tên đề>_out.json` và `<tên đề>.svg`). Có thể nạp vào Web Demo bằng
   nút **Chọn input** / **Chọn output** để xem và soi khe.

### Linux / macOS

```bash
make                                   # cần g++ hỗ trợ C++17, không cần thư viện ngoài
./solver/nester data/samples/set_000000.json out.json --time 30
pip install -r requirements.txt        # shapely, chỉ dùng cho checker & bộ test
python3 checker/check.py data/samples/set_000000.json out.json
python3 tools/render.py data/samples/set_000000.json out.json layout.svg
```

### Windows (MinGW-w64 / WinLibs)

```powershell
mingw32-make PYTHON=python             # biên dịch tĩnh solver\nester.exe (0 cảnh báo)
.\solver\nester.exe data\samples\set_000000.json out.json --time 30
python checker/check.py data/samples/set_000000.json out.json
python tests/run_e2e.py --self-test
python tests/run_e2e.py --tier 1
```

### Tham số solver

* `--time S`: ngân sách giây (mặc định `110`, đề giới hạn `120`).
* `--threads T`: số luồng song song (mặc định `0` = tự động `min(6, hw_threads)`; dùng `--threads 1` để tất định hoàn toàn).
* `--fast-tiebreak`: bật cơ chế dừng sớm bảo thủ khi đã hội tụ để ưu tiên thời gian chạy khi hòa `WA`.
* `--res R`: cạnh ô lưới mịn theo mm (mặc định `1.0`).
* `--rot K`: mức góc xoay ứng viên (mặc định `12`, sinh tối đa 14 góc thích nghi gồm MBR, cạnh dài, chéo, góc nghiêng cài răng lược).
* `--seed K`: hạt giống ngẫu nhiên (mặc định `1`).
* `--max-evals N`: giới hạn số lần đánh giá BLF (tùy chọn).
* `--quiet`: chỉ in 1 dòng JSON thống kê tối giản ra `stderr`.

### Benchmark hàng loạt & Web demo

`tools/benchmark.py` hỗ trợ đọc trực tiếp cả thư mục `train/` lẫn file nén `.zip` của BTC
(https://github.com/miqua2308/ITHackathon):

```bash
python tools/benchmark.py --data ../ITHackathon-main.zip --count 40 --step 25 --time 30 --jobs 1
```

Web demo (HTML/CSS/JS thuần — có **Soi khe nhỏ nhất**, **Chuyển đổi trực tiếp bố cục V0 ↔ V8**, **Xuất SVG** và tự chấm trên trình duyệt):

* **Bản triển khai trực tuyến (Vercel)**: https://vainest-web.vercel.app/
* **Chạy nội bộ (local)**:

```bash
python -m http.server -d web 8000      # mở http://localhost:8000
```

## Cấu trúc dự án

```
solver/
├── geom.hpp           hình học vector double-precision, SpatialGrid, tự kiểm tra nội bộ
├── raster.hpp         raster bảo thủ (int16_t free-run, FlatRun) + lưới lõi chống va chạm giả (dil < 0), BLF 2 chiều, W-Knapsack, MBR bất biến
├── compact.hpp        nén liên tục vector chính xác (-x, ±y, trượt chéo, vi xoay Δθ)
├── tiling.hpp         Động cơ A–C: ExactTight + Macro-Clustering (hốc lõm, 0° spoon/k-Arc, cặp 180°, trượt tiếp tuyến, cụm 2×2) + Lát tuần hoàn
├── lanes.hpp          Động cơ D & E: đóng gói đa dải ngang & đa cột dọc cài răng lược song song (X/Y interlock, lật 180°, hMode=3 chèn đỉnh, cứu nghiệm nén + nhấc-chèn 2 tầng)
├── separate.hpp       GLS Overlap Separator kiểu Sparrow (lưới lõi nạp góc khớp cặp liên tục) + Direct Squeeze giữ nguyên góc + Pairwise Swap + Multi-Body Elastic Wave
├── search.hpp         tìm kiếm đa luồng 2 độ phân giải (2 mm / 1 mm), Phase 1C/1D song song, Shared Near-Miss Pool, SA (maskPreset = 3), Tail R&R, mở rộng 115s
└── nester.cpp         parser/serializer JSON chặt (≥ 10 chữ số thập phân) và CLI
checker/check.py       checker độc lập bằng Shapely theo đặc tả đề
tests/                 bộ kiểm thử E2E 4 tầng (72 test), self-test (34 test), kiểm toán công bằng PE/ELF
tools/benchmark.py     chạy benchmark hàng loạt (thư mục hoặc .zip) + chấm + xuất CSV
tools/render.py        vẽ bố cục ra SVG (trục y hướng lên như đề)
web/                   trang xem, chuyển đổi trực tiếp bố cục V0 ↔ V8, soi khe nhỏ nhất, xuất SVG và chấm bố cục tĩnh
data/samples/          5 bộ rập mẫu từ tập train
results/               kết quả benchmark (V8 & V0), báo cáo E2E 4 tầng và output 5 bộ mẫu
docs/THUAT_TOAN.md     giải thích chi tiết thuật toán V8 và chứng minh hợp lệ
docs/ThuyetMinh_S1_VaiNest.docx   thuyết minh đăng ký (Mẫu S1 — đã đồng bộ kết quả V8)
AI_USAGE.md            khai báo trung thực việc dùng công cụ AI (Điều 10 thể lệ)
```

## Tóm tắt thuật toán (V8)

1. **Raster bảo thủ + BLF 2 chiều đáy/đỉnh + Sắp thứ tự cột `W`-Knapsack (`raster.hpp`)**: nở mảnh `0,502 mm` trên lưới
   `int16_t` free-run trải phẳng (`FlatRun`), đảm bảo hai mảnh rời ô luôn cách nhau `> 1,0 mm`; bổ sung chế độ quét lõi
   (`dil < 0`) chống va chạm biên giả cho GLS, MBR chuẩn hóa 4 góc phần tư, dịch pha dưới pixel (`0,00137·res`), quét
   đáy/đỉnh xen kẽ (`findTopInCol`), và chiến lược ghép nhóm cột hỗn hợp theo khổ `W` (`sortMode = 4`).
2. **Năm động cơ hình học (`tiling.hpp`, `lanes.hpp`)**:
   * **Động cơ A (`ExactTight`)**: đặt trực tiếp trên vector `double` cho các tấm vải sát đúng khe `1,000000 mm`.
   * **Động cơ B (`Macro-Clustering`)**: hốc lõm + `0°` Spoon/k-Arc + cặp `180°` trượt tiếp tuyến (`tangentialSlidePair`)
     + cụm lưới `2×2`, chấm điểm ước khổ `W`.
   * **Động cơ C (`Periodic Strip & 180° Super-block Tiling`)**: thu gọn `blkNX` cho `ub >= 40`, nén khối $k \in \{2,1,3,4\}$
     bộ, lát tuần hoàn thuận & siêu khối xoay `180°`, điền đuôi tăng dần không cấp phát lại (`std::swap`).
   * **Động cơ D (`solveMultiLaneStrip`, Phase 1C song song)**: đóng gói các cặp mảnh lớn thành nhiều dải ngang cài răng lược
     theo bước tuần hoàn X (`findMinPeriodicPitch`), chồng dải theo trục Y có lật `180°` và dịch ngang tường gạch, xả dải thưa,
     chế độ chèn đỉnh trộn loại (`hMode = 3`), điền dư ghép cặp `Composite-BLF` và cứu nghiệm trực tiếp bằng nén vector + nhấc-chèn 2 tầng.
   * **Động cơ E (`solveMultiColStrip`, Phase 1D song song)**: đối ngẫu `90°` của Động cơ D — chồng cặp dọc theo khổ `W` bằng
     bước tuần hoàn Y chính xác (`findMinPeriodicPitchY`), gộp cột thiếu và xả cột thưa, cài răng lược giữa các cột dọc theo trục X
     (`findMinInterlockShiftX`, lật `180°` + dịch dọc tường gạch), đặt cột đầy về bên trái để gộp khoang mở phía phải cho bước điền dư
     & cứu nghiệm nén vector + nhấc-chèn đuôi 2 tầng.
3. **Nén liên tục vector chính xác (`compact.hpp`)**: trượt `-x`, trọng lực luân phiên `-y/+y`, trượt chéo đa độ dốc
   và vi xoay `Δθ`, kéo khe thực tế về sát `1,0001 mm`.
4. **Tìm kiếm đa luồng 2 độ phân giải + GLS lưới lõi giữ góc cặp / Direct Squeeze (`separate.hpp`, `search.hpp`)**: Phase 1A/1B
   tìm nhị phân `2 mm → 1 mm`, Phase 1C/1D đa dải ngang & đa cột dọc song song, Phase 2 kết hợp Composite-Order SA (`maskPreset = 3`),
   Raw Bidirectional SA + Tail R&R, **Shared Near-Miss Pool** cấp nghiệm tràn nhẹ cho luồng **GLS Overlap Separator** (lưới lõi `dil = -1.0`
   được nạp thêm góc khớp cặp liên tục từ `fineMacros` để loại bỏ bẻ góc 5°–14°), nhánh **Direct Squeeze giữ nguyên góc liên tục**
   (`tryDirectSqueezeSeparate`), **Pairwise Swap Escape** & **Multi-Body Elastic Wave Separation**, tự động mở rộng ngân sách khi chạy
   thi đấu `>= 60s`, và kết thúc bằng cổng tự kiểm tra `verifySolution(..., 1.0 - 1e-7)`.

Chi tiết xem tại [docs/THUAT_TOAN.md](docs/THUAT_TOAN.md).

## Lưu ý thể lệ cho cả nhóm (Vòng loại & Chung kết)

* **Vòng loại (Điều 7.2, Điều 8)**: điền thông tin thành viên (`A3`/`A5`, cần **3 đến 5 thành viên**) trong
  `docs/ThuyetMinh_S1_VaiNest.docx` và nộp trước `23:59 ngày 20/12/2026`.
* **Điều 9.1 & 9.2**: sản phẩm Chung kết **bắt buộc** kế thừa bản Vòng loại; repo nền này cần chuyển **public trước ngày
  khai mạc 26/12/2026**; phần phát triển thêm trong 24+ giờ Chung kết viết trên repo mới tạo sau khi công bố đề, commit
  ít nhất mỗi 2 giờ.
* **Định hướng 24 giờ Chung kết (Tiêu chí "Kỹ thuật & AI", 25 điểm)**: xây dựng mô hình **ML Meta-Policy chạy ngoại tuyến**
  (huấn luyện trên 16 đặc trưng hình học của 1.000 file `train`, xuất trọng số C++ thuần) để tự động phân bổ danh mục chiến
  lược/tham số theo từng dạng bộ rập, kèm đáp ứng các ràng buộc phát sinh của đề Chung kết.
* **Điều 10 & Điều 32**: khai báo trung thực việc dùng AI theo mẫu BTC (xem `AI_USAGE.md`), mọi thành viên đều phải hiểu
  và giải thích được thuật toán.
