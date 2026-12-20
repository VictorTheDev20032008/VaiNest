# Thuật toán của VảiNest (bản V8 — 5 động cơ hình học: Đa dải ngang & Đa cột dọc cài răng lược song song + GLS lưới lõi giữ góc cặp)

Tài liệu này giải thích kiến trúc và thuật toán của solver C++17 trong `solver/` để cả nhóm đọc, bảo trì và giải thích trước Ban Giám khảo.

## 1. Phát biểu bài toán

Tấm vải hình chữ nhật $[0, L] \times [0, W]$ (mặc định $6000 \times 1500\text{ mm}$). Một bộ rập gồm tối đa 30 loại mảnh (đa giác đơn CCW 3–256 đỉnh, có thể lõm, hoặc hình tròn bán kính nguyên $\ge 1$), mỗi loại có số lượng `quantity` cố định (tổng tối đa 40 mảnh/bộ).

* Mảnh được xoay liên tục $\theta \in [0, 2\pi)$, **không được lật** (chỉ phép dời cứng dương — rigid motion).
* Mảnh nằm trọn trong $[0, L] \times [0, W]$ (được phép chạm biên).
* Hai mảnh bất kỳ cách nhau khoảng cách Euclid $\ge g = 1.0\text{ mm}$ (sai số checker $\varepsilon = 10^{-6}\text{ mm}$, độ lệch bảo toàn hình học $\le 10^{-6}\text{ mm}$).
* Chỉ tính các **bộ rập hoàn chỉnh** (`set_id` nguyên, đủ đúng `quantity` mỗi loại).
* Mục tiêu: tối đa hóa số bộ hoàn chỉnh $n$ (tương đương tối thiểu hóa diện tích phế phẩm $WA = L \cdot W - n \cdot A_{\text{bộ}}$); hòa ($|\Delta WA| < 0.01\text{ mm}^2$) xét thời gian chạy nhanh hơn; giới hạn cứng $120\text{ s}$/bộ.

Cận trên diện tích hiển nhiên: $n \le \lfloor L \cdot W / A_{\text{bộ}} \rfloor$. Solver dừng sớm khi chạm cận này.

## 2. Kiến trúc 8 mô-đun (`solver/`)

```
solver/
├── geom.hpp      Hình học vector chính xác double-precision, SpatialGrid, tự kiểm tra nội bộ
├── raster.hpp    Raster bảo thủ (int16_t free-run, FlatRun), lưới lõi dil < 0 cho GLS, BLF 2 chiều, cột W-Knapsack, MBR bất biến
├── compact.hpp   Nén liên tục vector chính xác (-x, ±y, trượt chéo, vi xoay Δθ)
├── tiling.hpp    Động cơ A–C: ExactTight + Macro-Clustering (hốc, 0°-Spoon, cặp 180°, trượt tiếp tuyến, 2×2) + Periodic Tiling
├── lanes.hpp     Động cơ D & E: Đóng gói đa dải ngang & đa cột dọc cài răng lược song song + Cứu nghiệm nén vector & nhấc-chèn 2 tầng
├── separate.hpp  Bộ tách chồng lấn GLS lưới lõi nạp góc khớp cặp + Direct Squeeze giữ nguyên góc + Pairwise Swap + Elastic Wave
├── search.hpp    Tìm kiếm đa luồng 2 độ phân giải (2 mm / 1 mm), Phase 1C/1D song song, Shared Near-Miss Pool, SA (maskPreset = 3), Tail R&R, mở rộng 115s
└── nester.cpp    Parser/Serializer JSON chặt (≥ 10 chữ số thập phân), CLI (--fast-tiebreak, --threads, ...)
```

## 3. Raster bảo thủ, Bất biến góc quay & BLF 2 chiều (`raster.hpp`)

### 3.1. Chứng minh tính hợp lệ của raster bảo thủ

* Mỗi mảnh ở mỗi góc xoay ứng viên được "nở" thêm $d = 0.502\text{ mm}$ (nửa khe dao cộng biên an toàn).
* Một ô bị đánh dấu nếu tâm ô nằm trong đa giác hoặc khoảng cách chính xác từ một cạnh tới hình vuông ô $\le d$ (`segBoxDist`). Với hình tròn bán kính $R$: khoảng cách từ tâm tới hình vuông ô $\le R + d$.

**Mệnh đề.** Nếu tập ô của hai mảnh rời nhau (không chung ô nào) thì khoảng cách vector thực giữa hai mảnh $\ge 2d = 1.004 > 1.0\text{ mm}$.

*Chứng minh.* Mảnh nở $A_d$ nằm gọn trong hợp các ô đánh dấu của $A$, tương tự $B_d$ của $B$. Hai tập ô có phần trong rời nhau $\implies \text{int}(A_d) \cap \text{int}(B_d) = \emptyset \implies \operatorname{dist}(A, B) \ge 2d > 1\text{ mm}$. $\blacksquare$

### 3.2. Tối ưu tốc độ, bất biến góc quay & BLF đáy/đỉnh xen kẽ

* **Bất biến góc quay**: `computeCanonicalMBR` xét đều cả 4 hướng chuẩn hóa của hình chữ nhật bao nhỏ nhất, kết hợp dịch pha dưới pixel (`0.00137 * res`) khi raster để loại bỏ hiện tượng lật ô ở ranh giới đúng `0.500` khi đầu vào bị xoay góc lẻ (ví dụ $37^\circ$).
* **Tập 14 góc xoay thích nghi**: 4 góc chuẩn MBR ($\theta_{\text{mbr}} + k \cdot 90^\circ$), 4 góc theo cạnh dài nhất, 2–4 góc chéo $45^\circ$, và 4 góc nghiêng cài răng lược ($\pm 0.052 \text{--} 0.068\text{ rad} \approx \pm 3.2^\circ$) cho mảnh thon/lõm.
* **BLF 2 chiều đáy/đỉnh (`yMode` + `findTopInCol`) & Sắp thứ tự cột `W`-Knapsack (`sortMode = 4`)**: sau khi `findWithDeadline` xác định cột trái nhất `x` đặt vừa (bảo toàn 100% tính đơn điệu của `frontier` mà không cần thêm RAM), `findTopInCol` tìm vị trí cao nhất trong cùng cột `x`. Chế độ `yMode = 2` (đáy/đỉnh xen kẽ) phân bổ mảnh đều hai mép `y = 0` và `y = W`; đồng thời chiến lược `sortMode = 4` (chạy trên tập $\le 360$ phần tử) tự động nhóm các mảnh/cụm theo chiều cao tối thiểu sao cho tổng chiều cao mỗi cột xấp xỉ $W$ (giảm lãng phí mép trên ở bài toán nhiều kích cỡ mảnh).
* **Bộ nhớ gọn L3**: `Sheet::fu` dùng `int16_t` (`NY <= 32000`, tổng ô $\le 12\text{M}$), các đoạn dọc trải phẳng vào `FlatRun`, reset chỉ quét vùng cột bẩn (`maxDirtyX`).

## 4. Năm động cơ hình học chuyên biệt (`tiling.hpp`, `lanes.hpp`)

### 4.1. Động cơ A — Đặt vector chính xác cho bài toán sát khe (`solveExactTight`)

Đặt trực tiếp trên không gian liên tục `double` bằng `hasClearance` chính xác, giải trọn vẹn bài toán khe sát đúng `1.000000 mm` (nơi raster nở `1.004 mm` không đặt được).

### 4.2. Động cơ B — Ghép cụm hốc lõm, `0°` Spoon-Nesting & Cặp `180°` (`buildMacroLibrary`)

* **Cavity pre-nesting**: nhét mảnh nhỏ/hình tròn vào hốc lõm của mảnh lớn, nén khít bằng vector.
* **`0°` Spoon-Nesting & k-Arc Spoon Stack (`k = 3, 4`)**: với mảnh cong dạng vòm/cạp quần (độ phủ MBR `< 60%`, chiếm 22,4% tập train), ghép lồng cùng hướng `0°` (như xếp thìa) và tự động chồng `3–4` bản cùng vectơ dịch chuyển, tiết kiệm 17%–50% diện tích bao so với ghép `180°`.
* **Pair clustering (cùng loại & khác loại), Trượt tiếp tuyến & Cụm lưới `2×2`**: quét biên tiếp xúc 2D tốc độ cao (nhắm điểm chuyển tiếp tự do trên lưới cục bộ L2) với xoay `180°`, góc vát rộng `±0.11 rad` và khớp cạnh dài thực trên đa giác, chấm điểm theo **độ khít ước khổ vải $W$** (`eff * (1 + 0.14 * wPenalty)`). Sau đó áp dụng **trượt tiếp tuyến dọc đường may** (`tangentialSlidePair`, chỉ nhận khi giảm `> 1%` điểm MBR) cho top-4 cặp lớn nhất, và sinh **cụm lưới `2×2`** (`isLattice4 = true`, chỉ dùng ở Plan 2 để không làm cứng Plan 1) cho mảnh ống quần thuôn (`quantity >= 4, fill < 70%`).
* **4 kế hoạch macro không xung đột** (`buildDiverseMacroPlans`): `Raw`, `Best Single-Type` (ưu tiên cặp `180°` hoặc `0°` spoon/k-stack tốt nhất cho từng loại mảnh), `Best Disjoint` (gồm cả cụm `2×2` và ghép khác loại), và `Cavity + Top-3`.

### 4.3. Động cơ C — Lát tuần hoàn & siêu khối xoay `180°` (`solvePeriodicTiling`)

Tự động thu gọn chiều rộng lưới tạm `blkNX` khi `ub >= 40` (giảm 7,5× băng thông RAM cho các tấm hàng trăm bộ rập), nén khối $k \in \{2, 1, 3, 4\}$ bộ (gồm cả thử nghiệm `W`-Knapsack cho bộ nhiều mảnh), tìm bước dịch ngang nhỏ nhất `dx1` và siêu khối xen kẽ xoay $180^\circ$ $(B, \text{Rot}_{180}(B))$ với bước `dx2`, sau đó chạy **điền đuôi tăng dần không cấp phát lại** (`std::swap`) và nén vector toàn cục 1 lần cuối.

### 4.4. Động cơ D — Đóng gói đa dải ngang cài răng lược song song (`solveMultiLaneStrip`, `lanes.hpp`)

Phá vỡ trần "dải chết mép trên" $130\text{--}245\text{ mm}$ của BLF cột trên rập ống quần thuôn theo 5 bước:

1. **Danh mục đơn vị dải (`LaneUnit`)**: lấy các cặp tốt nhất từ Plan 1 và mảnh lớn ở cả 2 hướng ngang (`0°`) & dọc (`90°`), tính đồng thời bước tuần hoàn cài răng lược ngang `xPitch = findMinPeriodicPitch(...)` và dọc `yPitch = findMinPeriodicPitchY(...)`.
2. **Lập kế hoạch đa ngưỡng & hai hồ ứng viên**: quét 4 ngưỡng tỉ trọng `kCutoffs = {1.5%, 4.5%, 9.5%, 14.5%}` và 4 chế độ (`hMode = 0..3`, gồm FFDH, dải đầy trước + gộp dải thiếu, xả dải thưa `hMode = 2`, và chèn đầu dải trộn loại + xả thưa `hMode = 3`), nuôi song song `poolFree` và `poolNet` (tối đa 32 kế hoạch xen kẽ, biên dọc `+11%`).
3. **Chồng dải cài răng lược theo trục Y song song đa luồng**: ghép X chính xác (`findMinInterlockShift`), chồng Y bằng `findMinInterlockShiftY` có lật dải `180°`, dịch ngang tường gạch và ưu tiên đặt dải đầy xuống đáy (`oFull`) để gộp khoang trống lên dải mở trên đỉnh.
4. **Điền dư ghép cặp (`Composite-BLF`) + đơn lẻ (`Fine-BLF`)**: giữ nguyên cặp đã xả ở đáy/đỉnh trước khi thử đơn lẻ.
5. **Cứu nghiệm nén vector & nhấc-chèn đuôi 2 tầng tại chỗ (`rescueNearMissInPlace`)**: mọi nghiệm tràn nhẹ `<= 1.090 * L` được nén liên tục `compactLayout` ngay lập tức (kéo thẳng nghiệm `6050–6150 mm` về `<= 5995 mm` hoặc nhấc-chèn 2 độ sâu `~10% / ~20%` vùng đuôi phải), rồi mới xuất nghiệm đã nén vào `SharedBest` cho GLS.

### 4.5. Động cơ E — Đóng gói đa cột dọc cài răng lược song song (`solveMultiColStrip`, `lanes.hpp`)

Đối ngẫu hình học `90°` của Động cơ D (chạy ở Phase 1D song song trên `min(threads, 8)` luồng):

* Khi dải ngang để lại mảnh lẻ theo trục $L$ nhưng chia tròn theo khổ $W$, Động cơ E chồng cặp dọc theo `[0, W]` bằng bước tuần hoàn Y chính xác `findMinPeriodicPitchY`, gộp cột thiếu + chèn đỉnh trộn loại (`hMode = 3`) + xả cột thưa (`hMode = 2, 3`).
* Khớp các cột cạnh nhau dọc trục $X$ bằng `findMinInterlockShiftX` có lật cột `180°` và dịch dọc kiểu tường gạch, ưu tiên đặt cột đầy bên trái (`oFull`) để gộp khoang trống của cột thiếu thẳng vào vùng mở rộng `[maxX, L] × [0, W]` bên phải, sau đó điền dư `Composite-BLF`/`Fine-BLF` và áp dụng `rescueNearMissInPlace`.

## 5. Nén liên tục bằng hình học vector (`compact.hpp`)

`compactLayout` dịch chuyển chính xác từng mảnh trong không gian thực `double` qua `SpatialGrid` và tìm nhị phân bước trượt: trượt `-x`, trọng lực luân phiên `-y / +y`, trượt chéo đa độ dốc $(-1, \pm 0.22)$ & $(-1, \pm 0.65)$, và vi xoay $\Delta\theta$, thu khe dao thực tế về `1.00005 – 1.00010 mm`.

## 6. Bộ tách chồng lấn GLS lưới lõi giữ góc cặp + Direct Squeeze + Elastic Wave (`separate.hpp`)

Lấy cảm hứng từ hướng tiếp cận *Sparrow / Jagua-RS* để vượt trần của BLF thuần khi nghiệm $n + 1$ bộ chỉ tràn nhẹ $1\%\text{--}10\%$ quá mép $L$:

1. **Shared Near-Miss Pool**: mọi luồng BLF/Macro/SA và Động cơ D/E chia sẻ các bố cục $n + 1$ bộ có `maxX <= 1.11 * L` vào bể dùng chung trong `SharedBest`.
2. **Lưới mật độ lõi `2.0 mm` chống va chạm giả (`dil = -1.0`) & Nạp góc khớp cặp liên tục**: chỉ đánh dấu ô lõi bên trong đa giác/hình tròn (loại bỏ ~150 báo va chạm biên giả ở khe `1,0001 mm`), đồng thời nạp trực tiếp tối đa 4 góc khớp cặp liên tục của `fineMacros` vào `sepRTypes` (chỉ dùng cho GLS, 0 chi phí BLF) để loại bỏ hoàn toàn hiện tượng bẻ góc `5°–14°` khi near-miss từ Động cơ D/E đi vào GLS.
3. **Vòng lặp Guided Local Search (GLS) + Pairwise Swap Escape**: kẹp nghiệm tràn vào $[0, L] \times [0, W]$ (xen kẽ `uniform squeeze` và `pocket drop`), khảo sát lân cận đa tỉ lệ + nhảy vào cột mật độ thấp + đổi góc xoay. Khi kẹt (`stall >= 6`), kích hoạt **hoán đổi vị trí theo cặp** giữa hai mảnh diện tích tương đương, đồng thời tăng trọng số nhiệt `heat[i]`.
4. **Direct Continuous-Angle Squeeze (`tryDirectSqueezeSeparate`) & Multi-Body Elastic Wave (`tryElasticWaveSeparate`)**: trên các bố cục tràn cực nhẹ `<= 4,5%`, ưu tiên nén nhẹ tâm ngang và giải chồng lấn vector chính xác mà **giữ nguyên 100% góc quay liên tục** của các cặp `180°`/dải/cột, sau đó mới gọi nhánh dự phòng đẩy-xoay đàn hồi đa vật thể (`<= 3,5%`).
5. **Hợp thức hóa vector chính xác (`resolveExactVectorOverlaps`)**: khi chồng lấn lưới về 0 hoặc cực nhỏ, chạy lực đẩy tách cặp liên tục + vi xoay $\Delta\theta$ + `compactLayout` và chỉ nhận nghiệm khi vượt qua `verifySolution(in, cand, 1.0 - 1e-7)`.

## 7. Tìm kiếm đa luồng 2 độ phân giải, Mở rộng 115s & Tham số (`search.hpp`, `nester.cpp`)

* **Phase 0**: `solveExactTight` + `solvePeriodicTiling` (tự động mở rộng ngân sách chuẩn bị lên `macroCap = 1.80s`, `tileCap = 4.2s` khi chạy ở chế độ thi đấu `--time >= 60`).
* **Phase 1A & 1B**: tìm nhị phân siêu nhanh trên lưới thô `2.0 mm` (hoàn tất trọn vẹn các bước nhị phân, bảo đảm tính tất định trên cả bài toán `ub > 500`), sau đó tinh chỉnh trên lưới mịn `1.0 mm`.
* **Phase 1C & 1D (Động cơ D & E song song)**: chạy nối tiếp `solveMultiLaneStrip` (`2.4s` / `4.8s`) và `solveMultiColStrip` (`2.1s` / `4.2s`, bỏ qua khi `ub > 140`), dừng sớm ngay khi vượt `target`, vừa tìm thẳng nghiệm $n+1$ vừa tiếp tế near-miss đã nén vào `SharedBest`.
* **Phase 2 (6 luồng mặc định, hoặc `--threads 1` tất định 100%)**: kết hợp Composite-Order SA (bổ sung mặt nạ hướng tối ưu khổ `W` độc lập cho từng macro `maskPreset = 3`, `yMode`, `W`-Knapsack), Raw Bidirectional SA + Tail R&R, và luồng chuyên trách GLS lưới lõi / Direct Squeeze / Elastic Wave (`tid = 3`).
* **Nén cuối + Dò ghép thêm tăng dần (`extraProbe`) + Cổng tự kiểm tra**: phân bổ ngân sách riêng biệt giữa nén cuối và dò ghép thêm (`std::swap` không cấp phát lại), kết thúc bằng `verifySolution` với ngưỡng chặt `min_gap >= 1.0 - 1e-7` (chặt hơn 10× so với checker chuẩn `1.0 - 1e-6`), xuất JSON $\ge 10$ chữ số thập phân.

| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `--time S` | `110` | Ngân sách thời gian (giây); đề giới hạn tối đa `120` |
| `--threads T` | `0` (tự động `min(6, cores)`) | Số luồng chạy song song; `--threads 1` đảm bảo tất định |
| `--fast-tiebreak` | tắt | Dừng sớm bảo thủ sau khi hội tụ để thắng khi hòa `WA` |
| `--res R` | `1.0` | Độ phân giải lưới mịn (mm) |
| `--rot K` | `12` | Mức góc xoay ứng viên (sinh tối đa 14 góc thích nghi) |
| `--seed K` | `1` | Hạt giống bộ sinh ngẫu nhiên |
| `--max-evals N` | `0` (không giới hạn) | Giới hạn số lần đánh giá BLF |
| `--quiet` | tắt | Tắt log thống kê JSON trên `stderr` |
