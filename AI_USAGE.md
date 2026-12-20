# Khai báo sử dụng công cụ AI (Điều 10 thể lệ IT Hackathon 2026)

> Nhóm điền lại theo **mẫu khai báo chính thức** BTC công bố trên fanpage. File này là bản ghi nội bộ để
> khai báo trung thực, đầy đủ.

| Công cụ | Phạm vi sử dụng | Mục đích |
|---|---|---|
| Claude (Anthropic) | Bản Vòng loại đầu tiên (`v0`): `solver/nester.cpp`, `checker/check.py`, `tools/*.py`, `web/*`, `README.md`, `docs/THUAT_TOAN.md`, bản nháp thuyết minh Mẫu S1 | Sinh mã ban đầu, gợi ý thuật toán raster bảo thủ + BLF, viết tài liệu |
| Google Antigravity (Gemini) | Nâng cấp bản V4.1–V8: tách 8 mô-đun `solver/{geom,raster,compact,tiling,lanes,separate,search}.hpp`, nén vector liên tục, ghép cụm hốc/`0°` spoon-nesting/cặp `180°`/trượt tiếp tuyến/cụm `2×2`, BLF 2 chiều, sắp xếp cột `W`-Knapsack, lát tuần hoàn, **Động cơ D & Động cơ E đóng gói đa dải ngang / đa cột dọc cài răng lược song song + cứu nghiệm nén vector & nhấc-chèn 2 tầng (`solver/lanes.hpp`)**, bộ tách chồng lấn GLS lưới lõi chống va chạm giả (`dil < 0`) nạp góc khớp cặp liên tục + Direct Squeeze giữ nguyên góc + Pairwise Swap + Multi-Body Elastic Wave, mặt nạ hướng tối ưu theo khổ `W` (`maskPreset = 3`), mở rộng ngân sách 115s, đa luồng 2 độ phân giải; bộ kiểm thử E2E 72 test & kiểm toán công bằng `tests/*`; nâng cấp Web Demo (chuyển đổi trực tiếp V0 ↔ V8, soi khe nhỏ nhất, xuất SVG), Mẫu S1 (`docs/ThuyetMinh_S1_VaiNest.docx`) và tài liệu | Thiết kế kiến trúc, tối ưu hiệu năng/tỉ lệ sử dụng vải, kiểm chứng tự động E2E 4 tầng + stress-test 115s + benchmark 40 bộ đơn tiến trình |

## Cam kết của nhóm

- Nhóm đã đọc, chạy thử và chịu trách nhiệm kiểm tra toàn bộ mã do AI tạo ra; mọi thành viên phải giải thích được
  thuật toán (raster bảo thủ, BLF free-run, frontier, tìm nhị phân + leo đồi) khi Ban Giám khảo hỏi.
- Kết quả thực nghiệm trong `results/` do chương trình sinh ra và được chấm bằng checker, không chỉnh tay.
- Solver không gọi mô hình AI hay truy cập mạng khi chạy; không nhận diện bộ test.
- Mã nguồn có sẵn trước Cuộc thi chỉ dùng ở Vòng Chung kết nếu đã công khai trước ngày khai mạc và được khai báo
  (Điều 9.2). Phần "phát triển thêm" ở Chung kết sẽ viết trong 24+ giờ thi, trên repo mới tạo sau khi công bố đề.

## Nhật ký (cập nhật khi dùng thêm)

| Ngày | Người dùng | Công cụ | Việc |
|---|---|---|---|
| 19/12/2026 | Lê Hoàng Vũ | Claude | Dựng bản Vòng loại: solver, checker, web demo, tài liệu, thuyết minh |
| 20/12/2026 | Nhóm VảiNest | Google Antigravity (Gemini) | Nâng cấp solver V4.1–V6 (7 mô-đun C++17, nén vector, `0°` spoon-nesting, trượt tiếp tuyến & cụm `2×2`, BLF 2 chiều, cột `W`-Knapsack, lát tuần hoàn, GLS + Pairwise Swap + Elastic Wave, mở rộng 115s), dựng bộ E2E 72 test + kiểm toán công bằng, stress-test 115s & benchmark 40 bộ (`--jobs 1`), nâng cấp Web Demo chuyển đổi V0 ↔ V6 trực tiếp và đồng bộ Mẫu S1 |
| 20/12/2026 | Nhóm VảiNest | Google Antigravity (Gemini) | Nâng cấp đột phá bản **V7** (mô-đun thứ 8 `solver/lanes.hpp` — Động cơ D đóng gói đa dải ngang cài răng lược song song + xả dải thưa + điền dư ghép cặp; lưới lõi chống va chạm giả `dil < 0` cho GLS; mặt nạ hướng tối ưu theo khổ `W` `maskPreset = 3`), vượt chuẩn 40 bộ lên **81,78%** (`797/946`, `28W-12T-0L` vs V0, `20W-20T-0L` vs V5), **72/72 E2E** (Tier 4 **81,77%**), stress-test 115s **6/6**, làm mới 5 bộ mẫu (**82,96%**), Web Demo V7 & Mẫu S1 |
| 20/12/2026 | Nhóm VảiNest | Google Antigravity (Gemini) | Nâng cấp bản **V8** (**Động cơ E đóng gói đa cột dọc cài răng lược song song** đối ngẫu 90° với `findMinPeriodicPitchY` & `hMode = 3` chèn đỉnh trộn loại; cứu nghiệm nén vector + nhấc-chèn đuôi 2 tầng ngay trong Engine D/E; `tryDirectSqueezeSeparate` giữ nguyên góc liên tục & nạp góc khớp cặp liên tục vào `sepRTypes` cho GLS), phá ngưỡng 40 bộ lên **82,28%** (**802/946**, `30W-10T-0L` vs V0, `5W-35T-0L` vs V7, **32/40 bộ ≥ 80%**), **72/72 E2E** (Tier 4 **82,41%**), stress-test 115s **6/6**, 5 bộ mẫu đạt **84,49%** (`set_000000 = 31/35 = 86,43%`), đồng bộ Web Demo V8 & Mẫu S1 |
