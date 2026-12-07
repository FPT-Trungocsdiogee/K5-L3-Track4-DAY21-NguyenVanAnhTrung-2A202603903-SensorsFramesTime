# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Claude Code (Claude Sonnet 5.5) |Rà soát các dự đoán 1, 2, 5, 6 xem có hợp lý không. |Chưa thấy sai vì ý 6 đúng với bài giảng, còn ý 1,2 do Gemini gợi ý, ý 5 được sửa sau khi hoàn thành ý 3 và ý 4 |
|Claude Code| Giải thích câu 3 và câu 4 trong dự đoán|Chưa tìm ra lỗi vì các dự đoán có thể sai và không được thay đổi khi thực hiện|
|Gemini|Gợi ý các dự đoán cho câu 1 và câu 2|Câu 1 đã được nói rõ ở checkpoint 4.
| Claude Code (Claude Opus 5.5) | Viết mã cho 18 TODO của CP1–CP5 trong `starter/` (sensors, camera, frames, extrinsics, timing), sửa 4 lỗi cài sẵn B1–B4, và thêm chú thích cho từng dòng mã. | Không phát hiện gợi ý sai trong logic: cả 34 test của CP1–CP5 đều qua và `python run.py all` báo ĐẠT cho CP1–CP5. Lần chạy `run.py all` đầu tiên bị dừng vì lỗi mã hoá ký tự của console Windows (cp1252 không in được chữ tiếng Việt), không phải lỗi mã; đặt `PYTHONIOENCODING=utf-8` thì chạy được. |
|Claude Code|Hỗ trợ điền số vào bảng trong CP1 và kèm trả lời các câu hỏi|Encoder tính quãng đường bằng cách tích phân vận tốc vì trong quá trình tìm hiểu về encoder, nó đo quãng đường bằng cách nhân số xung với quãng đường đi được trong 1 xung
| Claude Code (Claude Opus 5.5) | Điền số và lời giải thích cho mục 3–8 của REPORT.md: bảng chẩn đoán CP4/CP5, 4 câu "đo được và không đo được", bảng 4 lỗi cài sẵn, đối chiếu 6 dự đoán, deskew và giới hạn. Không sửa mục 1 (dự đoán). | Không thấy sai về số: mọi số lấy từ `results/cp4_extrinsics.json`, `results/cp5_time.json`, `results/cp5_deskew.json`, `results/cp1_sensors.json`. Thông báo lỗi của B1–B4 lấy bằng cách chạy lại 4 test trên mã gốc (commit `1965601`), không đoán. Phần cần tự kiểm lại là các lời giải thích (vì sao đường cost S3 có đáy nhọn, vì sao τ theo calib ban đầu lệch −6,75 ms). |
|Github Copilot|Hỗ trợ hoàn thành trong việc viết lại lời giải CP3|Chưa thấy sai sót vì `python run.py check CP3` trả kết quả đạt

### Các lỗi cài sẵn đã sửa

| Lỗi | Hàm | Sai ở đâu | Cách sửa | Test phát hiện |
|---|---|---|---|---|
| B1 | `camera.normalize` | Lấy nhầm `cx = K[1, 2]` và `cy = K[0, 2]` (đảo cx, cy). Với ảnh vuông cx = cy nên không lộ lỗi; ảnh 1280×720 thì sai. | `x = (u − K[0, 2]) / fx`, `y = (v − K[1, 2]) / fy` | `test_normalize_b1` |
| B2 | `frames.chain` | `out = T @ out` nhân ngược thứ tự, nên `chain(A, B, C)` cho C·B·A. | `out = out @ T`, để `chain(A, B, C) = A @ B @ C` (phép bên phải áp dụng trước). | `test_chain_order_b2` |
| B3 | `frames.R_B_from_C` | Hàng thứ hai là `[1, 0, 0]` (y_B = +x_C), làm det = −1 (phép phản xạ, không phải phép xoay). | Hàng thứ hai thành `[−1, 0, 0]`, đúng bảng y_B = −x_C; det = +1. | `test_R_B_from_C_slide29_b3` |
| B4 | `timing.camera_time` | Trả `t_recv` (lúc driver nhận ảnh, trễ 30 ms) thay vì thời điểm đo. | Trả `t_meas` (giữa lúc phơi sáng). | `test_camera_time_b4` |

### Kết quả tự kiểm chứng (log của MSHV)

- CP4: θ = 0,823°, d = −2,69 cm; RMS pixel trên S0 giảm từ 10,35 px xuống 0,077 px (< 1 px).
- CP5: τ = 114,75 ms với calib đã sửa, 108,0 ms với calib ban đầu.
- Deskew (S3): RMS tường giảm từ 14,1 cm xuống 1,7 cm.
- Cách kiểm tra: chạy `python -m pytest tests/test_cp1_sensors.py ... tests/test_cp5_timing.py` (34/34 qua), rồi `python run.py all` và đọc lại `results/cp4_extrinsics.json`, `results/cp5_time.json`, `results/cp5_deskew.json`.


Nếu không dùng AI, ghi "không dùng" trong bảng. Mô tả một kết quả bạn tự kiểm chứng và cách kiểm tra.

## Việc tốn nhiều thời gian nhất

Dự đoán và ghi file này vì việc đó phải nghĩ rất nhiều

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Hiệu chỉnh các cảm biến của robot trước khi triển khai thuật toán, vì đã từng đổ thẳng thuật toán khi chưa hiệu chỉnh dẫn đến robot không đạt mục tiêu như mong muốn
