# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Sai số hiệu chỉnh vì ma trận extrinsics bị sai. Khi đó nhiễu chắc chắn xuất hiện, ảnh hưởng mạnh đến kết quả đo |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? |Sai lệch đồng bộ dữ liệu giữa chuyển động của robot và độ trễ timestamp giữa Lidar và camera|
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? |Lệch xoay và lệch tịnh tiến của lidar vì khi robot di chuyển hay xoay thì các tia sẽ bị lệch theo. |
| 4 | Loại lệch nào thay đổi theo vận bị tốc, và thay đổi thế nào? |Lch thời gian vì điểm của Lidar và ảnh được chụp ở 2 thời điểm khác nhau. Nếu không bù, điểm lidar sẽ trông như bị đẩy đi |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S1 vì lệch thời gian tỉ lệ thuận với vận tốc|
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? |Encoder vì encoder có sai số nhỏ nhất vì chúng chỉ vướng sai số khi trượt bánh và sai số đó nhỏ nhất|

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 29.9976 | t = 15.174 s, 66.9 ms; t = 16.007 s, 66.6 ms | — |
| LiDAR | 9.9999 | Không có | 79.51 |
| odom | 100.0000 | Không có | 9.83 |
| GNSS | 10.0000 | t = 11.95 s, 3.10 s | 2052.13 |
|IMU|200.0000|Không có|Không có

(IMU: 200.0000 Hz, không mất mẫu.)

Sai số vị trí sau 30 s mất GNSS (m):
 - IMU: 15.34m
 - Encoder 0.46m
 - Giữ mẫu GNSS cuối 45.00 (quãng đường thật 45.0 m).

Vì sao sai số vị trí của IMU tăng theo t²: IMU đo gia tốc, nên muốn ra vị trí phải tích phân hai lần. Một độ lệch (bias) gia tốc không đổi b sau lần tích phân thứ nhất thành sai số vận tốc b·t, sau lần thứ hai thành sai số vị trí ½·b·t², nên sai số tăng theo bình phương thời gian.  Encoder đo trực tiếp quãng đường (tích phân một lần từ vận tốc bánh xe), nên sai số chỉ tăng gần tuyến tính và nhỏ hơn nhiều.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch _(điền)_ px | _(điền)_ | _(điền)_ | θ = _(điền)_°, d = _(điền)_ cm; RMS tái chiếu trước/sau khi sửa: _(điền)_ px | _(điền)_ | _(điền)_ |
| Khi chạy: lệch _(điền)_ m | _(điền)_ | _(điền)_ | τ = _(điền)_ ms; độ dịch ở S1/S2 = _(điền)_ | _(điền)_ | _(điền)_ |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? _(điền)_
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Dẫn đường `curves.S0`–`curves.S3` trong `results/cp5_time.json` và hình cost. _(điền)_
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Muốn hiệu chuẩn lại sau va chạm thì log cần có những đoạn chuyển động nào? _(điền)_
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là _(điền)_ ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là _(điền)_ ms. Giải thích kết quả: _(điền)_

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | _(điền)_ | _(điền)_ | _(điền)_ |
| B2 `frames.chain` | _(điền)_ | _(điền)_ | _(điền)_ |
| B3 `frames.R_B_from_C` | _(điền)_ | _(điền)_ | _(điền)_ |
| B4 `timing.camera_time` | _(điền)_ | _(điền)_ | _(điền)_ |

## 6. Đối chiếu dự đoán

Với từng dự đoán ở mục 1: đúng hay sai, và vì sao (dẫn số đo). _(điền)_

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: _(điền)_ / _(điền)_ m (`results/cp5_deskew.json`).

Deskew sửa được gì, không sửa được gì: _(điền)_

## 8. Giới hạn

Log mô phỏng này khác robot thật ở những điểm nào, và các khác biệt đó ảnh hưởng thế nào tới kết luận của bạn? _(điền)_
