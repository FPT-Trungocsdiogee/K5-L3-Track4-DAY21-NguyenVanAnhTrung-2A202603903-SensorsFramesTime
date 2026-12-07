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
| camera | 30.00 | t = 15.174 s, 66.9 ms; t = 16.007 s, 66.6 ms | — (luồng tham chiếu) |
| LiDAR | 10.00 | Không có | 79.51 |
| odom | 100.00 | Không có | 9.83 |
| IMU | 200.00 | Không có | — (không đo) |
| GNSS | 10.00 | t = 11.95 s, 3.10 s | 2052.13 |

Sai số vị trí sau 30 s mất GNSS (quãng đường thật 45.0 m):

- IMU: 15.34 m
- Encoder: 0.46 m
- Giữ mẫu GNSS cuối: 45.00 m

Vì sao sai số vị trí của IMU tăng theo t²: IMU đo gia tốc, nên muốn ra vị trí phải tích phân hai lần. Một độ lệch (bias) gia tốc không đổi b sau lần tích phân thứ nhất thành sai số vận tốc b·t, sau lần thứ hai thành sai số vị trí ½·b·t², nên sai số tăng theo bình phương thời gian.  Encoder đo trực tiếp quãng đường từ việc nhân số xung đếm được với quãng đường đi được trên 1 xung, nên sai số chỉ tăng gần tuyến tính và nhỏ hơn nhiều.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 8,7–10,9 px (RMS 10,35 px), gần như chỉ theo phương ngang (dv ≤ 0,14 px) | Ngoại tham số $^{B}T_L$ sai: lệch xoay quanh trục z (yaw) **và** lệch tịnh tiến ngang (`kind = both`) | So Δu ở cọc gần và cọc xa, khớp du = a + b/Z: phần a không đổi theo Z là lệch xoay, phần b/Z giảm theo khoảng cách là lệch tịnh tiến. Cọc gần Z = 5,7 m: du = 8,68 px; cọc xa Z = 34,7 m: du = 10,95 px; a = 11,46 px, b = −15,91 px·m (hình `fig_cp4_du_vs_Z.png`) | θ = 0,823°, d = −2,69 cm; RMS tái chiếu trước/sau khi sửa: 10,35 / 0,077 px | Ước lượng thô θ, d từ a, b (θ ≈ atan(a/f) = 0,821°, d ≈ b/f = −1,99 cm), rồi quét lưới thô + mịn cực tiểu RMS pixel trên S0 (`refine_extrinsics`) | **Tệp calib**: thay `T_B_L` (ghi ra `results/calib_corrected.json`); không sửa mã |
| Khi chạy: lệch 0,172 m ở S1 (1,5 m/s) và 0,085 m ở S2 (0,75 m/s) theo hướng chạy (với τ = 0) | Lệch thời gian τ: driver LiDAR gắn `scan_stamp` lúc nhận dữ liệu, trễ hơn lúc quét thật một khoảng τ | So độ dịch ở hai tốc độ: 0,172 / 0,085 = 2,02 ≈ 1,50 / 0,75 = 2,0, tức độ dịch tỉ lệ với v (lệch hình học thì không phụ thuộc v). So đường cost: S0 phẳng (0,85–0,97 px), S3 đáy nhọn ở 114 ms (hình `fig_cp5_cost.png`) | τ = 114,75 ms; độ dịch ở S1/S2 = 0,172 / 0,085 m với τ = 0, còn 0,0001 / −0,0002 m với τ ước lượng; RMS S1: 11,32 → 1,02 px, S3: 189,7 → 1,07 px | Sửa B4 (ghép camera theo `t_meas`), ước lượng τ bằng `estimate_tau` trên S1–S3, rồi lấy thời điểm đo của điểm LiDAR là `scan_stamp − τ + t_rel` khi nội suy pose | **Driver gắn timestamp** của LiDAR (trừ τ ngay khi gắn stamp), hoặc nếu chưa sửa được driver thì bù τ ở **bước nội suy pose** trong pipeline. Không sửa trong tệp calib hình học |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

Sau va chạm: chạy lại log có S0 (kiểm RMS pixel < 1 px với calib hiện tại) và S1/S3 (kiểm τ vẫn ≈ 115 ms, độ dịch ở S1 ≈ 0). Va chạm thường làm lệch giá đỡ, tức ngoại tham số, nên phần cần kiểm trước là S0.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được $^{C}T_L$, mà không tách được lỗi của $^{B}T_L$ với lỗi của $^{B}T_C$? Dữ liệu chỉ so điểm LiDAR chiếu lên ảnh với vị trí cọc trong ảnh, mà phép chiếu đó chỉ dùng tích $^{C}T_L$ = ($^{B}T_C$)⁻¹ · $^{B}T_L$. Ví dụ: nếu cả hai cảm biến cùng lệch một phép biến đổi E so với thân xe (cả giá đỡ bị xô lệch), thì $^{C}T_L$ mới = (E · $^{B}T_C$)⁻¹ · (E · $^{B}T_L$) = ($^{B}T_C$)⁻¹ · E⁻¹ · E · $^{B}T_L$ = $^{C}T_L$: E triệt tiêu, ảnh giống hệt nhau. Tương tự, cùng một sai lệch giữa hai cảm biến có thể giải thích bằng lỗi ở $^{B}T_L$ hoặc bằng lỗi ở $^{B}T_C$, dữ liệu không phân biệt được. Không có cảm biến nào đo trực tiếp vị trí của LiDAR hay camera so với thân xe {B}. Vì vậy ta quy ước giữ $^{B}T_C$ cố định và dồn toàn bộ phần sửa vào $^{B}T_L$ (θ = 0,823°, d = −2,69 cm).
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Cost là RMS pixel khi LiDAR được dời theo pose tại thời điểm t − τ. Độ dời này bằng chuyển động của robot trong khoảng sai Δτ.
   - `curves.S0`: robot đứng yên, pose như nhau ở mọi thời điểm nên τ không đổi gì; đường phẳng 0,85–0,97 px trên cả dải −50…250 ms (phần còn lại là lệch hình học và nhiễu).
   - `curves.S2`: 0,75 m/s, độ dời chỉ v·Δτ = 7,5 cm cho mỗi 100 ms sai, và với cọc xa vài chục mét thì ra rất ít pixel; đáy thoải, cực tiểu 1,27 px ở 120 ms, hai đầu chỉ lên 1,94 / 1,60 px.
   - `curves.S1`: 1,5 m/s, dốc hơn: cực tiểu 1,01 px ở 114 ms, hai đầu 15,8 / 16,4 px.
   - `curves.S3`: quay 90°/s, mỗi 100 ms sai làm hướng nhìn lệch 9°, tức khoảng 800·tan 9° ≈ 127 px cho mọi cọc, bất kể xa gần; đáy nhọn, cực tiểu 1,55 px ở 114 ms, hai đầu 277 / 228 px.
   - Tổng (`curves.total`) có cực tiểu ở 114 ms; quét mịn cho τ = 114,75 ms.
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Tìm được lệch hình học $^{C}T_L$ (θ, d) vì ở S0 không có ảnh hưởng của thời gian. Không tìm được τ (đường cost S0 phẳng), không tách được $^{B}T_L$ với $^{B}T_C$, và không kiểm được drift của odom/IMU khi chạy. Muốn hiệu chuẩn lại sau va chạm, log cần: một đoạn đứng yên nhìn thấy cọc ở nhiều khoảng cách (gần ~5 m và xa ~35 m) để tách lệch xoay với lệch tịnh tiến; hai đoạn chạy thẳng ở hai tốc độ khác nhau (như 1,5 và 0,75 m/s) để kiểm độ dịch tỉ lệ với v; và một đoạn quay tại chỗ (như 90°/s) để đường cost có đáy nhọn, ước lượng τ chính xác.
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 108,0 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là −6,75 ms. Giải thích kết quả: với calib ban đầu, mọi điểm LiDAR đã lệch sẵn khoảng 10 px theo phương ngang do $^{B}T_L$ sai. Khi robot chuyển động, một phần lệch hình học này giống với lệch thời gian, nên bộ ước lượng chọn τ lệch đi để bù, cho 108,0 ms thay vì 114,75 ms. Sai 6,75 ms vẫn dưới ngưỡng 10 ms nhưng là sai có hệ thống, nên phải sửa ngoại tham số (CP4) trước rồi mới ước lượng τ (CP5).

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1`: "normalize sai với ảnh 1280×720: kiểm lại cx, cy lấy từ đâu trong K (lỗi cài sẵn B1)"; được [0,45; −0,3], đúng phải là [0,1; 0,05] | Lấy `cx = K[1, 2]`, `cy = K[0, 2]` (đảo cx và cy). Ảnh vuông có cx = cy nên không lộ lỗi; ảnh 1280×720 có cx = 640, cy = 360 nên sai | `x = (u − K[0, 2]) / fx`, `y = (v − K[1, 2]) / fy` |
| B2 `frames.chain` | `test_chain_order_b2`: "chain(A, B) phải bằng A @ B: phép bên phải (B) được áp dụng trước (lỗi cài sẵn B2)" | Vòng lặp viết `out = T @ out`, nên `chain(A, B, C)` cho C·B·A. Phép nhân ma trận không giao hoán, nên chuỗi biến đổi đi sai thứ tự (ví dụ slide 36 cho kết quả sai) | `out = out @ T`, để `chain(A, B, C) = A @ B @ C` |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3`: "(1; 0,5; 10) trong {C} = (10; −1; −0,5) trong {B}: kiểm lại bảng đổi trục (lỗi cài sẵn B3)"; được (10; 1; −0,5) | Hàng thứ hai là `[1, 0, 0]` (y_B = +x_C), trái với bảng slide 29 (y_B = −x_C); định thức = −1, tức là phép phản xạ, không phải phép xoay | Hàng thứ hai thành `[−1, 0, 0]`; định thức = +1 |
| B4 `timing.camera_time` | `test_camera_time_b4`: "ghép theo thời điểm đo, không theo lúc nhận (lỗi cài sẵn B4)"; được [1,03; 2,03], đúng phải là [1,0; 2,0] | Trả `t_recv` (lúc driver nhận ảnh, trễ 30 ms) thay vì `t_meas` (thời điểm đo). Nếu giữ lỗi này, τ tìm được lệch thêm đúng 30 ms | Trả `t_meas` |

## 6. Đối chiếu dự đoán

1. **Đúng.** Dự đoán: ngoại tham số sai. Ở S0 điểm LiDAR lệch 8,7–10,9 px; sửa `T_B_L` (θ = 0,823°, d = −2,69 cm) thì RMS giảm từ 10,35 xuống 0,077 px. Cụ thể lỗi là cả lệch xoay lẫn lệch tịnh tiến (`kind = both`).
2. **Đúng.** Dự đoán: lệch đồng bộ thời gian giữa LiDAR và camera. τ = 114,75 ms; khi dùng τ này, độ dịch ở S1 giảm từ 0,172 m xuống 0,0001 m.
3. **Sai một phần.** Dự đoán: cả lệch xoay và lệch tịnh tiến đều đổi theo khoảng cách, do robot di chuyển hay xoay. Thực tế chỉ lệch tịnh tiến đổi theo khoảng cách, và giảm theo 1/Z: phần b/Z = −15,91/Z px là −2,8 px ở cọc 5,7 m nhưng chỉ −0,46 px ở cọc 34,7 m. Lệch xoay cho độ lệch pixel không đổi (a = 11,46 px) ở mọi khoảng cách. Hai loại lệch này có ngay cả khi robot đứng yên, nên không phải do robot chuyển động.
4. **Đúng.** Dự đoán: lệch thời gian đổi theo vận tốc. Độ dịch ở S1 (1,5 m/s) là 0,172 m, ở S2 (0,75 m/s) là 0,085 m; tỉ số 2,02 ≈ tỉ số vận tốc 2,0, đúng với công thức độ dịch = v·τ.
5. **Sai.** Dự đoán: S1. Đoạn đo τ rõ nhất là S3 (quay 90°/s): đường cost của S3 lên tới 277 px ở hai đầu và đáy nhọn ở 114 ms, còn S1 chỉ lên 16 px. Lý do: khi quay, mọi cọc đều bị lệch hướng nhìn (90°/s × 0,1 s = 9° ≈ 127 px) bất kể xa gần, còn khi chạy thẳng độ dời v·Δτ chỉ vài chục cm, ra ít pixel với cọc ở xa. Ý "lệch thời gian tỉ lệ với vận tốc" vẫn đúng, nhưng cần tính cả vận tốc góc.
6. **Đúng.** Dự đoán: encoder. Sau 30 s mất GNSS: encoder sai 0,46 m, IMU sai 15,34 m, giữ mẫu GNSS cuối sai 45,00 m.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0,141 / 0,017 m (`results/cp5_deskew.json`, đoạn S3, 32 vòng quét).

Deskew sửa được gì, không sửa được gì: Deskew sửa méo do robot chuyển động trong lúc quét. Một vòng quét kéo dài 100 ms, trong đó ở S3 robot đã quay 9°, nên tường thẳng bị cong. Deskew đưa từng điểm về {B} tại thời điểm t0 bằng pose nội suy tại thời điểm đo của chính điểm đó (`scan_stamp − τ + t_rel`), nên tường thẳng lại (RMS 14,1 cm → 1,7 cm). Deskew không sửa được: lệch ngoại tham số (phải sửa calib), τ sai (nếu τ sai thì deskew dùng nhầm pose), sai số của chính odom (trượt bánh, drift), vật đang chuyển động trong cảnh, và nhiễu đo khoảng cách của LiDAR.

## 8. Giới hạn

Log mô phỏng này khác robot thật ở những điểm nào, và các khác biệt đó ảnh hưởng thế nào tới kết luận của bạn?

- **Đồng hồ lý tưởng:** odom, IMU, GNSS có jitter p95 cỡ 10⁻¹² ms, và τ là hằng số. Trên robot thật, jitter lớn hơn nhiều và τ có thể trôi theo thời gian hoặc theo tải CPU, nên cần ước lượng τ lại định kỳ, và đường cost sẽ có đáy rộng hơn.
- **Camera không méo:** hệ số `dist` toàn 0. Camera thật có méo ống kính, nên phải hiệu chỉnh nội tham số trước; nếu không, lệch do méo ở rìa ảnh sẽ bị lẫn vào θ, d.
- **Mục tiêu sạch:** cọc có bán kính biết trước, mặt đất phẳng, không có vật che hay vật chuyển động. Trên đường thật việc tìm tâm cọc nhiễu hơn, nên RMS 0,077 px sau khi sửa là quá lạc quan.
- **Odom ít lỗi:** encoder chỉ sai 0,46 m sau 30 s. Trên sàn trơn hoặc khi phanh gấp, trượt bánh lớn hơn nhiều, nên kết luận "encoder đáng tin nhất khi mất GNSS" chỉ đúng trong khoảng thời gian ngắn và trên mặt đường bám tốt. Bias IMU thật cũng thay đổi theo nhiệt độ, không phải hằng số.
- **Giá đỡ cứng:** ngoại tham số không đổi trong suốt log. Trên robot thật, rung và va chạm có thể làm ngoại tham số đổi dần, nên cần kiểm lại bằng đoạn S0 định kỳ.
