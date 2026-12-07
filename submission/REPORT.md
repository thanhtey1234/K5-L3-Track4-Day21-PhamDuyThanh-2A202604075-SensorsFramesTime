# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

Họ tên: **Phạm Duy Thành**

MSHV: **2A202604075**

Lớp: **K5 L3 — Track 4**

Báo cáo được soạn với hỗ trợ của Codex; phạm vi hỗ trợ và các bước kiểm chứng được khai báo trong `REFLECTION.md`.

## 1. Dự đoán

Các dự đoán dưới đây được ghi với hỗ trợ AI trước khi triển khai 21 TODO và trước khi xem kết quả thí nghiệm trên log riêng. Phần này được giữ nguyên khi đối chiếu ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Dự đoán do extrinsics khai báo chưa khớp vị trí/hướng lắp thật của camera và LiDAR. Khi robot đứng yên, độ trễ không tạo thêm dịch chuyển hình học. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Dự đoán hai cảm biến được ghép ở các thời điểm đo khác nhau; dùng sai timestamp hoặc pose làm vật đứng yên có vẻ dịch chuyển. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Dự đoán lệch tịnh tiến ngang tạo sai số pixel giảm gần theo 1/Z; lệch xoay tạo sai số gần hằng theo khoảng cách với các cọc gần tâm ảnh. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Dự đoán lệch thời gian gây độ dịch trong thế giới gần bằng v·Δτ; cùng độ trễ thì giảm nửa vận tốc sẽ giảm gần nửa độ dịch. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | Dự đoán S3 nhạy nhất vì quay nhanh làm pixel thay đổi mạnh khi dịch thời gian; S0 không xác định được τ, còn S2 kém nhạy hơn S1. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Dự đoán encoder tốt nhất trong mô hình này: IMU tích phân bias hai lần nên trôi theo t²; giữ GNSS cuối không theo kịp quãng đường robot đã đi. |

## 2. Cảm biến (CP1)

Các số dưới đây lấy từ `results/cp1_sensors.json`. Thời gian dùng giây trong mã; độ cũ được đổi sang ms khi báo cáo.

| Luồng | Số mẫu | Tần số đo được (Hz) | Khoảng mất mẫu: timestamp trước khoảng trống, độ dài | Độ cũ p95 khi có ảnh (ms) |
|---|---:|---:|---|---:|
| camera | 626 | 30.021916 | bắt đầu 5.207007 s, dài 0.066605 s; bắt đầu 18.073861 s, dài 0.066334 s | — |
| LiDAR | 209 | 9.998897 | Không phát hiện | 97.5885 |
| odom | 2099 | 100.000000 | Không phát hiện | 9.8115 |
| IMU | 4199 | 200.000000 | Không phát hiện | — |
| GNSS | 179 | 10.000000 | bắt đầu 11.950000 s, dài 3.100000 s | 2052.0707 |

Camera có hai khoảng cách giữa khung liên tiếp khoảng 66 ms, gần gấp đôi chu kỳ bình thường 33 ms, phù hợp mất hai khung ảnh. Khoảng GNSS 11,95–15,05 s dài 3,1 s bao gồm cả một chu kỳ lấy mẫu 0,1 s; không mâu thuẫn với mất tín hiệu trong khoảng giây 12–15. Độ cũ GNSS p95 hơn 2 s phản ánh việc tiếp tục dùng mẫu cuối trong khoảng mất tín hiệu. LiDAR, odom và GNSS ở bảng này dùng timestamp luồng như CLI quy định, chưa thay bằng thời điểm đã hiệu chỉnh của từng điểm LiDAR.

Sau 30 s mất GNSS, robot đi 45.0 m:

| Nguồn | Sai số vị trí cuối (m) |
|---|---:|
| IMU tích phân hai lần | 20.618218 |
| Encoder | 0.577110 |
| Giữ mẫu GNSS cuối | 45.000000 |
| Trung bình đơn giản IMU và encoder | 10.597664 |

Encoder tốt nhất trong thí nghiệm này. Trung bình hai nguồn cho sai số lớn hơn encoder riêng lẻ, nên phép trung bình không tự động cải thiện một nguồn đã tốt. Với bias gia tốc b gần hằng, sai số vận tốc là b·t và sai số vị trí là ½·b·t²: gấp đôi thời gian làm sai số vị trí gấp bốn. `dead_reckon` giữ đúng cả vận tốc và vị trí ban đầu, rồi dùng tích phân hình thang hai lần.

Ở S0, bias gyro ước lượng là -0.00704014 rad/s; yaw tích phân trôi -0.03234848 rad (-1.8534°) trong cửa sổ 0.202–4.797 s. Ngoại suy bias hằng tới 60 s cho -24.2022°, đây là ngoại suy chứ không phải phép đo 60 s của log chính.

![Sai lệch vị trí khi mất GNSS 30 s](../results/fig_cp1_drift.png)

## 3. Bảng chẩn đoán (CP4, CP5)

Quy ước Δu = u_LiDAR − u_camera. θ và d dưới đây là phần hiệu chỉnh áp vào `T_B_L` ban đầu; giữ nguyên `T_B_C`.

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log riêng | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên vẫn lệch: RMS 9.8478 px | Sai extrinsics, có cả lệch xoay và lệch ngang | Dùng S0 loại ảnh hưởng chuyển động; so cọc gần/xa và fit Δu = a + b/Z | θ = -0.876530°; d = 5.145880 cm; RMS trước/sau = 9.847773/0.072767 px | Quét lưới thô 31×31 và lưới mịn 31×31, cực tiểu RMS của phép chiếu đầy đủ | Tệp calib: `results/calib_corrected.json`, trường `T_B_L` |
| Khi chạy, cọc đứng yên có vẻ dịch dọc x: S1 +0.195317 m, S2 +0.098233 m khi τ = 0 | Timestamp LiDAR trễ so với lúc đo; cần dùng pose ở đúng hai thời điểm | So hai vận tốc và đường cost S0–S3; độ dịch gần tỷ lệ vận tốc | τ = 130.000 ms; tỷ số S1/S2 = 1.988312; sau sửa độ dịch còn 0.000233/0.000437 m | Dùng t_point = scan_stamp − τ + t_rel; nội suy pose và đưa điểm về thời điểm ảnh | Driver gắn timestamp; `timing.camera_time`, `interp_pose`, `project_center_at_camera_time` trong pipeline |

Ở cọc gần nhất, Z = 5.7135 m và Δu = -6.0567 px; ở cọc xa nhất, Z = 34.6877 m và Δu = -11.1258 px. Fit cho a = -12.211686 px và b = 35.247038 px·m, phân loại `both`. Cả hai hệ số đều có ý nghĩa: thành phần xoay âm gần hằng, còn thành phần tịnh tiến dương b/Z giảm khi Z tăng. Vì chúng trái dấu, tổng độ lệch âm có độ lớn tăng ở cọc xa; không được kết luận chỉ từ chiều tăng/giảm của tổng Δu.

Fit tuyến tính gần đúng cho θ = -0.874530°, d = 4.405880 cm. Tinh chỉnh bằng mô hình đầy đủ cho θ = -0.876530°, d = 5.145880 cm. Hình dưới hiển thị fit tuyến tính, còn calib xuất ra dùng kết quả tinh chỉnh. Đặc biệt phải tính đúng khoảng cách 0,3 m giữa camera và LiDAR theo x; không dùng trực tiếp mô hình gần đúng làm kết quả cuối. RMS 0.072767 px được tính trên tâm trung bình theo cọc ở S0, không phải RMS trên từng khung ảnh.

![Độ lệch theo nghịch đảo khoảng cách](../results/fig_cp4_du_vs_Z.png)

Vận tốc đo từ odometry là 1.499716 và 0.749670 m/s. Với τ chưa sửa, độ dịch S1/S2 gần 2, phù hợp mô hình v·Δτ. Sau sửa, các độ dịch chỉ còn 0.2335 và 0.4371 mm. Tỷ số của hai số sát 0 không còn là chỉ số tin cậy để kiểm quy luật vận tốc; nên nhìn độ dịch tuyệt đối còn lại.

RMS pixel trên từng cặp camera–LiDAR, dùng calib đã sửa:

| Đoạn | τ = 0 (px) | τ ước lượng (px) |
|---|---:|---:|
| S0 | 0.9123 | 0.9571 |
| S1 | 12.5076 | 0.9363 |
| S2 | 1.3553 | 0.9374 |
| S3 | 215.6631 | 1.2188 |

S0 không có chuyển động đáng kể nên RMS không nhất thiết giảm khi đổi τ; sự dao động nhỏ đến từ nhiễu pose và nội suy. S1 và S3 giảm rõ rệt. RMS khoảng 1 px ở bảng này và RMS khoảng 0,07 px của CP4 dùng các tập số đo và cách lấy trung bình khác nhau.

![Cost pixel theo độ lệch thời gian](../results/fig_cp5_cost.png)

## 4. Đo được và không đo được

1. **Vì sao chỉ xác định phép biến đổi tương đối?** Trong phép khớp hai cảm biến của lab, phép chiếu tĩnh phụ thuộc vào `T_C_L = inv(T_B_C) @ T_B_L`. Cùng đổi cả hai bằng một phép biến đổi cứng H ở bên trái thì `inv(H @ T_B_C) @ (H @ T_B_L)` vẫn bằng `T_C_L`. Vì vậy chỉ từ độ lệch giữa hai nguồn chưa thể quy trách nhiệm riêng cho từng gá lắp. Lab cố định `T_B_C` và chỉ tối ưu yaw, độ dịch y của `T_B_L`; muốn kiểm riêng từng gá cần thêm chuẩn đo độc lập hoặc ràng buộc khác.

2. **Vì sao độ nhạy với τ khác nhau?** Ở S0, thay thời điểm không làm robot đổi pose một cách có hệ thống, nên không có thông tin chuyển động để xác định τ. Đường `curves.S0` chỉ dao động từ 0.8625 tới 0.9903 px trên cùng 817 cặp hợp lệ xuyên suốt lưới; cực tiểu do nhiễu không phải phép đo τ. S2 chạy chậm nên đáy thoải; S1 nhanh hơn nên nhạy hơn; S3 quay nhanh làm hướng nhìn thay đổi mạnh nên đáy nhọn nhất. Ví dụ trực tiếp từ `curves.S0`–`curves.S3`:

| Đoạn | τ thử = 110 ms, RMS px | τ thử = 130 ms, RMS px | τ thử = 150 ms, RMS px |
|---|---:|---:|---:|
| S0 | 0.9192 | 0.9545 | 0.9251 |
| S1 | 2.3827 | 0.9363 | 2.4579 |
| S2 | 0.9496 | 0.9374 | 0.9766 |
| S3 | 32.6579 | 1.2188 | 32.7695 |

`estimate_tau` chọn cực tiểu tổng bình phương sai số `sum(rms²·n)` của S1–S3, rồi quét mịn ±3 ms với bước 0,25 ms. Đường `total` hiển thị RMS gộp có trọng số theo số cặp; S0 chỉ là đối chứng, không tham gia chọn τ. Hình cost ở mục 3 thể hiện rõ độ nhạy khác nhau này.

3. **Nếu chỉ có log đứng yên và khi hiệu chuẩn sau va chạm?** Với đủ cọc chung ở nhiều khoảng cách, log đứng yên cho phép ước lượng sai lệch hình học tương đối trong hai tham số của lab; nó không xác định được τ. Sau va chạm, cần ghi lại S0 với vật gần/xa để kiểm extrinsics, chạy thẳng ở ít nhất hai vận tốc để kiểm quan hệ v·Δτ và quay tại chỗ để làm phép đo thời gian nhạy hơn. Trên robot thật nên có cả hai chiều quay, nhiều góc nhìn, kiểm lại gá camera và LiDAR bằng chuẩn độc lập. Sửa hình học trước, sau đó sửa thời gian, rồi đo lại RMS tĩnh, dịch chuyển của vật cố định và độ thẳng tường sau deskew.

4. **Ảnh hưởng của calib lên τ:** `tau_initial_calib_ms` = 134.500 ms; `tau_ms` với calib đã sửa = 130.000 ms; `tau_delta_initial_minus_corrected_ms` = +4.500 ms. Sai extrinsics có thể được thuật toán tối ưu bù một phần bằng cách dịch thời gian, nên hai lỗi ảnh hưởng lẫn nhau. Chênh lệch trên log này là 4.500 ms, không phải một hằng số dùng cho log khác, và cũng khác độ trễ nhận ảnh 30 ms của B4. Cần sửa cả calib và thời gian theo đúng mô hình, thay vì chấp nhận calib cũ chỉ vì τ tìm được khá gần.

## 5. Bốn lỗi cài sẵn

Bộ test CP1–CP5 trước triển khai có 34 test thất bại. B1, B3 và B4 được ghi nhận trực tiếp ở lần chạy đó; B2 được chạy lại riêng sau khi đã có `make_T` và `rot_z`, trước khi sửa `chain`, để tách lỗi thứ tự nhân khỏi các TODO phụ thuộc.

| Lỗi | Triệu chứng test trước khi sửa | Nguyên nhân | Cách sửa và kiểm lại |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1`: nhận `[0.45, -0.3]`, cần `[0.1, 0.05]`; thông báo “normalize sai với ảnh 1280×720” | Đổi nhầm vị trí cx và cy trong K | Dùng cx = K[0,2], cy = K[1,2]; kiểm round trip pixel → 3D → pixel. Ảnh có cx = cy có thể che lỗi này. |
| B2 `frames.chain` | `test_chain_order_b2`: tịnh tiến nhận `(1, 2, 0)`, cần `(-1, 0, 0)`; thông báo “chain(A, B) phải bằng A @ B” | Nhân mỗi ma trận mới ở bên trái nên đảo thứ tự chuỗi | Tích luỹ `out = out @ T`; phép bên phải áp dụng trước. Test dùng xoay kết hợp tịnh tiến vì các phép không giao hoán. |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3`: nhận `(10, 1, -0.5)`, cần `(10, -1, -0.5)` | Sai dấu trục x optical khi đưa sang y body | Dùng x_B = z_C, y_B = −x_C, z_B = −y_C; ma trận sau sửa có định thức +1. |
| B4 `timing.camera_time` | `test_camera_time_b4`: nhận `[1.03, 2.03]`, cần `[1.0, 2.0]`; thông báo “ghép theo thời điểm đo, không theo lúc nhận” | Dùng `t_recv`, muộn hơn thời điểm đo 30 ms | Dùng `t_meas`; giữ dấu `t_point = scan_stamp − tau + t_rel` cho LiDAR. |

Cả bốn test lỗi và toàn bộ test của CP2, CP3, CP5 đều qua sau sửa. `inv_T` dùng trực tiếp `[Rᵀ, −Rᵀt]`, không gọi `np.linalg.inv`, `pinv` hay `solve`. Nội suy yaw dùng `np.unwrap`; truy vấn pose ngoài khoảng dữ liệu ném `ExtrapolationError`.

## 6. Đối chiếu dự đoán

Giữ nguyên sáu dự đoán đã ghi ở CP0:

| # | Kết luận | Đối chiếu bằng số đo |
|---|---|---|
| 1 | Phù hợp với kết quả | S0 đứng yên nhưng RMS hình học 9.8478 px; chỉ sửa extrinsics đã giảm còn 0.0728 px. |
| 2 | Phù hợp với kết quả | Dùng calib đã sửa nhưng τ = 0 vẫn có dịch S1 0.1953 m; sau sửa τ còn 0.000233 m. |
| 3 | Phù hợp, cần xét dấu từng thành phần | Fit có cả a = -12.2117 px và b = 35.2470 px·m. Thành phần tịnh tiến giảm theo 1/Z, nhưng tổng Δu âm tăng độ lớn với khoảng cách do triệt tiêu một phần ở cọc gần. |
| 4 | Phù hợp với kết quả | Giảm tốc độ gần một nửa làm độ dịch từ 0.1953 xuống 0.0982 m; tỷ số 1.9883. |
| 5 | Phù hợp với kết quả | Ở quanh cực tiểu, S3 đổi mạnh khi dịch τ ±20 ms, trong khi S0 gần phẳng và S2 chỉ thay đổi nhẹ; xem bảng cost mục 4. |
| 6 | Phù hợp trong mô hình mô phỏng | Sai số encoder 0.5771 m nhỏ hơn IMU 20.6182 m và giữ GNSS cuối 45.0 m. Không suy rộng kết luận này sang tình huống bánh xe trượt. |

## 7. Deskew

Từ `results/cp5_deskew.json`, trung vị RMS khoảng cách điểm tường tới đường thẳng khớp tốt nhất trên 32 vòng quét S3:

| Trước deskew (m) | Sau deskew (m) | Mức giảm |
|---:|---:|---:|
| 0.14116181 | 0.01674163 | 88.14% |

RMS sau sửa là 1.6742 cm, dưới ngưỡng 3 cm. Mỗi điểm được đưa qua LiDAR → body tại lúc đo → world → body tại đầu vòng quét thật t0. Nhờ vậy các điểm đo ở các thời điểm khác nhau cùng biểu diễn trong một hệ quy chiếu.

Deskew bù biến dạng do robot di chuyển trong một vòng quét. Nó vẫn phụ thuộc extrinsics, τ và pose đúng; không tự tìm hay sửa các đại lượng đó, không xoá nhiễu LiDAR và không bù chuyển động riêng của vật đang di chuyển.

![Tường trước và sau deskew ở S3](../results/fig_cp5_deskew.png)

## 8. Giới hạn

- Cọc và tường đứng yên, điểm LiDAR đã có nhãn, bán kính cọc đã biết và phát hiện camera có sẵn. Robot thật phải chịu lỗi detector, phân đoạn, che khuất, hình dạng vật và chuyển động riêng của vật; những lỗi đó có thể bị nhầm với lỗi calib hoặc thời gian.
- Camera dùng pinhole với distortion bằng 0; giả thiết mặt đất phẳng và trục quang ngang cho phép suy độ sâu từ chân cọc. Camera thật có méo thấu kính, rolling shutter, pitch/roll và mặt đất không phẳng, nên phải kiểm lại các giả thiết này.
- Odometry được coi là chuẩn, chỉ có nhiễu nhỏ. Encoder thật có thể trượt; bias IMU thay đổi theo nhiệt độ; GNSS có multipath và chất lượng thay đổi. Vì vậy thứ tự độ tin cậy ở thí nghiệm mất GNSS chỉ áp dụng cho mô hình này.
- Bài chỉ hiệu chỉnh yaw và dịch ngang của LiDAR, với một độ lệch thời gian hằng. Nó không thay thế hiệu chuẩn đủ sáu bậc tự do, kiểm drift đồng hồ, jitter truyền dữ liệu hoặc hiệu chuẩn nội tại camera.
- RMS CP4 nhỏ nhờ lấy trung bình theo cọc; không đồng nghĩa mọi khung đều sai dưới 0,1 px hay đã biết sai số so với extrinsics thật. θ, d và τ trên log riêng là các giá trị ước lượng từ số đo; không tra đáp án của bộ sinh hay fixture để ghi vào báo cáo.
- Điểm máy công khai không thay thế bộ test/log ẩn hoặc 30 điểm giảng viên chấm báo cáo và vấn đáp.

Kiểm tra tái lập trên Python 3.12.14, numpy 2.4.6:

```powershell
uv sync --locked
.\.venv\Scripts\python.exe run.py gen-data --mshv 2A202604075
.\.venv\Scripts\python.exe run.py preflight
.\.venv\Scripts\python.exe run.py all
.\.venv\Scripts\python.exe run.py test
.\.venv\Scripts\python.exe evaluate.py
.\.venv\Scripts\python.exe run.py submit-check
```

Lượt kiểm phần chính: **51 test qua; điểm D công khai 70/70**. Các JSON và bốn hình core do `run.py all` sinh; không chỉnh sửa tay. Mã được kiểm tra độc lập về chuỗi biến đổi, dấu timestamp, nội suy và lưới tìm kiếm. Cả ba phần thêm ST1–ST3 cũng đã hoàn thành, có kết quả dữ liệu thật và mô phỏng trong [STRETCH.md](STRETCH.md). Lượt kiểm gộp phần chính, hồ sơ stretch và test bổ sung đạt **74/74 test**.
