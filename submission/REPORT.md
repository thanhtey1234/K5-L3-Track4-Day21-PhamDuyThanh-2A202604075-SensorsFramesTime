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

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | _(điền)_ | _(điền)_ | — |
| LiDAR | _(điền)_ | _(điền)_ | _(điền)_ |
| odom | _(điền)_ | _(điền)_ | _(điền)_ |
| GNSS | _(điền)_ | _(điền)_ | _(điền)_ |

Sai số vị trí sau 30 s mất GNSS (m): IMU _(điền)_, encoder _(điền)_, giữ mẫu GNSS cuối _(điền)_.

Vì sao sai số vị trí của IMU tăng theo t²: _(điền)_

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
