# Tự đánh giá (Reflection)

Họ tên: **Phạm Duy Thành**

MSHV: **2A202604075**

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách phát hiện |
|---|---|---|
| Codex (OpenAI), gồm các tác vụ ST1/ST2/ST3 và review độc lập | Đọc yêu cầu; lập dự đoán có khai báo; triển khai 21 TODO, sửa B1–B4 và cả ba stretch; tạo môi trường; tải dữ liệu thật từ nguồn chính thức; chạy test/thí nghiệm; soạn báo cáo từ JSON; review chuỗi biến đổi và xử lý thời gian | Ở ST3, cách thử ban đầu dùng `solvePnP` để fit lại pose trên bộ kiểm bị mất ổn định với distortion cực lớn của nghiệm chỉ chụp trung tâm. Kiểm mô phỏng phát hiện điều đó; phương pháp cuối dùng chiếu thuận ở pose mô phỏng biết trước và ghi rõ đây là chẩn đoán ngoại suy. Không loại trial bất lợi, không đổi seed để ép kết luận. B1–B4 là lỗi do đề cài, không phải lỗi AI tạo ra. |

Trong phiên hoàn thiện này, mã và nội dung báo cáo được Codex soạn với yêu cầu của học viên; các lệnh kiểm chứng cũng do Codex chạy trong workspace. Sáu dự đoán có AI hỗ trợ được ghi và commit ở CP0 trước khi triển khai, rồi giữ nguyên để đối chiếu. Không khẳng định học viên đã tự viết hoặc tự thực hiện thủ công các bước này. Trước khi nộp và vấn đáp, học viên cần đọc mã, tự chạy lại các kiểm tra và giải thích được kết quả.

Một kết quả đã được kiểm chứng bằng thực thi là hiệu quả sửa thời gian: khi τ = 0, cọc dịch 0.195317 m ở S1 và 0.098233 m ở S2, tỷ số 1.988312, gần tỷ số vận tốc 2. Sau áp dụng τ = 130.000 ms, độ dịch còn 0.000233 và 0.000437 m. Có thể tự kiểm lại bằng `run.py all`, mở `results/cp5_time.json`, so `world_shift_tau0` với `world_shift_tau_est` và xem `fig_cp5_cost.png`. Cách kiểm này đối chiếu cả quy luật vật lý và số đo còn lại, không dựa vào đáp án fixture.

Kiểm chứng thứ hai: `test_chain_order_b2` đã được chạy sau khi có `make_T` và `rot_z` nhưng trước sửa `chain`; nhận tịnh tiến `(1, 2, 0)` thay vì `(-1, 0, 0)`. Sau đổi thứ tự tích luỹ, test đó và toàn bộ CP3 đều qua. Một test chỉ dùng hai phép tịnh tiến sẽ khó phát hiện lỗi vì chúng giao hoán.

Kiểm chứng độc lập ở phần thêm: ST2 chỉ dùng LiDAR và odometry cho τ = 129 ms, sau đó mới so với CP5 có camera cho 130 ms. Lấy riêng cửa sổ quay đều không đo được độ trễ bằng cross-correlation yaw rate; cần chuyển tiếp tốc độ góc. ST3 giữ nguyên 30 cặp seed/nhiễu và báo cáo trung thực rằng phủ toàn ảnh chỉ cho sai số f thấp hơn trong 15/30 lần. Review đã tính lại các tổng hợp từ từng trial và kiểm chuỗi biến đổi ST1 bằng ma trận thuần nhất độc lập.

## Việc tốn nhiều thời gian nhất

Phần cần rà soát kỹ nhất là CP5: một tâm cọc phải đi từ LiDAR tại t_point qua world rồi về body tại t_cam; transpose sai ma trận xoay hoặc nhầm dấu τ vẫn có thể tạo hình có vẻ hợp lý. Cách xử lý là bám từng hệ trong chuỗi, kiểm nội suy qua ±π và lỗi ngoại suy, sau đó đối chiếu chuyển động thẳng với chuyển động quay. Phần báo cáo cũng phải phân biệt fit gần đúng trên hình CP4 với calib đã tinh chỉnh, và RMS tâm trung bình với RMS của từng cặp ảnh.

Đây là mô tả công việc của lượt hoàn thiện có AI hỗ trợ, không phải nhật ký đo thời gian thao tác thủ công của học viên.

## Một điều sẽ kiểm tra ngay khi làm với robot thật

Kiểm timestamp có biểu diễn thời điểm đo hay chỉ lúc driver nhận dữ liệu, cùng quy ước trục và độ chắc của gá lắp. Sau va chạm, ghi đoạn đứng yên có vật gần/xa để kiểm hình học, rồi chạy ở hai vận tốc và quay để kiểm τ; sau cùng đo lại độ thẳng tường sau deskew. Cần kiểm thêm độ tin cậy odometry, rolling shutter và vật chuyển động trước khi quy mọi độ lệch cho calibration.

Các điểm cần tự giải thích khi vấn đáp: tại sao nghịch đảo cứng dùng Rᵀ; tại sao nhân chuỗi từ phải sang trái; ý nghĩa của a và b/Z; vì sao timestamp LiDAR phải trừ τ; vì sao S0 không đo được τ; và vì sao deskew không sửa được chuyển động riêng của vật.

Phần stretch cần phân biệt độ chênh hai cách chiếu với sai số chuẩn ở ST1; phân biệt quay đều với chuyển tiếp yaw rate ở ST2; và phân biệt RMS huấn luyện, sai số tham số và chẩn đoán ngoại suy ở ST3. Chi tiết, dữ liệu, hình và lệnh chạy lại nằm trong `STRETCH.md`.
