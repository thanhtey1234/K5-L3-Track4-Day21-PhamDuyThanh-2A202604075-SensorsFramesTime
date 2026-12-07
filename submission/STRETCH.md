# Bài làm thêm ST1–ST3 — Day 21

Họ tên: **Phạm Duy Thành**

MSHV: **2A202604075** — K5 L3, Track 4

Ba phần dưới đây đã được triển khai và chạy thực tế. Số liệu lấy từ `results/stretch_ST1.json`, `stretch_ST2.json`, `stretch_ST3.json`; không thay số bằng đáp án fixture hay tham số của bộ sinh. Phần chính CP0–CP6 vẫn có điểm D công khai 70/70. Điểm bonus do giảng viên đánh giá theo rubric, tối đa cộng 10 điểm và tổng điểm tối đa 100.

## ST1. nuScenes-mini: đưa LiDAR về thời điểm camera

**Dữ liệu:** nuScenes v1.0-mini, từ [trang tải chính thức](https://www.nuscenes.org/download) và [archive trên CDN chính thức](https://d36yt3mvayqw5m.cloudfront.net/public/v1.0/v1.0-mini.tgz). Lượt chạy này tải các byte đầu của archive bằng HTTP Range, trích xuất trọn 13 bảng JSON cùng 404 keyframe `LIDAR_TOP` và 404 ảnh `CAM_FRONT` (821 tệp, khoảng 386,7 MB sau giải nén). Các tệp cần cho bài đều nằm trước phần sweeps; không cần tải hết sweeps để đo 10 sample. Dữ liệu nằm trong `.cache/nuscenes/data/`, được Git bỏ qua. Không dùng log mô phỏng thay cho dữ liệu thật.

**Chọn mẫu:** sắp xếp 10 scene theo tên, lấy sample đầu mỗi scene. Quy tắc được ấn định trước khi đo, không chọn theo độ chênh pixel lớn/nhỏ. JSON lưu đầy đủ sample token, sensor token, tên tệp và timestamp để đối chiếu.

Với cùng một điểm LiDAR, chiếu hai lần:

1. Cách (a) coi body tại lúc LiDAR và lúc camera là cùng một pose, nên chỉ còn `inv(T_B_C) @ T_B_L`.
2. Cách (b) dùng chuỗi `inv(T_B_C) @ inv(T_W_B_camera) @ T_W_B_lidar @ T_B_L`, rồi nhân K và chia cho độ sâu để có pixel. Đây là cùng chuỗi hai thời điểm trong [mã devkit chính thức](https://github.com/nutonomy/nuscenes-devkit/blob/master/python-sdk/nuscenes/nuscenes.py#L837).

Giữ đúng **các chỉ số điểm chung** có độ sâu camera > 1 m và nằm trong ảnh ở cả hai cách. Mỗi sample lấy trung vị chuẩn Euclid của hiệu hai tọa độ pixel. Tốc độ xe tính bằng chuẩn độ dịch 3D của ego pose giữa các timestamp LiDAR lân cận, đổi microsecond sang second; các sample đầu scene dùng sai phân một phía vì chưa có mẫu trước.

| Scene | Tốc độ xe (m/s) | Camera − LiDAR (ms) | Điểm chung hợp lệ | Trung vị độ chênh (px) |
|---|---:|---:|---:|---:|
| scene-0061 | 9.135392 | -35.491 | 2871 | 12.722121 |
| scene-0103 | 8.736575 | -35.186 | 2774 | 9.781514 |
| scene-0553 | 0.000037 | -35.513 | 2315 | 0.010966 |
| scene-0655 | 7.404383 | -37.695 | 2663 | 10.123378 |
| scene-0757 | 5.153650 | -38.997 | 2966 | 9.194808 |
| scene-0796 | 12.684733 | -35.179 | 2852 | 14.400500 |
| scene-0916 | 4.031261 | -34.789 | 3549 | 17.926795 |
| scene-1077 | 6.575404 | -35.116 | 2568 | 22.973364 |
| scene-1094 | 0.142388 | -35.659 | 3538 | 0.126563 |
| scene-1100 | 0.000993 | -35.239 | 2809 | 0.023965 |

**Trung vị của 10 trung vị sample: 9.952446 px.** Đây là thống kê cho trọng số mỗi sample bằng nhau, không phải trung vị gộp mọi điểm. Các scene gần đứng yên có độ chênh rất nhỏ; khi xe di chuyển, bỏ qua thời điểm chụp có thể làm khác biệt hàng chục pixel. Quan hệ không chỉ phụ thuộc tốc độ tịnh tiến: tốc độ quay, độ sâu/phân bố điểm và chênh timestamp cũng ảnh hưởng. Vì thế không khớp hay khẳng định một đường tuyến tính phổ quát chỉ từ 10 mẫu.

![Độ chênh pixel theo tốc độ xe trên 10 sample](../results/stretch_ST1_speed.png)

![Cùng điểm LiDAR theo hai giả thiết ego pose trên ảnh thật](../results/stretch_ST1_projections.png)

**Giới hạn:** độ chênh giữa hai cách chiếu là mức ảnh hưởng của giả thiết ego pose, không phải sai số so với pixel chuẩn. Chưa bù chuyển động riêng của xe/người trong cảnh, chưa kiểm che khuất và chưa deskew từng điểm trong vòng LiDAR. Mã đọc trực tiếp JSON/quaternion wxyz và bản ghi LiDAR 5 float theo schema nuScenes; không cần thêm devkit vào môi trường chính. Hai hình có ảnh nuScenes là nội dung phái sinh; nguồn ảnh: nuScenes, [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/) theo giấy phép được đề lab nêu. Dữ liệu gốc không được commit.

## ST2. Tìm τ bằng cross-correlation, không dùng camera

Chỉ dùng LiDAR và yaw của odometry trên log MSHV `2A202604075`. Script không dùng quan sát camera hay đọc `cp5_time.json` để tìm τ; phép đối chiếu với CP5 được thực hiện sau khi ST2 chạy xong.

**Phương pháp:** trong mỗi vòng quét, fit pháp tuyến tường có mô hình quay đều trong vòng, tham chiếu tại `mean(t_rel)`. Góc pháp tuyến chỉ xác định modulo π nên unwrap góc nhân hai rồi chia lại. Từ hai vòng liên tiếp, lấy âm của hiệu góc chia khoảng thời gian để được yaw rate của robot. Với mỗi τ trên lưới −300…300 ms, bước 1 ms, tính yaw rate odometry bằng hiệu yaw nội suy ở đúng hai đầu khoảng sau khi trừ τ. Hai luồng vì vậy cùng dùng trung bình theo khoảng thời gian, tránh so một đạo hàm tức thời nhiễu với một phép trung bình vòng quét. Tập khoảng so sánh được giữ cố định trên toàn lưới độ trễ.

Kết quả trên 203 khoảng có dữ liệu hợp lệ:

| Đại lượng | Giá trị |
|---|---:|
| τ từ ST2, không camera (ms) | 129.000 |
| τ từ CP5, có camera và calib đã sửa (ms) | 130.000 |
| ST2 − CP5 (ms) | -1.000 |
| Pearson correlation lớn nhất | 0.999964330 |
| RMS chênh yaw rate tại τ tốt nhất (rad/s) | 0.004874775 |
| τ chỉ dùng vùng S3 và phần vào cua trước đó (ms) | 130.000 |

Quy ước dấu: `physical_time = scan_stamp + t_rel − tau`, nên τ dương nghĩa là timestamp LiDAR muộn. Độ lệch hai cách ước lượng 1.000 ms phù hợp với kết quả đã kiểm thử, nhưng không phải chứng minh sai số so với đồng hồ chuẩn bên ngoài.

**Vì sao cần chuyển động quay có thay đổi tốc độ góc?** Chạy thẳng không làm góc tường biến đổi. Quay với yaw rate hằng cho một chuỗi gần hằng; dịch chuỗi hằng không xác định được độ trễ. Trong phương pháp đạo hàm/cross-correlation này, thông tin nằm ở đoạn bắt đầu hoặc kết thúc quay, hoặc đoạn tốc độ góc thay đổi. Toàn log có đoạn vào cua nên đo được τ. Nếu chỉ cắt phần trong S3 quay đều thì không đủ, dù CP5 dùng vị trí pixel tuyệt đối vẫn rất nhạy ở S3.

| Cửa sổ trong đoạn, tránh biên trên toàn dải τ | Số khoảng | Độ lệch chuẩn yaw rate LiDAR (rad/s) | Kết quả τ |
|---|---:|---:|---|
| S0 | 39 | 0.001604 | Không xác định |
| S1 | 44 | 0.001111 | Không xác định |
| S2 | 44 | 0.000665 | Không xác định |
| S3 | 26 | 0.002786 | Không xác định |

Điều kiện nhận dạng trong script là ít nhất 5 khoảng và độ lệch chuẩn cả hai chuỗi lớn hơn 0,01 rad/s. Đây là ngưỡng kinh nghiệm để tránh nhận nhiễu làm tín hiệu, không phải kiểm định thống kê hay khoảng tin cậy. Mã trả `tau_s = null` ở các cửa sổ không đủ thông tin thay vì báo một cực đại ngẫu nhiên.

![Cross-correlation và các cửa sổ không quan sát được độ trễ](../results/stretch_ST2_xcorr.png)

Giới hạn: fit tường giả thiết quay đều trong một vòng quét và bỏ qua dịch chuyển theo pháp tuyến tường; log này chuyển động thẳng song song tường trước khi quay. Đoạn chuyển tiếp có gia tốc góc làm mô hình xấp xỉ. Chỉ một vài chuyển tiếp ràng buộc thời gian; bước lưới 1 ms không tương đương độ tin cậy 1 ms.

## ST3. RMS nhỏ chưa xác nhận hiệu chuẩn camera đúng

**Thiết kế:** 30 lần Monte Carlo ghép cặp, seed gốc 20261207 đã chọn trước khi mô phỏng; không đổi seed để có kết quả mong muốn. Mỗi cách chụp có 18 tư thế bàn cờ 9×6 góc, cạnh ô 0,03 m. Ảnh 1280×720, f_x thật = 900 px, f_y thật = 880 px và distortion Brown–Conrady đã khai báo trong JSON. Mỗi cặp giữ nguyên kích thước bàn cờ, phép quay, khoảng cách theo z và từng mẫu nhiễu Gaussian σ = 0.25 px trên mỗi tọa độ; chỉ dịch bàn cờ theo x/y để tạo độ phủ khác nhau. Mỗi lần dùng nhiễu và tư thế độc lập với lần khác.

Gọi `cv2.calibrateCamera` để đồng thời fit fx, fy, cx, cy, năm hệ số distortion và pose từng bàn cờ, không khởi tạo bằng K thật. API và định nghĩa RMS theo [OpenCV](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html); thí nghiệm dùng OpenCV 5.1.0 và numpy 2.4.6. RMS là `sqrt(mean(du² + dv²))` theo góc bàn cờ. Sai số f là trung bình của `abs(fx_hat−fx)` và `abs(fy_hat−fy)`.

| Chỉ số trên 30 lần | Chỉ vùng giữa | Phủ toàn ảnh |
|---|---:|---:|
| RMS huấn luyện trung bình (px) | 0.341685 | 0.341801 |
| Sai số tuyệt đối f trung bình (px) | 6.410189 | 7.177359 |
| Sai số tuyệt đối f trung bình (%) | 0.720085 | 0.806316 |
| Diện tích bao lồi góc bàn cờ / ảnh, trung bình (%) | 2.977768 | 61.622615 |
| Sai số tuyệt đối f, trung vị (px) | 6.276428 | 5.646527 |
| RMS ngoại suy ở pose biết trước, trung vị (px) | 24774.438566 | 9.865748 |

Hai cách có RMS huấn luyện gần như nhau, khoảng 0,342 px, nhưng sai số f vẫn nhiều pixel. Phủ toàn ảnh có sai số f thấp hơn trong **15/30 lần**; trung vị thấp hơn nhưng trung bình cao hơn. Chênh sai số f ghép cặp (giữa − toàn ảnh) có trung bình -0.767170 px, p05 = -8.928821 px, p95 = +6.068572 px. Vì vậy thí nghiệm này **không chứng minh một lợi thế tiêu cự nhất quán** của chụp phủ ảnh. Nó chứng minh phải kiểm trực tiếp tham số và vùng sử dụng, không chọn calibration chỉ theo một RMS huấn luyện.

Chỉ chụp giữa ảnh còn làm các hệ số méo xuyên tâm bậc cao rất kém ràng buộc. Khi chiếu lên một bộ bàn cờ độc lập phủ toàn ảnh, một số nghiệm trung tâm cho sai lệch rất lớn ngoài miền đã quan sát. Con số RMS ngoại suy rất lớn trong bảng là kết quả thực, không bỏ các lần bất lợi hay cắt chúng khỏi hình. Đây là chẩn đoán ở **pose mô phỏng biết trước, ảnh góc không nhiễu, không fit lại pose**; do đó khác RMS huấn luyện và không phải sai số vận hành thực tế của một hệ ước lượng pose. Giá trị này còn bao gồm sai lệch principal point, không thể quy toàn bộ cho tiêu cự.

![Tất cả 30 cặp kết quả: RMS, sai số tiêu cự và ngoại suy](../results/stretch_ST3.png)

Hình dùng từng điểm và đường nối các lần ghép cặp, không chỉ trình bày trung bình; trục ngoại suy dùng symlog và có ghi rõ. Giới hạn: mô hình lens đúng, góc bàn cờ luôn được phát hiện, nhiễu độc lập, không blur hay rolling shutter. Cùng kích thước/khoảng cách bàn cờ không bảo đảm diện tích ảnh chiếu giống nhau vì perspective/distortion ở rìa ảnh. Khi dùng camera thật, cần nhiều tư thế/độ sâu, độ phủ rộng, kiểm tham số méo hợp lý và một tập kiểm độc lập.

## Chạy lại và kiểm thử

Môi trường phụ dùng các phiên bản ghim trong `stretch/requirements.txt`; không đổi `pyproject.toml`, lock hay môi trường chính:

```powershell
uv venv --python 3.12 .venv-stretch
uv pip install --python .venv-stretch/Scripts/python.exe -r stretch/requirements.txt

.\.venv-stretch\Scripts\python.exe stretch/nuscenes_project.py --dataroot .cache/nuscenes/data --version v1.0-mini --samples 10 --out-dir results
.\.venv\Scripts\python.exe stretch/xcorr_offset.py --log data/my_log --out-dir results
.\.venv-stretch\Scripts\python.exe stretch/calib_coverage.py --trials 30 --seed 20261207 --out-dir results

.\.venv-stretch\Scripts\python.exe -m pytest -q -p no:cacheprovider -o addopts='' tests stretch/tests
.\.venv\Scripts\python.exe evaluate.py
.\.venv\Scripts\python.exe run.py submit-check
```

Để tái lập ST1 ở máy khác, tải v1.0-mini từ nguồn chính thức rồi giải nén vào `--dataroot`. Thư mục đó phải chứa `v1.0-mini/*.json`, `samples/LIDAR_TOP/*.bin` và `samples/CAM_FRONT/*.jpg`. Có thể bỏ các kênh khác và sweeps; file metadata vẫn chứa pose của các timestamp dùng tính vận tốc. Nếu thiếu dữ liệu, ST1 báo lỗi cụ thể và không tạo số đo giả. Các phần stretch tự sinh JSON/hình bằng script tương ứng, theo ngoại lệ minh chứng stretch trong `docs/STRETCH.md`; các kết quả core vẫn sinh duy nhất bằng `run.py all`.

Lượt kiểm gộp cuối: **74 test đạt**, gồm 51 test phần chính, 3 test định dạng minh chứng stretch và 20 test bổ sung (11 ST1, 4 ST2, 5 ST3). Test bổ sung nằm trong `stretch/tests/` được phép sửa; không sửa bộ test bị khóa. ST1 có test hình học giải tích và tích hợp IO mô phỏng trong thư mục tạm; chỉ kết quả chạy dữ liệu thật mới vào `results/`. ST2 kiểm được độ trễ dương/âm và tính không nhận dạng ở rate hằng. ST3 kiểm thu hồi K không nhiễu, thiết kế ghép cặp, độ phủ và phép ngoại suy. Review độc lập không phát hiện vấn đề trọng yếu trong mã hoặc số liệu của ba phần.

Các tệp minh chứng bổ sung: 3 JSON và 4 PNG. Việc hoàn thành phần thêm không tự động bảo đảm bonus hay điểm chính thức; việc chấm vẫn theo rubric và vấn đáp. Khai báo AI đầy đủ nằm trong [REFLECTION.md](REFLECTION.md).
