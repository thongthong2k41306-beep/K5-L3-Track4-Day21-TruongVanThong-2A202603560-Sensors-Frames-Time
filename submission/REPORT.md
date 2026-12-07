# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Tôi dự đoán phép biến đổi ngoại tại giữa LiDAR và camera bị sai. Sai góc xoay hoặc sai vị trí tương đối đều có thể làm điểm LiDAR chiếu lệch dù robot đứng yên. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Tôi dự đoán timestamp của LiDAR và camera bị lệch. Robot đã di chuyển giữa hai thời điểm đo, khiến điểm chiếu lệch thêm theo hướng chạy khi ghép hai mẫu như thể chúng được ghi cùng lúc. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Tôi dự đoán độ lệch trên ảnh do sai tịnh tiến ngang giảm xấp xỉ theo `1/Z`, với `Z` là độ sâu của cọc. Với các cọc có góc nhìn tương tự, độ lệch do sai góc xoay ít phụ thuộc vào độ sâu. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Tôi dự đoán độ lệch do sai thời gian tăng gần tuyến tính theo tốc độ khi robot chạy thẳng, theo `\|Δx\| ≈ \|vτ\|`. Với cùng độ lệch thời gian, độ dịch ở S1 khoảng gấp đôi S2. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | Tôi dự đoán S3 cho thấy độ lệch thời gian rõ nhất. Khi robot quay ở 90°/s, một thay đổi nhỏ của độ lệch thời gian làm góc nhìn thay đổi rõ rệt. Ở S0, robot đứng yên nên phép chiếu gần như không đổi khi thay đổi độ lệch thời gian. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Tôi dự đoán encoder đáng tin nhất trong 30 giây mất GNSS nếu bánh xe ít trượt. Sai lệch gia tốc của IMU tích lũy qua hai lần tích phân, còn giữ mẫu GNSS cuối khiến sai số tăng khi robot đi xa vị trí đó. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 30,004 | 8,341 s (0,0665 s) và 16,574 s (0,0668 s) | — |
| LiDAR | 9,999 | Không phát hiện | 87,976 |
| odom | 100,000 | Không phát hiện | 9,864 |
| GNSS | 10,000 | 11,950 s (3,100 s) | 2052,420 |

Sai số vị trí sau 30 s mất GNSS (m): IMU 30,000, encoder 0,552, giữ mẫu GNSS cuối 45,000. Encoder có sai số nhỏ nhất trên log này.

Với sai lệch gia tốc gần như không đổi (b), tích phân lần đầu tạo sai số vận tốc (bt). Tích phân lần hai tạo sai số vị trí `½bt²`, nên khi thời gian gấp đôi, sai số vị trí do thành phần này tăng gấp bốn.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch ngang từ −22,83 đến −16,82 px | Ngoại tại LiDAR–camera sai cả góc xoay và tịnh tiến ngang. | Trên S0, khớp `du = a + b/Z`. Thành phần gần như không đổi là `a = −15,66 px`, thành phần phụ thuộc độ sâu có `b = −41,12 px·m`. | Hiệu chỉnh θ = −1,123°, d = −4,220 cm. RMS tái chiếu giảm từ 19,067 xuống 0,058 px. | Xoay phần quay quanh trục z của đế robot và cộng d vào tọa độ y của phần tịnh tiến. | Sửa `T_B_L` trong `results/calib_corrected.json` theo quy ước giữ `T_B_C` cố định. |
| Khi chạy: lệch dọc trục x 0,210 m ở S1 và 0,107 m ở S2 khi dùng τ = 0 | Timestamp đầu vòng quét LiDAR bị trễ. Đưa điểm về hệ thế giới bằng pose sai thời điểm làm vị trí cọc bị dịch theo hướng robot chạy. | So với S0, độ dịch S1/S2 xấp xỉ 1,96, gần tỷ lệ tốc độ 2:1. Quét τ để tìm RMS tái chiếu nhỏ nhất trên S1–S3. | τ = 139,5 ms. Độ dịch còn lại ở S1/S2 là 0,0008 m và 0,0023 m. | Tính `t_point = scan_stamp − τ + t_rel` rồi nội suy pose tại thời điểm từng điểm LiDAR và thời điểm camera đo. | Ghép dữ liệu LiDAR–camera trong `starter/timing.py`. |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? Phép chiếu chỉ phụ thuộc vào tích `inv(T_B_C) @ T_B_L`. Nếu cùng nhân hai ma trận ngoại tại ở bên trái với một phép biến đổi cứng, phép biến đổi chung triệt tiêu trong tích và phép chiếu giữ nguyên. Cần thêm phép đo độc lập so với đế robot mới tách được sai lệch của từng cảm biến.
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Trong `results/cp5_time.json`, `curves.S0` chỉ dao động khoảng 0,847–0,939 px vì pose gần như cố định. `curves.S1` nhạy hơn `curves.S2` do S1 chạy nhanh gấp đôi. S2 chạy chậm nên độ dịch do sai τ nhỏ và đáy thoải. `curves.S3` có đáy nhọn vì khi robot quay ở 90°/s, sai τ làm thay đổi nhanh góc chiếu. Xem `results/fig_cp5_cost.png`.
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Muốn hiệu chuẩn lại sau va chạm thì log cần có những đoạn chuyển động nào? Dùng đoạn đứng yên với các cọc ở nhiều độ sâu để ước lượng hiệu chỉnh ngoại tại LiDAR–camera theo mô hình của lab. Độ trễ τ không xác định được từ đoạn này vì các pose gần như giống nhau. Sau va chạm, nên thu cả đoạn đứng yên, đoạn chạy thẳng ở ít nhất hai tốc độ để kiểm tra quan hệ độ dịch theo vận tốc, và đoạn quay để ước lượng τ rõ hơn.
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 155,5 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là 16,0 ms. Khi robot chuyển động, thay đổi τ làm thay đổi pose dùng để chiếu điểm và có thể bù một phần sai lệch ngoại tại. Vì vậy cần hiệu chỉnh ngoại tại từ S0 trước khi ước lượng τ từ các đoạn chuyển động.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1` báo “normalize sai với ảnh 1280×720”. Pixel (720, 400) cho (0,45; −0,30), trong khi giá trị mong đợi là (0,10; 0,05). | Công thức chuẩn hóa lấy nhầm `cy` cho trục ngang và `cx` cho trục dọc. Với ảnh vuông có tâm chiếu ở giữa, `cx = cy` nên việc tráo hai giá trị cho cùng kết quả. | Trừ `K[0, 2]` khỏi `u` trước khi chia cho `fx`, và trừ `K[1, 2]` khỏi `v` trước khi chia cho `fy`. |
| B2 `frames.chain` | `test_chain_order_b2` báo `chain(A, B)` phải bằng `A @ B`. Cột tịnh tiến nhận được là (1; 2; 0), trong khi kết quả mong đợi xấp xỉ (−1; 0; 0). | Vòng lặp nhân ma trận mới vào bên trái, khiến `chain(A, B)` trả `B @ A`. | Dùng `out = out @ T` để giữ thứ tự đối số. Khi áp dụng lên một điểm, phép biến đổi bên phải được thực hiện trước. |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3` nhận điểm body (10; 1; −0,5) thay vì (10; −1; −0,5) từ điểm camera (1; 0,5; 10). | Trục x của camera hướng sang phải, ngược chiều trục y của đế robot hướng sang trái. Ma trận cũ thiếu dấu âm ở thành phần đó. | Đổi phần tử hàng 2, cột 1 từ `+1` thành `−1`, cho ánh xạ `(x_B, y_B, z_B) = (z_C, −x_C, −y_C)`. |
| B4 `timing.camera_time` | `test_camera_time_b4` báo phải ghép theo thời điểm đo. Hàm trả [1,03; 2,03] s thay vì [1,00; 2,00] s. | Hàm lấy `t_recv`, tức thời điểm nhận ảnh sau độ trễ truyền dữ liệu. | Trả `cam["t_meas"]`, tức thời điểm giữa lúc phơi sáng. |

## 6. Đối chiếu dự đoán

1. **Đúng.** Ở S0, hiệu chỉnh ngoại tại giảm RMS từ 19,067 xuống 0,058 px (`results/cp4_extrinsics.json`).
2. **Đúng.** Ở S1, khi đặt τ = 0, tâm cọc trong hệ thế giới dịch +0,210 m so với S0. Khi dùng τ = 139,5 ms, độ dịch còn khoảng +0,0008 m (`results/cp5_time.json`).
3. **Đúng.** Mô hình khớp trên S0 cho thành phần gần như không đổi −15,66 px và thành phần tịnh tiến −41,12/Z px. Độ lệch ngang đo được giảm về độ lớn từ 22,83 px ở độ sâu 5,72 m xuống 16,82 px ở 34,68 m (`results/cp4_extrinsics.json`).
4. **Đúng.** S1 và S2 chạy khoảng 1,501 và 0,750 m/s. Khi đặt τ = 0, tỷ lệ độ dịch là 0,210/0,107 ≈ 1,96 (`results/cp5_time.json`).
5. **Đúng.** Trên lưới quét τ, RMS ở S0 chỉ dao động từ 0,847 đến 0,939 px và ở S2 từ 1,064 đến 1,854 px. Đường S3 tăng từ khoảng 1,403 px ở đáy đến hơn 300 px trên cùng lưới, thể hiện độ nhạy cao khi quay (`results/cp5_time.json` và `results/fig_cp5_cost.png`).
6. **Đúng trên log này.** Sau 30 giây mất GNSS, sai số encoder là 0,552 m, so với 30,000 m của IMU và 45,000 m khi giữ mẫu GNSS cuối (`results/cp1_sensors.json`).

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0,1400 / 0,0166 m (trung vị trên 32 vòng quét S3, `results/cp5_deskew.json`).

Deskew bù chuyển động trong một vòng quét bằng cách đưa mỗi điểm về pose của robot tại đầu vòng. Độ lệch timestamp giữa LiDAR và camera và sai số ngoại tại cần được hiệu chỉnh riêng vì deskew sử dụng các giá trị đó làm đầu vào.

## 8. Giới hạn

Log mô phỏng này khác robot thật ở những điểm nào, và các khác biệt đó ảnh hưởng thế nào tới kết luận của bạn? Trong lab, điểm LiDAR đã có nhãn cọc, cọc có bán kính đã biết, và sai ngoại tại được mô hình hóa bằng một góc xoay cùng một độ dời ngang. Ngoài thực tế, che khuất và ghép nhầm cọc có thể làm sai ước lượng, còn va chạm có thể làm đổi cả góc nghiêng và các thành phần tịnh tiến khác. Độ trễ cũng có thể dao động theo tải truyền dữ liệu, làm mô hình một τ cố định kém chính xác. Kết quả encoder trong bài phụ thuộc mức trượt bánh, còn độ thẳng sau deskew phụ thuộc chất lượng pose odom. Các số đo ở trên mô tả log này.
