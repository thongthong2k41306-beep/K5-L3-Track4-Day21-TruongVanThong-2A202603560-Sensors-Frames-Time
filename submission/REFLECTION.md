# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| ChatGPT (Codex) | Gợi ý và điền sáu dự đoán CP0. Triển khai bốn hàm CP1, chạy kiểm tra và điền số đo từ `results/cp1_sensors.json`. | Chạy tự kiểm tra CP1 cho kết quả 6/6 test đạt. Các dự đoán còn lại sẽ được đối chiếu với số đo ở các checkpoint sau. |
| ChatGPT (Codex) | Triển khai các phép chiếu CP2, sửa lỗi B1 trong `camera.normalize` và ghi kết quả kiểm tra vào báo cáo. | Sau khi sửa B1, `check CP2` cho kết quả 8/8 test đạt. |
| ChatGPT (Codex) | Triển khai các phép biến đổi CP3, chạy test để ghi lại lỗi B2 và B3 trước khi sửa, rồi cập nhật báo cáo. | Hai test B2 và B3 tái hiện lỗi trước khi sửa. Sau khi sửa, `check CP3` cho kết quả 8/8 test đạt. |
| ChatGPT (Codex) | Triển khai ghép tâm cọc, phân loại sai lệch và quét lưới hiệu chuẩn CP4. Điền số đo từ `results/cp4_extrinsics.json`. | `check CP4` đạt 5/5 test. Trên log cá nhân, RMS sau hiệu chỉnh là 0,058 px. |
| ChatGPT (Codex) | Triển khai nội suy pose, quét độ trễ và deskew CP5. Ghi nhận và sửa lỗi B4, rồi điền số đo từ các đầu ra CP5. | Test B4 tái hiện lỗi lấy thời điểm nhận ảnh. Sau khi sửa, `check CP5` đạt 7/7 test và RMS tường sau deskew là 0,0166 m trên log cá nhân. |
| ChatGPT (Codex) | Tổng hợp kết quả CP6 và chạy chấm thử, kiểm tra hồ sơ. | Đối chiếu từng dự đoán với JSON sinh từ log cá nhân. |

Một kết quả kiểm chứng trên log là quan hệ giữa tốc độ và độ dịch khi dùng τ = 0. Lấy `dx_S1_m` và `dx_S2_m` trong `world_shift_tau0` của `results/cp5_time.json` để tính tỷ lệ 1,96, gần tỷ lệ tốc độ 2:1 từ odom.

## Việc tốn nhiều thời gian nhất

Phần có nhiều bước cần kiểm tra nhất là CP5. Cần kiểm tra dấu khi trừ τ khỏi `scan_stamp`, nội suy pose ở hai thời điểm, rồi dùng cả đường cost và độ dịch S1/S2 để xác nhận kết quả.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Tôi sẽ kiểm tra driver dùng thời điểm đo hay thời điểm nhận cho timestamp. Tôi sẽ ghi log đoạn đứng yên, chạy thẳng và quay để xem lỗi còn lại khi đứng yên hay tăng theo tốc độ.
