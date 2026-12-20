# 09 · Vấn đề và thứ tự xử lý

**Quyết định sau giai đoạn 1** — có thể viết kiến trúc, mô hình, phương pháp và phần kiểm tra chức năng. Chưa khóa kết quả định lượng. Không phát hiện lỗi P0 diện rộng như chạy hai mô hình cản hoặc đảo toàn bộ trục. Có một bất nhất P0 đối với kết luận độ chính xác độ sâu tuyệt đối. Phân hạng theo tác động đến phép đo, không theo công sức sửa.

| Mức | Bằng chứng và tác động | Điều kiện đóng đề xuất |
|---|---|---|
| P0 theo bài sâu | [04](04_SENSOR_EKF_AUDIT.md) có ba gradient 9810, 10042,01 và 9800 Pa/m cho vật lý, sinh áp và đổi ngược. Sai lệch tỷ lệ có thể vượt dải ±5 cm ở 3 m. Không đủ căn cứ gán mọi lỗi cho PID | Giữ baseline, đo tĩnh dốc và intercept. Thống nhất mô hình tham chiếu hoặc công bố riêng sai số từng tầng trước khi xét độ chính xác tuyệt đối |
| P0 nếu phân loại sai dữ liệu | [08](08_EXISTING_TEST_RESULTS.md) control-check dùng GPS, dvl_check chạy 19 và 2. Dùng hai tập này để tuyên bố Position Hold không GPS sẽ sai đối tượng | Tách nhãn profile bằng PARAM_VALUE, MODE, cờ EKF và dữ liệu GT. Đây là điều kiện loại dữ liệu, không phải lỗi firmware |
| P1 đã tái hiện | G/test/check_thrusters.py:81–90,217–223. Khi timeout SIGINT 75 s ở domain 89, rclpy đã mất context, publish zero ném RCLError trước khi dừng nhóm launch tách riêng. Nhóm 11213 còn sống | Đã dừng đúng nhóm kiểm toán và kiểm tra host sạch. Lượt domain 88 không ngắt đạt. Giai đoạn sau bảo đảm cleanup dù publish thất bại và thử ngắt giữa xung |
| P1 đo thời gian | dvl_check.py:85–94 pha dùng wall time. J không lockstep, đã thấy cảnh báo trùng/mất frame khi khởi động. Một pha 14 s wall không cố định số giây sim | Chốt cửa sổ theo sim, báo RTF, gap, jitter, mẫu bị loại. Đo watchdog riêng theo wall |
| P1 ước lượng | Adapter gán confidence 100, không mang covariance sang EKF, delay cố định dựa trên thời điểm nhận. Vận tốc tốt sau khóa lại không sửa vị trí tích lũy | Thử lệch stamp, dropout và innovation. So cờ EKF với lock, ghi rõ thời điểm dừng giữ ngang |
| P1 điều khiển | [05](05_CONTROL_ALGORITHMS.md) FS_EKF_ACTION=0, fallback ngang khi position_ok mất, chuẩn hóa mixer không phản ánh đầy đủ qua cờ limit | Xác minh thực tế khi mất khóa, áp suất lỗi, bão hòa phối hợp và phục hồi. Không tự đổi tham số an toàn |
| P1 tái lập | Không truy xuất HEAD gốc, có diff ArduSub, EEPROM lưu riêng và build cũ. Thiếu manifest liên kết log với world và patch | Gắn SHA, defaults, tham số đọc lại, lệnh launch, mã bài thử và định danh phiên trước mọi lần đo |
| P1 tích hợp | Bridge trực tiếp giữ lệnh. Gate chỉ ở core, nhiều GCS có thể gửi đồng thời. TF động camera chưa thấy ở launch | Kiểm một writer, dừng cưỡng bức, thu hồi quyền và chiếu bia theo tilt trước khi dùng định lượng |
| P2 hình học | [03](03_THRUSTER_AUDIT.md) N/Y=−0,005 m tại O. Thuận/nghịch khác nhau làm roll/pitch sinh heave. Hộp collision cao 50,23 mm | Đo ghép hai dấu và khoảng hở. Chưa có bằng chứng để dời motor |
| P2 mô hình | Khối lượng, quán tính, CG/CB, added mass, damping, K, ánh xạ tuyến tính, đáp ứng ESC chưa nhận dạng. Áp suất và từ kế dùng trạng thái mô phỏng. Chưa có nhiễu lắp thật | Lập bảng bất định. Không gọi bộ tham số là kết quả đo BlueROV2 thật |
| P2 môi trường | [06](06_ENVIRONMENT_AUDIT.md) chưa đo kích thước chìm, dòng đều, proxy cọc, hệ số NTU, phản xạ, speckle, vị trí đèn và gain giả định | Chỉ tuyên bố mô phỏng kịch bản, cần khảo sát và hiệu chuẩn độc lập để ngoại suy |
| P3 tài liệu và công cụ | external/README.md:436 nói chưa có đèn, mode_althold.cpp:122 chú thích 5 cm khác cấu hình −10 cm, mode_stabilize.cpp:9–10 return lặp. IDE có đường dẫn cá nhân, XML gz:type khó đọc bằng parser chuẩn | Cập nhật mô tả đúng phiên bản và cách đọc world sau khi được duyệt |

## Thứ tự đề nghị

1. Đóng băng bằng chứng và phân profile. Lưu phiên bản trước mọi sửa đổi. Bảo đảm ngắt bài thử không để lại lệnh hay tiến trình.
2. Tách chuẩn áp suất khỏi PID. Giữ kết quả gốc và đo lại cùng mốc. Không điều chỉnh hệ số để khớp đồ thị.
3. Kiểm đồng hồ, quyền phát, drop và bão hòa. Đo ghép ngang/yaw từ hình học hiện tại.
4. Chạy các vòng riêng rồi tích hợp Cầu Mới. Chốt phạm vi tuyên bố theo kết quả, sau đó xử lý P3.

Không thay PID, EKF, firmware, SDF, Xacro, cảm biến hay mã nguồn trong kiểm toán. Chưa có chứng cứ sẵn sàng chạy ROV thật.
