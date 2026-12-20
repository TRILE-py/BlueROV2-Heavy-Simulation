## Các tình huống bổ sung
### Vách, tốc độ và hướng dòng
Raw từ 2 m và 1,5 m cho khoảng cách nhỏ nhất 0,949 và 0,957 m. Dòng đẩy về vách 0,10 và 0,30 m/s cho 0,946 và 0,960 m. Dòng ngược 0,30 m/s cho 0,953 m và dòng ngang 0,10 m/s cho 0,941 m. Các pha đều giữ lệnh tiến 450. Chưa đủ lần lặp để xếp hạng độ bền vững.
### Xâm nhập và mất hỗ trợ
Trong near15, đưa vách tới x = 1,65 m sau pha lùi. ROV tự lùi khoảng 8,7 cm khi cần trung tính. Ping cuối pha đạt 1,002 m. Khi hạ đáy, số tia khóa về 0, cờ EKF về 167 dù heartbeat còn 22. Khi đáy trở lại, bốn tia và cờ 303 phục hồi. Quay lệch làm mất tia trước, PHDS báo mất dữ liệu.
### Môi trường cầu
bridge01 có 344 lần ghi scan. Ở 100 NTU, độ lệch chuẩn RGB toàn ảnh giảm từ 0,203 xuống 0,075 so với 0 NTU. Lệnh đèn tăng từ 1100 lên 1600 µs. Tiếp cận cọc đến khoảng 1,9 m rồi nhả. Phép thử 1 m có đối chứng dùng vách riêng.
### Khe cọc và liên kết
Trong gap01 tại 51,40 s, tâm ROV ở (−2,598, −0,053) m đi qua giữa hai hàng cọc. Ping trước báo 2,306 m dù khoảng cách ngang từ tâm tới mặt cọc gần nhất chỉ khoảng 0,447 m. Đây là khoảng cách từ tâm, chưa trừ bề rộng thân. Tia trước không bảo vệ bên hông.
Trong link01, tạm dừng SITL 2 s làm plugin báo mất liên kết và đặt lại điều khiển. ROV còn dịch 1,515 m theo Đông. Các giá trị MAVLink lặp khi offline là trạng thái cũ. Ngừng cả cần và heartbeat từ 39,72 s cho trạng thái disarm lúc 42,74 s, cảnh báo GCS lúc 44,94 s. Không quy disarm này cho riêng GCS.
### Contact trong dòng ngược
Lượt counter01 dùng ACTION = 1, dòng 0,30 m/s hướng Tây, lệnh 400 trong 6 s. Kết thúc tiến, Ping còn 2,173 m. Không ghi nhận chốt nhầm trong lượt này. Chưa thử đủ trường hợp bị dòng đẩy lùi liên tục trong khi vẫn yêu cầu tiến.
