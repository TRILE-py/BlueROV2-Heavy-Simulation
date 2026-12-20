# Ôn bảo vệ • từ mô hình đến bằng chứng

Cách mở đầu trong 30 giây. Khi khảo sát cọc cầu, người lái cần giữ độ sâu, vị trí và khoảng hở trước mũi trong dòng chảy. Em xây dựng môi trường để kiểm tra trực tiếp firmware bằng cảm biến mô phỏng, đo sai số độc lập và thử thuật toán của thành viên nhóm. Phát hiện đáng chú ý là sau hiệu chỉnh áp suất, hệ thống vẫn còn sai lệch mốc và Mode 22 vẫn có thể vượt ngưỡng 1 m.

## Mô hình

1. **Tại sao chọn Gazebo?** DART cho phép cùng một vật thể chịu lực nổi, lực cản, quán tính và lực từ tám joint. Có thể giữ nguyên firmware và chỉ thay world thử.
2. **ROS 2 làm gì?** Nối các adapter cảm biến, tham số dòng chảy và quan sát thí nghiệm. Vòng tốc độ góc chạy trong ArduSub.
3. **Vì sao dùng SITL?** Có thể kiểm tra mode, điều kiện arm, estimator, mixer và failsafe của chính firmware qua MAVLink. Một bộ PID viết ngoài sẽ khó phản ánh các tương tác này.
4. **Ground Truth có đi vào điều khiển?** Gazebo tạo chuyển động và đầu vào vật lý của cảm biến. Bộ đánh giá dùng odometry. Mode 22 chỉ đọc RangeFinder và ước lượng AHRS, không nhận khoảng cách tính từ tọa độ tường.
5. **Hệ trục nào dễ sai nhất?** FLU sang FRD giữ x, đổi dấu y và z. NED sang ENU còn hoán đổi hai trục ngang. Kiểm tra bằng xung từng trục trước khi so RMSE.
6. **Vì sao mô hình có sáu bậc tự do?** Ba vận tốc tịnh tiến và ba tốc độ góc. Tư thế quyết định phép biến đổi vận tốc thân sang tốc độ thay đổi tọa độ thế giới.
7. **Added Mass biểu diễn gì?** Nước xung quanh cũng tăng tốc. Với 20 N dọc, gia tốc đầu giảm từ 1,468 xuống 1,282 m/s² khi thêm quán tính nước.
8. **Lực cản cần thiết thế nào?** Xấp xỉ thành phần tuyến tính và bậc hai theo vận tốc tương đối. Sau ngắt lực, tốc độ dọc danh nghĩa giảm từ khoảng 0,935 xuống 0,117 m/s trong 4 s.
9. **Vì sao ROV tự cân bằng?** Tâm thể tích nổi cao hơn CG thân khoảng 31 mm, tạo mô-men phục hồi khi nghiêng. Đáp ứng thụ động nằm ở restoring.png, khác đáp ứng có điều khiển.
10. **Tám động cơ tạo sáu bậc tự do bằng cách nào?** B có sáu hàng và tám cột [dᵢ, rᵢ × dᵢ]ᵀ, hạng 6. Bốn động cơ ngang điều khiển X, Y, N, bốn đứng điều khiển Z, K, M.
11. **Hạng 6 có bảo đảm điều khiển mọi lúc?** Chỉ đảm bảo sinh lực cục bộ khi còn biên. Giới hạn thuận/nghịch và vùng chết làm tập lực thực bị giới hạn.
12. **Vì sao sway gây yaw?** Tay đòn hai cặp không bằng nhau. Lệnh Y = 14,142 N sinh N = −0,07071 N·m. Cần dự trữ lực cho yaw để bù.
13. **Đường PWM là số đo thực?** Đường tĩnh suy từ plugin với dấu multiplier âm. 1100/1500/1900 µs tương ứng +51,48/0/−40,21 N. Cần bệ đo để kiểm tra điện áp và dòng chân vịt.

## Vòng kín

14. **Manual làm gì?** Chuẩn hóa kênh và đưa vào mixer. Dùng để kiểm tra chiều lệnh, có vận tốc dư giữa các xung.
15. **Stabilize làm gì?** Điều khiển tư thế ngoài và tốc độ góc trong. Sau nhả, roll từ 22,60° vào dải ±1° sau 0,50 s và pitch từ −17,82° sau 1,62 s.
16. **Có đo được sai số bám yaw không?** stock01 chỉ cho quỹ đạo và hướng cuối. Hướng trung bình giây cuối dùng làm mốc ổn định, không chứng minh bám một góc đặt biết trước.
17. **Chống tích lũy ở đâu?** AC_PID kẹp I và hạn chế tăng theo cờ bão hòa. Mixer chuẩn hóa nhóm có thể không phản ánh đủ mọi giới hạn về vòng trước.
18. **Depth Hold hoạt động ra sao?** Sai lệch độ sâu tạo tốc độ đứng đặt, sau đó đến gia tốc và lực đẩy đứng. Đích ở xa được phát định kỳ trong thử nghiệm, PID giữ nguyên.
19. **Vì sao phải sửa gradient áp suất?** Mô phỏng vật lý 1000 × 9,81 khác SITL 1024 × 9,80665 và quy ước 9800 của firmware. Chỉnh tầng tạo áp suất và hệ số đổi, kiểm bằng hồi quy năm mức.
20. **Vì sao còn sai số sau sửa?** Mốc hiệu chuẩn, lượng tử hóa độ cao, bộ lọc và quá độ. Ở bậc 3 m, sai lệch GT trung bình 3 s cuối khoảng +2,79 cm.
21. **DVL có đo vị trí không?** Đo vận tốc tương đối đáy khi khóa đủ tia. Sai số tích phân khiến vị trí trôi.
22. **Tại sao cần EKF3?** Kết hợp dự báo IMU với vận tốc, áp suất và hướng. GPS tắt, không có phép đo vị trí ngang tuyệt đối.
23. **Confidence 100 có nghĩa không nhiễu?** Không. Với σ nhỏ hơn mức tối thiểu của ánh xạ, giá trị đã bão hòa. VISION_POSITION_DELTA chỉ truyền một số độ tin cậy.
24. **Position Hold khác Depth Hold ở đâu?** Vòng ngang đóng theo vị trí và vận tốc NE. Ở 0,30 m/s, RMS dịch chuyển ngang 8 s là 0,010 so với 1,108 m.
25. **Mất khóa còn Mode 16 thì sao?** Cờ vị trí tương đối mất, firmware có thể chuyển sang nhánh điều khiển ngang tay. Kiểm tra beams, flags, trạng thái aiding và quỹ đạo cùng lúc.
26. **Lấy lại DVL có khôi phục tọa độ cũ?** Không có mốc tuyệt đối để xóa toàn bộ sai số đã tích lũy. Quan sát đoạn recover trong lock.png.

## Thuật toán của nhóm

27. **Mode 22 được thêm ra sao?** Khai báo enum, lớp kế thừa PosHold, đăng ký mode.cpp, tham số PHDS và thư viện lọc. Xác nhận bằng heartbeat, MODE và PHDS trong DataFlash. Hàm number() còn tham chiếu CIRCLE.
28. **Giới hạn khác bám hai phía thế nào?** Khi ở xa, thả cần không tự tiến. Khi gần, giới hạn lệnh dương. Dưới ngưỡng, yêu cầu vận tốc âm nếu đo còn hợp lệ.
29. **Tại 0,95 m thì sao?** Lệnh tiến bị giới hạn còn −5 cm/s theo luật tỷ lệ. Vận tốc thực còn phụ thuộc quán tính và điều khiển bên dưới.
30. **Có giữ tuyệt đối 1 m?** Không. raw15 xuống 0,954 m và hai nhánh lọc khoảng 0,928 m. Phải phân biệt ngưỡng điều khiển với khoảng hở bảo đảm.
31. **KF khác EKF thế nào?** KF dùng mô hình tuyến tính, EKF tuyến tính hóa mô hình phi tuyến quanh ước lượng. Cả hai lớp lọc khoảng cách ở đây có F và H tuyến tính dù tên nhánh thứ hai là EKF.
32. **DVL vào bộ lọc bằng đường nào?** Qua EKF3, vận tốc NED của AHRS được quay về trục dọc. Đây là ước lượng đã hợp nhất và có khả năng tương quan với dự báo.
33. **Lọc mượt có chính xác hơn?** raw01 cho RMSE 2,88/7,23/3,71 cm tương ứng Raw/KF/KF có vận tốc. Độ lệch chuẩn cuối pha thấp có thể đi kèm bias hoặc trễ khi thay đổi nhanh.
34. **Khi mất Ping có an toàn không?** Hết hạn thì chặn lệnh tiến mới. Trong khoảng chờ timeout, quán tính, dòng và đích vị trí cũ vẫn có thể làm ROV tiến.
35. **Contact phát hiện lực chạm?** Chỉ suy luận từ cần, lệnh ra, vận tốc thấp và thời gian. Dòng ngược cũng thỏa điều kiện. Không có load cell, chỉ thử trong Gazebo.
36. **So sánh hai firmware có tách được tác dụng riêng của thuật toán?** So cùng điều kiện và lệnh nhưng nền 4.7.2 khác 4.8.0-dev. Muốn suy luận nhân quả cần ablation trên cùng commit, lặp nhiều seed và kiểm soát tốc độ vào.

## Chuyển giao và đóng góp

37. **Navigator khác SITL thế nào?** Navigator chạy trên Pi qua AP_HAL_Linux với driver, thời gian và PWM thật. SITL dùng AP_HAL_SITL, đồng hồ mô phỏng và JSON.
38. **Tái sử dụng thuật toán ra sao?** Cùng source Mode 22 biên dịch cho hai target. Build ARM32 đã thành công, cần kiểm tra ABI BlueOS, hwdef và tham số của bo trước khi đánh giá tiếp.
39. **rov2_core đóng vai trò nào?** Hướng thư viện độc lập, CTest 1/1. Vòng kín đã thử chạy trong ArduSub.
40. **Đóng góp cá nhân nằm ở đâu?** Nêu đúng phần phụ trách mô phỏng, tích hợp, hiệu chỉnh áp suất, phép thử và phân tích. Ghi nhận nền tảng mở và đồng đội là tác giả thuật toán PHDS. Đối chiếu lại phân công của nhóm trước khi trình bày.
41. **Kiểm chứng tiếp theo là gì?** Thu .BIN, .tlog, Ping, DVL và khoảng cách chuẩn độc lập, khớp thời gian rồi so cùng kịch bản. Không coi một lần mô phỏng là xác nhận ngoài thực địa.
