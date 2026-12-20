# Xây dựng môi trường mô phỏng và đánh giá các thuật toán điều khiển robot lặn BlueROV2 Heavy phục vụ khảo sát trụ cầu theo hướng Sim-to-Real

## Chương 1. Tổng quan

### 1.1. Khoảng hở trước mũi khi khảo sát cọc cầu

**Người lái cần giữ đồng thời hướng, độ sâu và khoảng cách trong dòng chảy.**

Đề tài xét BlueROV2 Heavy có bốn động cơ ngang và bốn động cơ đứng. Khi quay camera về cọc, chuyển động trôi ngang làm sai khung hình. Khi tiếp cận nhanh, quán tính có thể đẩy đầu đo vào vùng cấm dù người lái đã nhả cần.

![Hình 1. Khoảng hở trước mũi khi khảo sát cọc cầu — 01_architecture/system.png](01_architecture/system.png)

Ba câu hỏi dẫn dắt phép thử là độ sâu có đúng theo mét vật lý, DVL có giảm trôi và luật giới hạn có giữ được khoảng hở tối thiểu hay không. Chọn các biến quan sát trước khi chạy và lưu cả trường hợp vượt ngưỡng.

### 1.2. Đối chứng và phạm vi đóng góp

**Đánh giá bằng quỹ đạo độc lập và trạng thái firmware.**

Nhóm mô phỏng tích hợp Gazebo, cảm biến, MAVLink, công cụ ghi dữ liệu và kịch bản. Thuật toán PosHoldDistance và các lớp lọc đến từ repository Custom của thành viên nhóm. ArduPilot cung cấp nền điều khiển và ước lượng.

![Hình 2. Đối chứng và phạm vi đóng góp — 01_architecture/control.png](01_architecture/control.png)

Đối chứng 4.7.2 dùng hiệu chỉnh nước ngọt riêng. Custom chạy nguyên nền 4.8.0-dev với cùng hiệu chỉnh. Khác biệt API, logic nhả cần và phiên bản khiến phép so sánh chỉ có ý nghĩa giữa hai cấu hình hoàn chỉnh.

## Chương 2. Cơ sở lý thuyết

### 2.1. Sáu bậc tự do và hệ tọa độ

**η̇ = J(η)ν với ν = [u, v, w, p, q, r]ᵀ.**

Tư thế xác định phép quay giữa hệ thân và thế giới. Gazebo dùng ENU, FLU. ArduSub dùng NED, FRD ở giao diện dẫn đường. Vị trí đổi từ (x,y,z) sang (y,x,−z) khi gốc trùng nhau. Vận tốc thân đổi thành (u,−v,−w).

![Hình 3. Sáu bậc tự do và hệ tọa độ — 03_thrusters/dof.png](03_thrusters/dof.png)

Sai dấu ở trục đứng có thể tạo phản hồi dương. Trước khi xét sai số bám, thử từng mẫu lực và so dấu biến thiên sáu vận tốc. Đồ thị dùng các xung riêng sau khi đặt lại trạng thái.

### 2.2. Động lực học theo Fossen

**Mν̇ + C(ν)ν + D(ν)ν + g(η) = Bf**

M gồm quán tính vật rắn và nước kèm. C chứa các hạng do chuyển động quay. D tiêu tán năng lượng. g biểu diễn trọng lực và lực nổi theo tư thế. Thành phần dọc của lực cản là −5uᵣ − 8uᵣ·abs(uᵣ) theo cấu hình.

![Hình 4. Động lực học theo Fossen — src/rov2_gazebo/models/bluerov2_heavy/model.sdf, dòng 415–432, Mô phỏng](12_source_code/code_03.png)

Khi có dòng, vận tốc tương đối của thân là vᵣ = v − Rᵀv_c. Phân biệt quán tính vật rắn theo ν với tải thủy động theo νᵣ. DART và plugin chia nhau các hạng. Chưa kiểm chứng đủ mọi hiệu ứng dòng không đều.

### 2.3. Cân bằng tĩnh và lực phục hồi

**F nổi = ρg∇, với ∇ xấp xỉ 0,0132 m³.**

Thân 13 kg và tám rotor mỗi chiếc 0,002 kg. Lực nổi khi ngập khoảng 129,49 N, lớn hơn trọng lực khoảng 1,81 N. Tâm nổi nằm trên CG thân khoảng 31 mm, tạo cánh tay đòn phục hồi khi roll hoặc pitch.

![Hình 5. Cân bằng tĩnh và lực phục hồi — 02_dynamics/restoring.png](02_dynamics/restoring.png)

Dùng pha thả tự do và pha ngắt xung để tách tác động cơ học khỏi bộ điều khiển. Trong 2 s đầu thả tự do, z tăng từ −2,000 lên −1,833 m. Hộp thể tích xấp xỉ khiến kết quả gần mặt thoáng cần thận trọng.

### 2.4. Khối lượng nước kèm và lực cản

**Xung dọc 20 N làm gia tốc ban đầu thay đổi 1,468 → 1,282 m/s².**

Giữ nguyên hình học và toàn bộ cản, bỏ riêng fluid_added_mass trong world tạm. Khớp đường thẳng cho vận tốc trong 0,18 s đầu. Cấu hình danh nghĩa có khối lượng nước kèm dọc 2 kg nên gia tốc nhỏ hơn đối chứng.

![Hình 6. Khối lượng nước kèm và lực cản — 02_dynamics/mass.png](02_dynamics/mass.png)

Sau khi ngắt lực, vận tốc danh nghĩa giảm từ 0,935 xuống 0,117 m/s trong 4 s. Kết quả đúng về xu hướng vật lý. Một xung chưa đủ nhận dạng độc lập toàn bộ ma trận cản.

### 2.5. T200 và ánh xạ PWM

**u = clip((1500 − PWM)/400, −1, 1)**

Hệ số multiplier âm đổi chiều biến chuẩn hóa. Lực dương bằng 51,48u và lực âm bằng 40,21u theo mô hình 16 V. Giá trị nhỏ hơn 0,196 N về độ lớn nằm trong vùng chết.

![Hình 7. T200 và ánh xạ PWM — 03_thrusters/pwm.png](03_thrusters/pwm.png)

Điểm 1100 µs cho lực dương cực đại, 1900 µs cho lực âm cực đại, 1500 µs trung tính. Đã thử từng động cơ bằng xung ±8 N. Đường tĩnh chưa phản ánh sụt áp, tương tác dòng chân vịt hoặc đáp ứng ESC thực.

### 2.6. Phân bổ lực và mô-men

**τ = Bf, Bᵢ = [dᵢ, rᵢ × dᵢ]ᵀ, rank(B) = 6.**

Đọc pose và trục của tám joint trong SDF, tính hướng lực dᵢ trong hệ FLU rồi lấy tích có hướng với vị trí rᵢ. T1–T4 sinh X,Y,N. T5–T8 sinh Z,K,M. Mixer firmware dùng hệ số riêng và chuẩn hóa từng nhóm.

![Hình 8. Phân bổ lực và mô-men — external/ardupilot/libraries/AP_Motors/AP_Motors6DOF.cpp, dòng 156–166, Stock fb77356](12_source_code/code_06.png)

Với mẫu sway 14,142 N, mô-men yaw −0,07071 N·m. Tỷ số −0,005 m đến từ bất đối xứng tay đòn. Vòng yaw chỉ có thể bù khi còn đủ biên điều khiển.

### 2.7. PID nối tầng và giới hạn

**u = Kₚ e + I + Kᴅ LPF(Δe/Δt)**

Vòng góc tạo tốc độ đặt từ sai lệch tư thế. Vòng tốc độ dùng gyro và phản hồi cờ giới hạn từ mixer. Roll có P = 0,135, I = 0,09, D = 0,0036, IMAX = 0,444. Bộ lọc đích và đạo hàm ở 30 Hz.

![Hình 9. PID nối tầng và giới hạn — external/ardupilot/libraries/AC_AttitudeControl/AC_AttitudeControl_Sub.cpp, dòng 421–433, Stock fb77356](12_source_code/code_08.png)

Khi bão hòa, tránh tăng tích phân theo chiều gây bão hòa, vẫn cho phép giảm. Chu kỳ danh nghĩa 2,5 ms. Đồ thị thu ở tốc độ thấp hơn nên không xác minh jitter vòng nhanh.

### 2.8. Kalman và EKF3

**x⁺ = x⁻ + K(z − Hx⁻)**

Kalman cân bằng độ bất định dự báo và phép đo. Với mô hình phi tuyến, EKF tuyến tính hóa quanh ước lượng. EKF3 dẫn đường dùng IMU, từ kế, áp suất và vận tốc hỗ trợ để cập nhật trạng thái.

![Hình 10. Kalman và EKF3 — external/ardupilot/libraries/AP_NavEKF3/AP_NavEKF3_PosVelFusion.cpp, dòng 1941–1956, Stock fb77356](12_source_code/code_13.png)

Không có GPS hoặc phép đo tọa độ ngang tuyệt đối trong các thử vòng kín này. Sau mất vận tốc đáy, sai lệch vị trí tích lũy không tự biến mất. Bộ lọc khoảng cách của nhóm chỉ ước lượng hai biến.

## Chương 3. Xây dựng hệ thống mô phỏng

### 3.1. Hai đường trao đổi với firmware

**JSON cho mô phỏng vật lý, MAVLink cho lệnh và phép đo bổ sung.**

Gazebo Harmonic 8.15.0 chạy world và hệ vật lý. ROS 2 Humble đưa Range và DVL tới adapter. SITL phản hồi tám PWM cho plugin. Odometry được ghi riêng để tính chỉ tiêu sau chạy.

![Hình 11. Hai đường trao đổi với firmware — 01_architecture/system.png](01_architecture/system.png)

Các thử nghiệm dùng domain 86, partition riêng, thư mục EEPROM mới và UDP localhost. Lưu tham số khởi tạo, lệnh runtime và mã kiểm tra SHA-256. Phép đánh giá không trả khoảng cách hình học vào bộ điều khiển.

### 3.2. Hiệu chỉnh áp suất tại nguồn

**P = P₀ − 9810z, h = (P − P_ground)/(9800·SPEC_GRAV)**

Gazebo dùng nước 1000 kg/m³ và g = 9,81 m/s². SITL trước sửa tạo gradient gần 10042,01 Pa/m. Khi chia 9800, sai lệch hệ số đạt khoảng 2,47%.

![Hình 12. Hiệu chỉnh áp suất tại nguồn — external/stock_fresh/libraries/AP_Baro/AP_Baro_SITL.cpp, dòng 121–133, Stock fb77356 + FINAL](12_source_code/code_04.png)

Đặt hệ số hiệu dụng bằng 9810/9800 và sửa riêng nguồn mô phỏng. Giữ nguyên thuật toán chung, PID và cây Stock gốc. Nếu mốc áp suất mặt sai, kết quả vẫn còn sai lệch hằng.

### 3.3. DVL và chất lượng dữ liệu

**Δs_FRD = diag(1, −1, −1) v_FLU Δt**

DVL 10 Hz dùng tối thiểu ba trong bốn tia. Adapter kiểm tra tuổi dưới 300 ms, thời gian giữa hai mẫu 50–150 ms, hiệp phương sai hữu hạn và bán xác định dương. Mất đáy phải được phân biệt với vận tốc bằng 0.

![Hình 13. DVL và chất lượng dữ liệu — src/rov2_gazebo/scripts/dvl_mavlink.py, dòng 88–102, Tích hợp FINAL](12_source_code/code_12.png)

VISION_POSITION_DELTA mang độ tin cậy vô hướng. Độ lệch chuẩn lớn nhất ánh xạ theo ngưỡng 0,1–0,9 m/s nên nhiễu nhỏ vẫn có thể cho 100. Không truyền được toàn bộ tương quan giữa các trục.

### 3.4. Ping, camera và hình học cọc

**Ping trước mũi → Range → DISTANCE_SENSOR → RNGFND1**

Đầu đo đặt tại (0,25, 0, −0,015) m theo FLU. Mẫu hợp lệ 0,30–8 m được đổi sang cm, hướng trước, id 20. Phép đo phản ánh giao cắt tia trong Gazebo và nhiễu mô phỏng.

![Hình 14. Ping, camera và hình học cọc — 10_sonar_camera/camera.png](10_sonar_camera/camera.png)

World bridge có hai hàng năm cọc bán kính 0,30 m. Khe hẹp 0,70 m chỉ dư tổng 0,125 m so với hộp rộng 0,575 m khi thẳng. Ảnh bridge01 tại 0 và 100 NTU cho thấy độ tương phản giảm. Sáu nguồn sáng dùng lệnh chung. Phản xạ và tán xạ chưa hiệu chuẩn thực địa.

## Chương 4. Tích hợp và phân tích thuật toán

### 4.1. Manual và Stabilize

**Mode 19 kiểm tra kênh, Mode 0 đóng vòng góc.**

Manual đưa kênh chuẩn hóa tới mixer. Stabilize lấy góc nghiêng và tốc độ yaw mong muốn, chuyển sang giữ hướng sau khi nhả. Ba hệ số góc P danh nghĩa đều bằng 6 s⁻¹.

![Hình 15. Manual và Stabilize — external/ardupilot/ArduSub/mode_stabilize.cpp, dòng 32–44, Stock fb77356](12_source_code/code_09.png)

Tách các xung điều khiển từng trục với pha giữ nghiêng rồi nhả. Đo thời gian đến khi sai lệch nằm trong dải và còn tối thiểu 3 s dữ liệu. Không xem hướng cuối là góc đặt đã biết.

### 4.2. Depth Hold

**h* → tốc độ đứng → gia tốc → lực T5–T8**

Vòng vị trí đứng có P = 3, vòng tốc độ có P = 8, vòng gia tốc P/I = 0,05/0,01 và D = 0. Có giới hạn tốc độ, jerk và xử lý mặt nước. Cần đánh giá cả bám đích và sai số ước lượng.

![Hình 16. Depth Hold — external/ardupilot/ArduSub/mode_althold.cpp, dòng 117–130, Stock fb77356](12_source_code/code_10.png)

Lệnh đích xa một lần cho kết quả không đáng tin cậy do giới hạn đích nội bộ. Lượt depth02 phát lại cùng giá trị cách khoảng 0,1 s thời gian máy, dừng phát trong 2 s cuối. Không thay hệ số điều khiển.

### 4.3. Position Hold

**v* = v_ff + P_s(p* − p̂), a* = a_ff + PI(v* − v̂)**

Lệnh dọc và ngang trong thân được quay về NE. Đích vị trí và vận tốc qua bộ điều khiển để tạo lực tiến, ngang. Vòng đứng hoạt động song song. Hệ số vị trí ngang 1 s⁻¹, PI tốc độ 6 và 0,5.

![Hình 17. Position Hold — external/ardupilot/ArduSub/mode_poshold.cpp, dòng 110–127, Stock fb77356](12_source_code/code_11.png)

Điều kiện position_ok phải được theo dõi liên tục. Nếu mất định vị, nhánh dự phòng có thể truyền lệnh ngang trực tiếp. Nhãn mode một mình chưa chứng minh ROV giữ được vị trí.

### 4.4. Đăng ký PosHoldDistance

**Heartbeat và DataFlash cùng xác nhận mode 22.**

Firmware b1b9f6a khai báo POSHOLD_DIST, lớp ModePosholdDist kế thừa ModePoshold. Phần tích hợp chọn binary, EEPROM, nguồn Ping và DVL. Không dùng fake_wall_ping.py.

![Hình 18. Đăng ký PosHoldDistance — external/bluerov_custommode/ArduSub/mode.cpp, dòng 44–57, Custom b1b9f6a](12_source_code/code_15.png)

Hàm number() vẫn tham chiếu CIRCLE và nhánh đăng ký có cả số 7. Chỉ dùng 22. Lượt raw01 vào 22 tại 33,510 s và trở lại 2 tại 62,438 s theo DataFlash.

### 4.5. Bảo vệ một phía ở 1 m

**Từ 1,00 đến 1,30 m, tốc độ tiến bị chặn ở V(d−1)/0,30.**

V = 200 cm/s và d tính bằng mét. Khi ở xa, lệnh không đổi. Ở 1,15 m trần bằng 100 cm/s, có thể lớn hơn lệnh thực nên chưa chắc đã giảm tốc. Tại ngưỡng, lệnh dương bị chặn.

![Hình 19. Bảo vệ một phía ở 1 m — 01_architecture/limit.png](01_architecture/limit.png)

Vòng ngang và quán tính vẫn chi phối chuyển động. Do đó đánh giá bằng khoảng cách nhỏ nhất và thời gian hãm, không chỉ xem giá trị lệnh đã giới hạn.

### 4.6. Tự lùi và mất phép đo

**v* = min(v, max(−V/2, −100(1−d))) cm/s**

Công thức áp dụng khi 0,10 < d < 1 và còn hợp lệ. Ở 0,95 m, lệnh tiến bị thay bằng yêu cầu lùi 5 cm/s. Lệnh lùi mạnh hơn của người lái vẫn được giữ.

![Hình 20. Tự lùi và mất phép đo — external/bluerov_custommode/ArduSub/mode_poshold_dist.cpp, dòng 166–181, Custom b1b9f6a](12_source_code/code_17.png)

Khi không còn tín hiệu, chặn yêu cầu tiến mới. Không có thông tin khoảng cách để lùi theo sai lệch. Timeout, vận tốc còn dư và hướng nhìn thay đổi tạo rủi ro.

### 4.7. Hai bộ lọc khoảng cách tuyến tính

**d⁺ = d − vΔt − aΔt²/2, v⁺ = v + aΔt**

Cùng dự báo trạng thái [d,v]ᵀ với Q gia tốc 0,5. Ping cập nhật H = [1,0], R = 0,05. Nhánh mang tên EKF bổ sung vận tốc dọc AHRS có hỗ trợ DVL với H = [0,1], R = 0,1.

![Hình 21. Hai bộ lọc khoảng cách tuyến tính — external/bluerov_custommode/libraries/AP_CustomEKF/AP_CustomKF_Ping.cpp, dòng 25–39, Custom b1b9f6a](12_source_code/code_18.png)

F và H tuyến tính theo trạng thái. Cổng đổi mới 5σ ưu tiên thay đổi về phía gần. Cần phân biệt làm mượt tín hiệu với sai lệch động do trễ. Đọc thêm CUSTOM_MODE_ANALYSIS.md.

## Chương 5. Kết quả mô phỏng và đánh giá

### 5.1. Năm mức áp suất tĩnh

**Gradient 10042,012 → 9810,000 Pa/m.**

Bàn thử JSON áp đặt năm mức 0, 0,5, 1, 2 và 3 m. Mỗi mức lấy trung bình 80 bản ghi trong 4 s cuối rồi hồi quy có hệ số chặn. RMSE độ sâu EKF trên năm trung bình giảm từ 3,09 xuống 1,08 cm.

![Hình 22. Năm mức áp suất tĩnh — 05_depth_hold/pressure.png](05_depth_hold/pressure.png)

Ở 3 m, ước lượng thay đổi từ 3,057 sang 2,983 m. Đây là phép thử tĩnh tách khỏi vòng điều khiển. Phải kiểm tra tiếp trong Gazebo vì điều kiện khởi tạo EKF và chuyển động khác.

### 5.2. Phục hồi tư thế sau nhả cần

**Roll vào ±1° sau 0,50 s, pitch sau 1,62 s.**

Lượt stock01 bắt đầu nhả ở roll 22,60° và pitch −17,82°. Sai lệch trung bình 2 s cuối lần lượt +0,15° và −0,31°. Trong cửa sổ này không ghi nhận vượt qua mốc 0° ở hai trục.

![Hình 23. Phục hồi tư thế sau nhả cần — 04_stabilize/stabilize.png](04_stabilize/stabilize.png)

Yaw chuyển từ −47,32° khi nhả tới trung bình cuối −49,51°. Tín hiệu lực trong hình suy từ PWM. Lượt gần mặt nước và tác động đồng thời hai trục chưa đủ để nhận dạng riêng từng vòng.

### 5.3. Đáp ứng bậc độ sâu

**Bậc 3 m xác lập trong dải ±5 cm sau 1,80 s.**

Sau bước chuẩn bị, lần lượt đặt 1, 2, 3, 2 m. Thời gian xác lập tương ứng 0,86, 1,34, 1,80 và 2,60 s. Sai lệch GT trung bình 3 s cuối ở 3 m là +2,79 cm. Quá điều chỉnh 5,18 cm.

![Hình 24. Đáp ứng bậc độ sâu — 05_depth_hold/depth.png](05_depth_hold/depth.png)

Tại bậc 3 m, RMSE bám đích toàn bậc là 0,246 m còn RMSE ước lượng là 0,028 m. Chỉ tiêu thứ nhất bao gồm chuyển động từ mức trước. Không dùng hai số thay cho nhau.

### 5.4. Chống nhiễu theo trục đứng

**Lệnh ngoại lực 8 N hướng lên ở đích 2 m.**

Sau lệnh persistent, độ sâu thấp nhất quan sát trong pha force là 2,001 m. Sau clear, cuối pha recovery đạt 2,028 m. Tín hiệu trung bình bốn động cơ đứng thay đổi khi bị tác động.

![Hình 25. Chống nhiễu theo trục đứng — 05_depth_hold/force.png](05_depth_hold/force.png)

Cửa sổ quan sát ngắn hơn 1,5 s vì gọi gz topic đồng bộ. Vùng tô chỉ thể hiện nhãn pha, chưa có cảm biến đo trực tiếp thời điểm hay biên độ lực thực tế.

### 5.5. DVL và vận tốc ước lượng

**Trong pha hold, RMSE vận tốc 3D của DVL là 0,00716 m/s.**

So mẫu DVL duy nhất với vận tốc GT tại đầu đo, bù tay đòn 0,16 m. EKF3 đạt RMSE vận tốc khoảng 0,00691 m/s trong các pha hold. Tuổi mẫu DVL trung vị khi ghi là 40 ms.

![Hình 26. DVL và vận tốc ước lượng — 06_dvl_ekf/velocity.png](06_dvl_ekf/velocity.png)

Độ trễ này bao gồm lịch lấy mẫu, bridge và quan sát. Đường trên hình là thành phần Đông tại thời điểm ghi gần nhất. Bảng CSV tính trên ba trục sau căn thời gian.

### 5.6. Giữ vị trí dưới dòng chảy

**Dòng 0,30 m/s, RMS dịch chuyển ngang 0,010 so với 1,108 m.**

So 8 s đầu từng pha với gốc tại đầu pha. Position Hold đạt cực đại 0,0153 m, Depth Hold đạt 2,022 m. Với dòng 0,10 m/s, RMS tương ứng 0,0031 và 0,3548 m.

![Hình 27. Giữ vị trí dưới dòng chảy — 07_position_hold/flows.png](07_position_hold/flows.png)

Dòng hướng Đông, tốc độ là lệnh đặt cho plugin. Hai pha nối tiếp, không cùng trạng thái đầu tuyệt đối. RMS đo độ trôi cục bộ, không phải độ chính xác định vị toàn cục.

### 5.7. Mất khóa đáy ở Mode 16

**Giữ nhãn mode trong khi mất hỗ trợ vận tốc.**

Hạ đáy ra ngoài tầm DVL. Cờ trạng thái từ 303 xuống 167, mất bit vị trí ngang tương đối. EKF3 báo dừng aiding quanh 161,36 s. ROV dịch khoảng 0,38 m theo Đông trong pha mất 10 s.

![Hình 28. Mất khóa đáy ở Mode 16 — 06_dvl_ekf/lock.png](06_dvl_ekf/lock.png)

Sau khôi phục, EKF3 báo fusing odometry từ khoảng 166,56 s. Sai lệch vị trí tích lũy còn tồn tại. FS_EKF_ACTION = 0 nên không kỳ vọng tự disarm chỉ vì mất hỗ trợ.

### 5.8. Đối chứng trên vách phẳng

**Cùng lệnh tiến 450 trong 15 s từ khoảng 3 m.**

Stock Mode 16 đưa điểm đặt đầu đo qua mặt phẳng vách khoảng 1,6 cm. Mode 22 dùng Raw đạt cực tiểu 0,954 m, kết thúc lệnh ở 1,001 m. Hai nhánh lọc cùng đạt cực tiểu khoảng 0,928 m.

![Hình 29. Đối chứng trên vách phẳng — 08_custom_mode/comparison.png](08_custom_mode/comparison.png)

Khoảng cách pháp tuyến tính từ vị trí đầu đo, không phải khoảng hở nhỏ nhất toàn thân. Đầu đo là mốc hình học. Không suy ra độ biến dạng hoặc lực va chạm từ giá trị âm.

### 5.9. Tốc độ tiếp cận và tự lùi

**Tăng lệnh từ 450 lên 700 làm mức xâm nhập tăng từ khoảng 4,5 lên 17,1 cm.**

Trong raw01, tốc độ Đông cực đại 0,206 m/s rồi xuống −0,027 m/s ngay khi vẫn giữ cần tiến. Khoảng cách sau nhả trở lại 1,000 m. Với fast01, cực đại 0,453 m/s và khoảng cách nhỏ nhất 0,829 m.

![Hình 30. Tốc độ tiếp cận và tự lùi — 08_custom_mode/reverse.png](08_custom_mode/reverse.png)

Cả hai lượt giữ lệnh tiến 12 s. Trễ và quán tính làm giảm dự trữ hãm. Cần xem xét giới hạn theo tốc độ và khoảng dừng trong nghiên cứu tiếp theo.

### 5.10. Sai số động và độ mượt

**RMSE Raw, KF và KF có vận tốc lần lượt 2,88, 7,23 và 3,71 cm.**

Lấy 74 bộ ba MAVLink cùng lần phát trong raw01. Độ lệch chuẩn phần dư 2 s cuối khoảng 0,95, 0,30 và 0,24 cm. Hai bộ lọc làm mượt cuối pha nhưng có sai số toàn lượt lớn hơn Raw.

![Hình 31. Sai số động và độ mượt — 09_distance_filters/filters.png](09_distance_filters/filters.png)

Dịch thời gian để tìm RMSE nhỏ nhất cho độ trễ biểu kiến 0,15, 0,09 và 0,17 s. Độ dịch này chịu ảnh hưởng bias và lượng tử cm. Không coi là thời gian xử lý CPU.

### 5.11. Mất Ping và giới hạn Contact

**Hai hành vi tách biệt theo PHDS_ACTION.**

Trong raw01, khi vách ra khỏi tầm, Ping báo vô cực và PHDS trả sentinel. ROV vẫn dịch khoảng 1,2 cm theo Đông trong pha 2 s. Đưa vách về giúp khôi phục phép đo. Hết hạn không thể xóa quán tính tức thì.

![Hình 32. Mất Ping và giới hạn Contact — 08_custom_mode/contact.png](08_custom_mode/contact.png)

Contact bỏ bảo vệ Ping, suy luận tiếp xúc từ tốc độ thấp kéo dài và yêu cầu tiến. Dòng ngược có thể tạo điều kiện tương tự. Lượt contact01 chốt 8% ở 54,48 s và thoát ở 60,06 s khi lùi. Chưa đo lực. Không dùng Contact trên phần cứng.

## Chương 6. Sim-to-Real, kết luận và hướng phát triển

### 6.1. Cùng mã nguồn cho SITL và Navigator

**Đã chạy x86-64 và biên dịch chéo navigator ARM 32-bit.**

Cùng commit b1b9f6a dùng AP_HAL_SITL cho Gazebo và AP_HAL_Linux cho target navigator. Binary thứ hai là ELF32 ARM EABI5. Cần đối chiếu ABI, hệ điều hành, image BlueOS, hwdef, driver và cấu hình chạy trên Pi 4.

![Hình 33. Cùng mã nguồn cho SITL và Navigator — 01_architecture/transfer.png](01_architecture/transfer.png)

rov2_core là hướng thư viện độc lập, CTest hợp đồng đạt 1/1 trên x86-64. Chưa thử ARM64, chưa chạy trên bo, chưa kết nối ROV. Thu thập tham số, log, mốc đo và video đồng bộ trước đối chiếu.

### 6.2. Kết luận và câu hỏi còn mở

**Đã chứng minh tác dụng hạn chế tiếp cận trong mô phỏng. Ngưỡng 1 m vẫn có thể bị vượt.**

Hiệu chỉnh áp suất giảm sai số tĩnh. DVL hỗ trợ giữ vị trí khi có đáy. Mode 22 giảm mức tiếp cận so với Stock trong thử vách. Kết quả tốc độ cao cho thấy cần đánh giá khoảng dừng trước khi suy rộng.

![Hình 34. Kết luận và câu hỏi còn mở — 08_custom_mode/wall.png](08_custom_mode/wall.png)

Các điều kiện chủ yếu có một lượt. Cần lặp nhiều seed và hướng tiếp cận, xem xét chuyển tiếp mất tín hiệu, đo lực và hệ số cản trong bể thử. Mọi kết luận hiện giới hạn ở cấu hình đã ghi.

## Phụ lục kiểm chứng

[Xem bảng và phương pháp](FINAL_TEST_RESULTS.md) · [Điều khiển](ALGORITHM_ANALYSIS.md) · [Mode 22](CUSTOM_MODE_ANALYSIS.md) · [Chuyển giao](SIM_TO_REAL_DEPLOYMENT.md)
