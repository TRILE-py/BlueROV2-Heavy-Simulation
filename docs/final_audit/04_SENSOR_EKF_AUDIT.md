# 04 · Cảm biến, đồng hồ và EKF3

Đường dẫn theo [01](01_SYSTEM_ARCHITECTURE.md). Tần số dưới đây là cấu hình hoặc lịch trong code, trừ mẫu ghi rõ đo mới. Không có hồ sơ hiệu chuẩn thiết bị. Khi không nêu covariance, cận vật lý, trễ hoặc thời gian phục hồi, trường đó chưa được xác minh. Không thay bằng số 0. Mẫu JSON đi theo thời gian mô phỏng, SITL có clock boot, các timeout monotonic tính theo đồng hồ máy.

| Nguồn, vị trí FLU (m) | Đơn vị và nhịp | Nhiễu, thời điểm và điều kiện sử dụng |
|---|---|---|
| IMU tại O, roll π, L:282–299, J:1841–1861,2030–2067 | FRD. Gyro rad/s, gia tốc riêng m/s². Gazebo 1000 Hz | Không khai báo noise ở sensor. JSON chứa giá trị IMU gần nhất, không có covariance hay stamp riêng từng trục. Không suy 1000 mẫu độc lập/s tại EKF. |
| Gyro SITL F/AP_InertialSensor/AP_InertialSensor_SITL.cpp:210–295 | A 1000, B 760 Hz danh định | SIM_GYR1_RND=0, bias trục 1 bằng 0 ở phiên chuẩn. Backend:221–247 vẫn cộng radians(0,04°/s) nhân rand_float(), có nhánh nhiễu theo throttle. Kiểm mất mẫu bằng thời gian IMU, health và chuyển lane. |
| Accel cùng backend:73–187, .h:10–11, AP_InertialSensor.cpp:1215 | A 1000, B 800 Hz, SIM_IMU_POS=0 | SIM_ACC1_RND=0. Backend:109–125 cộng 0,01 m/s² nhân rand_float() từng trục. Default sub-6dof.parm có offset/scale. Không đồng nhất tắt tham số random với IMU lý tưởng tuyệt đối. |
| Từ kế do F/SITL/SIM_JSON.cpp:601 và F/AP_Compass/AP_Compass_SITL.cpp:76–146 sinh theo vị trí và tư thế | thân, mG nội bộ, 100 Hz, millis | SIM_MAG_RND=0, SIM_MAG_DELAY=0. Không có vị trí gắn riêng đo được hay mô hình thép tại trụ. Kiểm health, innovation và yaw alignment sau khôi phục. |
| Áp suất F/AP_Baro/AP_Baro_SITL.cpp:18–23,55–133 | altitude SITL, Pa, 100 Hz, millis | Hai baro, RND/DRIFT/DELAY bằng 0 trong lượt chuẩn. Có disable, freeze, glitch và bộ đệm. Kiểm calibration và barometer health. Không có đầu dò vật lý gắn riêng. |
| DVL tại (0,0,−0.16), L:149–177,475–488 | FLU m/s, range m, 10 Hz, 0,05–50 m | 4 tia nghiêng 25°, khẩu độ 2°, σ=0,003 m/s, resolution 0,01, stamp Gazebo, covariance vận tốc 3×3 sang ROS. Chi tiết dưới. |
| Altimeter trước (0.250,0,−0.015) theo +X, L:179–222 | 9×9 tia, 5 Hz, nón 25°, ROS m, MAVLink cm, Ping mm | G/scripts/ping_altimeter.py:19–58 lấy gần nhất trong nón, Gaussian σ=0,005r, tia từ 0,05 m nhưng đầu ra 0,30–8 m mặc định. −∞ quá gần, +∞ không echo. Giữ stamp cloud, covariance MAVLink 255 chưa biết. |
| Ping360 trái trên (0,0.180,0.190), L:224–241 | 401×13 tia 5 Hz, phương vị ±π, góc cao ±18,75°, 0,9°/bước, 0,75–50 m sau xử lý | G/scripts/ping360_acoustics.py:9–30,132–176 và config/ping360_acoustics.yaml dùng vận tốc âm 1500 m/s, hấp thụ 0,23 dB/m, speckle 0,48, noise 1,8, seed 360. Mô hình giả định. |
| Camera (0.245,0,0.055) L:31–95 | optical, 30 Hz, 110°, clip 0,05–100 m, 1280×720 hoặc 848×480 | Stamp ảnh mô phỏng, không có covariance thị giác. Tilt SERVO10 1100–1900 µs, ±90°, thay hướng render. Kiểm gián đoạn bằng stamp và ảnh giải mã. |
| Sáu Lumen, G/config/lumen_lights.json:2–14, L:97–146 | cơ cấu chiếu sáng cùng SERVO9, mức chuẩn hóa, theo frame ảnh | Không có mẫu phản hồi độ rọi, covariance hay phép đo lux. Phân bố, giới hạn và kiểm tra ở 06. |

Các bộ ba vị trí dùng dấu chấm thập phân. Ping Altimeter chuyển DISTANCE_SENSOR thẳng đến UDP 14678 của QGC (ping_altimeter.py:25–26). G/scripts/ping_protocol.py:129–137,220–254 kiểm dữ liệu mới trong 2 s monotonic, hết hạn trả confidence 0 hoặc bỏ frame. Cloud mới hợp lệ cập nhật lại. LaserScan ngang giữ stamp cloud. Tốc độ yêu cầu qua Viewer khác tốc độ tia mới. Ping không đưa vào EKF trong launch này.

## Bất nhất áp suất cần xử lý trước khi chấm Depth Hold

F/AP_Baro/AP_Baro_HIL.cpp:11–37 dùng $P=P_0+1024\cdot9.80665h$ Pa (F/AP_Math/definitions.h:45). F/AP_Baro/AP_Baro.cpp:923–926 đổi độ cao theo $(P_{ground}-P)/(9800\,BARO\_SPEC\_GRAV)$. Cả hai phiên sạch đọc BARO_SPEC_GRAV=1. Gazebo dùng 1000×9,81. Tỷ lệ độ sâu gia tăng trong đường baro là 10042,0096/9800 ≈ 1,02469. Với chênh 3 m, độ chênh lý thuyết khoảng 7,41 cm. Đây là sai lệch hệ số, chưa gồm zero ban đầu, lọc và phản hồi EKF.

Kiểm chéo cũ bằng OLS có intercept trên external/sitl-run/control-check/telemetry.csv, lấy mọi cặp hữu hạn depth_gz_m >0,3 và 100×pressure_hpa, n=4497. Hệ số 10039,37 Pa/m, intercept 101277,60 Pa. Có trễ, lặp mẫu và chuyển động, không coi đây là hiệu chuẩn độc lập. Phải đo tĩnh nhiều độ sâu với cùng mốc và phân rã lỗi ước lượng trước khi quy cho PID.

## DVL đến EKF3

1. G/src/dvl_bridge.cpp:20–30,44–84,103–146 đọc /rov2/dvl/raw, xét mỗi 5 ms wall, đợi 30 ms theo /clock, loại tuổi ≥300 ms, báo NO_DATA sau >300 ms, xóa hàng chờ khi thời gian lùi. BOTTOM_LOCK đòi target đáy, range hợp lệ, ≥3 beam locked, reference SHIP, mean hữu hạn và đủ 9 phần tử covariance. Sai thì NaN và NO_BOTTOM_LOCK. Chỉ kiểm kích thước covariance, chưa kiểm xác định dương.
2. G/scripts/dvl_mavlink.py:31–67 đặt origin địa lý cố định, thử lại sau 2 s, heartbeat quá 3 s hoặc vận tốc lỗi xóa mẫu trước. Cần hai stamp cách 50–150 ms. [VISION_POSITION_DELTA](https://mavlink.io/en/messages/ardupilotmega.html#VISION_POSITION_DELTA) gửi $\Delta p=(v_x,-v_y,-v_z)\Delta t$, delta góc 0, confidence 100. Covariance ROS không đi qua gói. Không có kiểm tuổi tuyệt đối tại callback Python, chuỗi stamp đều nhưng chậm vẫn có thể lọt.
3. F/AP_VisualOdom/AP_VisualOdom_Backend.cpp:41–69 dùng millis khi nhận. F/AP_NavEKF3/AP_NavEKF3_Measurements.cpp:113–141 trừ VISO_DELAY_MS=30, lấy $v=\Delta p/\Delta t$ và nội suy sai số từ quality. Không dùng time_usec nguồn để loại jitter. Trễ 30 ms là bù cho bộ đệm, không phải hai lần cộng trễ.
4. AP_NavEKF3_PosVelFusion.cpp:1430–1445,1567,1730,1893,2016–2034 xét nguồn XY ExternalNav, hợp nhất lần lượt ba trục. Dự báo $v_s=R^Tv_{NED}+\omega_{IMU}\times(r_s-r_{IMU})$. VISO_POS_Z=+0,16 FRD. Không bù lần nữa tại adapter. Cần quay roll/pitch để thử cánh tay đòn, chỉ yaw quanh trục z không kích thích offset thẳng đứng.

| Đo mới qua PARAM_VALUE | underwater mặc định | bridge dvl=true |
|---|---|---|
| AHRS_EKF_TYPE / EK3_ENABLE |3 / 1|3 / 1|
| GPS1_TYPE / SIM_GPS1_ENABLE |1 / 1|0 / 0|
| GPS2_TYPE / SIM_GPS2_ENABLE |0 / 0|0 / 0|
| EK3_SRC1 POSXY, VELXY, POSZ, VELZ, YAW |3,3,1,0,1|0,6,1,6,1|
| Nhận định |GPS mô phỏng cho XY|không POSXY tuyệt đối, vận tốc ngoài, áp suất, compass|

Đo mới bridge disarm ở 13,9 s sim thấy BOTTOM_LOCK 4 tia. STATUSTEXT báo AHRS EKF3 active, IMU0 và IMU1 fusing odometry, origin set, started relative aiding và MAG0 initial yaw alignment complete. EKF_STATUS_REPORT flags 303. Có Lost manual control khi không gửi lệnh lái. Đây là bằng chứng hợp nhất lúc khởi động, chưa thử giữ vị trí hoặc phục hồi sau mất khóa.

**Ranh giới Ground Truth.** J:1944–1978,2030–2067 → F/SITL/SIM_JSON.cpp:383–434,601 có cả pose, quaternion, vận tốc, gyro, gia tốc. Trạng thái thật của simulator gián tiếp sinh áp suất, từ trường và GPS nếu bật. /odom từ S:433–438 phục vụ đánh giá, không thấy subscription của adapter DVL lấy /odom để phát delta. Không tuyên bố hệ độc lập hoàn toàn với trạng thái mô phỏng. Khi tích phân vận tốc, bias b tạo trôi xấp xỉ bt, khóa lại không tự khôi phục vị trí tuyệt đối.
