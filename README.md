# BlueROV2 Heavy trên Ubuntu 22.04 và ROS 2 Humble

## Gazebo Harmonic

Chạy từ thư mục gốc workspace:

```bash
cd ~/rov2_ws
source /opt/ros/humble/setup.bash
source install_humble/setup.bash
source src/rov2_gazebo/scripts/setup_harmonic_local.bash
ros2 launch rov2_gazebo rov2_sim.launch.py
```

Thêm `gui:=false` để chạy không giao diện. Trong terminal thứ hai đã nạp Humble, xem độ sâu mô phỏng bằng `ros2 topic echo /odom --once`. Bridge cũng chuyển `/clock` và `/joint_states` từ Gazebo sang ROS 2.

Gazebo Sim 8.15.0 và bridge Humble–Harmonic 0.244.12 được giải nén từ các gói Jammy vào `.local/harmonic`, chạy trực tiếp trên máy. File setup chỉ chỉnh đường dẫn cho terminal đang dùng. Danh sách đúng phiên bản nằm trong `backups/harmonic-jammy-packages.txt` và bản mô phỏng APT nằm trong `backups/harmonic-jammy-apt-simulation.log`. Bản cài cục bộ có một số đường dẫn được chuyển từ prefix hệ thống sang prefix workspace, nên cần cấu hình lại nếu di chuyển cả workspace sang đường dẫn khác.

Để build lại source, dùng một terminal Humble:

```bash
source /opt/ros/humble/setup.bash
colcon --log-base log_humble build --base-paths src \
  --build-base build_humble --install-base install_humble
```

Plugin reset được build với header SDK Harmonic trong `.local/harmonic`. Danh sách gói SDK nằm ở `backups/harmonic-jammy-sdk-packages.txt`. Với bản cài Harmonic cấp hệ thống, CMake tìm SDK `gz-sim8`. Nếu chỉ cần build đường chạy Classic, thêm `--cmake-args -DROV2_BUILD_HARMONIC=OFF`.

## Vật lý Harmonic

| Thông số | Giá trị | Căn cứ |
| --- | --- | --- |
| Khối lượng cứng | 13,016 kg gồm thân 13 kg và 8 link cánh quạt 0,002 kg/link | Kế thừa mô hình, giả định |
| Tâm khối lượng, hệ `base_link` | (0, 0, −0,01095) m | Tính từ các link |
| Tâm thể tích khi ngập hoàn toàn | (0, 0, +0,020) m | Giả định hình học |
| Ma trận quán tính thân | diag(0,26; 0,23; 0,37) kg·m² | Kế thừa mô hình, giả định |
| Quán tính tổng quanh tâm khối lượng | diag(0,26052; 0,23034; 0,37074) kg·m² ở tư thế danh định | Tính từ các link |
| Thể tích chiếm nước, mật độ nước | 13,2 L và 1.000 kg/m³ | Hộp thay thế, nước ngọt |
| Lực nổi dư khi ngập hoàn toàn | khoảng 1,81 N hướng lên, bằng 1,4% trọng lượng | Tính từ mô hình |
| Added Mass theo Surge, Sway, Heave | 2 / 4 / 5 kg | Giả định, ma trận đường chéo |
| Added Mass theo Roll, Pitch, Yaw | 0,08 / 0,10 / 0,12 kg·m² | Giả định, ma trận đường chéo |
| Cản tuyến tính tịnh tiến / quay | 5 / 8 / 5 N·s/m và 1 / 1 / 2 N·m·s/rad | Kế thừa hệ số giả định |
| Cản bậc hai tịnh tiến / quay | 8 / 12 / 8 N·s²/m² và 0,30 / 0,35 / 0,45 N·m·s²/rad² | Giả định |

DART tích phân Added Mass và các hạng Coriolis tương ứng. Plugin Hydrodynamics dùng cản tuyến tính và bậc hai trong hệ thân. Lực nổi phân lớp của Gazebo tính phần thể tích chìm so với mặt nước z = 0. Plugin `BuoyancyMetadata` khôi phục dữ liệu hình học mà hệ Buoyancy cần sau Reset World. Hộp va chạm xấp xỉ thể tích chiếm nước. Added Mass và các hệ số cản là bộ giá trị nước tĩnh, chưa hiệu chỉnh theo thí nghiệm biển hoặc biến thiên theo độ ngập. [Tài liệu Gazebo Hydrodynamics](https://gazebosim.org/api/sim/8/theory_hydrodynamics.html)

## Điều khiển tám T200

Mỗi động cơ nhận `std_msgs/msg/Float64` theo **Newton** qua topic `/rov2/thrusters/tN/cmd_thrust` với N từ 1 đến 8. Topic Gazebo tương ứng là `/model/bluerov2_heavy/joint/thrusterN_joint/cmd_thrust`. Plugin nhận lực tĩnh theo lệnh và quay cánh quạt ở tốc độ xấp xỉ.

| Động cơ | Vị trí x, y, z (m) | Hướng lực dương trong `base_link` |
| --- | --- | --- |
| T1 | (+0,140; −0,092; 0) | (+0,707; +0,707; 0) |
| T2 | (+0,140; +0,092; 0) | (+0,707; −0,707; 0) |
| T3 | (−0,140; −0,102; 0) | (−0,707; +0,707; 0) |
| T4 | (−0,140; +0,102; 0) | (−0,707; −0,707; 0) |
| T5 | (+0,118; −0,215; +0,064) | (0; 0; +1) |
| T6 | (+0,118; +0,215; +0,064) | (0; 0; +1) |
| T7 | (−0,118; −0,215; +0,064) | (0; 0; +1) |
| T8 | (−0,118; +0,215; +0,064) | (0; 0; +1) |

Giới hạn mô phỏng tại **16 V** là **−40,21 đến +51,48 N**, quy đổi từ 4,10 / 5,25 kgf. Ngưỡng chết 0,196 N dựa trên mức lực tối thiểu công bố và đường kính cánh quạt là 76 mm. Hệ số quay xấp xỉ 0,0113 được suy ra từ lực và khoảng 3.533 rpm ở đầu thuận của bảng dữ liệu 16 V. Mô hình hiện dùng lệnh lực trực tiếp, với hệ số RPM chung và chiều quay theo CW/CCW. Động học ESC, độ trễ motor, đường cong PWM và ảnh hưởng của vận tốc nước lên lực đẩy còn nằm ngoài mô hình. [Thông số T200](https://bluerobotics.com/store/thrusters/t100-t200-thrusters/t200-thruster-r2-rp/) · [Bảng thử T200 của Blue Robotics](https://cad.bluerobotics.com/T200-Public-Performance-Data-10-20V-September-2019.xlsx)

Mở một terminal khác đã nạp Humble để thử T1, rồi gửi 0 N để dừng:

```bash
ros2 topic pub --once /rov2/thrusters/t1/cmd_thrust std_msgs/msg/Float64 '{data: 8.0}'
ros2 topic pub --once /rov2/thrusters/t1/cmd_thrust std_msgs/msg/Float64 '{data: 0.0}'
```

Gazebo giữ lệnh cuối. Sau mỗi lần thử, gửi `0.0` tới những động cơ đã kích hoạt. Đổi dấu lệnh để thử chiều nghịch. Quan sát `ros2 topic echo /joint_states --once` và `ros2 topic echo /odom --once`.

Các mẫu lệnh thử theo thứ tự T1–T8. Nhân dấu trong bảng với 5 N để thử ngắn từng trục.

| Chuyển động | T1 | T2 | T3 | T4 | T5 | T6 | T7 | T8 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Surge | + | + | − | − | 0 | 0 | 0 | 0 |
| Sway | + | − | + | − | 0 | 0 | 0 | 0 |
| Heave | 0 | 0 | 0 | 0 | + | + | + | + |
| Roll | 0 | 0 | 0 | 0 | − | + | − | + |
| Pitch | 0 | 0 | 0 | 0 | − | − | + | + |
| Yaw | + | − | − | + | 0 | 0 | 0 | 0 |

Để chạy bộ kiểm thử tự mở phiên Harmonic riêng, nạp ba file setup như khi chạy mô phỏng, rồi chạy:

```bash
ROS_DOMAIN_ID=89 ROS_LOCALHOST_ONLY=1 python3 src/rov2_gazebo/test/check_thrusters.py
```

## Kết quả kiểm thử trên Harmonic 8.15.0

- ROV cân bằng ở `z = −0,0515 m` cả lúc khởi động và sau Reset World, dao động 0,0160 m trong hai giây cuối của mỗi phép thử.
- Với trọng lực world −9,81 m/s², trọng lượng khô theo mô hình là 127,69 N. Phép thử thả ROV trong không khí đo gia tốc ban đầu khoảng −6,90 m/s², gần giá trị −7,08 m/s² tính với Added Mass heave vẫn đang bật. Các hệ số nước được giữ cố định qua mặt nước trong cấu hình hiện tại.
- Với lực surge 20 N trong phép thử tách cản và trọng lực, gia tốc từ 1,5365 m/s² giảm còn 1,3310 m/s² khi bật Added Mass. Trong phép thử surge kết hợp yaw, mức thay đổi vận tốc ngang theo world trong 0,30 s là +0,01436 m/s ở bản có Added Mass và +0,00436 m/s ở bản đối chiếu. Đây là phép kiểm tra có đáp ứng ghép, chưa phải phép hiệu chỉnh Coriolis theo dữ liệu thực.
- Phép thả trôi thân đơn cho gia tốc cản surge −0,479 và −0,145 m/s² tại 0,685 và 0,296 m/s. Cản yaw đo được −6,745 và −2,437 rad/s² tại 1,284 và 0,533 rad/s, phù hợp với luật cản tuyến tính cộng bậc hai đã đặt.

| T200 | Δv dọc hướng lực với +8 N (m/s) | Δv với −8 N (m/s) | Dấu tốc độ quay tại +8 N |
| --- | ---: | ---: | --- |
| T1 | +0,121 | −0,120 | + |
| T2 | +0,121 | −0,121 | + |
| T3 | +0,121 | −0,121 | − |
| T4 | +0,121 | −0,120 | − |
| T5 | +0,128 | −0,088 | + |
| T6 | +0,128 | −0,088 | − |
| T7 | +0,128 | −0,088 | − |
| T8 | +0,128 | −0,088 | + |

Độ lớn tốc độ quay của từng cánh quạt ở ±8 N là 145,7 rad/s. Các cánh còn lại giữ trạng thái dừng. T1 nhận +100 N và −100 N cho độ lớn tốc độ quay 369,5 và 326,6 rad/s, tương ứng các giới hạn lực đã cấu hình. Lệnh 0,1 N nằm trong vùng chết. Tám plugin dùng cùng cấu hình giới hạn.

Với mỗi hàng trong bảng lệnh ±5 N, độ tăng vận tốc theo trục đích sau xung ngắn lần lượt là Surge +0,228, Sway +0,198, Heave +0,289 m/s và Roll +1,737, Pitch +1,009, Yaw +1,005 rad/s. Ma trận ánh xạ lực và mô-men tính từ vị trí động cơ có hạng 6. Các phép thử này xác nhận chiều và khả năng kích thích đủ sáu trục, chưa đo độ chính xác so với xe thật.

## Quay về Gazebo Classic

Mở terminal mới, nạp Humble và overlay rồi dùng launch Classic:

```bash
cd ~/rov2_ws
source /opt/ros/humble/setup.bash
source install_humble/setup.bash
ros2 launch rov2_gazebo rov2_classic.launch.py
```

Launch này giữ node thủy động lực Classic và giao diện `/cmd_force` → `/applied_force`. Bản sao nguồn trước khi chuyển nằm ở `backups/rov2-classic-humble-before-harmonic.tar.gz`. Có thể dùng `tar -tzf` để kiểm tra nội dung rồi giải nén sang một thư mục trống để đối chiếu.

## ArduSub SITL độc lập

Xem [hướng dẫn ArduSub SITL](external/README.md) để khởi động firmware với frame BlueROV2 Heavy và kiểm tra MAVLink qua loopback.

## ArduSub SITL và Gazebo Harmonic

Dùng `ros2 launch rov2_gazebo rov2_ardusub.launch.py` sau khi nạp môi trường Humble và Harmonic. Xem [cấu hình JSON, ánh xạ PWM và lệnh build](external/README.md#ardusub-và-gazebo-harmonic).

## QGroundControl

Sau khi chạy launch ArduSub–Gazebo, mở QGroundControl bằng `./external/run-qgroundcontrol.sh`. Xem [hướng dẫn kết nối và đọc telemetry](external/README.md#qgroundcontrol-cho-mô-phỏng).

## Bàn phím điều khiển ROV

Sau khi mở Gazebo và ArduSub SITL, chạy `./external/run-rov2-keyboard.sh`. Xem [bảng phím và cách dùng đồng thời với QGroundControl](external/README.md#lái-rov-bằng-bàn-phím).

## Định vị dưới nước với DVL

Dùng `ros2 launch rov2_gazebo rov2_ardusub.launch.py dvl:=true` sau khi nạp
môi trường Harmonic và Humble. Xem [cấu hình cảm biến, EKF3 và kết quả thử](external/README.md#dvl-bottom-track-và-ekf3-không-gps).
