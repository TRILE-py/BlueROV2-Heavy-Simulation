# BlueROV2 Heavy · Kiến trúc Sim-to-Real

Mục tiêu là dùng cùng mã nguồn thuật toán để kiểm thử trên x86-64 với Gazebo Harmonic và triển khai trên Raspberry Pi 4 ARM64. Navigator và Linux/BlueOS là đích dự kiến. Bản Navigator, cách triển khai trên BlueOS, model và giao thức cảm biến, ESC và sơ đồ đấu nối cần xác minh trên thiết bị. ArduSub SITL 4.7.2 tiếp tục là bộ điều khiển tham chiếu.

## Kiểm kê workspace

Đánh giá dưới đây dựa trên mã, cấu hình và kết quả kiểm thử đã ghi trong workspace. Đợt lập kế hoạch này dùng kiểm tra tĩnh.

| Thành phần | Khả năng hiện có | Ranh giới chuyển giao |
| --- | --- | --- |
| `src/rov2_description` | Xacro/URDF, mesh, launch hiển thị RViz | Tái sử dụng mô tả hình học làm điểm xuất phát. Đối chiếu với SDF Harmonic và đo ngoại chuẩn trên xe thật trước khi chọn nguồn tham số chuẩn. [Mô tả robot](../src/rov2_description/) |
| `src/rov2_hydrodynamics` | Node C++ của luồng Classic, ánh xạ `/cmd_force` sang `/applied_force` cùng mô hình thủy động lực | Phụ thuộc ament, rclcpp, thông điệp ROS và tf2. Đây là mô hình đối tượng mô phỏng. Nếu lõi cần mô hình dự báo, đưa phương trình cần dùng vào C++ độc lập sau khi xác minh đơn vị và tham số. [Node Classic](../src/rov2_hydrodynamics/src/hydrodynamics_node.cpp) |
| `src/rov2_gazebo` | Harmonic dùng DART, Added Mass, cản, lực nổi, tám T200, reset và odometry 50 Hz. Launch Classic riêng. Có world nước thử và Cầu Mới với dòng chảy, camera, độ đục và đèn | SDF, world generator, plugin C++, bridge ROS, shader/render, `/clock` và setup Harmonic thuộc mô phỏng. `/odom` từ OdometryPublisher phục vụ đánh giá. [Model Harmonic](../src/rov2_gazebo/models/bluerov2_heavy/model.sdf) · [Launch Cầu Mới và SITL](../src/rov2_gazebo/launch/rov2_ardusub.launch.py) |
| Cảm biến DVL | Bottom Track có stamp, covariance và trạng thái lock. Mô phỏng 10 Hz, đệm 30 ms. ROS báo mất khóa hoặc mất mẫu, adapter dừng gửi delta khi mẫu không hợp lệ | Bridge C++ phụ thuộc Gazebo và ROS. Adapter Python chuyển FLU sang FRD và gửi `VISION_POSITION_DELTA`. Profile EKF3 tắt GPS mô phỏng và tích phân vận tốc DVL, vẫn dùng áp suất và từ kế SITL. Tái sử dụng ngữ nghĩa đo và trạng thái khi thay nguồn. [DVL và EKF3](../external/README.md#dvl-bottom-track-và-ekf3-không-gps) |
| IMU, áp suất và hướng | IMU FRD được gắn trong launch ArduSub, cấu hình 1000 Hz. JSON mang cả pose, vận tốc và quaternion trực tiếp từ mô phỏng. SITL dùng trạng thái đó để tổng hợp cảm biến, gồm áp suất và GPS lý tưởng mặc định | Lõi dùng phép đo IMU và áp suất theo hợp đồng. Giữ JSON trong backend SITL. Khi so sánh dưới nước, dùng profile tắt GPS lý tưởng, công bố nguồn ước lượng và độ lý tưởng của áp suất/từ kế. [Dữ liệu SITL](../external/README.md#dữ-liệu-mô-phỏng) |
| Ping Altimeter, Ping360 và camera | Có Range, LaserScan/PointCloud2, Ping Protocol cho Ping Viewer, và video ROS/QGroundControl. Ping Altimeter còn gửi MAVLink `DISTANCE_SENSOR` để hiển thị và cảnh báo | Ping360 lấy hình học từ lidar và tạo mẫu cường độ âm học. Camera độ đục dùng bản đồ độ sâu nội bộ để tạo ảnh. Quan sát thuật toán nhận gồm phép đo sonar và ảnh camera. Thuật toán phải chạy được khi nguồn đo tương ứng đến từ thiết bị thật. [Sonar và camera](../external/README.md#ping360-và-ping-altimeter-trong-gazebo) |
| `external/` | ArduSub upstream, plugin ArduPilot Gazebo, patch T200/camera trong package mô phỏng, pymavlink, QGroundControl, bàn phím, Ping Viewer và log SITL | ArduSub, EKF3, mixer và failsafe dùng cho phương án A. Plugin JSON và AppImage x86-64 phục vụ mô phỏng hoặc máy trạm. Bàn phím và GCS gửi lệnh người vận hành qua MAVLink. [Phiên bản, nguồn và tích hợp](../external/README.md) |
| Các thư mục hỗ trợ | `.local/harmonic` giữ SDK/runtime cục bộ, `build_humble/`, `install_humble/`, `log_humble/` và `log/` là đầu ra hoặc log. `backups/` giữ danh sách gói và bản sao Classic. `.vscode/` và `src/.vscode/` giữ cấu hình IDE | Prefix cục bộ có thể phải cấu hình lại khi chuyển workspace. Dựng lõi và adapter ARM64 từ nguồn, theo phiên bản phụ thuộc đã ghi. [Runtime Harmonic](../README.md#gazebo-harmonic) · [Quy tắc Git](../.gitignore) |

Đã có mô hình Heavy đủ tám động cơ, điều khiển tham chiếu, môi trường thử khảo sát và các đường cảm biến đủ để bắt đầu thiết kế giao diện. Các bài thử hiện có kiểm tra dấu lực, đáp ứng sáu trục, DVL/EKF3 và mất kết nối SITL. Khoảng trống chính là lõi độc lập, hợp đồng dữ liệu chung, backend Custom Controller, quyền điều khiển xuyên backend và adapter phần cứng.

Phiên bản baseline theo tài liệu workspace gồm ROS 2 Humble trên Ubuntu 22.04, Gazebo Sim 8.15.0, bridge Humble–Harmonic 0.244.12, ArduSub Sub-4.7.2 tại `fb773567896014da007bca58358704d4a0d8516f`, `ardupilot_gazebo` tại `f116b03552d05c8d0b0bed5ed67033a1183121d1` kèm patch, pymavlink 2.4.49, QGroundControl 5.0.8 và Ping Viewer 2.7.0. Nguồn AppImage QGroundControl và checksum nằm trong hướng dẫn vận hành. [README workspace](../README.md) · [README phụ thuộc](../external/README.md)

## Kiến trúc

| Lớp | Vị trí | Trách nhiệm |
| --- | --- | --- |
| Thuật toán | `src/rov2_core/` | Thư viện C++17 với CMake độc lập và giao diện bộ điều khiển. Giữ độ sâu là một mục tiêu có kiểu dữ liệu riêng. Mở rộng sang ước lượng, vận tốc, tư thế, vị trí, giữ khoảng cách, phân bổ lực và khảo sát khi có cảm biến và tiêu chí tương ứng. Giữ bộ điều khiển và allocator tách rời để dùng lại qua các mode và thuật toán. |
| Dữ liệu | Public headers của `rov2_core` | Struct C++ cho phép đo, trạng thái, tín hiệu đặt, đầu ra và sức khỏe cảm biến. Adapter chuyển đổi thông điệp. Giữ cấu hình xe và hiệu chuẩn tách khỏi logic. |
| Mô phỏng | `src/rov2_gazebo/` | Tái sử dụng SDF Heavy, hai world và các mô hình cảm biến. Bổ sung đường IMU/áp suất và adapter chạy Custom Controller khi cần. Giữ Classic và JSON SITL theo luồng hiện tại. |
| Phần cứng | Adapter riêng trong `src/` khi đã xác nhận thiết bị | Đọc IMU, áp suất, DVL, hai sonar và camera. Chuẩn hóa timestamp và ngoại chuẩn. Gửi đầu ra qua giao diện ArduSub hoặc Navigator/ESC tùy backend. Chọn MAVLink, Ping Protocol hoặc giao thức thiết bị theo phần cứng thực tế. |

Luồng Custom Controller dự kiến đi từ adapter cảm biến qua hợp đồng dữ liệu, bộ ước lượng và bộ điều khiển đến allocator tám động cơ. Lớp vận hành kiểm tra quyền và hiệu lực của lệnh trước khi adapter chấp hành ghi lực vào Gazebo hoặc PWM vào ESC. Đường telemetry và dữ liệu đánh giá tách khỏi đường điều khiển.

### Hợp đồng dữ liệu

- Chọn **NED cho hệ cục bộ** và **FRD cho hệ thân** để thuận tiện khi làm việc với ArduSub. Ghi gốc NED, mốc mặt nước, hướng Bắc hoặc gốc cục bộ đã hiệu chuẩn. Quy đổi ENU `(E,N,U) → (N,E,−U)` và FLU `(F,L,U) → (F,−L,−U)` tại adapter. Quaternion đơn vị lưu theo `(w,x,y,z)`, biểu diễn quay FRD sang NED. Đổi cả hai cơ sở khi đổi tư thế và dùng phép quay tương ứng cho covariance. Kiểm thử quay vòng và dấu cả sáu trục.
- Trạng thái gồm vị trí và vận tốc tuyến tính theo NED, quaternion, vận tốc góc FRD, độ sâu dương xuống từ mốc mặt nước và chất lượng từng thành phần. Mẫu IMU ghi gia tốc riêng theo FRD. DVL ghi vận tốc tương đối với đáy, hệ sensor, ngoại chuẩn, covariance và trạng thái bottom lock. Khi đưa DVL về tâm thân, tính hiệu chỉnh cánh tay đòn theo vận tốc góc.
- Chuẩn hóa áp suất Pa, khoảng cách m, vận tốc m/s, gia tốc m/s², góc rad và vận tốc góc rad/s. Ghi loại khoảng cách của altimeter, vùng đo và các trạng thái dưới tầm, ngoài tầm hoặc mất hồi âm. Ping360 giữ góc tia, khoảng cách giữa các bin, mẫu cường độ, dấu thời gian mỗi tia và ngoại chuẩn. Tín hiệu đặt và lệnh người vận hành ghi mode, hệ trục, nguồn và hạn hiệu lực.
- Mỗi mẫu mang timestamp lấy mẫu, thời điểm nhận, miền đồng hồ, trạng thái và độ tin cậy hoặc covariance khi có. Adapter đồng bộ hoặc ánh xạ đồng hồ trước khi so sánh tuổi mẫu. Dùng thời gian mô phỏng cho tiến trình thuật toán trong Gazebo và đồng hồ đơn điệu trên phần cứng. Truyền `dt` hiệu dụng, xử lý mẫu trễ hoặc sai thứ tự và xóa trạng thái thời gian khi mô phỏng reset. Đặt chu kỳ điều khiển, tần số từng cảm biến, độ trễ cho phép và timeout theo profile sau khi đo, với watchdog đầu ra theo đồng hồ đơn điệu của môi trường chạy.
- Đầu ra định kiểu theo mode gồm wrench thân FRD (N, N·m) hoặc setpoint vận tốc/tư thế, trạng thái thuật toán, cảnh báo và lỗi. Allocator xuất mảng T1–T8 chuẩn hóa trong `[-1,1]`. Số 0 là trung tính, dấu dương theo hướng lực dương của từng động cơ, hai nửa dải quy chiếu hai giới hạn lực riêng. Ma trận phân bổ dùng vị trí và hướng từng motor trong FRD. Adapter mô phỏng đổi sang N. Adapter thực đổi sang PWM µs theo hiệu chuẩn ESC, đảo dấu theo kết quả kiểm tra đấu nối và áp giới hạn từng kênh. Dãy SERVO1–8/JSON 0–7 hiện tại chỉ xác định ánh xạ của phiên mô phỏng. [Ánh xạ baseline](../external/README.md#ánh-xạ-pwm)

### Quyền điều khiển và hai backend

- **A · ArduSub.** Launch hiện gọi `gazebo_launch(..., direct_thrusters=False)`, dùng partition riêng và khóa phiên SITL. ArduSub sở hữu mixer và xuất PWM qua JSON. Patch T200 chuyển PWM thành lực và chặn lệnh cũ khi reset hoặc mất kết nối. Thuật toán cấp cao có thể đi qua setpoint MAVLink khi mode phù hợp. Một mode biên dịch trong firmware chỉ tái sử dụng lõi sau khi xác minh giao diện, bộ lập lịch và toolchain Navigator.
- **B · Custom Controller.** Tạo phiên riêng dùng cùng model/world, cảm biến và adapter nhưng có đường ước lượng, điều khiển và phân bổ riêng. Launch Harmonic trực tiếp hiện bridge tám topic lực và Gazebo giữ lệnh cuối. Bổ sung đường chấp hành có watchdog trước khi dùng cho điều khiển tự động. Adapter chấp hành phải là nguồn phát duy nhất vào topic motor trong partition của phiên; tắt đường raw command và plugin ArduPilot trong phiên Custom.
- Chọn backend khi khởi động và cấp quyền cho một chủ thể tại đích chấp hành, gồm quyền sở hữu thiết bị xuất PWM khi chạy trên Pi. Chuyển backend qua disarm, đưa tất cả đầu ra về trung tính, xác nhận nguồn cũ đã nhả quyền rồi mới cấp quyền và arm lại. Kiểm thử lệnh đến từ hai nguồn, timeout, pause/reset, khôi phục kết nối và quyền người vận hành giành lại điều khiển. Phân biệt giành quyền trong cùng backend với chuyển backend.
- Giữ watchdog, kiểm tra tuổi và tính hợp lệ cảm biến, E-stop, giới hạn lực/PWM và đường disarm ở nơi có thể vô hiệu hóa đầu ra khi tiến trình điều khiển chết. Định nghĩa hành vi từng mode khi mất DVL, mất kết nối hoặc mất đồng hồ. Xác minh chuyển sang mode còn đủ cảm biến hoặc trạng thái an toàn đã định nghĩa cho nhiệm vụ, cùng điều kiện phục hồi rõ ràng.

## Nền tảng C++ độc lập

Trước giai đoạn này, dữ liệu và lệnh đi giữa các plugin Gazebo, topic ROS 2 và backend ArduSub bằng kiểu riêng của từng giao diện. Workspace hiện có thêm một thư viện C++17 để thống nhất ranh giới cho thuật toán mới. Các launch và luồng vận hành hiện tại tiếp tục dùng giao diện cũ.

| File | Vai trò |
| --- | --- |
| [CMakeLists.txt](../src/rov2_core/CMakeLists.txt) | Target `rov2_core` và CTest độc lập. Dùng `add_subdirectory` khi adapter cần liên kết lõi. |
| [frames.hpp](../src/rov2_core/include/rov2/frames.hpp) | Đổi vectơ, quaternion và covariance giữa ENU/FLU và NED/FRD. Tính vận tốc tại gốc thân từ vận tốc tại cảm biến. |
| [data.hpp](../src/rov2_core/include/rov2/data.hpp) | Kiểu cho sáu nhóm dữ liệu, clock/epoch, chu kỳ lấy mẫu quan sát được, độ trễ và kiểm tra tuổi/thứ tự mẫu. |
| [sensor_conversions.hpp](../src/rov2_core/include/rov2/sensor_conversions.hpp) | Chuyển trục cho IMU và DVL FLU thẳng trục thân, giải mã quy ước Range của Ping Altimeter. Đây là các hàm thuần C++ để adapter gọi. |
| [controller.hpp](../src/rov2_core/include/rov2/controller.hpp) | Điểm vào `Controller::update` và `reset`, setpoint theo mode và đầu ra có trạng thái. |
| [actuation.hpp](../src/rov2_core/include/rov2/actuation.hpp) · [actuation.cpp](../src/rov2_core/src/actuation.cpp) | Wrench thân FRD, thứ tự T1–T8, đổi lệnh chuẩn hóa thành lực theo giới hạn hai chiều và cổng chấp hành có watchdog. |
| [core_test.cpp](../src/rov2_core/test/core_test.cpp) | Kiểm tra đổi trục và dấu, dữ liệu lỗi/quá hạn, epoch, map T200, quyền sở hữu và các nhánh dừng an toàn. |

### Ánh xạ nguồn đo

| Nguồn hiện tại | Quy tắc khi nối với lõi |
| --- | --- |
| IMU trong Gazebo–SITL | Dùng gia tốc riêng và gyro của cảm biến, hiện là FRD. Chỉ gọi `imu_from_flu` cho nguồn FLU thẳng trục thân. Giữ timestamp lấy mẫu và thời gian nhận. |
| Áp suất/độ sâu ArduSub | Lấy từ áp suất hoặc ước lượng độ sâu có mốc mặt nước đã xác định. Adapter áp suất chịu trách nhiệm mô hình chuyển đổi và hiệu chuẩn. Điền áp suất bằng Pa khi có số đo. `/odom` world không cấp độ sâu cho bộ điều khiển. |
| DVL ROS | Ghép `/rov2/dvl/velocity` và `/rov2/dvl/status` theo stamp lấy mẫu. Ánh xạ `NO_BOTTOM_LOCK` và `NO_DATA` thành `no_bottom_lock` và `missing`. Đổi phần covariance tuyến tính và vận tốc FLU, lưu vị trí lắp FRD. Bù vận tốc quay khi sử dụng tại tâm thân. |
| Ping Altimeter ROS | Dùng `/rov2/altimeter/range`. Ánh xạ `+Inf` thành `no_echo`, `-Inf` thành `below_range`, NaN thành `invalid`. Giữ khoảng cách xiên, giới hạn đo và ngoại chuẩn. |
| Ping360 | Với mỗi profile cường độ, giữ số đếm byte, góc tia theo sensor, tâm bin đầu, bước bin theo mét và stamp lấy mẫu. Adapter dùng cấu hình tốc độ âm, góc zero và hướng quay của nguồn. Lát `LaserScan` hiện tại đi vào `Ping360Scan` dưới dạng dãy khoảng cách theo góc có trạng thái hồi âm riêng. Chuyển dấu bước góc nếu trục quay của thông điệp ngược với trục cảm biến đã chọn. Giữ `Ping360Beam` ở trạng thái thiếu khi adapter chỉ nhận lát scan. |
| Ước lượng | Đưa trạng thái EKF3 hoặc estimator riêng vào `EstimatedState`, với chất lượng và stamp riêng từng trường. Chuyển world/body về NED/FRD khi cần. Dữ liệu OdometryPublisher của Gazebo chỉ phục vụ chấm kết quả. |

Adapter giữ stamp trước của dòng đã nhận để phát hiện mẫu lặp hoặc sai thứ tự. Khi clock mô phỏng reset, tăng epoch và xóa lịch sử. Nếu thiết bị chỉ cung cấp thời điểm nhận, adapter phải công bố nguồn timestamp và chính sách chất lượng thay vì báo độ trễ đo được. Tuổi dùng stamp lấy mẫu, đồng hồ phải cùng miền và epoch. Trạng thái payload và dữ liệu số vẫn cần kiểm tra theo cảm biến và mode. `ControlInput::step` là khoảng thời gian giữa hai lần điều khiển. Controller kiểm tra giới hạn dt và những mẫu bắt buộc cho mode trước khi tạo lệnh.

### Tích hợp cổng chấp hành

`ActuatorGate` thuộc vòng lặp tuần tự của **một đích chấp hành** và chỉ nhận lệnh của backend được chọn khi khởi tạo. Adapter gọi `arm` rõ ràng, gửi lệnh có thời điểm phát theo steady clock của đích, rồi gọi `tick` và dùng kết quả của tick làm khung duy nhất được phép ghi ra cơ cấu chấp hành. Lệnh cũ từ trước khi arm, lệnh quá hạn, đầu vào không hợp lệ và mất kết nối đưa đầu ra về trung tính. Khôi phục cần arm lại. E-stop cần xóa chốt và arm lại. Phạm vi clamp từng kênh do cấu hình cấp. Mỗi đầu mút normalized-to-force do backend cung cấp theo cấu hình, với dấu dương theo hướng lực dương mô hình. PWM và ánh xạ kênh thực thuộc adapter được hiệu chuẩn.

Cổng hiện được kiểm thử trong thư viện. Quyền sở hữu xuyên tiến trình phải được hoàn tất tại đích chấp hành bằng một writer duy nhất và khóa tài nguyên hoặc cách ly transport. Với phiên Custom tương lai, bỏ nguồn topic lệnh trực tiếp và plugin ArduPilot khỏi partition đó. Với ArduSub mặc định, tiếp tục dùng khóa phiên, mixer, watchdog JSON và failsafe có sẵn. Watchdog thư viện chỉ có tác dụng khi vòng lặp đích vẫn chạy. Khi tích hợp, bố trí watchdog tại tầng còn hoạt động nếu tiến trình controller chết và kiểm tra đầu ra thực sự về trung tính. Adapter cũng cần đưa gate về disarm khi reset phiên mô phỏng.

### Kiểm thử ngắn

```bash
core_build=$(mktemp -d /tmp/rov2-core.XXXXXX)
cmake -S src/rov2_core -B "$core_build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$core_build" --parallel 2
ctest --test-dir "$core_build" --output-on-failure
```

Đã kiểm tra bằng GCC 11.4 trên x86-64. Với ARM64, build cùng thư mục nguồn bằng CMake native trên Pi hoặc cung cấp toolchain cross-compile qua `CMAKE_TOOLCHAIN_FILE` và chạy bài test trên ARM64. Đợt này chưa có toolchain hoặc thiết bị ARM64 để xác minh. Giai đoạn tiếp theo là nối adapter mô phỏng thụ động, kiểm tra timestamp và nguồn phép đo, rồi tích hợp cổng tại đích chấp hành của phiên Custom khi có bài toán điều khiển.

## Khoảng cách mô phỏng và thực tế

| Nhóm | Việc cần chuẩn hóa và hiệu chuẩn |
| --- | --- |
| Vật lý | Dùng cấu hình có nguồn gốc cho khối lượng, quán tính, trọng tâm, tâm nổi, thể tích, Added Mass và cản. Đối chiếu cấu hình tải thực và dữ liệu thả trôi/thử lực. Các hệ số thủy động hiện tại là giả định. |
| T200 và ESC | Baseline 16 V dùng khoảng −40,21 đến +51,48 N, vùng chết 0,196 N và nội suy PWM từng nửa dải trong SITL. Ghi riêng điện áp, giới hạn, đường cong thuận/nghịch, vùng chết, tốc độ thay đổi và thời gian đáp ứng. Hiệu chuẩn theo motor/ESC và xác nhận map T1–T8 trước khi arm. |
| Cảm biến | Tách nhiễu, bias/drift, rate, latency, jitter, dropout, ngoại chuẩn và khoảng cách hữu dụng theo profile. Mô phỏng mất bottom lock và gián đoạn dữ liệu độc lập. Bổ sung áp suất có nhiễu và hiệu chuẩn, cùng nguồn hướng phù hợp, theo nhu cầu của thuật toán. |
| Môi trường | Dòng chảy hiện là vectơ ngang đồng nhất. Hình học phần chìm Cầu Mới, đáp ứng âm học và hệ số liên hệ NTU với ảnh là giả định. Dùng dữ liệu thực địa để hiệu chỉnh. Tách thông số khảo sát, cảm biến và điều khiển để có thể thay đổi từng nhóm trong kiểm thử. |

Mỗi tham số cần giá trị, đơn vị, nguồn, điều kiện, trạng thái giả định hoặc đã đo, và phiên bản hiệu chuẩn. Dùng Ground Truth và log thế giới để chấm sai số hoặc tạo phép đo. Cấp phép đo và ước lượng qua các đường dữ liệu riêng để có thể kiểm tra nguồn gốc của từng đầu vào.

## Thứ tự triển khai

| Giai đoạn | Công việc | Tiêu chí chuyển bước |
| --- | --- | --- |
| **Đã thực hiện · định hướng** | Kiểm kê workspace, xác định ranh giới và lưu tài liệu, bổ sung quy tắc gốc. | Đối chiếu tài liệu với mã và cấu hình hiện tại. |
| **Hiện tại · hợp đồng và lõi** | Chuẩn hóa mẫu đo, frame, clock, đầu ra và cổng chấp hành độc lập. | Build và kiểm thử ngắn trên x86-64 đã đạt. Xác nhận ARM64 khi có toolchain hoặc Pi. |
| **Sau đó · Custom trong Gazebo** | Nối IMU/áp suất từ mô phỏng, triển khai gate chấp hành một chủ thể, rồi kiểm tra giữ độ sâu trong world đơn giản. Phát lại log trước khi mở rộng estimator và allocator cho nhiều mode. | Đầu vào truy được về phép đo. Phát hiện nguồn lệnh thứ hai, timeout, mất cảm biến và reset. Kiểm thử đầu ra an toàn trước bài chạy tự động. |
| **Sau đó · kịch bản thực tế** | Tăng từng yếu tố nhiễu, bias, độ trễ, dropout và sai tham số. Thử tại Cầu Mới với dòng chảy và sonar/camera theo nhiệm vụ. Đối chiếu ArduSub bằng cùng thế giới, mục tiêu, điều kiện và giới hạn lực, công bố mọi khác biệt về nguồn ước lượng và tín hiệu đặt. | Ghi sai số xác lập, RMSE, thời gian đáp ứng/xác lập, quá điều chỉnh, ổn định và chống nhiễu, mức lực và bão hòa, tải CPU/bộ nhớ, jitter và số chu kỳ quá hạn. Đặt ngưỡng đạt theo mục tiêu của từng thuật toán trước khi chạy. |
| **Sau khi xác nhận thiết bị · ARM64 và xe thật** | Xác minh Navigator, BlueOS, model/giao thức cảm biến, nguồn và đấu nối. Build lõi từ cùng revision, kiểm tra replay và timing trên Pi 4, viết adapter phần cứng, thử bench với đầu ra bị cô lập, rồi thử HIL và thử nước có giám sát. | Đo thời gian xử lý và ổn định chu kỳ trên Pi. Xác nhận từng kênh, arm/disarm, E-stop, watchdog, giới hạn, mất DVL/liên lạc, đường giành quyền và phục hồi trước khi cấp quyền cho thuật toán thử nghiệm. |

Ưu tiên bài ngắn và headless cho phần điều khiển. Bật render khi bài thử cần dữ liệu như sonar hoặc camera, dùng 480p cho kịch bản Cầu Mới khi đủ cho mục tiêu. Hoãn Mode 22, thay firmware, driver phần cứng và mô hình hóa chi tiết cho đến khi nhu cầu và điều kiện của giai đoạn tương ứng được xác định.
