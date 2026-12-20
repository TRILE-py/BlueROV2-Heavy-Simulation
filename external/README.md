# ArduSub SITL độc lập

Máy kiểm thử dùng Ubuntu 22.04.5 và GCC 11.4.0. ArduSub lấy từ [bản phát hành chính thức Sub-4.7.2](https://github.com/ArduPilot/ardupilot/releases/tag/Sub-4.7.2), commit `fb773567896014da007bca58358704d4a0d8516f`.

- `ardupilot/` chứa checkout upstream và binary `build/sitl/bin/ardusub`.
- `.sitl-python/` chứa pymavlink 2.4.49 cho kiểm thử MAVLink cục bộ.
- `sitl-run/` chứa trạng thái giả lập và log. Mỗi thư mục chạy giữ tham số riêng.
- `COLCON_IGNORE` tách cây SITL khỏi quá trình tìm package của colcon.

## Khởi động

Từ terminal đầu tiên, chạy firmware với mô hình tàu lặn tích hợp sẵn và gửi MAVLink tới loopback.

```bash
cd ~/rov2_ws/external
mkdir -p sitl-run/manual
cd sitl-run/manual
../../ardupilot/build/sitl/bin/ardusub \
  --model vectored_6dof \
  --defaults ../../ardupilot/Tools/autotest/default_params/sub-6dof.parm \
  --instance 13 --serial0 udpclient:127.0.0.1:14678
```

Từ terminal thứ hai, nhận heartbeat.

```bash
cd ~/rov2_ws
PYTHONPATH="$PWD/external/.sitl-python" MAVLINK20=1 python3 - <<'PY'
from pymavlink import mavutil

link = mavutil.mavlink_connection("udpin:127.0.0.1:14678")
heartbeat = link.wait_heartbeat(timeout=15)
if heartbeat is None:
    raise SystemExit("Không nhận được MAVLink heartbeat trong 15 giây")
print(heartbeat)
PY
```

Dừng SITL bằng `Ctrl+C`. Frame `VECTORED_6DOF` đọc từ tham số `FRAME_CONFIG=2`, dành cho BlueROV2 Heavy với tám động cơ. Mô phỏng ở bước này sử dụng backend nội bộ của ArduSub. [Tài liệu frame ArduSub](https://ardupilot.org/sub/docs/sub-frames.html)

## Build lại từ checkout hiện tại

```bash
cd ~/rov2_ws/external/ardupilot
git submodule update --init --depth 1 --recursive --jobs 4 \
  modules/waf modules/mavlink modules/littlefs modules/lwip \
  modules/DroneCAN/DSDL modules/DroneCAN/pydronecan \
  modules/DroneCAN/dronecan_dsdlc modules/DroneCAN/libcanard
CC=/usr/bin/gcc CXX=/usr/bin/g++ ./waf configure --board sitl --disable-tests --no-submodule-update
./waf sub -j4
```

## Kết quả kiểm thử ngày 03-12-2026

- `./waf sub -j4` build thành công. MAVLink trả heartbeat kiểu `MAV_TYPE_SUBMARINE` và firmware chính thức `4.7.2` với mã commit rút gọn `fb773567`.
- `FRAME_CONFIG=2`. `SERVO1_FUNCTION` đến `SERVO8_FUNCTION` lần lượt là 33 đến 40, tương ứng Motor1 đến Motor8 trong firmware.
- `AHRS_EKF_TYPE=3`, `EK3_ENABLE=1`, và `EKF_STATUS_REPORT` báo đã có vị trí ngang tuyệt đối trong SITL. Tham số PID mẫu `ATC_RAT_RLL_P=0.135`.
- Firmware công bố 11 chế độ qua `AVAILABLE_MODES`: Stabilize, Acro, Depth Hold, Auto, Guided, Circle, Surface, Position Hold, Manual, Motor Detection, Surftrak.
- Manual, Stabilize, Depth Hold, Position Hold và Guided đều được xác nhận qua ACK và heartbeat khi SITL ở trạng thái disarmed. Position Hold và Guided cần đợi EKF sẵn sàng. Auto từ chối chuyển chế độ trong phiên kiểm thử vì chưa nạp mission.
- Phép thử kiểm tra nhận dạng, cấu hình và chuyển chế độ. Quỹ đạo, hiệu năng PID và chiều lực của các động cơ Gazebo thuộc giai đoạn tích hợp sau.

Log build nằm trong `sitl-run/build.log`. Kết quả MAVLink nằm trong `sitl-run/mavlink-smoke-final.log`.

## ArduSub và Gazebo Harmonic

Launch `rov2_ardusub.launch.py` chạy firmware ArduSub 4.7.2 với backend JSON và Gazebo Harmonic 8.15.0. Plugin [ArduPilot/ardupilot_gazebo](https://github.com/ArduPilot/ardupilot_gazebo/tree/f116b03552d05c8d0b0bed5ed67033a1183121d1) được ghim ở commit `f116b03552d05c8d0b0bed5ed67033a1183121d1`. CMake áp [bản vá T200](../src/rov2_gazebo/patches/ardupilot-gazebo-t200.patch) lên bản sao trong thư mục build. Bản vá chuyển PWM sang lực và xử lý lệnh cũ khi reset hoặc mất gói.

```bash
cd ~/rov2_ws
source /opt/ros/humble/setup.bash
source install_humble/setup.bash
source src/rov2_gazebo/scripts/setup_harmonic_local.bash
ros2 launch rov2_gazebo rov2_ardusub.launch.py
```

Thêm `gui:=false` để chạy headless. Launch tạo Gazebo partition riêng cho mỗi lần chạy và in tên partition khi khởi động. ArduSub dùng ROS domain 43 mặc định. Dùng `ros_domain_id:=<ID>` để chọn domain khác và đặt cùng `ROS_DOMAIN_ID` trong các terminal chạy lệnh ROS. Bridge lấy clock từ `/world/underwater/clock` và phát vào `/clock` của domain đó. Gazebo nhận JSON trên UDP loopback 9012 và QGroundControl nhận MAVLink trên UDP loopback 14678. Nhấn Ctrl+C hoặc đóng cửa sổ Gazebo rồi đợi launch thoát hẳn trước khi mở lại.

SITL từ checkout này chỉ cho Arm thông thường sau khi EKF3 đã căn chỉnh hướng xong, nếu EKF3 là bộ ước lượng được cấu hình. Khi bật DVL, SITL cũng đợi gốc tọa độ do bridge cấp. Nếu nhận `Waiting for EKF3 yaw alignment` hoặc `Waiting for EKF3 origin`, đợi hoàn tất rồi Arm lại. Thời gian chờ thực tế có thể dài hơn khi GUI và camera làm chậm thời gian mô phỏng. Dùng `camera_profile:=480p` để giảm tải camera hoặc `camera:=false` để kiểm tra riêng phần vật lý.

### Dữ liệu mô phỏng

IMU đặt trên `base_link` trả gyro và gia tốc theo FRD. Pose, vận tốc và quaternion trong JSON dựa trên trạng thái mô phỏng trực tiếp. Phép đổi thế giới Gazebo ENU sang NED là `(E,N,U) → (N,E,−U)`. Phép đổi thân FLU sang FRD là `(F,L,U) → (F,−L,−U)`. ArduSub suy ra áp suất nước và các tín hiệu SITL như GPS và từ kế từ trạng thái mô phỏng. GPS này là lý tưởng, kể cả khi ROV ở dưới nước. Áp suất dùng mô hình của ArduSub với mốc mặt nước `z=0`, nhiễu barometer tắt trong cấu hình tích hợp.

JSON truyền dấu thời gian của Gazebo. Chế độ không lockstep cho phép Gazebo tiếp tục chạy khi mất SITL. Reset World đưa thời gian Gazebo về đầu, còn bộ đếm khởi động của firmware tiếp tục tăng. Đầu ra giữ 0 N sau reset hoặc mất kết nối cho đến khi plugin nhận lại một khung cả tám PWM ở trung tính. Reset World có thể giữ trạng thái Arm của firmware.

### Ánh xạ PWM

Từng kênh dùng mức 1100 / 1500 / 1900 µs ứng với +51,48 / 0 / −40,21 N trong Gazebo. Nội suy tuyến tính theo từng nửa dải. Dấu đảo để khớp bộ phân bổ `VECTORED_6DOF` với trục dương các T200 của model hiện tại. Giới hạn này dùng từ mô hình 16 V đã có. Nội suy PWM là giả định và vùng chết lực 0,196 N vẫn do plugin Thruster hiện có xử lý.

| Đầu ra ArduSub | Kênh JSON / chỉ số motor test board | Gazebo | Dấu quay khi lực dương |
| --- | ---: | --- | --- |
| SERVO1 / Motor1 | 0 | T1 | + |
| SERVO2 / Motor2 | 1 | T2 | + |
| SERVO3 / Motor3 | 2 | T3 | − |
| SERVO4 / Motor4 | 3 | T4 | − |
| SERVO5 / Motor5 | 4 | T5 | + |
| SERVO6 / Motor6 | 5 | T6 | − |
| SERVO7 / Motor7 | 6 | T7 | − |
| SERVO8 / Motor8 | 7 | T8 | + |

### Build lại plugin

Các header bổ sung nằm ở `external/.gazebo-deps/`. Dùng `rapidjson-dev` Jammy 1.1.0+dfsg2-7 và header của `libgz-common5-graphics-dev`, `libgz-common5-io-dev` phiên bản 5.9.0-1~jammy trùng runtime hiện có. Giải nén các gói bằng `dpkg-deb -x <gói.deb> external/.gazebo-deps`. Build chỉ biên dịch system plugin JSON.

```bash
cd ~/rov2_ws
source /opt/ros/humble/setup.bash
source src/rov2_gazebo/scripts/setup_harmonic_local.bash
CMAKE_BUILD_PARALLEL_LEVEL=3 colcon --log-base log_humble build \
  --base-paths src --build-base build_humble --install-base install_humble \
  --packages-select rov2_gazebo --cmake-args -DROV2_BUILD_SITL=ON
```

### Kiểm thử tích hợp ngày 03-12-2026

- Gazebo mở cửa sổ 3D, ROS nhận 100 mẫu odometry và ArduSub trả heartbeat. Launch Harmonic độc lập cũng nhận odometry và giữ subscriber điều khiển T1.
- Pymavlink arm/disarm đúng theo heartbeat. Tám đầu ra đều về 0 N ở trung tính hoặc khi disarm. Hai đầu dải được đo riêng cho từng T200, với độ lớn tốc độ quay 369,5 rad/s tại +51,48 N và 326,6 rad/s tại −40,21 N.
- Xung Manual khoảng 0,55 giây đổi vận tốc theo FLU lần lượt +0,789 / −0,907 m/s theo surge, −0,709 / +0,823 m/s theo sway phải/trái, +0,641 / −0,546 m/s theo heave lên/xuống và −2,233 / +2,290 rad/s theo yaw phải/trái.
- Hướng lý tưởng theo `SIMSTATE` là 90° NED khi odometry báo 0° ENU. Ở mẫu đầu sau khi arm, `ATTITUDE` của EKF báo 77,2°. Phép thử trục dùng `SIMSTATE` và odometry để đối chiếu hai hệ tọa độ.
- Reset trả `/clock` từ 29,401 s về đầu. Sau 1,406 s mô phỏng mới, ROV ở z = −1,914 m với 0 N, và bộ đếm firmware tăng từ 29,303 lên 30,903 s. Lệnh tiến sau reset tăng vận tốc dọc 0,758 m/s.
- Tạm dừng tiến trình SITL trong lúc có lực đẩy làm tám lệnh về 0 N sau khoảng 0,145 s trên máy này. Launch tích hợp có watchdog 250 ms và xử lý timeout của plugin upstream.

Log định lượng nằm trong `sitl-run/gazebo/mavlink-integration-check.log`.

- Phép thử bổ sung ghi nhận Roll phải +3,408 rad/s và Pitch lên −2,038 rad/s theo FLU. Reset khi giữ lệnh tiến khóa cả tám đầu ra ở 0 N cho đến khung trung tính.
- Cấu hình dùng MAVLink làm nguồn lái bằng `SIM_RC_FAIL=1` để bỏ xung RC ảo. Sau khi ngừng `MANUAL_CONTROL` trong khi heartbeat GCS vẫn hoạt động, firmware ghi `Lost manual control` và heartbeat xác nhận Disarm. Tham số timeout là 3 s, và lần đo đọc được heartbeat Disarm trong khoảng 4 giây mô phỏng.
- Xem phép thử bổ sung tại `sitl-run/gazebo/mavlink-reset-active-check.log`.
- Lượt xác minh cuối dùng clock của world và remap qua `/clock`. Clock đi từ 7,392 s về đầu, firmware tiếp tục từ 7,303 lên 8,903 s. Sau khi ngắt JSON, đầu ra về 0 N trong 0,143 s và vẫn giữ 0 N khi kết nối lại với lệnh tiến đang được gửi. Qua trung tính rồi gửi lại lệnh tiến thì lực phục hồi. Xem `sitl-run/gazebo/mavlink-json-reconnect-check.log`.

## QGroundControl cho mô phỏng

Chạy launch ArduSub–Gazebo ở trên. Từ terminal thứ hai, mở [QGroundControl v5.0.8](https://github.com/mavlink/qgroundcontrol/releases/tag/v5.0.8) bằng lệnh sau.

```bash
cd ~/rov2_ws
./external/run-qgroundcontrol.sh
```

AppImage x86_64 nằm trong `external/qgroundcontrol/`. SHA-256 xác minh theo GitHub là `06969c67ef58ea063def0a8271447a1cc385438c4a7df36813315b4475146737`. Script dùng chế độ tự giải nén của AppImage và profile riêng trong workspace. Bản AppImage cũ đã có trên máy vẫn được giữ lại.

QGroundControl tự lắng nghe **UDP 14678** và học địa chỉ trả lời từ gói đầu tiên mà SITL gửi đến `127.0.0.1:14678`. Nếu thay đổi profile, kiểm tra mục **Application Settings → Comm Links**, dùng UDP và Listening Port 14678. Chạy một chương trình nhận MAVLink trên cổng này trong mỗi phiên.

- **Fly View** hiện trạng thái, chế độ, la bàn, vận tốc và độ cao tương đối. Khi odometry nằm dưới mốc mặt nước của SITL, độ sâu tương đối là đối dấu với độ cao. Đây là độ sâu mô phỏng tương đối với mốc, không phải khoảng cách tới đáy.
- **Analyze Tools → MAVLink Inspector → ATTITUDE** hiện Roll, Pitch và Yaw theo radian. `GLOBAL_POSITION_INT` hiện `relative_alt` theo mm, vận tốc theo cm/s và `hdg` theo phần trăm độ. `LOCAL_POSITION_NED` hiện vận tốc NED theo m/s.
- **Vehicle Configuration → Summary** ghi ArduSub 4.7.2, commit `fb773567`, frame Vectored 6DOF. Mục **Parameters** đọc được tham số từ firmware. Trang Summary có thể cảnh báo thiếu `ARMING_CHECK` mà giao diện cũ mong đợi. Giữ nguyên cấu hình arming của firmware.
- Đã thử trên giao diện việc chọn **Manual**, **Stabilize** và **Depth Hold**, cùng **Arm** và **Disarm** có xác nhận. Đây là kiểm thử chấp nhận lệnh và cập nhật trạng thái, chưa đo hiệu năng ổn định hoặc giữ độ sâu.

## Lái ROV bằng bàn phím

Khởi động `ros2 launch rov2_gazebo rov2_ardusub.launch.py` như trên. Mở QGroundControl bằng `./external/run-qgroundcontrol.sh` ở terminal riêng. Từ terminal thứ ba, chạy:

```bash
cd ~/rov2_ws
./external/run-rov2-keyboard.sh
```

Cửa sổ bàn phím dùng Tk và X11, đọc phím vật lý để xử lý nhấn giữ và nhấn đồng thời. QGroundControl vẫn kết nối UDP loopback 14678. Bàn phím dùng UDP loopback 14679 trên cổng MAVLink thứ hai của SITL. Để bàn phím là nguồn lái duy nhất, tắt Virtual Joystick và ngắt joystick trong QGroundControl nếu đã bật. Hai cửa sổ vẫn có thể mở đồng thời.

| Phím | Chức năng |
| --- | --- |
| W / S | Tiến / lùi |
| A / D | Sang trái / phải |
| ↑ / ↓ | Nổi / lặn |
| ← / → | Xoay trái / phải |
| Q / E | Roll trái / phải |
| R / F | Ngẩng / cúi |
| + / − | Tăng / giảm một bước gain. Có thể dùng = thay cho + |
| 1 / 2 / 3 | Manual / Stabilize / Depth Hold |
| 4 | Chuyển giữa Position Hold và Depth Hold |
| F8 / F9 | Arm khi đã nhả các phím lái / Disarm |
| Space | Trung tính. Nhả hết phím để lái tiếp |
| Esc | Trung tính, yêu cầu Disarm nếu SITL còn kết nối và đang Arm, rồi thoát |

Ứng dụng gửi `MANUAL_CONTROL` ở 20 Hz khi cửa sổ có focus và còn heartbeat. Các cặp phím ngược nhau triệt tiêu. ArduSub xử lý các trục chính, gain và Motor Mixer. Phím gain dùng BTN11/BTN12 đúng cấu hình BlueROV2 6DOF hiện tại. Roll/Pitch dùng hai trường mở rộng của MAVLink, theo gain mà firmware báo qua `PilotGain`. Position Hold chỉ được ArduSub chấp nhận khi có ước lượng vị trí hợp lệ.

Mất focus hoặc heartbeat quá 2,5 giây đưa lệnh về trung tính và ngừng gửi `MANUAL_CONTROL`. Khi kết nối hoặc focus trở lại, hãy nhả hết phím trước khi lái. Khi mất tín hiệu, cấu hình failsafe sẵn có vẫn quyết định hành vi của SITL. Trong các chế độ có điều khiển tự động, trung tính là thả cần lái về giữa và bộ điều khiển vẫn có thể tạo lực để giữ trạng thái.

Cách ánh xạ dựa trên [Blue Robotics](https://bluerobotics.com/learn/bluerov2-operation/), [nút joystick của ArduSub](https://ardupilot.org/sub/docs/buttons.html) và [hướng dẫn joystick QGroundControl](https://docs.qgroundcontrol.com/Stable_V5.0/en/qgc-user-guide/setup_view/joystick.html).

## Kiểm chứng Stabilize và Depth Hold

Kết quả ngày 03-12-2026 với ArduSub 4.7.2 và Gazebo Harmonic 8.15.0. Không đổi PID, EKF, hệ số vật lý, T200 hay failsafe. Thông số đọc được lưu trong [CSV tham số](sitl-run/control-check/controller-parameters.csv).

- [Đồ thị PDF](sitl-run/control-check/control-plots.pdf), [dữ liệu đồng bộ CSV](sitl-run/control-check/telemetry.csv) và [bảng chỉ số CSV](sitl-run/control-check/metrics.csv).
- Ground truth lấy từ odometry Gazebo, đổi góc ENU/FLU sang NED/FRD và lấy độ sâu bằng `-z`. Ước lượng và setpoint được đọc độc lập từ MAVLink/DataFlash. File DataFlash của lượt chính là `sitl-run/gazebo/logs/00000016.BIN`. Đồ thị dùng `ATT.DesRoll/DesPitch/DesYaw` và `PSCD.TPD/PD`. Đồng bộ PSCD theo thời gian boot từ bản tin ATTITUDE.
- Stabilize bắt đầu bài nhả cần tại Roll khoảng 9,14° và Pitch 6,16°. Với dải ±1°, hai trục xác lập trong 0,44 và 0,48 s mô phỏng. Khi nhả yaw, góc thực còn dịch khoảng 3,6° trong quá trình hãm rồi giữ ổn định. Trong 3 s cuối, heading thực là 119,21°, EKF báo 121,73° và bộ điều khiển đặt 121,72°.
- Depth Hold dùng lệnh đặt sâu có sẵn của firmware. Gửi mốc trong 6 s mỗi bước, sau đó giữ cần trung tính và dừng gửi mốc trong 8 s. Các mốc 1, 2, 3 m cho giá trị thực xác lập lần lượt 1,031 / 2,006 / 2,982 m. Biên ±5 cm cho thời gian xác lập 1,28 / 2,40 / 2,70 s tính từ đầu bước. Sai số xác lập là trung bình 3 s cuối. Dao động là biên đỉnh–đỉnh trong cùng cửa sổ. Quá điều chỉnh tính theo độ vượt mốc theo chiều bước.
- Sau khi nhả nổi và nhả lặn, sai số độ sâu thực so với mốc firmware chốt đạt tối đa 2,3 và 3,0 cm trong đoạn giữ. Bài nhiễu tại 2 m dùng lực 12 N hướng xuống và mô-men thế giới +1,4 / −1,0 N·m quanh X/Y trong khoảng 2,2 s mô phỏng. Sai lệch đỉnh là 2,82 cm theo độ sâu, 2,06° Roll và 0,27° Pitch. Roll trở lại dải ±1° sau 1,06 s kể từ khi bỏ nhiễu. Độ sâu ở trong dải ±5 cm suốt bài.
- Đã mở lại QGroundControl và Gazebo cùng cửa sổ bàn phím, xác nhận heartbeat đổi sang Stabilize, Depth Hold rồi Manual. Chờ hiệu chuẩn áp suất sau khi khởi động trước khi chọn Depth Hold.

## Camera trước và video QGroundControl

Lệnh `ros2 launch rov2_gazebo rov2_ardusub.launch.py` bật camera ở 1280 × 720 với x264. Gazebo đặt 30 FPS theo thời gian mô phỏng. Dùng `camera_gpu:=true` để thử RTX 3050/NVENC hoặc `camera_profile:=480p` để chạy 848 × 480. Dùng `camera:=false` nếu muốn tắt camera. Mở QGroundControl bằng `./external/run-qgroundcontrol.sh`. Trong **Application Settings → Video**, chọn **UDP h.264 Video Stream**, cổng **5600** và giải mã phần mềm. Video mặc định chỉ gửi tới loopback. Telemetry vẫn qua UDP 14678.

| Phím | Chức năng |
| --- | --- |
| I / K | Giữ để nghiêng camera lên / xuống, nhả để giữ góc |
| O | Trả camera về giữa |

Các phím gửi nút joystick MAVLink qua ArduSub. Mô hình dùng SERVO10, PWM 1100–1900 µs và giữa 1500 µs. Vị trí sensor trước cửa kính được ước lượng tại (0,245; 0; 0,055) m theo FLU. Góc nhìn ngang dưới nước 110° và hành trình ±90° dựa trên [Blue Robotics](https://bluerobotics.com/store/rov/bluerov2/). ROS 2 nhận `/rov2/camera/image_raw` và `/rov2/camera/camera_info` qua bridge khi có subscriber. CameraInfo dùng frame `rov2_camera_optical`. Camera mô phỏng chưa có TF động theo góc nghiêng.

Khi build lại package camera, dùng `colcon build --build-base build_humble --install-base install_humble --packages-select rov2_gazebo --cmake-args -DROV2_BUILD_CAMERA=ON` với môi trường Harmonic đã thiết lập. Plugin build từ checkout `external/ardupilot_gazebo`, commit `f116b03552d05c8d0b0bed5ed67033a1183121d1`, và patch của workspace. Headers GStreamer và các module runtime được giữ trong `external/.gazebo-deps`. Cần GStreamer core và plugins-base development, GstVideo, x264, RTP H.264 và H.264 parser. NVENC là tùy chọn khi GPU và driver hỗ trợ.

[Nhật ký kiểm thử RTX](sitl-run/camera-check/720p-rtx.log) ghi nhận khoảng 22–27 FPS giải mã, RTF 0,72–0,93, video tiếp tục sau Reset World và hình đổi theo các chuyển động tiến, lùi, xoay, nổi và lặn. [Nhật ký 720p x264](sitl-run/camera-check/720p.log) đo chênh lệch thời điểm nhận ảnh ROS và ảnh UDP giải mã, khoảng 26 ms trung vị và 213 ms p95. Phép đo này chưa bao gồm độ trễ hiển thị trên QGroundControl.

## DVL Bottom Track và EKF3 không GPS

Từ `~/rov2_ws`, nạp Humble, `install_humble/setup.bash` và
`src/rov2_gazebo/scripts/setup_harmonic_local.bash`, rồi chạy:

```bash
ros2 launch rov2_gazebo rov2_ardusub.launch.py dvl:=true
```

Có thể mở `./external/run-qgroundcontrol.sh` và `./external/run-rov2-keyboard.sh`
ở hai terminal khác. DVL dùng cổng MAVLink loopback 14680. Profile có DVL
dùng EEPROM riêng trong `sitl-run/gazebo-dvl`. Bỏ `dvl:=true` để dùng profile
mô phỏng trước đó. Build SITL của package cần `-DROV2_BUILD_SITL=ON`
và thêm `-DROV2_BUILD_CAMERA=ON` cho camera.

```mermaid
flowchart LR
  B[Đáy và 4 tia của Gazebo DVL] --> R[ROS 2: vận tốc, khoảng xiên, Bottom Lock]
  R --> M[Đổi FLU sang FRD và gửi VISION_POSITION_DELTA]
  M --> E[EKF3 ArduSub 4.7.2]
  I[IMU, từ kế và áp suất SITL] --> E
  E --> Q[QGroundControl: vị trí NED và bản đồ]
  G[Odometry Gazebo, chỉ dùng đối chiếu] --> C[CSV và đồ thị]
  R --> C
  E --> C
```

### Cảm biến mô phỏng

| Hạng mục | Giá trị |
| --- | --- |
| Sensor | DopplerVelocityLogSystem của Gazebo Harmonic 8.15.0, Bottom Track |
| Vị trí | Dưới `base_link` 0,16 m, giả định dựng mô hình. Bốn tia hướng xuống |
| Tầm tia | 0,05–50 m theo dải tham chiếu A50. Đây là giới hạn tia xiên của mô phỏng |
| Tia và nhiễu | Bốn tia góc phương vị ±45° và ±135°, lệch 25° so với hướng xuống, khẩu độ 2°. Nhiễu Gaussian giả định σ = 0,003 m/s trên từng tia |
| Tần số và trễ | 10 Hz theo thời gian mô phỏng, đệm 30 ms theo `/clock`. A50 thật có tần số phụ thuộc khoảng cách |
| Mất khóa | Chấp nhận ít nhất ba tia khóa và một nghiệm vận tốc hữu hạn. Khi mất khóa, bridge xuất NaN và dừng gửi MAVLink odometry |
| Đáy | Tái sử dụng đáy phẳng 50 × 50 m có mặt trên ở z = −9,9 m |

Tài liệu gốc gồm [Gazebo Harmonic](https://gazebosim.org/docs/harmonic/comparison/),
[Water Linked A50](https://docs.waterlinked.com/dvl/dvl-a50/) và
[hướng dẫn lắp DVL trên BlueROV2](https://bluerobotics.com/learn/dvl-a50-integration/).

| ROS 2 topic | Nội dung |
| --- | --- |
| `/rov2/dvl/velocity` | `TwistWithCovarianceStamped`, vận tốc tại cảm biến theo FLU, ma trận hiệp phương sai tuyến tính của Gazebo và thời điểm lấy mẫu. Vận tốc góc không đo được |
| `/rov2/dvl/bottom_range` | `sensor_msgs/Range`, khoảng cách xiên tổng hợp của các tia hợp lệ |
| `/rov2/dvl/status` | `DiagnosticArray` có stamp và số tia khóa. Trạng thái `BOTTOM_LOCK`, `NO_BOTTOM_LOCK` hoặc `NO_DATA` khi ngừng nhận mẫu theo thời gian mô phỏng |

### Đường MAVLink và tham số

Adapter pymavlink giữ quy ước `VISION_POSITION_DELTA` của
[driver BlueOS](https://github.com/bluerobotics/BlueOS-Water-Linked-DVL/blob/master/dvl-a50/dvl.py).
Nó nhân vận tốc DVL với khoảng thời gian giữa hai mẫu hợp lệ liên tiếp rồi
đổi `(x, y, z) → (x, −y, −z)` từ FLU sang FRD. ArduSub 4.7.2
đọc bản tin trong `AP_VisualOdom_Backend` và chia delta cho dt trước
khi hợp nhất vận tốc thân trong EKF3. IMU của ArduSub được dùng khi EKF3
hiệu chỉnh vận tốc quay tại vị trí lắp DVL. Dữ liệu covariance được
cung cấp trên ROS 2. Bản tin MAVLink này dùng trường confidence của
firmware, với 100% cho mẫu hợp lệ trong bài thử.

| Tham số profile DVL | Giá trị |
| --- | --- |
| `AHRS_EKF_TYPE`, `EK3_ENABLE` | 3, 1 |
| `GPS1_TYPE`, `GPS2_TYPE`, `SIM_GPS1_ENABLE`, `SIM_GPS2_ENABLE` | 0, 0, 0, 0 |
| `EK3_SRC1_POSXY`, `EK3_SRC1_VELXY` | 0, 6 (ExternalNav) |
| `EK3_SRC1_POSZ`, `EK3_SRC1_VELZ`, `EK3_SRC1_YAW` | 1 (Baro), 6 (ExternalNav), 1 (Compass) |
| `VISO_TYPE`, `VISO_POS_Z`, `VISO_DELAY_MS` | 1, +0,16 m FRD, 30 ms |

Gốc địa lý cố định được thiết lập bằng `SET_GPS_GLOBAL_ORIGIN`. EKF3 tích
phân vận tốc tương đối. Không truyền vị trí hoặc vận tốc lý tưởng từ `/odom`
vào EKF3. Áp suất và từ kế là mô hình SITL hiện có. QGroundControl hiển
thị vị trí và vận tốc ở **Analyze Tools → MAVLink Inspector → LOCAL_POSITION_NED**.
`GLOBAL_POSITION_INT` cung cấp tọa độ tương đối với gốc để vẽ bản đồ.
Không đổi PID hoặc tham số failsafe.

### Kiểm thử

- [PDF](sitl-run/dvl-check/dvl-ekf3.pdf), [CSV tổng hợp](sitl-run/dvl-check/metrics.csv),
  [DVL](sitl-run/dvl-check/dvl-aligned.csv), [EKF](sitl-run/dvl-check/ekf-aligned.csv),
  [Ground Truth](sitl-run/dvl-check/gazebo.csv) và [Bottom Lock](sitl-run/dvl-check/lock.csv).
- [QGroundControl hiển thị vị trí NED](sitl-run/dvl-check/qgroundcontrol-ekf.png)
  và [video cùng bản đồ](sitl-run/dvl-check/qgroundcontrol.png).
- Thử đứng yên ở độ sâu khoảng 2,74 m, tiến, lùi, hai hướng ngang, nổi, lặn,
  xoay tại chỗ và kết hợp trục. Trong các pha này, RMSE vectơ vận tốc DVL
  0,0075 m/s và EKF3 0,0078 m/s, RMSE vectơ vị trí EKF3 0,0247 m.
  Căn thời gian EKF bằng chênh lệch trung vị giữa SITL boot clock và thời gian
  nhận mẫu mô phỏng. Chỉ dùng một tịnh tiến gốc từ pha đứng yên.
- Dời đáy từ z = −10 m xuống z = −70 m và trả lại sau khoảng 9 s mô phỏng.
  Sai lệch ngang tích lũy thêm 0,17 m trong pha mất khóa. EKF3 hợp nhất lại
  sau khoảng 0,18 s tính từ mẫu khóa đầu tiên. Sai số vị trí 3D vẫn gần
  0,25 m sau phục hồi, do vận tốc mới không ràng buộc vị trí tuyệt đối.
- Khi camera x264 720p và phép ghi ROS cùng bật, RTF khoảng 0,44–0,63.
  Phép ghi camera nhận khoảng 5,6–10,6 FPS theo thời gian thực ở các pha chính.
  Đây là FPS của topic ROS, không phải FPS giải mã trên QGroundControl.
- Có thể tái tạo CSV bằng `src/rov2_gazebo/test/dvl_check.py` rồi tạo PDF
  bằng `src/rov2_gazebo/test/dvl_report.py`. Bài thử chiếm cổng 14679, chỉ
  chạy với SITL trong Gazebo, tự Arm, lái ROV, dời đáy và Disarm. Đóng
  ứng dụng bàn phím trước khi chạy. Nạp `MAVLINK20=1`, thêm
  `external/.sitl-python` vào PYTHONPATH và dùng đúng `GZ_PARTITION`
  của launch. Partition mặc định được tạo riêng theo phiên và in trong log. Có thể dùng `partition:=rov2_dvl_check` khi cần tên cố định cho phép thử. Cả hai script nhận đường dẫn thư mục kết quả.

## Position Hold với DVL

Khởi động bằng `ros2 launch rov2_gazebo rov2_ardusub.launch.py dvl:=true`.
Mở QGroundControl và bàn phím như trên. Đợi DVL báo `BOTTOM_LOCK` và
EKF3 có ước lượng vị trí ngang tương đối. Sau khi Arm, đưa ROV xuống dưới
mặt nước bằng Depth Hold rồi nhả các phím lái. Nhấn **4** để vào Position
Hold. Nhấn **4** lần nữa để về Depth Hold. Trên QGroundControl, chọn
**Position Hold** hoặc **Depth Hold** trong menu chế độ.

Trong Position Hold, **W/S/A/D** yêu cầu vận tốc ngang, **↑/↓** thay đổi
độ sâu và **←/→** đổi góc hướng. Nhả phím để bộ điều khiển ArduSub hãm và
giữ vị trí, độ sâu và góc hướng. Khi dùng bàn phím, giữ focus trong cửa
sổ bàn phím để luồng điều khiển trung tính tiếp tục được gửi.

Bottom Lock là trạng thái của cảm biến. Mốc quyết định giữ ngang là tính
hợp lệ của ước lượng EKF3. Khi ước lượng này hết hiệu lực, Position Hold
chính thức ngừng giữ ngang và cho phép phi công điều khiển ngang trực tiếp
nếu chế độ vẫn hoạt động. Failsafe sẵn có tiếp tục xử lý theo cấu hình
ArduSub. Có thể chủ động chọn Depth Hold để giữ độ sâu trong lúc kiểm tra
DVL. Trong lần thử đưa đáy ra ngoài tầm, giao diện vẫn báo Position Hold khi EKF3 đã mất cờ vị trí tương đối. Sau khi chuyển về Depth Hold, firmware từ chối vào Position Hold cho đến khi đáy trở lại tầm và EKF3 hợp nhất lại DVL.

## Ping360 và Ping Altimeter trong Gazebo

Bật cả hai sonar cùng DVL. Thêm `ping_test_wall:=true` khi cần bia thử trước mũi.

```bash
ros2 launch rov2_gazebo rov2_ardusub.launch.py dvl:=true ping:=true ping360:=true
```

| Cảm biến | Tâm đo trong `base_link` FLU (m) | Hướng đo | Ping Viewer |
| --- | --- | --- | --- |
| Ping360 | (0; +0,180; +0,190) | Quay 360° quanh trục đứng của ROV với chùm âm 2° × 25° | Ping360, UDP cổng `9092` |
| Ping Altimeter | (+0,250; 0; −0,015) | Hình nón 25° dọc +X | Ping1D, UDP cổng `9090` |

Vị trí gá được chọn theo mesh của khung ROV. Hai vỏ dùng STL chính thức Blue Robotics với kích thước gốc. Mesh Ping360 chỉ giữ thân và đoạn cáp sát vỏ. Cả hai vỏ được gắn làm visual trên `base_link`, không thêm collision, link có khối lượng hoặc lực. Camera và DVL dùng nguyên cấu hình lắp. [CAD và thông số Blue Robotics](https://bluerobotics.com/learn/technical-reference/#sonars).

### Hai cửa sổ Ping Viewer

Chạy mỗi lệnh ở một terminal từ thư mục gốc workspace. Hai phiên có cấu hình và thư mục ghi dữ liệu riêng. AppImage chạy qua chế độ giải nén của chính nó.

```bash
./external/run-ping-viewer.sh altimeter
./external/run-ping-viewer.sh ping360
```

Script dùng [Ping Viewer v2.7.0 cho Linux](https://github.com/bluerobotics/ping-viewer/releases/tag/v2.7.0). Nếu thiếu bản cục bộ, tải `pingviewer-Release.AppImage`, lưu thành `external/ping-viewer/PingViewer-v2.7.0.AppImage` rồi cấp quyền thực thi. Có thể dùng **Device Manager → Manual Connection** với loại thiết bị, cổng trong bảng và IPv4 in ở dòng `Ping … on UDP` của launch. Ping Viewer v2.7.0 trên máy thử yêu cầu IPv4 của máy thay cho địa chỉ loopback. Launch và script tự chọn IPv4 đầu tiên của máy. Nếu cần chọn địa chỉ khác, truyền `ping_address:=<IPv4>` vào launch và cùng IPv4 làm đối số thứ hai cho script. Hai listener chỉ trả lời các gói có địa chỉ nguồn trùng với IPv4 đã chọn trên máy chạy mô phỏng. [Hướng dẫn kết nối Ping Viewer](https://docs.bluerobotics.com/ping-viewer/device-manager/).

Ping360 phát danh định 750 kHz, với chùm ngang 2°, chùm đứng 25° và bước quay cơ bản 0,9°. Gazebo lấy mẫu một lưới 401 × 13 tia ở 5 Hz. Mỗi hồ sơ quét lấy tối đa 65 giao điểm trong và quanh chùm tia, cân theo đáp ứng Gaussian và cộng công suất theo cự ly xiên. Mỗi tia dừng ở bề mặt gần nhất. Cọc sau vẫn có thể phản hồi qua các tia đi qua khe, còn vùng bị chắn có mức tán xạ nước thấp hơn. [Thông số và ảnh quét cọc của Blue Robotics](https://bluerobotics.com/store/sonars/imaging-sonars/ping360-sonar-r1-rp/).

Mô hình dùng pháp tuyến ước lượng từ các tia lân cận để tính ảnh hưởng của góc tới, trộn tán xạ khuếch tán và phản xạ định hướng, rồi áp dụng tổn hao lan truyền hai chiều. Cự ly lấy mẫu theo `Δr = 1500 × Sample Period × 25 ns / 2` và `Range = Number of Samples × Δr`. Xung phát dài hơn làm tăng năng lượng và trải hồi âm trên nhiều mẫu. Gain ba mức được áp dụng trước khi giới hạn dữ liệu 8 bit. Hồ sơ cũng có nhiễu điện tử, tán xạ nước, speckle và đuôi dao động đầu dò ở cự ly gần. Cách dùng giao điểm tia, góc tới và đáp ứng xung dựa trên các phương pháp mô phỏng sonar của Project DAVE. [Ping360 Protocol](https://docs.bluerobotics.com/ping-protocol/pingmessage-ping360/) · [Ping Viewer Settings](https://docs.bluerobotics.com/ping-viewer/device-settings-ping360/) · [Project DAVE](https://github.com/Field-Robotics-Lab/nps_uw_multibeam_sonar) · [Bài báo về mô hình tia](https://doi.org/10.3390/s25051516).

Hiệu chỉnh khi khởi động qua [ping360_acoustics.yaml](../src/rov2_gazebo/config/ping360_acoustics.yaml). Có thể truyền bản sửa bằng `ping360_config:="$PWD/src/rov2_gazebo/config/ping360_acoustics.yaml"`. Các hệ số điều khiển phản xạ, mức tán xạ gồ ghề, suy hao, nhiễu, đuôi dao động và seed. GPU lidar cấp giao điểm hình học cho mô hình âm học. Mô hình dùng hướng pháp tuyến để nội suy giữa hệ số kiểu bê tông ở mặt bên và kiểu đáy ở các mặt gần nằm ngang. Đây là mô hình một lần phản xạ với vận tốc âm cố định 1500 m/s. Hệ số hiện tại là giá trị khởi đầu để hiệu chuẩn bằng hồ sơ cường độ đo tại Cầu Mới. [Bản ghi tham chiếu của Blue Robotics](https://cad.bluerobotics.com/PING360-SAMPLE-SCAN/20200206-135805947.bin) · [Bộ dữ liệu Ping360 thực địa](https://github.com/junayed/Sonar-Scan-Dataset-with-Ping-360).

Ping Altimeter lấy tia gần nhất trong hình nón, mặc định đo 0,3–8 m. Tùy chọn `ping_max_range` đặt tầm xa đến 100 m. [Ping1D Protocol](https://docs.bluerobotics.com/ping-protocol/pingmessage-ping1d/).

Ping Viewer khởi động Ping360 với **Range (m)** khoảng 2 m. Để xem bia thử, mở nút mũi tên ở góc trên trái, đặt **Range (m) = 10** và đợi một vòng quét. Bia nằm ngoài tầm mặc định. Script chạy bản đồ tròn qua OpenGL để hỗ trợ shader của Ping Viewer.

### Các đường dữ liệu tích hợp

- Ping360 nhận lưới `sensor_msgs/msg/PointCloud2` trên `/rov2/ping360/scan/points` và vẫn cung cấp lát ngang 401 mẫu dạng `sensor_msgs/msg/LaserScan` trên `/rov2/ping360/scan`, frame `rov2_ping360_link`.
- Ping Altimeter cung cấp `sensor_msgs/msg/Range` trên `/rov2/altimeter/range`, frame `rov2_ping_link`. `+Inf` báo không có hồi âm trong tầm. `−Inf` báo phát hiện dưới tầm danh định.
- QGroundControl vẫn nhận `DISTANCE_SENSOR` ID 20 từ Ping Altimeter qua UDP 14678. `./external/run-rov2-keyboard.sh --ping-warning 1.5` vẫn bật cảnh báo khoảng cách.
- Sonar phục vụ hiển thị và cảnh báo. Độ sâu dùng áp suất SITL, còn Position Hold dùng cấu hình DVL/EKF3 hiện có.

## Dòng chảy ngang trong Gazebo

Khởi động như phần ArduSub và bật bộ điều khiển dòng chảy. Ví dụ chạy cùng DVL và hai sonar.

```bash
ros2 launch rov2_gazebo rov2_ardusub.launch.py current:=true dvl:=true ping:=true ping360:=true
```

Mở bảng **Dòng chảy** trong cửa sổ bàn phím, dùng cùng ROS domain với launch.

```bash
ROS_DOMAIN_ID=43 ./external/run-rov2-keyboard.sh --current
```

Kéo **Vận tốc** từ 0 đến 0,30 m/s theo bước 0,01 m/s. Chỉnh **Hướng tới** từ 0 đến 360° theo chiều kim đồng hồ tính từ Bắc. Ví dụ 90° là nước chảy về Đông, 180° về Nam. Bấm **Bật dòng chảy** để áp dụng. Tắt đưa vận tốc nước về 0 và giữ giá trị đã chọn trên thanh kéo. Thanh trạng thái hiển thị lệnh đang áp dụng. Mũi tên xanh phía trên ROV chỉ hướng về nơi nước chảy tới và xuất hiện khi vận tốc khác 0. Mỗi lần khởi động bắt đầu ở trạng thái tắt, 0 m/s. Dùng `current:=false` để chạy phiên thường.

Hydrodynamics Harmonic nhận vận tốc nước ENU `(v sin θ, v cos θ, 0)` trên `/model/bluerov2_heavy/ocean_current`. Plugin trừ vectơ này khỏi vận tốc world của thân rồi xoay về FLU để tính cản. ENU sang NED đổi `(E,N,U)` thành `(N,E,−U)`, còn FLU sang FRD đổi dấu thành phần trái và lên. Hai phép đổi sang hệ của SITL thuộc đường JSON hiện có. DART giữ một ma trận `fluid_added_mass` và Harmonic 8.15.0 hiệu chỉnh Coriolis của ma trận đó theo dòng chảy. DVL Bottom Track tiếp tục lấy tham chiếu từ đáy. [Hydrodynamics Harmonic](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1Hydrodynamics.html)

Dòng chảy là vectơ ngang đồng nhất trong world, cập nhật tối đa mỗi 0,2 giây. Mô hình chưa có gradient theo độ sâu, dòng xoáy quanh vật cản, sóng hoặc nhiễu loạn. Mũi tên là marker của cảnh GUI, tách khỏi cảnh render camera và sonar.

## Môi trường khảo sát Cầu Mới

Chọn `world:=bridge` để mở đoạn sông Cầu Mới. Launch mặc định vẫn mở world kiểm thử `underwater`.

```bash
cd ~/rov2_ws
source /opt/ros/humble/setup.bash
source install_humble/setup.bash
source src/rov2_gazebo/scripts/setup_harmonic_local.bash
ros2 launch rov2_gazebo rov2_ardusub.launch.py world:=bridge dvl:=true ping:=true ping360:=true current:=true camera_profile:=480p
```

Chạy từng lệnh sau trong terminal riêng, từ thư mục workspace.

```bash
./external/run-qgroundcontrol.sh
ROS_DOMAIN_ID=43 ./external/run-rov2-keyboard.sh --current --ping-warning 1.5
./external/run-ping-viewer.sh altimeter
./external/run-ping-viewer.sh ping360
```

Trong Ping360, mở mũi tên ở góc trên trái và đặt **Range (m)** từ **10** trở lên để thấy các hàng cọc từ vị trí khởi tạo. Hai ảnh đối chiếu [trước](bridge-previews/04-ping360-before.png) và [sau](bridge-previews/04-ping360-after.png) chụp bằng Ping Viewer 2.7.0 ở cùng vị trí khởi tạo ENU `(-7,4; -0,8; -1,16) m`, mũi theo +X, với Range 10 m, Gain Low, 750 kHz, xung 53 µs và 1200 mẫu. Kích thước mặc định nằm trong [bridge_dimensions.json](../src/rov2_gazebo/config/bridge_dimensions.json). Có thể chỉnh file nguồn và truyền trực tiếp vào launch bằng `bridge_config:="$PWD/src/rov2_gazebo/config/bridge_dimensions.json"`. Tọa độ dùng mét theo ENU, với mặt nước z = 0 và cao độ đáy danh định −4 m. Dầm chạy ngang sông và đài dài dọc sông. ROV khởi tạo trước hàng cọc, mũi nhìn theo +X.

Đài có mesh bo viền, các cọc dùng collision hình trụ và đáy dùng mesh địa hình thưa. Các mảng sứt, thép lộ và cây/đá trang trí không thêm collision riêng. Vệt sinh vật bám và bong tróc là vật liệu trực quan. Hai ảnh Cầu Mới cung cấp bố cục nhìn thấy từ trên mặt nước. Kích thước, phần chìm, mố và địa hình bờ là giả định mô phỏng. Khoảng hở danh định giữa thành cọc là 0,70 m dọc hàng và 1,00 m giữa hai hàng. Khi qua khe cần giữ hướng thân phù hợp vì độ hở thực tế phụ thuộc góc lái.

World dùng texture 256², hình học va chạm tĩnh và profile camera 480p trong lệnh trên. Các ảnh bàn giao được lấy từ Gazebo, topic camera ROV và Ping Viewer. Lệnh trên chạy với camera gốc. Tùy chọn độ đục nằm ở phần kế tiếp.

## Độ đục quang học tại Cầu Mới

```bash
ros2 launch rov2_gazebo rov2_ardusub.launch.py world:=bridge dvl:=true ping:=true ping360:=true current:=true turbidity:=true camera_profile:=480p
ROS_DOMAIN_ID=43 ./external/run-rov2-keyboard.sh --current --turbidity --ping-warning 1.5
```

Chạy hai lệnh ở hai terminal. Trong bảng **Độ đục nước**, dùng thanh trượt hoặc nhập số nguyên từ 0 đến 500 NTU và bấm **Áp dụng** hoặc Enter. Mức mặc định là 0 NTU. Bỏ chọn **Bật hiệu ứng** để trở lại ảnh gốc trong khi vẫn giữ mức NTU đã chọn. Khi ô NTU có focus, bàn phím tạm dừng gửi lệnh lái từ các phím nhập. Mở QGroundControl như thường lệ, dùng video UDP H.264 cổng 5600.

Camera RGB vẫn dùng cấu hình lắp hiện có. Khi bật `turbidity:=true`, Gazebo thêm một luồng độ sâu đồng trục với RGB. Bộ xử lý ghép đúng timestamp, đổi độ sâu dọc trục thành khoảng cách theo từng tia và tính đoạn nằm dưới mặt nước z = 0. Camera gốc được giữ nguyên ở 0 NTU hoặc khi tắt hiệu ứng. ROS 2 `/rov2/camera/image_raw` và GStreamer nhận cùng ảnh xử lý. Mô hình quang học chỉ dùng trong đường camera.

Với (N) là NTU, (d_w) là chiều dài tia trong nước (m) và (c) là kênh RGB, mô hình sử dụng:

```text
I_c = J_c exp[-k_D,c N d_w] + B_inf,c (1 - exp[-k_B,c N d_w])
```

`J_c` là ảnh Gazebo trong không gian ánh sáng tuyến tính. `k_D` và `k_B` là các hệ số hiệu chuẩn độc lập (m^-1 NTU^-1) cho suy giảm tín hiệu trực tiếp và mức tăng tán xạ ngược. `B_inf` là cường độ tán xạ giới hạn trong không gian tuyến tính. Bộ xử lý dùng bảng tra ánh sáng và quang học trên CPU. Camera 480p giảm chi phí của lượt render độ sâu thêm. Mô hình giả định nước đồng nhất, tia thẳng qua mặt nước, và ánh sáng nền xanh lục pha nâu. Chưa mô phỏng khúc xạ, tán xạ tiến hay đèn gắn trên ROV. Thành phần tín hiệu trực tiếp và tán xạ được tách riêng để sau này có thể hiệu chuẩn lại khi tích hợp nguồn sáng trên ROV.

Hệ số tạm thời nằm trong [bridge_turbidity.yaml](../src/rov2_gazebo/config/bridge_turbidity.yaml). Để dùng trực tiếp file vừa sửa, thêm `turbidity_config:="$PWD/src/rov2_gazebo/config/bridge_turbidity.yaml"` vào lệnh launch. Hệ số được nạp lúc khởi động. Để hiệu chuẩn, có thể đo NTU và chụp bia có khoảng cách biết trước trong cùng điều kiện chiếu sáng, rồi khớp hai thành phần theo màu và quãng đường. Chưa có bộ quan trắc Cầu Mới để biến NTU thành tầm nhìn tuyệt đối. Bảy ảnh trong [turbidity-previews](turbidity-previews) minh họa cấu hình hiện tại.

### Sáu đèn Lumen

```bash
ros2 launch rov2_gazebo rov2_ardusub.launch.py world:=bridge dvl:=true ping:=true ping360:=true current:=true turbidity:=true lights:=true camera_profile:=480p
ROS_DOMAIN_ID=43 ./external/run-rov2-keyboard.sh --current --turbidity --ping-warning 1.5
```

Trong cửa sổ bàn phím, nhấn `L` để tắt cả sáu đèn hoặc khôi phục mức trước đó. Lần bật đầu tiên dùng mức 100%. Dùng `[` và `]` để giảm hoặc tăng một nấc từ 0 đến 100%. Các phím gửi chức năng Lights1 của ArduSub qua MAVLink. Với tay cầm Xbox trong QGroundControl, gán nút **Lights 1 Dimmer** và **Lights 1 Brighter** để điều khiển cùng đầu ra.

[lumen_lights.json](../src/rov2_gazebo/config/lumen_lights.json) đặt ba đèn mỗi bên. Sao chép file và truyền `lights_config:=/đường/dẫn/lumen_lights.json` để chỉnh từng đèn. `xyz_m` là tọa độ tâm mặt kính theo hệ FLU của `base_link`. `pitch_deg` dương chúc xuống, `yaw_deg` dương xoay trái. Hai góc chùm sáng trong file là độ mở toàn phần.

Sáu chùm sáng được cộng trong bộ xử lý ảnh dùng chung cho QGroundControl và ROS 2 `/rov2/camera/image_raw`. Độ đục 0–500 NTU chi phối suy giảm trên đường từ đèn đến vật thể, đường từ vật thể về camera và phần tán xạ ngược. `light_shadows:=false` là mặc định. `light_shadows:=true` bật ước lượng bóng động từ bản đồ độ sâu trong trường nhìn của camera. Cấu hình 480p và lưới tính chiếu sáng 2 × 2 giảm chi phí xử lý khi bật cả sáu đèn.

- Akkaynak và Treibitz (2018) tách hệ số suy giảm trực tiếp và tán xạ ngược trong mô hình tạo ảnh dưới nước. [A Revised Underwater Image Formation Model](https://openaccess.thecvf.com/content_cvpr_2018/papers/Akkaynak_A_Revised_Underwater_CVPR_2018_paper.pdf)
- Davies-Colley và Smith (2001) tổng hợp các quan hệ thực nghiệm giữa NTU, chất lơ lửng và độ trong. Thiết bị đo, kích thước hạt và đặc tính nước ảnh hưởng đến phép quy đổi. [Turbidity, Suspended Sediment, and Water Clarity](https://onlinelibrary.wiley.com/doi/10.1111/j.1752-1688.2001.tb03624.x)
- Zaneveld và Pegau (2003) liên hệ tầm nhìn ngang của một bia chuẩn với **hệ số suy giảm chùm sáng đo được**, nên kết quả đó không thể áp trực tiếp cho NTU chưa hiệu chuẩn. [Robust underwater visibility parameter](https://pubmed.ncbi.nlm.nih.gov/19471421/)
