# 01 · Kiến trúc và phạm vi kiểm toán ngày 19-12-2026

Phạm vi là bản làm việc tại gốc workspace, Ubuntu 22.04.5, ROS 2 Humble, Gazebo Sim 8.15.0 (đọc lại bằng gz sim --versions). Đường dẫn tính từ gốc. Trong các chương, G = `src/rov2_gazebo`, L = `G/launch/rov2_ardusub.launch.py`, S = `G/models/bluerov2_heavy/model.sdf`, A = `external/ardupilot`, F = `A/libraries`, J = `build_humble/rov2_gazebo/ArduPilotPlugin.cc`. Số sau dấu hai chấm là dòng, đánh số từ 1. “Đo mới” chỉ áp dụng cho phiên nêu rõ, “tính” là suy ra từ cấu hình, “cũ” là bằng chứng lưu trữ. Đối chiếu AGENTS.md, README.md, external/README.md, docs/SIM_TO_REAL.md và README mesh. Không sửa cấu hình hay dùng thiết bị thật.

## Đường chạy

```mermaid
flowchart LR
  X[Xacro] --> R[robot_state_publisher và TF]
  S[SDF và world sinh tại launch] --> G[DART và hệ Gazebo]
  G -->|IMU và trạng thái JSON| A[SITL]
  G -->|tia đáy| D[DVL ROS và MAVLink]
  D -->|delta FRD| A
  K[Bàn phím hoặc QGC] -->|MANUAL_CONTROL| A
  A -->|servo UDP 9012| P[ArduPilotPlugin đã vá]
  P -->|N theo T1 đến T8| T[Thruster]
  T --> G
  G -->|odom và clock| E[Đánh giá]
  G --> C[Camera và sonar]
  C --> V[ROS 2, QGC, Ping Viewer]
  U[Chỉ phiên Harmonic trực tiếp] -.->|bridge lệnh N| T
```

| Luồng | File thực thi và ranh giới |
|---|---|
| Mô tả | src/rov2_description/urdf/rov2.xacro:5–71 ghép base và thruster. launch/display.launch.py phục vụ hiển thị. Trong Harmonic Xacro cấp robot_description, SDF quyết định động lực. |
| Harmonic trực tiếp | G/launch/rov2_sim.launch.py:19–85 lấy package share từ ament, chạy gz sim server, GUI tùy chọn, bridge clock, odom, joint_states và tám lệnh N. Mặc định worlds/underwater.sdf. |
| SITL | L:257–344,367–469,586–607 tạo world tạm từ share, chèn IMU và JSON, tắt bridge lệnh trực tiếp, chạy A/build/sitl/bin/ardusub instance 13. Defaults theo thứ tự Tools/autotest/default_params/sub-6dof.parm, G/config/ardusub_gazebo.parm, tùy chọn ardusub_dvl.parm và ardusub_lights.parm. EEPROM ở external/sitl-run/gazebo hoặc gazebo-dvl có thể giữ giá trị khác. |
| Cầu Mới | L:408–425 và G/launch/bridge_world.py:188–297 sinh terrain và kết cấu từ config/bridge_dimensions.json. Chỉ mở bridge.sdf sẽ thiếu phần sinh lúc launch. |
| Classic | G/launch/rov2_classic.launch.py:16–62 gọi gazebo_ros, spawn Xacro và src/rov2_hydrodynamics/config/hydrodynamics.yaml. Node src/hydrodynamics_node.cpp:347–365 trong package này cộng lực nổi, cản, lệnh và xuất wrench. Không xuất hiện trong hai launch Harmonic. |
| Lõi | src/rov2_core là CMake độc lập, chưa có đường nối tới actuator đang chạy. Xem chương 07. |

L:632–662 mặc định underwater, GUI và camera 720p bật, DVL, current, Ping, Ping360, turbidity và lights tắt. G/scripts/setup_harmonic_local.bash đặt SDK .local/harmonic trước thư viện hệ thống. external/run-rov2-keyboard.sh, run-qgroundcontrol.sh và run-ping-viewer.sh là công cụ riêng. external/rov2_keyboard.py:377–395,520–561 kiểm heartbeat, focus và nhả phím. Không có bộ phân xử chung giữa hai người phát lệnh MAVLink.

## Kiểm tra host và phiên

Trước thử, ss -uln không thấy UDP mục tiêu bị chiếm, không thấy tiến trình SITL/GCS mô phỏng tương ứng, gz topic -l không trả topic, ROS mặc định và domain 43 localhost chỉ có /rosout và /parameter_events. Đây là ảnh chụp theo miền khám phá. L:427–456 khóa theo thư mục, kiểm clock và UDP 9012, 5631, 14680 nếu DVL, 9090/9092 nếu Ping. 14678 QGC và 14679 bàn phím là đích gửi, video 5600 cũng cần kiểm riêng. Ping có thể chọn IPv4 LAN đầu tiên nếu bỏ trống địa chỉ. Partition Gazebo không cách ly UDP.

Đo mới với HOME, log, EEPROM tạm, chỉ liên kết checkout sẵn có, ROS_LOCALHOST_ONLY=1, không gửi arm. Phiên underwater domain 43 camera tắt có heartbeat loại 12, base_mode 81, JSON không lockstep, thấy cảnh báo duplicate và missed 2 frames lúc đầu. Phiên bridge domain 87 DVL bật camera tắt có /clock, /odom, /joint_states, /tf, /tf_static, /rov2/dvl/{bottom_range,status,velocity}. Kết thúc có chủ đích bằng SIGINT, một số node báo exit −2 sau tín hiệu. Kiểm tra host sau thử không thấy nhóm còn lại, UDP mục tiêu trống, domain 88 chỉ còn /rosout và /parameter_events. Phép thử lực trực tiếp ở domain khác, xem 03. Không suy từ đó sang GUI, Classic hay EEPROM cũ.

## Build và nguồn gốc

- [ArduSub](https://github.com/ArduPilot/ardupilot/tree/fb773567896014da007bca58358704d4a0d8516f) HEAD fb773567896014da007bca58358704d4a0d8516f, runtime báo V4.7.2 fb773567. Git diff có ArduSub/AP_Arming_Sub.cpp:42–63 thêm chờ yaw EKF3 và origin khi visual odometry bật trong SITL. Binary chứa cả hai chuỗi Waiting for EKF3 origin và Waiting for EKF3 yaw alignment theo strings. Hash upstream không định danh bản sửa.
- [Plugin](https://github.com/ArduPilot/ardupilot_gazebo/tree/f116b03552d05c8d0b0bed5ed67033a1183121d1) HEAD f116b03552d05c8d0b0bed5ed67033a1183121d1, Git sạch. G/CMakeLists.txt:7–55,105–135 áp hai patch trong G/patches. Đã tái áp ra stdout và cmp khớp cả J và GstCameraPlugin.cc trong build. Cache:311–317 bật cả ba tùy chọn, mặc định SITL/camera OFF. G/package.xml:19–44 trộn phụ thuộc Classic và ROS, cần thêm SDK gz-sim8, transport13, msgs10, rendering8, GStreamer, patch, pymavlink theo external/README.md. Python hệ thống không tự tìm thấy pymavlink, L:469–472 thêm external/.sitl-python.
- So từng byte file tài nguyên, manifest, launch và script tương ứng trong install_humble (share và lib/package). Khớp 26 gazebo, 9 description, 2 hydrodynamics. Hai patch, ba test Python và setup_harmonic_local.bash chỉ thấy ở source theo ánh xạ này. Không so C++ với ELF bằng cách này. Git gốc không trả HEAD ngay cả khi đọc ngoài sandbox. Không chứng minh build tái lập từ revision gốc.
- src/.vscode/c_cpp_properties.json:10–12 cố định /home/tri/rov2_ws, L:637 mặc định ~/rov2_ws có thể đổi. Không di chuyển prefix đã build. Phiên bản theo tài liệu chưa chạy lại GUI là QGC 5.0.8, Ping Viewer 2.7.0, pymavlink 2.4.49, bridge 0.244.12.
- Giữ nguyên note trống, __pycache__, log/, log_humble/, build_humble/, install_humble/, backups/rov2-classic-humble-before-harmonic.tar.gz, danh sách gói, previews và các launch Classic. Một số là dữ liệu có thể sinh lại, một số là phụ thuộc hoặc bằng chứng. Chưa cho phép xóa.

## Dấu vân tay tại thời điểm kiểm toán

Các giá trị SHA-256 dưới đây định danh bản đang đọc, không gán ngược cho lượt cũ.

| Đường dẫn | SHA-256 |
|---|---|
| `external/ardupilot/build/sitl/bin/ardusub` | `72def8cfc991fdc40792b5caba025d8bb63e5f607893e9c88351f01d7b91b932` |
| `external/ardupilot/ArduSub/AP_Arming_Sub.cpp` | `419dffbff9372c6da169efc135b8760738326d1d185fee8260f6f5c6c4b94ee5` |
| `external/ardupilot/Tools/autotest/default_params/sub-6dof.parm` | `1e82c14242c7c386bf2dd6bfede0be887ee82f5277bd2d0d5c8055d019cf61d8` |
| `external/ardupilot/libraries/AP_Motors/AP_Motors6DOF.cpp` | `885259c78ae4e2e9fa770067494e2f4d1f04956f6c6f2975873f2edfe7260b32` |
| `external/rov2_keyboard.py` | `a1dd0bf49022aea12f51daa92b4282428ff1159985017260b037a3e1bc486c80` |
| `src/rov2_core/src/actuation.cpp` | `dc665eb8fb4db304aeef2661cf893b1f3d1f007763c61162ba0407b94f7e8a4f` |
| `src/rov2_core/test/core_test.cpp` | `534e27b3565217daef3b864d100db5907ad3d37c2e24767e720739b599c88fb5` |
| `src/rov2_gazebo/launch/bridge_world.py` | `3621fddecea9fa84d6f81e7c7ba14b73a4b8f97c31045dee8340553983189a3d` |
| `src/rov2_gazebo/launch/rov2_ardusub.launch.py` | `4044d895be699a8c376b4ab2bc9fb6a48a7919badc42c71bc837f462dce4d85f` |
| `src/rov2_gazebo/launch/rov2_classic.launch.py` | `f1b170b0bc25418671e62bc515d5ef1f67e38ba383ab8878c7d04d3b64fe3ae1` |
| `src/rov2_gazebo/launch/rov2_sim.launch.py` | `0f005e7884e24a0af8b52ec1eda0c2c1ba00b09b05012b1553ab4300aa01de9b` |
| `src/rov2_gazebo/scripts/dvl_mavlink.py` | `78b0409391ec94db459202defafa19c536c674e972c6f93000269a3dd8f9a729` |
| `src/rov2_gazebo/scripts/ping360_acoustics.py` | `b2f108634abf335001b84cfe39d0ee6b9dad848986da5bb8fd6f090f8e068c1e` |
| `src/rov2_gazebo/scripts/ping_altimeter.py` | `6ce6e211eb22fe6293d639d6602c56bd11342e8758ad4c845774403d84a1d2ed` |
| `src/rov2_gazebo/scripts/ping_protocol.py` | `0f8c413df2f601a2ca7a28f47431d720cf28365c5fda7d59e65cb5f71858a450` |
| `src/rov2_gazebo/src/buoyancy_metadata.cpp` | `56e9b31a764d38d86b0bb45cd81472598bc0a8c854b4fe91181b323dfbc25512` |
| `src/rov2_gazebo/src/dvl_bridge.cpp` | `84595fd3c019d2dfc22cf832bbce8b0b5961133cc60bc2f6fc3bb20f1257cbbf` |
| `src/rov2_gazebo/src/ocean_current.cpp` | `b0fd51f0cd16ce51ac13383a5c048875f3698d672b16c1e1d92101578c22acb6` |
| `src/rov2_gazebo/src/turbidity.cpp` | `8a28da21eccf3124f84116275486c4c840a605b7dff4fd2eb21675014987172f` |
| `src/rov2_gazebo/config/ardusub_dvl.parm` | `f8b78dd9d65d654a40f0952ae571fec0ce62e41d9617af78e180f7f3734b76a9` |
| `src/rov2_gazebo/config/ardusub_gazebo.parm` | `21ab717169f6cd90b4c6018779650e20bfaf3ea3767b22bd988cf1d799c9465e` |
| `src/rov2_gazebo/config/ardusub_lights.parm` | `0272e484a8367f4caa0a58581639ee29babbf9649947e1806ef7398f5c3cb1d0` |
| `src/rov2_gazebo/config/bridge_dimensions.json` | `f3e6965d5adcf96a63049967fcf5710dae344bad7d48aced03eefd088e59eaad` |
| `src/rov2_gazebo/config/bridge_turbidity.yaml` | `6f49a7d0de9be881456c1e295b3e517360525beb65466e9a145a589155787c9d` |
| `src/rov2_gazebo/config/lumen_lights.json` | `8e933d888b0ccf0ef974864f493f7e029df6fa17d3216a25790f0ac8a3b27d41` |
| `src/rov2_gazebo/config/ping360_acoustics.yaml` | `4ed70820b893e20aa001447cc9dbdb2deba5fe7fc826e6ca5389a4675122f0b9` |
| `src/rov2_gazebo/test/check_thrusters.py` | `0ab7b0226a970b005578d333cb6d17cc48948610b3aa06ec1751d786b9b71c14` |
| `src/rov2_gazebo/test/dvl_check.py` | `611be8442035d09f85f42506766c68c18c26a7a0d50b2982946a122ef16d2530` |
| `src/rov2_gazebo/test/dvl_report.py` | `0d9f6109dc39ea9a1f107bed1610be0286aa97386ab753dc37501e90549f3e57` |
| `src/rov2_gazebo/patches/ardupilot-gazebo-t200.patch` | `c6dd5b9398831b1deea313208957e188eeb54656aa40a8ec8548cbe008fa96fa` |
| `src/rov2_gazebo/patches/gst-camera.patch` | `f470b8f58ee4c8866ecb6846b105c9214247e660beffdf311c5f232db384c780` |
| `src/rov2_gazebo/worlds/bridge.sdf` | `cd0ed7ad16cddbf0db28add7d313a6bdecdd859c49f848a3f2586be62cd0eaee` |
| `src/rov2_gazebo/worlds/underwater.sdf` | `5722994bdc4bdb462c88701f9b20e540a3a72973ae3810708504842411afa8e6` |
| `src/rov2_gazebo/models/bluerov2_heavy/model.sdf` | `8c27cc0dc43ec5d4119e2eaac49ec7fabb13f332ffe7c839843ec74a96810be8` |
| `install_humble/rov2_gazebo/lib/libArduPilotPlugin.so` | `d777ab45f8832646e9e8a696deb6f574fb2f536dc5d462ab67ee86f4d844ce61` |
| `install_humble/rov2_gazebo/lib/libGstCameraPlugin.so` | `169fdb0cbe0bf028365dbffa3cb9e106ada0b0f1ec404be59f9d4bd8f0be7c5c` |
| `install_humble/rov2_gazebo/lib/librov2_buoyancy_metadata.so` | `f538c92df5ed62c40990c00c71530110804993850cef9c56304314b82959d0f4` |
| `install_humble/rov2_gazebo/lib/rov2_gazebo/rov2_dvl_bridge` | `b46ac92426f171dbd570f5d0778e45281107adb8ef37ae4bfa6398cfa2d53cff` |
| `install_humble/rov2_gazebo/lib/rov2_gazebo/rov2_ocean_current` | `88ca1be3384fbad0c48b4d40f5ffcf214b6cef29767992c56cb4cfcfaf7397c2` |
| `install_humble/rov2_gazebo/lib/rov2_gazebo/rov2_turbidity` | `a3fb92a06dab09dd27f57df070033b7e8de6ae50a5fa7b2ed7f4b8cefa907d2b` |
| `external/ardupilot/ArduSub/mode_acro.cpp` | `746caaae0b2909b42f51f501c83fa76275732f26f2a11941094f1f5d40b6ab58` |
| `external/ardupilot/ArduSub/mode_althold.cpp` | `12fddb8f8d661fe2258b517bb076ce9ed31e39287542b3d7401c9d923e51e0e7` |
| `external/ardupilot/ArduSub/mode_auto.cpp` | `a032582c97fa2259323e1564455333f3b8a68cbb5fc75cf41c7f7e3215c0ca23` |
| `external/ardupilot/ArduSub/mode_circle.cpp` | `abca1b696267b0936af410afbad9347b350a9307882a6e8239694b54b7d564af` |
| `external/ardupilot/ArduSub/mode_guided.cpp` | `0ebd850e3887649d0d841f7c51965f33a2c7dda35bc69585af60d396550fe406` |
| `external/ardupilot/ArduSub/mode_manual.cpp` | `0c6e13cbf878cae236cde441c69530e516c28c1d6db133138b51335124e1d80a` |
| `external/ardupilot/ArduSub/mode_motordetect.cpp` | `343a24a0bee528effd0ba372c219bb7c4d8441b5c78d741e4e9920dabca5a07e` |
| `external/ardupilot/ArduSub/mode_poshold.cpp` | `d71fb0c7c83060875083547286825294e8fef45804bc4dffeeae696d1e07fe95` |
| `external/ardupilot/ArduSub/mode_stabilize.cpp` | `37eed4e58fca70f416ff122d4fa8d18cad7b820b1a3dde8c6f721c891f7beb8d` |
| `external/ardupilot/ArduSub/mode_surface.cpp` | `b9ffced7010616f9f37bc99e051fc391bc51e7410a7b17c0a22a0e988d37611e` |
| `external/ardupilot/ArduSub/mode_surftrak.cpp` | `a784dca7f48940e23b42904f7ca8222dd918efcc64a308a780b566feb1e19aa3` |

## Mục lục

- [02 · Động lực học sáu bậc tự do](02_PHYSICS_AUDIT.md)

- [03 · Tám T200 và phân bổ lực](03_THRUSTER_AUDIT.md)

- [04 · Cảm biến, đồng hồ và EKF3](04_SENSOR_EKF_AUDIT.md)

- [05 · Điều khiển ArduSub 4.7.2](05_CONTROL_ALGORITHMS.md)

- [06 · Môi trường khảo sát](06_ENVIRONMENT_AUDIT.md)

- [07 · Khả năng chuyển giao](07_SIM_TO_REAL_AUDIT.md)

- [08 · Kiểm toán dữ liệu lịch sử](08_EXISTING_TEST_RESULTS.md)

- [09 · Vấn đề và thứ tự xử lý](09_ISSUES_AND_PRIORITIES.md)

- [10 · Kế hoạch thí nghiệm chính thức để duyệt](10_FINAL_EXPERIMENT_PLAN.md)
