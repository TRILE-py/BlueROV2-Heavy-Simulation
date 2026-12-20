# Chuyển giao cho Raspberry Pi 4 và Navigator

## Mức bằng chứng

Một cây Custom b1b9f6a, hai bản dịch và hai lớp phần cứng. Đã xác nhận chạy vòng kín trên x86-64 và biên dịch chéo target navigator. Chưa chạy binary ARM, chưa xác nhận hệ điều hành Pi, chưa kết nối phần cứng. Xem 11_sim_to_real/binary.sha256, rovnav.log, custombuild3.log và ctest.txt.

```mermaid
flowchart TB
 C[ArduSub b1b9f6a • Mode 22 và bộ lọc] --> S[AP_HAL_SITL • x86-64]
 C --> L[AP_HAL_Linux • navigator armhf]
 S <-->|JSON và PWM| G[Gazebo Harmonic • động lực học và cảm biến]
 G --> R[ROS 2 • DVL và Ping] -->|MAVLink| S
 H[IMU, compass, baro và adapter DVL, Ping] -.-> L
 L -.-> P[PWM Navigator → ESC → T200]
 B[BlueOS • tiến trình, tham số và định tuyến MAVLink] -.-> L
 K[rov2_core • thư viện C++ độc lập] -.-> T[Adapter riêng sau kiểm thử]
```

Các nhánh nét đứt là kế hoạch. Gazebo sinh trạng thái và phép đo. AP_HAL_SITL dùng đồng hồ mô phỏng và backend JSON. Trên Pi cần AP_HAL_Linux cùng hwdef, bus, thời gian thực tế và đầu ra PWM. Giữ giao diện MAVLink cho DVL, Ping nếu kiểm chứng được cùng ngữ nghĩa. Không mang plugin, nguồn phát giả lập, nguồn gốc SITL hoặc tham số SIM sang Pi.

## Build đã thử

Từ gốc workspace, chỉ khi cần tái tạo build. Xem tools/final/build.bash và navigator.bash về PYTHONPATH và cờ cấu hình. Không chạy lại trên bản Stock gốc.

```bash
bash tools/final/build.bash bluerov_custommode
bash tools/final/navigator.bash
file external/bluerov_custommode/build-nav/navigator/bin/ardusub
sha256sum -c docs/final_results/11_sim_to_real/binary.sha256
```

Target navigator có libraries/AP_HAL_Linux/hwdef/navigator/hwdef.dat. Đã dùng arm-linux-gnueabihf-g++ 11.4, ELF32 ARM EABI5, trình nạp /lib/ld-linux-armhf.so.3. navigator64/hwdef.dat kế thừa cấu hình và đặt aarch64-linux-gnu. Chưa build ARM64. Trước khi lựa chọn, đối chiếu kiến trúc CPU, userland, ABI và trình nạp của môi trường BlueOS thực tế, phiên bản bo, image dịch vụ autopilot, hwdef và thư viện động. Không suy ra ABI từ tên Pi 4. Không có bước cài hay nạp trong tài liệu này.

Build cục bộ dùng modules vendored của fork, bổ sung thư mục generator/C còn thiếu từ external/ardupilot/modules/mavlink/pymavlink commit ec06837a50688b5974094876c3c9d1b8bf86629d và đường dẫn pydronecan từ cây Stock. Giữ hai thư mục build riêng. Lưu commit phụ thuộc ở 11_sim_to_real/dependencies.txt. Chênh lệch phiên bản và lựa chọn thư viện hạn chế khả năng tái tạo binary giống từng byte.

## Điều kiện trước một đợt đối chiếu khác

1. Đề nghị thành viên giữ ROV cung cấp commit và diff, target, checksum, phiên bản BlueOS, .param, .BIN, .tlog, dữ liệu Ping/DVL gốc và video có đồng hồ. Ghi nước ngọt/mặn, nhiệt độ, áp suất mặt, chiều sâu chuẩn, dòng và hướng, tải, dây, kích thước cọc và thước độc lập.
2. Đối chiếu IMU, compass và hướng bo, áp suất và tỷ trọng đo, CG/CB, độ trễ và offset cảm biến, hướng tia, mức tin cậy, tần số, hệ trục, đồng hồ và timeout. Không chép nguyên BARO_SPEC_GRAV hoặc FS_EKF_ACTION của mô phỏng.
3. Đánh giá riêng thứ tự T1–T8, chiều ESC, trung tính, biên, vùng chết, lực và sụt áp bằng hồ sơ thử được phê duyệt. Kiểm tra quyền phát lệnh duy nhất, giành lại điều khiển, dừng khẩn độc lập, lỗi liên kết và watchdog. Cần rà soát an toàn riêng trước mọi thử nghiệm có năng lượng. Contact nằm ngoài phạm vi.
4. Đồng bộ epoch qua dấu thời gian MAVLink/DataFlash và sự kiện độc lập. Tách độ trễ, kiểm tra drift đồng hồ, resample trong miền có mẫu hợp lệ. Ghép thử theo tốc độ tiếp cận đo được, hướng dòng, mốc mặt đầu đo và cửa sổ. Ghi RMSE, bias, cực trị, thời gian hãm, tỷ lệ mất khóa và bão hòa từng lần. Báo số lần, phân tán và sai số tham chiếu trước khi kết luận chuyển giao. Mẫu trống tại 11_sim_to_real/field_template.csv.

## Hướng thư viện độc lập

src/rov2_core giữ nguyên, CTest x86-64 đạt 1/1 cho hợp đồng. ActuatorGate trong src/actuation.cpp chỉ được kiểm thử mức thư viện. Không có đường nối tự động vào Mode 22, không thể dùng kết quả CTest để chứng minh watchdog của SITL hay Navigator. Xem [kiểm toán](../final_audit/07_SIM_TO_REAL_AUDIT.md). Lệnh kiểm chứng độc lập dùng thư mục tạm.

```bash
d=$(mktemp -d)
cmake -S src/rov2_core -B "$d" -DCMAKE_CXX_COMPILER=/usr/bin/g++
cmake --build "$d"
ctest --test-dir "$d" --output-on-failure
```
