# 07 · Khả năng chuyển giao

Đọc cùng [kiến trúc hiện tại](../SIM_TO_REAL.md). Đường dẫn trong bảng từ src/rov2_core, header thuộc include/rov2. CMakeLists.txt:1–15 tạo thư viện C++17 từ src/actuation.cpp và kiểm thử CTest, không cần ROS, Gazebo, MAVLink hoặc API phần cứng.

| Thành phần | Đã có và bằng chứng | Ranh giới |
|---|---|---|
| frames.hpp, test/core_test.cpp:18–30 | đổi ENU/NED, FLU/FRD, quaternion, $P'=RPR^T$, $v_O=v_s-\omega\times r$ | có thể biên dịch lại cho Pi, chưa xác minh ARM |
| data.hpp:15–79,81–155 | clock, epoch, stamp thu/nhận, chu kỳ, confidence và trạng thái. IMU, depth, DVL, sonar, state và ControlInput | adapter phải tạo epoch mới khi reset. sample_status chỉ có tác dụng nếu được gọi khi nhận và mỗi tick |
| sensor_conversions.hpp:13–60 | chuyển IMU/DVL, offset, range ±∞, phân biệt no_echo và below_range | chưa thay thế dvl_bridge.cpp hay Python runtime |
| controller.hpp:9–36 | Setpoint theo nguồn, tuổi tối đa, variant đích, reset/update thuần ảo, trạng thái và lệnh | chưa có controller cụ thể, bộ ước lượng, solver phân bổ lực hay backend Navigator trong core |
| src/actuation.cpp:9–24 | to_thrust_newtons kiểm hữu hạn và miền ±1, dùng hai giới hạn từng T | không đọc điện áp hay PWM, không tự áp deadband, không thay thế J |
| src/actuation.cpp:26–131 | ActuatorGate kiểm owner, arm, disconnect, inputs_valid, timeout, kẹp, lỗi thời gian và dừng khẩn | lớp thư viện cần caller gọi tick đều và ghi đầu ra an toàn tại đích, không có watchdog phần cứng |

## Hợp đồng và giới hạn

Độ trễ $t_r-t_a$ chỉ hợp lệ cùng clock và epoch, $0\le t_a\le t_r\le t_{now}$. Mẫu trùng hoặc lùi so với mẫu trước bị đánh out_of_order. Tuổi **lớn hơn** max_age là stale. Giá trị vận tốc 0 vẫn có thể valid. Trạng thái missing trả sớm. Không tự kiểm hữu hạn mọi kiểu dữ liệu khi gọi sample_status.

Lệnh chỉ nhận nếu đúng backend, đã arm, sau thời điểm arm, không tương lai, mới hơn lệnh trước và tuổi **nhỏ hơn** timeout monotonic. stop hủy arm và trả mảng 0. Emergency stop phải clear rồi arm lại. Sai owner bị từ chối, không chiếm quyền. Watchdog không thể tự chạy nếu thread ngừng. Không đổi lệnh lực 0 thành PWM 0, với SITL trung tính là 1500 µs.

## Đo mới, không sửa build workspace

```bash
d=$(mktemp -d)
cmake -S src/rov2_core -B "$d" -DCMAKE_CXX_COMPILER=/usr/bin/g++
cmake --build "$d"
ctest --test-dir "$d" --output-on-failure
```

Ngày 19-12-2026 x86_64, rov2_core_contract đạt 1/1. Lần cấu hình đầu qua ccache không tạo được thư mục /run/user/1000, đã dùng g++ trực tiếp trong thư mục tạm mới. Test/core_test.cpp:16–84 kiểm đổi hệ, covariance, offset, clock, lock, range, chủ quyền, kẹp, timeout, lệnh cũ, mất liên kết, mất đầu vào, E-stop và NaN. 100 ms, ±0,6, −40/+50 N trong test chỉ là dữ liệu thử. Chưa đo WCET, jitter hay sức chịu tải. Không tìm thấy aarch64-linux-gnu-g++ trên PATH, chưa có kết quả native Pi 4.

## Quyền phát lệnh thực tế

- SITL dùng ArduSub và plugin đã vá, tắt bridge ROS điều khiển trực tiếp, có khóa phiên theo runtime. Vẫn có thể có nguồn khác trên cùng GZ_PARTITION hoặc nhiều GCS cùng gửi pilot input.
- Harmonic trực tiếp nhận topic N. Lệnh cuối được giữ nếu publisher dừng, không có ActuatorGate ở đích. Classic có đường wrench riêng. Không chạy hai backend cùng điều khiển một model.
- Adapter dvl_bridge, ocean_current, turbidity cần ROS/Gazebo. dvl_mavlink và Ping phụ thuộc ROS, MAVLink hoặc UDP và giao thức. QGC/Viewer thuộc máy trạm. Lõi có thể dùng lại bằng biên dịch từ nguồn, không sao chép ELF x86.
- Chưa có kiểm thử takeover độc quyền, E-stop đầu cuối, mất nguồn, hiệu chuẩn ESC hoặc xác nhận Pi/Navigator, sơ đồ điện và cảm biến. Chỉ có thể kết luận sẵn sàng tiếp tục kiểm thử mô phỏng. Không cấp quyền điều khiển phần cứng.
