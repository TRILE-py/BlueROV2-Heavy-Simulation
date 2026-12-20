# Demo cục bộ, chỉ dành cho mô phỏng

Dùng máy có workspace đã build. Không kết nối ROV, cáp điều khiển, GCS từ xa hoặc joystick. Dừng các phiên mô phỏng khác trước. Mỗi lệnh dưới đây chạy riêng từ ~/rov2_ws, chờ kết thúc trước khi chạy lệnh tiếp. Script tạo HOME và EEPROM tạm, chỉ điều khiển SITL riêng qua loopback. Không mở bàn phím trong khi chạy tự động vì UDP 14679 thuộc script. Không dùng môi trường env.bash để chạy một ứng dụng khác sau thử.

## Demo 1 • nhánh Stock 4.7.2 đã hiệu chỉnh nước ngọt

```bash
cd ~/rov2_ws
(source tools/final/env.bash && python3 tools/final/run.py controls "demo_att_$(date +%s)")
(source tools/final/env.bash && python3 tools/final/run.py depth "demo_depth_$(date +%s)")
(source tools/final/env.bash && python3 tools/final/run.py holds "demo_hold_$(date +%s)")
```

Dùng lượt controls cho sáu kênh Manual và nhả góc ở Stabilize. Với bản controls hiện tại đích cũng được phát lại. Dùng depth để trình bày bước độ sâu và nhiễu. Trong holds, quan sát mode 16 và 2 khi đổi tốc độ nước. Các dòng terminal lần lượt in pha, t, mode, arm, x, y, z, D, flags, beams, Ping, PHDS_Raw. Kết quả ở 07_position_hold. Nếu thời gian ngắn, trình chiếu 04_stabilize/stabilize.png, 05_depth_hold/depth.png và 07_position_hold/flows.png. Tại đoạn lost kiểm tra flags cùng số mode.

Giao diện Stock từng được thử theo external/README.md mục QGroundControl. Nếu cần trình bày thủ công riêng, mở terminal thứ nhất và dùng luồng gốc sau. Đây là firmware stock nguyên trạng, có hệ số áp suất cũ. Dùng các lượt tự động ở trên cho số liệu đã hiệu chỉnh.

```bash
cd ~/rov2_ws
source /opt/ros/humble/setup.bash
source install_humble/setup.bash
source src/rov2_gazebo/scripts/setup_harmonic_local.bash
ros2 launch rov2_gazebo rov2_ardusub.launch.py
```

Ở terminal thứ hai chạy `./external/run-qgroundcontrol.sh` từ root. Chỉ dùng profile mô phỏng UDP 14678. Đợi heartbeat loại submarine và hiệu chuẩn, kiểm tra Manual, Stabilize và Depth Hold. Thả lệnh, Disarm và xác nhận trước khi đóng QGC rồi Ctrl+C terminal launch. Giao diện này có bằng chứng từ workspace trước FINAL. Các phép đo mới dùng MAVLink headless.

## Demo 2 • Custom, Ping và DVL trên vách thử

```bash
cd ~/rov2_ws
(source tools/final/env.bash && python3 tools/final/run.py custom "demo_wall_$(date +%s)" 0 0 90 15 450)
(source tools/final/env.bash && python3 tools/final/run.py custom "demo_flow_$(date +%s)" 0 0.1 90 15 450)
```

Tham số cuối lần lượt là bộ lọc, m/s, hướng dòng theo độ từ Bắc, thời gian tiến (s), trục x MANUAL_CONTROL. Runner bật firmware:=custom, dvl:=true, ping:=true, current:=true, ping_test_wall:=true, gui:=false. Nó kiểm tra bốn tia, EKF3 fusing odometry, PHDS_DIST_MIN = 1 và heartbeat 22. Quan sát far_release gần 3 m, approach, release, reverse, mất và khôi phục Ping, trở về 2, disarm. Xem 08_custom_mode/reverse.png để phân biệt vận tốc âm khi cần còn tiến với pha reverse bằng tay. Mở 09_distance_filters/filters.png khi giải thích độ trễ. Không dùng Contact để biểu diễn bảo vệ. Không phụ thuộc QGC hiển thị tên mode tùy chỉnh.

## Kết thúc và dự phòng

Kết thúc tự động phải có dòng disarm, arm bằng 0 và complete.txt. Khi phải ngắt dùng Ctrl+C tại đúng terminal runner, đợi finally gửi disarm và dừng nhóm launch. Kiểm tra `ps -eo pid,pgid,args | grep -E 'gz sim|ardusub|tools/final/run.py'` và `ss -uln`. Không dùng pkill diện rộng. Nếu khởi động không đạt điều kiện hoặc đang có phiên khác giữ cổng, dùng đồ thị lưu sẵn. Các số liệu báo cáo gắn với tên lượt cố định, các lượt demo không thay số liệu đó.
