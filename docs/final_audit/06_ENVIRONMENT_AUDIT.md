# 06 · Môi trường khảo sát

Dùng ký hiệu [01](01_SYSTEM_ARCHITECTURE.md). Đã chạy headless underwater và bridge+DVL, đồng thời gọi make_world từ bản install với camera 480p, DVL, hai Ping, dòng, đục và đèn trong thư mục tạm. Kiểm kê world sinh ra có 6 sensor (IMU, DVL, RGB, depth, Ping, Ping360), 10 collision proxy cọc, 6 visual đèn, control 0–7,9,8 và đúng 1 Hydrodynamics. Đây là kiểm tra cấu trúc. Chưa chạy đồng thời toàn bộ renderer và GUI. XML chuẩn ElementTree báo unbound prefix ở gz:type khi đọc lại. Đã đếm bằng cách đổi tiền tố trong chuỗi bộ nhớ phục vụ phân tích. Gazebo đã nạp được DVL thực tế. Phân biệt lỗi tương thích công cụ XML với lỗi thực thi Gazebo.

## Hình học và va chạm

| Đối tượng | Giá trị ENU, mét | Hình học thật sự tham gia |
|---|---|---|
| G/worlds/underwater.sdf:4–42 và phần sea_bottom cuối file | spawn (0,0,−2), đáy tâm −10, hộp 50×50×0,20 | mặt trên đáy −9,90. Từ DVL ở −2,16 đến đáy theo phương đứng ban đầu 7,74 m, không dùng 8 m làm chuẩn tia xiên |
| G/config/bridge_dimensions.json:2–7 và G/launch/bridge_world.py:164–221 | đoạn 50×30, luồng 22, sâu danh nghĩa 4, spawn (−7.4,−0.8,−1.16), hướng +X | địa hình mesh thay đổi theo vị trí, mặt nước là visual. Độ sâu cục bộ cần tính tại điểm giao |
| Đài và trụ, generator:217–236 | đài 7×3×1,5 bo 1,2, mặt dưới z=+0,22. Trụ 2,55×1,16×3,8 bắt đầu +1,72 | đài mesh, trụ hộp, kết cấu tĩnh. Ở mực nước mặc định phần thân trụ và đài nằm trên nước. Mục tiêu khảo sát chìm chính là cọc |
| Cọc, generator:247–267 | x=−2,6 / −1,3 / 0 / 1,3 / 2,6, y=±0,8, bán kính 0,30. Từ z=−4,23 đến +0,28 | 2×5 trụ tròn proxy, khe 0,70 và 1,00. Bề mặt hư hại ở cọc 1_2, 1_3, 2_4 khác collision. Thép lộ, đá, cây và hà bám không có tiếp xúc riêng |

Kích thước là giả định theo external/README.md:413–415. Không có hồ sơ đo phần chìm. Hộp ROV rộng 0,575 m để lại 0,125 m tổng khi căn đúng trục qua khe 0,70 m. Chiếu ngang khi yaw θ là $0.575|\cos\theta|+0.457|\sin\theta|$ m. Ở 45° được 0,730 m. Không dùng khoảng hở hình ảnh để bảo đảm an toàn. Kiểm va chạm tương lai phải so contact, mesh nhìn thấy và vị trí thân. Không ép xe chìm chạm mặt dưới đài nằm trên nước.

## Dòng chảy

G/src/ocean_current.cpp:21–23 khởi tạo enabled=false và speed=0. Chỉ đặt current:=true mới khởi động node, cần đọc lại enabled, speed và heading để chứng minh dòng thực sự khác 0. L:271–275 thêm namespace, default_current=0 khi bật. G/src/ocean_current.cpp:22–37,55–70 cập nhật wall timer 200 ms, topic /model/bluerov2_heavy/ocean_current. $v_c=U(\sin\theta,\cos\theta,0)$, U=0–0,30 m/s, hướng **chảy tới** đo thuận kim đồng hồ từ Bắc. 0° Bắc, 90° Đông, 180° Nam, 270° Tây. Cản dùng vận tốc tương đối ở 02. Ở thân nằm ngang hướng Đông và đứng yên, dòng Đông 0,30 cho lực cản đẩy về Đông $5(0.3)+8(0.3)^2=2.22$ N theo mô hình. Đây là dự báo. Marker GUI chỉ hiển thị, DVL giữ tham chiếu đáy. Không có trường dòng quanh từng cọc, xoáy tách dòng hoặc biến thiên theo sâu.

## Quang học và video

L:390–398,414–415,531–579 yêu cầu bridge và camera khi bật turbidity, lights cần turbidity. G/src/turbidity.cpp:91–105,124–147,278–280,361–388,402–447 dùng RGB tuyến tính, depth đồng bộ và pose /odom gần nhất để tính đoạn tia trong nước. Đây là sử dụng Ground Truth trong bộ sinh ảnh. Pose không được ghép stamp chặt như cặp RGB/depth. Đèn được lấy mẫu theo khối 2×2 pixel. Với $E=NTU\,d_{water}$,

$$I_c=J_c(1+L_c)e^{-k_{D,c}E}+B_{\infty,c}(1-e^{-k_{B,c}E})+S_{lamp,c}.$$

G/config/bridge_turbidity.yaml:3–6 cho RGB $k_D=(0.0038,0.0023,0.0031)$, $k_B=(0.0031,0.0024,0.0030)$ m⁻¹ NTU⁻¹, nền (0.19,0.24,0.13). 0–500 NTU. Khi đèn tắt và 0 NTU, công thức trả ảnh gốc. 100 NTU, 2 m cho truyền qua đỏ khoảng 0,468 theo giả định. Không quy NTU sang tầm nhìn thực. Thiếu tán xạ tiến, khúc xạ, bùn bị khuấy và hiệu chuẩn theo mẫu nước.

G/config/lumen_lights.json:2–14, L:114–145 đặt x=0,248, bên trái y dương, bên phải đối xứng. Trên/giữa/dưới có |y|=0,195/0,232/0,195 và z=0,105/0,024/−0,061. Pitch 8°/0°/−8°, yaw trái 9°/13°/6°, phải ngược dấu. Góc mở toàn phần 135°, vùng mạnh 55°, gain trực tiếp 2,8 và tán xạ 0,2. Vỏ là STL theo G/models/bluerov2_heavy/meshes/README.md:3–7. Ánh sáng tác động lên ảnh xử lý, không thêm khối lượng hoặc mô hình công suất. external/README.md:436 còn ghi chưa có đèn, mâu thuẫn với L và phần hướng dẫn ngay sau đó.

GstCameraPlugin.cc trong build_humble/rov2_gazebo:214–225,293–305 cập nhật tilt hai lượt render. Không thấy TF động tương ứng trong L. ROS /rov2/camera/image_raw và video H.264 RTP UDP 5600 nhận ảnh sau xử lý, không chắc đồng nhất độ trễ do mã hóa. Không lấy FPS ROS làm FPS QGC. Chưa đo trễ đầu cuối, kiểm tilt bằng bia và TF trước khi dùng định lượng.

## Âm học

G/scripts/ping_protocol.py:107–137,208–254 và external/run-ping-viewer.sh:5–17 phân Ping1D 9090 và Ping360 9092. [Ping Viewer](https://docs.bluerobotics.com/ping-viewer/device-manager/) hiển thị giao thức. Với [Ping360](https://bluerobotics.com/store/sonars/imaging-sonars/ping360-sonar-r1-rp/), công suất phản hồi trong G/scripts/ping360_acoustics.py:132–176 tỷ lệ $wR(5/r)^3 10^{-2\alpha r/10}$ và thêm nhiễu, ringdown, tán xạ thể tích. Từng tia dừng ở giao điểm đầu tiên. Phản xạ bê tông 0,85 và đáy 0,12 là giả định. Không giải lan truyền đa đường, phản xạ mặt nước hoặc liên hệ NTU với âm học. Ảnh cũ của Viewer dùng để minh họa, chưa đo xác suất phát hiện.
