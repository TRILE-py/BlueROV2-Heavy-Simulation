# PosHoldDistance trong Custom ArduSub

Nguồn [nguyentrongtri-05/bluerov_custommode](https://github.com/nguyentrongtri-05/bluerov_custommode/tree/b1b9f6a081330f26af673630f9b85c7bb9bbea89), b1b9f6a081330f26af673630f9b85c7bb9bbea89, nền 4.8.0-dev. Phần Mode và thư viện lọc do thành viên nhóm phát triển. Đợt FINAL tích hợp launch, đường cảm biến, lựa chọn mode, bản vá áp suất SITL và kiểm thử. Không chuyển thuật toán sang 4.7.2. Đối chiếu 12_source_code/bluerov_custommode.patch. Giữ giấy phép và ghi nhận tác giả ArduPilot cùng fork theo GPLv3.

## Từ mã đến trạng thái

- ArduSub/mode.h dòng 54 và 388–404 định nghĩa POSHOLD_DIST = 22 và lớp kế thừa ModePoshold. number() còn trả CIRCLE. mode.cpp 46–56 ánh xạ cả 7 và 22 tới cùng đối tượng. control_mode được gán theo yêu cầu. Tránh số 7. 08_custom_mode/raw01/MODE.csv ghi 22 ở 33,510 s và 2 ở 62,438 s. raw.csv xác nhận heartbeat, PHDS.csv xác nhận vòng điều khiển đã chạy.
- mode_poshold_dist.cpp 24–107 lấy RangeFinder backend 0. Gazebo lidar trước → ping_altimeter.py → Range → dvl_mavlink.py → DISTANCE_SENSOR (cm, id 20, hướng 0, covariance 255, chất lượng 0 là chưa biết) → RNGFND1_TYPE=10. Kiểm tra mốc thời gian, frame, hữu hạn và dải 0,3–8 m trước khi gửi. has_data có thể bao gồm trạng thái ngoài dải. Không gửi vô cực hoặc 0 thay mất mẫu. Sau khoảng 500 ms không có cập nhật, backend và logic lọc có thể hết hạn ở các thời điểm khác nhau.
- Vận tốc của bộ lọc thứ hai đến từ AHRS.get_velocity_NED và phép quay về trục tiến. DVL góp qua EKF3. Nguồn này có thể tiếp tục trả ước lượng khi thiếu bottom lock. Đầu vào gia tốc lấy từ mặt phẳng ngang của AHRS, giả định hướng gần pháp tuyến, vách tĩnh.
- mode_poshold.cpp 106–166 có hàm apply_pier_limits_and_slew rỗng và giới hạn đích nhả cần theo từng trục khoảng 0,25 m. Không dựa vào tên PHDS_FWD_MAX, LAT_MAX, SLEW_RATE hoặc SPD_SCL để khẳng định có đủ giới hạn. Có khác biệt nhánh PosHold cơ sở và API giữa hai firmware.

## Luật vận tốc, ACTION = 0

Ký hiệu d là số đo được chọn (m), V = PILOT_SPEED = 200 cm/s, v là lệnh dọc đã qua gain và vùng chết. 450 là đơn vị MANUAL_CONTROL, không phải cm/s. Từ mode_poshold_dist.cpp 123–197, với DIST_MIN = 1 m.

| Miền | Lệnh dọc (cm/s) | Ý nghĩa |
|---|---|---|
| d ≥ 1,30 | v | Thả xa không tự tiến |
| 1 ≤ d < 1,30 | min(v, V(d−1)/0,30) | Chặn lệnh dương tại ngưỡng, cho phép lùi |
| 0,10 < d < 1, hợp lệ | min(v, max(−V/2, −100(1−d))) | Chủ động lùi, kể cả khi người lái vẫn tiến |
| Mất hiệu lực hoặc d ≤ 0,10 | min(v, 0) | Ngăn yêu cầu tiến mới, không hủy quán tính hoặc dòng |

Ví dụ giải tích tại 1,15 m trần bằng 100 cm/s. Tại 0,95 m yêu cầu tối đa −5 cm/s. Đây là giới hạn tốc độ một phía trước vòng NE. Trần lớn hơn lệnh thực trong một phần vùng đệm, nên robot có thể bắt đầu hãm khá sát ngưỡng. Code 212–241 dùng lệnh trước can thiệp để phát hiện nhả cần. Nếu position_ok sai thì chuyển qua chia tốc độ cho V, không còn vòng giữ vị trí ngang. Khe giữa cọc, yaw lệch và độ trễ làm phép đo trước mũi không đại diện khoảng hở toàn thân.

## PHDS_USE_EKF và phép đo

0 dùng Raw. 1 dùng lớp AP_CustomKF_Ping. 2 dùng AP_CustomEKF_Distance. Trong libraries/AP_CustomEKF, hai nhánh đều dự báo x = [d,v]ᵀ theo F = [[1,−Δt],[0,1]], B = [−Δt²/2,Δt]ᵀ. x⁻ = Fx + Ba, P⁻ = FPFᵀ + 0,5 BBᵀ. H_d = [1,0], R_d = 0,05. Nhánh 2 bổ sung H_v = [0,1], R_v = 0,1. Với từng phép đo z, S = HP⁻Hᵀ + R, K = P⁻Hᵀ/S, x⁺ = x⁻ + K(z−Hx⁻), P⁺ = (I−KH)P⁻. Đây là hai KF tuyến tính theo trạng thái. EKF3 ước lượng dẫn đường là bộ riêng.

Dự báo khi 0 < Δt < 0,5 s. Mỗi mẫu Ping mới chỉ dùng một lần. Vận tốc AHRS có thể cập nhật mỗi vòng dù DVL chậm hơn nên các lần đo tương quan. Nhánh 1 cũng có thể khởi tạo bằng vận tốc AHRS. Cổng 5σ ưu tiên vật đột ngột đến gần, reset ngay khi sai số âm vượt cổng, cần năm lần loại liên tiếp ở phía dương. Dấu thời gian fused có thể được làm mới khi update_distance loại mẫu. Không đồng nhất cờ hợp lệ với độ chính xác. PHDS_Raw/KF/EKF phát số nguyên cm, −1 là sentinel, CSV đã chia 100. PHDS.csv từ DataFlash lưu thêm cờ, lựa chọn và Cont. Xem 09_distance_filters cho cách so sánh đồng thời.

## ACTION = 1 và rủi ro

Nhánh Contact 199–265 bỏ bảo vệ Ping. Đòi position_ok, lệnh tiến vượt 2 lần STALL_VEL, forward_out dương và vận tốc dọc nhỏ hơn 0,05 m/s liên tục 1 s. So sánh có dấu làm dòng ngược có thể gây xác nhận nhầm. Khi chốt, lệnh tiến chuẩn hóa bằng clamp(PHDS_PUSH,0,0,30) với giá trị đặt 0,08. Nhả cần có thể tiếp tục đẩy. Cần lùi hoặc tắt ACTION để thoát, kiểm tra lại disarm. Không suy ra lực N từ phần trăm. Không sử dụng trên ROV thật.
