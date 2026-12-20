# Điều khiển đối chứng và đường truyền tín hiệu

Các lượt Stock vòng kín dùng 4.7.2 fb77356 với bản vá kiểm tra yaw/origin tồn tại trước FINAL và chuyển đổi nước ngọt. Tên hàm, hệ số đầy đủ, bộ lọc và sơ đồ nhánh xem [kiểm toán điều khiển](../final_audit/05_CONTROL_ALGORITHMS.md) và [mixer](../final_audit/03_THRUSTER_AUDIT.md). Ưu tiên params.json của từng lượt nếu khác kiểm toán. Các số dưới đây đọc từ stock01. Chu kỳ danh nghĩa vòng nhanh 1/400 s. CSV lấy theo odometry 50 Hz, không xác nhận jitter của vòng nhanh.

## Khung tham chiếu
Thế giới Gazebo ENU, thân FLU. Cùng vectơ vị trí p_NED = [y,x,−z]ᵀ nếu gốc trùng nhau. Vận tốc thân FRD = [u,−v,−w]ᵀ. Roll dương quanh trục tiến, yaw ENU tăng ngược chiều kim đồng hồ từ Đông, heading tăng theo chiều kim đồng hồ từ Bắc. So sánh yaw phải quấn sai số về ±180°. Vận tốc DVL ở điểm đặt đầu đo là v_O + ω × r. Trong evaluate.py đạo hàm vị trí điểm đo đã quay sang ENU trước khi đổi về thân.

## Động lực học và phân bổ
η̇ = J(η)ν. Trong nước đứng, Mν̇ + C(ν)ν + D(ν)ν + g(η) = Bf. Khi có dòng đều, đặt νᵣ = ν − [Rᵀv_c,0]ᵀ. Dạng tách gồm M_RB ν̇ + C_RB(ν)ν + M_A ν̇ᵣ + C_A(νᵣ)νᵣ + D(νᵣ)νᵣ + g(η). Đây là phương trình tham chiếu. DART tích hợp quán tính bổ sung trên thân, plugin tính cản theo nước. Không suy ra đã tái tạo đủ hạng dòng biến thiên. Xem [kiểm toán vật lý](../final_audit/02_PHYSICS_AUDIT.md).

| Thành phần | model.sdf trong src/rov2_gazebo/models/bluerov2_heavy | Tham số và nguồn | Đối chiếu |
|---|---|---|---|
| M_RB, trọng lực | 5–15, 46–221 | Thân 13 kg và 8 rotor 0,002 kg, CG thân z = −11 mm, cấu hình mô hình | Thả từ z = −2 m trong nominal.csv |
| g và lực nổi | 35–43 | Hộp 13,2 L ở z = 20 mm. Nước 1000 kg/m³, B ≈ 129,49 N, dư ≈ 1,81 N khi ngập hoàn toàn | restoring.png, điểm nổi sát mặt chịu ảnh hưởng hộp |
| M_A, C_A | 16–25, 418–419 | Giả định đường chéo 2,4,5 kg và 0,08/0,10/0,12 kg·m². Tắt tính trùng plugin | mass.csv, slope 0,18 s đầu |
| D | 415–432 | Cản tịnh tiến tuyến tính 5/8/5 N·s/m, bậc hai 8/12/8 N·s²/m². Cản quay 1/1/2 và 0,30/0,35/0,45 theo rad/s. Hệ số giả định | Giảm tốc tự do 4 s, chưa nhận dạng bể |
| Bf | 46–330, 334–414 | Hướng khớp và vị trí tương đối O, f N, mô-men N·m. Biên mô hình 16 V | B.csv, pulses.csv và sway_yaw.csv |

Cột Bᵢ = [dᵢ, rᵢ × dᵢ]ᵀ sau khi quay hướng joint về FLU. Hạng bằng 6 cho thấy đủ sáu hướng cục bộ khi không bão hòa. FRAME_CONFIG = 2, SERVO1…8_FUNCTION = 33…40. AP_Motors6DOF.cpp 156–166 và 500–545 trộn theo hệ số và chuẩn hóa nhóm. Ma trận mixer không phải nghịch đảo chính xác của B. Từ p (µs), u = clip((1500−p)/400,−1,1). Lực đặt f = 51,48u nếu u ≥ 0 và 40,21u nếu u < 0. Dưới 0,196 N coi bằng 0. Không đổi ra lực đo thật. Với mẫu sway, N/Y = −0,005 m do chênh khoảng cách ngang hai cặp. Vòng yaw có thể tạo mô-men đối kháng nếu còn biên. Thử xung hở chỉ chứng minh ghép chéo.

## Các đường điều khiển

| Mode | Đầu vào → khối xử lý → đầu ra | Điều kiện và giới hạn |
|---|---|---|
| 19 Manual | RC → norm_input → roll, pitch, yaw đã nhân gain, ga (1+u)/2, forward, lateral → mixer | mode_manual.cpp 17–34. Không phản hồi góc, lệnh liên tiếp nên có vận tốc dư |
| 0 Stabilize | RC → góc roll/pitch, yaw rate hoặc hướng giữ → sai lệch quaternion → tốc độ đặt → gyro PID/PI → mixer | mode_stabilize.cpp 13–68. Nhả yaw có cửa sổ chuyển khoảng 250 ms. Chuyển động tịnh tiến vẫn do người lái |
| 2 AltHold | h*, h EKF → tốc độ đứng → gia tốc → lực đứng, song song Stabilize | mode_althold.cpp 73–130. Kiểm tra baro, giới hạn gần mặt/đáy, điều chỉnh theo tốc độ leo và jerk |
| 16 PosHold | Cần thân → v* NE → đích vị trí → tốc độ → gia tốc ngang → translate_pos_control_rp → forward/lateral | mode_poshold.cpp 101–132. Cần position_ok khi vào. Nếu mất, có nhánh dùng trực tiếp tốc độ cần chuẩn hóa. Giữ độ sâu vẫn riêng |

Kiểm tra mode.cpp 74–112,157–170 trước khi thay mode. Đối chiếu heartbeat sau lệnh. Khi disarm, bộ điều khiển được thả và ga trung tính. Khâu góc gần điểm làm việc có P = 6 s⁻¹ cả ba trục, ngoài vùng tuyến tính có giới hạn gia tốc. Ở vòng roll, e = LPF(ω* − ω), đầu ra gần đúng Kp e + I + Kd LPF(Δe/Δt). P/I/D = 0,135/0,09/0,0036. Lọc đích và đạo hàm 30 Hz, IMAX 0,444. AC_PID.cpp 196–309 cho phép tích phân giảm khi bị giới hạn. Không phải mọi chuẩn hóa nhóm đều phản ánh đủ vào cờ limit. Vòng đứng PSC_D_POS_P = 3, PSC_D_VEL_P = 8, PSC_D_ACC_P/I = 0,05/0,01, D = 0. Vòng ngang PSC_NE_POS_P = 1, PSC_NE_VEL_P/I = 6/0,5. v* = v_ff + P_s(p*−p̂), a* = a_ff + PI(v*−v̂), với P_s có giới hạn căn bậc hai. Không suy diễn mọi khâu đều PID.

## Áp suất và định vị

Gazebo → JSON độ cao → SITL sim_alt → AP_Baro_SITL.cpp 126–128 → AP_Baro.cpp 923–926 → EKF3 → AltHold. Đường này tái tạo áp suất từ độ cao. Hệ số cũ 1024 × 9,80665 ≈ 10042,01 Pa/m. Mốc nước z = 0, P₀ xấp xỉ 101325 Pa. Tách hai lỗi bằng P = P₀ − 9810z trong bản SITL riêng và BARO_SPEC_GRAV = 9810/9800 cho h = (P−P_ground)/(9800·SPEC_GRAV). Hệ số hiệu dụng phục vụ quy ước chuyển đổi. Nếu mốc hiệu chuẩn khi đang ngập sai, chỉnh hệ số không xóa sai lệch hằng. Độ cao SITL có lượng tử hóa cm. Áp suất tĩnh dùng bàn JSON độc lập, EKF động có mốc, quán tính và trễ riêng. Lệnh đích xa một lần có thể bị giới hạn trong AC_PosControl.cpp quanh dòng 1100. depth02 duy trì cùng đích qua MAVLink đến trước khi kết thúc bậc 2 s, không tuning.

DVL 10 Hz → kiểm tra đáy và ≥3 tia → adapter → VISION_POSITION_DELTA → EKF3. GPS1/2 và SIM_GPS1 tắt, SRC1_POSXY=0, VELXY/Z=6, POSZ=1, YAW=1. Gốc địa lý cấu hình riêng, không cấp tọa độ GT. Với dấu thời gian mẫu Δt từ 50 tới 150 ms, Δs = v_FRD Δt. Bỏ mẫu quá 300 ms, số không hữu hạn và covariance bất hợp lệ. Confidence = clip(100(0,9−√λmax)/0,8,0,100) theo EK3_VIS_VERR_MIN/MAX. Nhiễu danh nghĩa thấp thường vẫn đạt 100. Thông điệp không mang ma trận covariance đầy đủ. Cập nhật EKF theo phần dư vận tốc thân và hiệp phương sai, vị trí ngang tích phân vẫn trôi. Xem [phân tích cảm biến](../final_audit/04_SENSOR_EKF_AUDIT.md) cho đường mã gốc, các thay đổi FINAL nằm tại scripts/dvl_mavlink.py.
