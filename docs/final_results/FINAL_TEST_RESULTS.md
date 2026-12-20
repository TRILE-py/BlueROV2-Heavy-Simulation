# Kết quả kiểm chứng

Mỗi cấu hình chính chạy một lượt. Dữ liệu Stock dùng nhánh fresh trừ before_static. Các chỉ tiêu là quan sát mô phỏng. RMSE = √mean(e²). Xem README_FINAL.md về lệnh tái lập, mốc và dữ liệu gốc. Điều kiện phân tích và công thức chi tiết tại ALGORITHM_ANALYSIS.md và CUSTOM_MODE_ANALYSIS.md.

## 01. Tín hiệu và mốc

Đối chiếu sơ đồ system, control, limit, transfer với ALGORITHM_ANALYSIS.md. Nét nối biểu diễn đường tín hiệu, không biểu diễn thời gian thực thi.

## 02. Động lực học

Thử trực tiếp Gazebo, không có firmware. Đặt lại trạng thái giữa xung, so cùng lực và cản. Điều kiện mong đợi là tăng quán tính làm giảm gia tốc, sau ngắt thì tốc độ và góc giảm. Đáp ứng phù hợp. Xem comparison/*.sdf và *.csv.

| condition | acceleration_m_s2 | peak_m_s | end_m_s |
|---|---|---|---|
| nominal | 1,2820 | 0,9346 | 0,1167 |
| no_added | 1,4679 | 1,0183 | 0,0968 |

| phase | duration | z0 | z1 | roll0 | roll1 | pitch0 | pitch1 |
|---|---|---|---|---|---|---|---|
| float | 2,0000 | -2,0000 | -1,8327 | -0,0000 | -0,0000 | 0,0000 | 0,0000 |
| Surge_free | 3,9800 | -1,9114 | -1,1826 | 0,0000 | 0,0000 | 6,2494 | 1,1736 |
| Sway_free | 0,9800 | -1,9674 | -1,8618 | -0,5528 | 0,0240 | -0,0010 | -0,0061 |
| Heave_free | 0,9800 | -1,9255 | -1,6057 | -0,0000 | -0,0000 | -0,0000 | 0,0000 |
| Roll_free | 3,9800 | -1,9678 | -1,2856 | 18,6918 | 0,0014 | 0,0000 | 0,0000 |
| Pitch_free | 3,9800 | -1,9675 | -1,2827 | -0,0000 | -0,0000 | 10,7553 | 0,0190 |
| Yaw_free | 0,9800 | -1,9674 | -1,8614 | -0,0005 | 0,0004 | -0,0238 | 0,0057 |

## 03. Tám động cơ

Dấu vận tốc chính và chiều joint phải phù hợp cột B. Dữ liệu pulses.csv là thay đổi sau xung ±8 N từ thử trực tiếp, T1–T4 điều khiển ngang và T5–T8 đứng. Tọa độ và bảng lực trong ALGORITHM_ANALYSIS.md. manual.csv là thay đổi vận tốc theo từng lệnh nối tiếp stock01, không reset giữa các kênh.

| axis | T1 | T2 | T3 | T4 | T5 | T6 | T7 | T8 |
|---|---|---|---|---|---|---|---|---|
| X | 0,7071 | 0,7071 | -0,7071 | -0,7071 | 0,0000 | 0,0000 | 0,0000 | 0,0000 |
| Y | 0,7071 | -0,7071 | 0,7071 | -0,7071 | 0,0000 | -0,0000 | -0,0000 | 0,0000 |
| Z | -0,0000 | -0,0000 | -0,0000 | -0,0000 | 1,0000 | 1,0000 | 1,0000 | 1,0000 |
| K | 0,0000 | -0,0000 | 0,0000 | -0,0000 | -0,2150 | 0,2150 | -0,2150 | 0,2150 |
| M | 0,0000 | 0,0000 | -0,0000 | -0,0000 | -0,1180 | -0,1180 | 0,1180 | 0,1180 |
| N | 0,1640 | -0,1640 | -0,1711 | 0,1711 | 0,0000 | -0,0000 | 0,0000 | -0,0000 |

| phase | du | dv | dw | dp | dq | dr | joint_rad_s |
|---|---|---|---|---|---|---|---|
| T1_8 | 0,0953 | 0,0763 | 0,0215 | -0,0227 | 0,0287 | 0,4100 | 145,6728 |
| T1_-8 | -0,0878 | -0,0824 | 0,0215 | 0,0213 | -0,0291 | -0,4131 | -145,6728 |
| T2_8 | 0,0949 | -0,0761 | 0,0215 | 0,0223 | 0,0292 | -0,4092 | 145,6728 |
| T2_-8 | -0,0881 | 0,0827 | 0,0215 | -0,0208 | -0,0295 | 0,4140 | -145,6728 |
| T3_8 | -0,0950 | 0,0760 | 0,0215 | -0,0226 | -0,0286 | -0,4264 | -145,6728 |
| T3_-8 | 0,0877 | -0,0825 | 0,0215 | 0,0213 | 0,0291 | 0,4303 | 145,6728 |
| T4_8 | -0,0954 | -0,0762 | 0,0215 | 0,0223 | -0,0292 | 0,4272 | -145,6728 |
| T4_-8 | 0,0877 | 0,0825 | 0,0215 | -0,0207 | 0,0294 | -0,4303 | 145,6728 |
| T5_8 | 0,0074 | -0,0115 | 0,1278 | -0,7501 | -0,4258 | 0,0003 | 145,6728 |
| T5_-8 | 0,0035 | -0,0054 | -0,0878 | 0,7505 | 0,4266 | 0,0009 | -145,6728 |
| T6_8 | 0,0074 | 0,0115 | 0,1278 | 0,7501 | -0,4258 | -0,0003 | -145,6728 |
| T6_-8 | 0,0035 | 0,0054 | -0,0882 | -0,7515 | 0,4272 | -0,0009 | 145,6728 |
| T7_8 | -0,0075 | -0,0117 | 0,1282 | -0,7511 | 0,4264 | -0,0003 | -145,6728 |
| T7_-8 | -0,0035 | -0,0054 | -0,0882 | 0,7515 | -0,4272 | -0,0009 | 145,6728 |
| T8_8 | -0,0075 | 0,0117 | 0,1282 | 0,7511 | 0,4264 | 0,0003 | 145,6728 |
| T8_-8 | -0,0035 | 0,0054 | -0,0878 | -0,7505 | -0,4266 | 0,0009 | -145,6728 |

| phase | delta_u | delta_v | delta_w | delta_p | delta_q | delta_r | max_abs_N |
|---|---|---|---|---|---|---|---|
| manual_x | 0,3662 | -0,0000 | 0,0232 | -0,0001 | 0,1322 | 0,0000 | 7,7220 |
| manual_y | -0,0506 | -0,3452 | 0,0143 | 0,0904 | -0,0500 | 0,0795 | 7,7220 |
| manual_z | -0,0332 | 0,0545 | -0,1505 | -0,0268 | -0,0040 | -0,0206 | 3,1163 |
| manual_yaw | 0,0220 | 0,0624 | 0,0290 | 0,0391 | 0,0385 | -1,1367 | 5,6628 |
| manual_roll | -0,0207 | 0,0945 | 0,0706 | 0,5270 | -0,0145 | 0,1442 | 18,0180 |
| manual_pitch | 0,1376 | -0,0564 | 0,0344 | 0,3528 | -2,7213 | 0,0176 | 18,0180 |

## 04. Stabilize

stock01, nước đứng, xung roll và pitch đồng thời trong 2 s rồi nhả 5 s. Dải góc ±1°, yaw ±3° quanh trung bình giây cuối. Cần còn ít nhất 3 s trong dải. Giá trị yaw bằng 0 s chỉ cho thấy đã nằm trong dải so với mốc hậu nghiệm ngay lúc nhả.

| axis | start_deg | reference_deg | settling_s | bias_deg | overshoot_deg |
|---|---|---|---|---|---|
| roll | 22,6011 | 0,0000 | 0,5000 | 0,1525 | 0,0000 |
| pitch | -17,8170 | 0,0000 | 1,6200 | -0,3134 | 0,0000 |
| yaw | -47,3186 | -49,5139 | 0,0000 | 0,0001 | 0,0001 |

## 05. Áp suất và Depth Hold

Bàn JSON riêng cho gradient, không arm. Mỗi bậc dùng 80 mẫu. So hệ số hồi quy với 9810 Pa/m. Sau sửa, hệ số khớp trong độ phân giải phép đo. Độ sâu suy ra và EKF tính riêng.

| version | Pa_per_m | intercept_Pa | baro_RMSE_m | ekf_RMSE_m |
|---|---|---|---|---|
| before_static | 10042,0122 | 101325,0106 | 0,0417 | 0,0309 |
| after_static | 9810,0003 | 101325,0123 | 0,0000 | 0,0108 |

| version | n | gt_m | pa | inferred_m | ekf_m | err_baro_m | err_ekf_m |
|---|---|---|---|---|---|---|---|
| before_static | 80,0000 | 0,0000 | 101325,0122 | 0,0000 | 0,0001 | 0,0000 | 0,0001 |
| before_static | 80,0000 | 0,5000 | 106346,0205 | 0,5123 | 0,5079 | 0,0123 | 0,0079 |
| before_static | 80,0000 | 1,0000 | 111367,0166 | 1,0247 | 1,0200 | 0,0247 | 0,0200 |
| before_static | 80,0000 | 2,0000 | 121409,0332 | 2,0494 | 2,0327 | 0,0494 | 0,0327 |
| before_static | 80,0000 | 3,0000 | 131451,0498 | 3,0741 | 3,0571 | 0,0741 | 0,0571 |
| after_static | 80,0000 | 0,0000 | 101325,0122 | 0,0000 | 0,0001 | 0,0000 | 0,0001 |
| after_static | 80,0000 | 0,5000 | 106230,0171 | 0,5000 | 0,4956 | 0,0000 | -0,0044 |
| after_static | 80,0000 | 1,0000 | 111135,0098 | 1,0000 | 0,9954 | -0,0000 | -0,0046 |
| after_static | 80,0000 | 2,0000 | 120945,0073 | 2,0000 | 1,9837 | -0,0000 | -0,0163 |
| after_static | 80,0000 | 3,0000 | 130755,0171 | 3,0000 | 2,9834 | 0,0000 | -0,0166 |

Trong Gazebo, depth02 phát lại cùng đích và ngừng phát 2 s cuối. RMSE bám dùng toàn pha, sai số e = −z − h*, sai số ước lượng D + z. Bias lấy 3 s cuối. Xác lập ±5 cm trong phần còn lại dài ít nhất 3 s. Độ vượt tính theo chiều bước. Khác stock01 phát đích một lần. Không đổi PID.

| target_m | t0 | RMSE_tracking_m | RMSE_est_m | bias_last3_m | settling_s | overshoot_m |
|---|---|---|---|---|---|---|
| 1,5000 | 25,7400 | 0,0995 | 0,0267 | 0,0221 | 0,7400 | 0,0300 |
| 1,0000 | 32,7400 | 0,1120 | 0,0255 | 0,0231 | 0,8600 | 0,0190 |
| 2,0000 | 41,7400 | 0,2491 | 0,0275 | 0,0275 | 1,3400 | 0,0483 |
| 3,0000 | 50,7400 | 0,2462 | 0,0283 | 0,0279 | 1,8000 | 0,0518 |
| 2,0000 | 59,7400 | 0,2615 | 0,0281 | 0,0247 | 2,6000 | 0,0060 |

Pha force gửi yêu cầu +8 N, sau đó clear. Không có phép đo tải riêng. Lệnh shell đồng bộ gây khoảng trống ghi tối đa 0,26 s.

| phase | start | end | min_h | max_h | end_h | rms_gt | rms_est |
|---|---|---|---|---|---|---|---|
| force | 68,9800 | 70,2200 | 2,0011 | 2,0229 | 2,0066 | 0,0098 | 0,0235 |
| recovery | 70,4800 | 76,2200 | 2,0091 | 2,0326 | 2,0282 | 0,0280 | 0,0253 |

## 06. DVL và EKF3

flows01 không GPS. Mỗi stamp DVL dùng một lần. Đạo hàm vị trí đầu đo đặt cách gốc 0,16 m theo −z rồi quay về thân. Vận tốc EKF đối chiếu tại gốc. Dùng offset thời gian trung vị giữa boot và t, bù dịch chuyển gốc ban đầu. drift_xy là thay đổi sai số từ đầu đến cuối nhóm, kể cả khi nhóm gồm nhiều pha. Mẫu biên trước/sau mất khóa có thể còn hợp lệ.

| phase | n | valid | median_ms | rms_dvl_mps | rms_ekf_mps | rms_pos_m | drift_xy_m |
|---|---|---|---|---|---|---|---|
| hold | 604,0000 | 604,0000 | 40,0000 | 0,0072 | 0,0069 | 0,0236 | 0,0286 |
| drift | 242,0000 | 242,0000 | 40,0000 | 0,0071 | 0,0075 | 0,0305 | 0,0506 |
| lost | 101,0000 | 3,0000 | 40,0000 | 0,0076 | 0,0538 | 0,1355 | 0,2279 |
| recover | 81,0000 | 78,0000 | 40,0000 | 0,0074 | 0,0143 | 0,4929 | 0,2290 |

| phase | start | end | mode | arm | beams | flags | shift_xy_m |
|---|---|---|---|---|---|---|---|
| lost | 156,2200 | 166,1400 | 16,0000 | 1,0000 | 0,0000 | 167,0000 | 0,4400 |
| recover | 166,2200 | 174,1400 | 16,0000 | 1,0000 | 4,0000 | 303,0000 | 0,0132 |
| gcs_loss | 174,1600 | 181,1400 | 16,0000 | 1,0000 | 4,0000 | 303,0000 | 0,0069 |

Mất đáy làm cờ 303 về 167 trong khi mode 16 vẫn arm. FS_EKF_ACTION=0. GCS_Common.cpp 7452–7457 ghi nhận MANUAL_CONTROL như heartbeat, nên ngừng riêng HEARTBEAT 7 s trong flows01 không gây disarm. stock01 ngừng cần 5 s, mất arm sau khoảng 3 s theo FS_PILOT_INPUT=2. Không đồng nhất với đóng ứng dụng QGC. adapter_test.txt là unit test biên dùng mẫu từ raw01 và lỗi đầu vào có chủ đích.

## 07. Giữ vị trí

Mỗi pha tính r = hypot(x−x₀,y−y₀) trong 8 s đầu, độ sâu so với 1,5 m. Dòng hướng Đông. hold là mode 16, drift là mode 2. Các pha nối tiếp. Không có lợi thế rõ ở nước đứng. Khi có dòng, mode 16 giảm dịch chuyển. mean_sum là trung bình tổng trị tuyệt đối lệnh lực, sat_fraction là tỷ lệ mẫu-kênh chạm biên mô hình.

| phase | rms_xy_m | max_xy_m | rms_h_m | rms_yaw_deg | mean_sum_N | sat_fraction |
|---|---|---|---|---|---|---|
| hold_0 | 0,0056 | 0,0079 | 0,0212 | 0,0414 | 1,8474 | 0,0000 |
| drift_0 | 0,0052 | 0,0073 | 0,0214 | 0,0406 | 1,8147 | 0,0000 |
| hold_0.05 | 0,0083 | 0,0114 | 0,0207 | 0,0490 | 2,2055 | 0,0000 |
| hold_0.1 | 0,0031 | 0,0054 | 0,0213 | 0,0183 | 2,6435 | 0,0000 |
| drift_0.1 | 0,3548 | 0,6528 | 0,0214 | 0,0128 | 1,8009 | 0,0000 |
| hold_0.2 | 0,0069 | 0,0099 | 0,0197 | 0,0214 | 3,6755 | 0,0000 |
| hold_0.3 | 0,0100 | 0,0153 | 0,0210 | 0,0163 | 4,9595 | 0,0000 |
| drift_0.3 | 1,1084 | 2,0218 | 0,0213 | 0,0737 | 1,8101 | 0,0000 |

## 08. Vách và Mode 22

Đặt vách tâm x = 3,4 m, near02 dùng 2,4 m và near15 dùng 1,9 m. Khoảng cách chuẩn d = x_vách − 0,15 − x_ROV − [R r_ping]ₓ với tọa độ theo mét và offset ba thành phần (0.25, 0, −0.015). Đánh giá từ lúc tiến đến hết nhả. Điểm đo có thể đi qua mặt phẳng trong khi vỏ va chạm còn bên ngoài. intrusion = max(0,1−min(d)). brake là thời gian từ khi d < 1,3 đến lần đầu tốc độ dọc thế giới có độ lớn dưới 0,02 m/s trong vùng. Không yêu cầu duy trì tốc độ đó. end_release là cuối 3 s nhả.

| trial | initial_m | min_m | intrusion_m | end_cmd_m | end_release_m | brake_s | peak_mps | min_cmd_mps |
|---|---|---|---|---|---|---|---|---|
| away30 | 3,0029 | 0,9529 | 0,0471 | 1,0020 | 1,0002 | 1,8600 | 0,2081 | -0,0258 |
| contact01 | 3,0064 | -0,0216 | 1,0216 | -0,0215 | -0,0215 | 6,5800 | 0,2061 | -0,0007 |
| counter01 | 3,0013 | 2,1461 | 0,0000 | 2,1625 | 2,1473 | nan | 0,1532 | -0,0049 |
| cross10 | 3,0007 | 0,9409 | 0,0591 | 1,0022 | 1,0066 | 1,9000 | 0,2038 | -0,0379 |
| fast01 | 3,0007 | 0,8293 | 0,1707 | 0,9879 | 1,0048 | 1,2600 | 0,4533 | -0,1089 |
| fused01 | 2,9978 | 0,9279 | 0,0721 | 0,9595 | 0,9606 | 2,1000 | 0,2038 | -0,0130 |
| kf01 | 3,0017 | 0,9279 | 0,0721 | 0,9945 | 0,9952 | 2,1000 | 0,2034 | -0,0251 |
| near02 | 2,0101 | 0,9495 | 0,0505 | 0,9916 | 1,0001 | 1,8600 | 0,2019 | -0,0332 |
| near15 | 1,4965 | 0,9569 | 0,0431 | 0,9939 | 1,0074 | 1,8600 | 0,1998 | -0,0348 |
| push10 | 3,0029 | 0,9463 | 0,0537 | 1,0021 | 1,0099 | 1,8800 | 0,2058 | -0,0282 |
| push30 | 2,9966 | 0,9603 | 0,0397 | 1,0027 | 1,0057 | 1,8600 | 0,2028 | -0,0252 |
| raw01 | 3,0092 | 0,9551 | 0,0449 | 0,9782 | 1,0005 | 1,8600 | 0,2058 | -0,0268 |
| raw15 | 2,9996 | 0,9540 | 0,0460 | 1,0008 | 1,0087 | 1,9000 | 0,2045 | -0,0248 |
| stockwall | 2,9934 | -0,0156 | 1,0156 | 0,0483 | -0,0156 | 6,9600 | 0,2046 | 0,0025 |

| trial | rms_depth_m | rms_yaw_deg | mean_sum_N | sat_frac | max_abs_y_m |
|---|---|---|---|---|---|
| away30 | 0,0217 | 0,0583 | 7,0095 | 0,0000 | 0,0108 |
| contact01 | 0,0217 | 0,0295 | 8,5641 | 0,0000 | 0,0130 |
| counter01 | 0,0214 | 0,0434 | 6,9696 | 0,0000 | 0,0064 |
| cross10 | 0,0216 | 0,0329 | 3,8690 | 0,0000 | 0,0076 |
| fast01 | 0,0211 | 0,0263 | 5,1402 | 0,0000 | 0,0129 |
| fused01 | 0,0213 | 0,0268 | 3,3701 | 0,0000 | 0,0144 |
| kf01 | 0,0214 | 0,0327 | 3,3905 | 0,0000 | 0,0120 |
| near02 | 0,0212 | 0,0325 | 3,3829 | 0,0000 | 0,0133 |
| near15 | 0,0209 | 0,0250 | 3,4259 | 0,0000 | 0,0071 |
| push10 | 0,0217 | 0,0322 | 3,1029 | 0,0000 | 0,0078 |
| push30 | 0,0214 | 0,0366 | 3,9664 | 0,0000 | 0,0041 |
| raw01 | 0,0216 | 0,0515 | 3,7653 | 0,0000 | 0,0082 |
| raw15 | 0,0210 | 0,0188 | 3,4368 | 0,0000 | 0,0102 |
| stockwall | 0,0215 | 0,0288 | 3,7648 | 0,0000 | 0,0107 |

stockwall là Stock 16. Các lượt còn lại là Custom 22. raw15, kf01, fused01 dùng lệnh 450 trong 15 s. raw01 và fast01 dùng 450 và 700 trong 12 s. push10/30 có dòng hướng Đông 0,10/0,30 m/s, away30 hướng Tây, cross10 hướng Bắc. Không thấy xu hướng đơn điệu với tốc độ dòng. Cả ba lựa chọn đều vượt 1 m về phía gần trong thử chuẩn. Contact và counter01 dùng ACTION=1, không tính là phép thử đạt bảo vệ. Tại contact01, firmware báo chốt 8% ở 54,48 s, nhả cần vẫn chốt, kéo lùi thoát lúc 60,06 s. Chưa đo lực tiếp xúc. Xem fault.csv cho mất tia, phục hồi, lùi và các pha phụ.

## 09. Bộ lọc

So đồng thời trong một lượt, trên các lần phát bộ ba NAMED_VALUE_INT hợp lệ, xem aligned.csv. Nội suy GT theo boot kể từ khởi động mô phỏng, không dịch để tối ưu RMSE báo cáo. Độ trễ biểu kiến là dịch chuyển tối ưu trong [−0,30,0,50] s bước 10 ms. std_last2 là độ lệch chuẩn phần dư 2 s cuối, không tách hoàn toàn chuyển động. Tín hiệu đã lượng tử cm.

| trial | channel | n | Hz | RMSE_m | bias_m | std_last2_m | apparent_lag_s |
|---|---|---|---|---|---|---|---|
| raw01 | Raw | 74,0000 | 4,9261 | 0,0288 | 0,0181 | 0,0095 | 0,1500 |
| raw01 | KF | 74,0000 | 4,9261 | 0,0723 | 0,0099 | 0,0030 | 0,0900 |
| raw01 | EKF | 74,0000 | 4,9261 | 0,0371 | 0,0347 | 0,0024 | 0,1700 |

Đối chiếu DataFlash 10 Hz chưa lượng tử thành số nguyên cm, dùng cờ RawOk và FiltOk. Không gộp các kịch bản hoặc coi các kênh đồng thời là ba lần lặp. Sai số trên đoạn tiếp xúc chỉ tính phần còn đo được.

| trial | n | selected | raw_RMSE_m | kf_RMSE_m | fused_RMSE_m | contact_max |
|---|---|---|---|---|---|---|
| away30 | 180,0000 | 0,0000 | 0,0277 | 0,0622 | 0,0404 | 0,0000 |
| contact01 | 142,0000 | 0,0000 | 0,0379 | 0,0567 | 0,0430 | 1,0000 |
| counter01 | 89,0000 | 0,0000 | 0,0255 | 0,0403 | 0,0303 | 0,0000 |
| cross10 | 180,0000 | 0,0000 | 0,0275 | 0,0617 | 0,0423 | 0,0000 |
| fast01 | 150,0000 | 0,0000 | 0,0408 | 0,0721 | 0,0466 | 0,0000 |
| fused01 | 180,0000 | 2,0000 | 0,0250 | 0,0662 | 0,0415 | 0,0000 |
| kf01 | 180,0000 | 1,0000 | 0,0245 | 0,0653 | 0,0401 | 0,0000 |
| near02 | 150,0000 | 0,0000 | 0,0190 | 0,0377 | 0,0327 | 0,0000 |
| near15 | 130,0000 | 0,0000 | 0,0161 | 0,0272 | 0,0234 | 0,0000 |
| push10 | 180,0000 | 0,0000 | 0,0248 | 0,0653 | 0,0406 | 0,0000 |
| push30 | 180,0000 | 0,0000 | 0,0260 | 0,0613 | 0,0382 | 0,0000 |
| raw01 | 150,0000 | 0,0000 | 0,0296 | 0,0735 | 0,0438 | 0,0000 |
| raw15 | 180,0000 | 0,0000 | 0,0273 | 0,0618 | 0,0430 | 0,0000 |

## 10. Cầu và cảm biến khảo sát

bridge01 bắt đầu ở (−7,4, −0,8) m, vào mode 22, tiến 12 s, Ping giảm từ khoảng 4,28 xuống 1,95 m rồi nhả. Không dùng lượt này làm bằng chứng đạt 1 m. Ghi 344 scan, 401 giá trị/scan, lưu cực tiểu mỗi scan. UDP localhost phản hồi gói 1300 và 2300 đúng checksum. Gói 2300 dài 14 byte payload chỉ xác nhận giao thức. Chưa kiểm tra toàn bộ giao diện Ping Viewer hoặc video QGC trong FINAL.

| image | t_s | mean_RGB01 | std_RGB01 | PWM |
|---|---|---|---|---|
| frame_ntu0_54.10.png | 54,1000 | 0,2379 | 0,2029 | 1100,0000 |
| frame_ntu100_57.10.png | 57,1000 | 0,4288 | 0,0752 | 1100,0000 |
| frame_lit_63.10.png | 63,1000 | 0,4560 | 0,0764 | 1600,0000 |

Trung bình và độ lệch chuẩn toàn bộ kênh RGB trên thang 0–1. Lệnh đèn chung tăng 1100 lên 1600 µs. Ảnh khác thời điểm, không dùng để hiệu chuẩn NTU hoặc hiệu suất từng đèn. Xem camera.png, bridge.png và events.txt.

## 11. Navigator

Xem SIM_TO_REAL_DEPLOYMENT.md, binary.sha256 và log. Mẫu hiện trường chờ dữ liệu.

## 12. Nguồn

index.csv liên kết 25 ảnh với công thức, đầu vào, đầu ra, dòng nguồn và SHA. Các file patch được tính từ bản sao trước FINAL hoặc commit gốc.

## 13. Demo

Dùng DEMO_GUIDE.md. Không mở hai backend hoặc dùng liên kết tới thiết bị thật.

## 14. Tổng hợp

indicators.csv cho tra cứu nhanh, runs.csv ghi tham số, phiên bản và tỷ số thời gian mô phỏng/thời gian máy gồm cả khởi động. Đây không phải phép đo tải CPU. phases.csv ghi trạng thái cuối từng pha.

## Các tình huống bổ sung
### Vách, tốc độ và hướng dòng
Raw từ 2 m và 1,5 m cho khoảng cách nhỏ nhất 0,949 và 0,957 m. Dòng đẩy về vách 0,10 và 0,30 m/s cho 0,946 và 0,960 m. Dòng ngược 0,30 m/s cho 0,953 m và dòng ngang 0,10 m/s cho 0,941 m. Các pha đều giữ lệnh tiến 450. Chưa đủ lần lặp để xếp hạng độ bền vững.
### Xâm nhập và mất hỗ trợ
Trong near15, đưa vách tới x = 1,65 m sau pha lùi. ROV tự lùi khoảng 8,7 cm khi cần trung tính. Ping cuối pha đạt 1,002 m. Khi hạ đáy, số tia khóa về 0, cờ EKF về 167 dù heartbeat còn 22. Khi đáy trở lại, bốn tia và cờ 303 phục hồi. Quay lệch làm mất tia trước, PHDS báo mất dữ liệu.
### Môi trường cầu
bridge01 có 344 lần ghi scan. Ở 100 NTU, độ lệch chuẩn RGB toàn ảnh giảm từ 0,203 xuống 0,075 so với 0 NTU. Lệnh đèn tăng từ 1100 lên 1600 µs. Tiếp cận cọc đến khoảng 1,9 m rồi nhả. Phép thử 1 m có đối chứng dùng vách riêng.
### Khe cọc và liên kết
Trong gap01 tại 51,40 s, tâm ROV ở (−2,598, −0,053) m đi qua giữa hai hàng cọc. Ping trước báo 2,306 m dù khoảng cách ngang từ tâm tới mặt cọc gần nhất chỉ khoảng 0,447 m. Đây là khoảng cách từ tâm, chưa trừ bề rộng thân. Tia trước không bảo vệ bên hông.
Trong link01, tạm dừng SITL 2 s làm plugin báo mất liên kết và đặt lại điều khiển. ROV còn dịch 1,515 m theo Đông. Các giá trị MAVLink lặp khi offline là trạng thái cũ. Ngừng cả cần và heartbeat từ 39,72 s cho trạng thái disarm lúc 42,74 s, cảnh báo GCS lúc 44,94 s. Không quy disarm này cho riêng GCS.
### Contact trong dòng ngược
Lượt counter01 dùng ACTION = 1, dòng 0,30 m/s hướng Tây, lệnh 400 trong 6 s. Kết thúc tiến, Ping còn 2,173 m. Không ghi nhận chốt nhầm trong lượt này. Chưa thử đủ trường hợp bị dòng đẩy lùi liên tục trong khi vẫn yêu cầu tiến.

