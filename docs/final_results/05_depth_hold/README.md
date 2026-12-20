# 05. Áp suất và Depth Hold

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

[Xem lệnh tái lập, phiên bản và quy ước](../README_FINAL.md) · [Danh sách lượt](../14_summary/runs.csv) · [Bảng kết quả](../FINAL_TEST_RESULTS.md)
