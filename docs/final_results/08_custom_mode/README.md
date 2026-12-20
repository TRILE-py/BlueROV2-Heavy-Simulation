# 08. Vách và Mode 22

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

[Xem lệnh tái lập, phiên bản và quy ước](../README_FINAL.md) · [Danh sách lượt](../14_summary/runs.csv) · [Bảng kết quả](../FINAL_TEST_RESULTS.md)
