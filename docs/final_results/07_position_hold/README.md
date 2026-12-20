# 07. Giữ vị trí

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

[Xem lệnh tái lập, phiên bản và quy ước](../README_FINAL.md) · [Danh sách lượt](../14_summary/runs.csv) · [Bảng kết quả](../FINAL_TEST_RESULTS.md)
