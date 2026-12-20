# 02. Động lực học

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

[Xem lệnh tái lập, phiên bản và quy ước](../README_FINAL.md) · [Danh sách lượt](../14_summary/runs.csv) · [Bảng kết quả](../FINAL_TEST_RESULTS.md)
