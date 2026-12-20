# 06. DVL và EKF3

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

[Xem lệnh tái lập, phiên bản và quy ước](../README_FINAL.md) · [Danh sách lượt](../14_summary/runs.csv) · [Bảng kết quả](../FINAL_TEST_RESULTS.md)
