# 10. Cầu và cảm biến khảo sát

bridge01 bắt đầu ở (−7,4, −0,8) m, vào mode 22, tiến 12 s, Ping giảm từ khoảng 4,28 xuống 1,95 m rồi nhả. Không dùng lượt này làm bằng chứng đạt 1 m. Ghi 344 scan, 401 giá trị/scan, lưu cực tiểu mỗi scan. UDP localhost phản hồi gói 1300 và 2300 đúng checksum. Gói 2300 dài 14 byte payload chỉ xác nhận giao thức. Chưa kiểm tra toàn bộ giao diện Ping Viewer hoặc video QGC trong FINAL.

| image | t_s | mean_RGB01 | std_RGB01 | PWM |
|---|---|---|---|---|
| frame_ntu0_54.10.png | 54,1000 | 0,2379 | 0,2029 | 1100,0000 |
| frame_ntu100_57.10.png | 57,1000 | 0,4288 | 0,0752 | 1100,0000 |
| frame_lit_63.10.png | 63,1000 | 0,4560 | 0,0764 | 1600,0000 |

Trung bình và độ lệch chuẩn toàn bộ kênh RGB trên thang 0–1. Lệnh đèn chung tăng 1100 lên 1600 µs. Ảnh khác thời điểm, không dùng để hiệu chuẩn NTU hoặc hiệu suất từng đèn. Xem camera.png, bridge.png và events.txt.

[Xem lệnh tái lập, phiên bản và quy ước](../README_FINAL.md) · [Danh sách lượt](../14_summary/runs.csv) · [Bảng kết quả](../FINAL_TEST_RESULTS.md)
