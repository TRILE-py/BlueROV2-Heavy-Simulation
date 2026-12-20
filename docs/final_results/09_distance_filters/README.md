# 09. Bộ lọc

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

[Xem lệnh tái lập, phiên bản và quy ước](../README_FINAL.md) · [Danh sách lượt](../14_summary/runs.csv) · [Bảng kết quả](../FINAL_TEST_RESULTS.md)
