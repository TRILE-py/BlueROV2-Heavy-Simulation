# Bàn giao Đồ án 2 • BlueROV2 Heavy

**Kết luận bảo vệ.** Hệ thống chạy vòng kín trong Gazebo với hai nhánh firmware độc lập. Mode 22 hạn chế tiến gần vách nhưng **không bảo đảm khoảng hở 1 m**. DVL giảm trôi khi còn khóa đáy. Chỉ xác nhận biên dịch cho Navigator ARM32. Chưa có dữ liệu ROV thật hoặc kiểm chứng an toàn phần cứng.

## Hồ sơ trình bày

- [Báo cáo Word](BAO_CAO_DO_AN_2_FINAL.docx) và [PDF](BAO_CAO_DO_AN_2_FINAL.pdf), [PowerPoint có ghi chú](SLIDE_DO_AN_2_FINAL.pptx) và [PDF trình chiếu](SLIDE_DO_AN_2_FINAL.pdf).
- [Báo cáo Markdown](FINAL_TECHNICAL_REPORT.md), [bảng kết quả từng nhóm](FINAL_TEST_RESULTS.md), [CSV chỉ tiêu](14_summary/indicators.csv), [từng lượt](14_summary/runs.csv), [từng pha](14_summary/phases.csv), [hình, đồ thị, dữ liệu và SHA](14_summary/files.csv).
- [Phân tích điều khiển](ALGORITHM_ANALYSIS.md), [thuật toán của thành viên nhóm](CUSTOM_MODE_ANALYSIS.md), [đối chiếu Navigator](SIM_TO_REAL_DEPLOYMENT.md), [25 trích đoạn mã](12_source_code/index.csv), [41 câu hỏi](DEFENSE_GUIDE.md), [demo](DEMO_GUIDE.md), [tái lập](README_FINAL.md) và [nhật ký](../FINAL_PROGRESS.md).
- Gói từ gốc workspace là docs/BLUEROV2_DO_AN_2_FINAL.zip. Kiểm tra bằng `sha256sum -c docs/BLUEROV2_DO_AN_2_FINAL.zip.sha256`. Chưa điền thông tin cá nhân, ngày hoặc chữ ký.

## Những số liệu cần nhớ

| Chỉ tiêu | Kết quả | Cách đọc |
|---|---|---|
| Gradient áp suất trước → sau | 10042,012 → 9810,000 Pa/m | Bàn JSON, năm mức |
| RMSE độ sâu EKF tĩnh | 3,09 → 1,08 cm | Trên năm trung bình |
| Gia tốc surge có / bỏ Added Mass | 1,282 / 1,468 m/s² | Xung 20 N |
| Tám T200 | 16 xung ±8 N, B hạng 6 | N/Y = −0,005 m với mẫu sway |
| Roll / pitch | 0,50 / 1,62 s | Dải ±1° sau nhả |
| Bước đến 3 m | Bias +2,79 cm, xác lập 1,80 s | Dải ±5 cm |
| DVL / EKF3 | RMSE vận tốc 0,00716 / 0,00691 m/s | Các pha hold |
| Dòng 0,30 m/s | RMS ngang 0,010 / 1,108 m | Mode 16 / 2, trong 8 s |
| Stock / Raw / KF / KF có vận tốc | −0,016 / 0,954 / 0,928 / 0,928 m | Khoảng cách pháp tuyến nhỏ nhất, 450 trong 15 s |
| Tiến nhanh | 0,829 m | Lệnh 700 trong 12 s |
| RMSE Raw / KF / KF có vận tốc | 2,88 / 7,23 / 3,71 cm | Cùng 74 lần phát trong raw01 |
| Navigator | ELF32 ARM EABI5 | Chỉ build, rov2_core x86 CTest 1/1 |

## Thành phần và phiên bản

1. external/ardupilot giữ Stock 4.7.2 fb773567896014da007bca58358704d4a0d8516f với sửa đổi AP_Arming_Sub.cpp đã có trước đợt này. SHA binary bắt đầu 72def8cf. external/stock_fresh dùng cùng commit, giữ kiểm tra yaw/origin và thêm gradient SITL nước ngọt. SHA 160c3b33. Không sử dụng stock gốc cho biểu đồ sau hiệu chỉnh.
2. external/bluerov_custommode lấy từ [fork của thành viên nhóm](https://github.com/nguyentrongtri-05/bluerov_custommode) b1b9f6a081330f26af673630f9b85c7bb9bbea89, 4.8.0-dev. SITL 523ae9fe và navigator 03bfbfca. Xem 11_sim_to_real cho hash đầy đủ, nguồn phụ thuộc và log. Không thay đổi luật điều khiển gốc của tác giả. Bản vá áp suất chỉ thuộc nguồn SITL.
3. Thay đổi workspace có diff tại [workspace.patch](12_source_code/workspace.patch). Trong src/rov2_gazebo gồm launch/rov2_ardusub.launch.py (chọn binary, khóa phiên, tách runtime), config/freshwater.parm và custom_distance.parm, scripts/dvl_mavlink.py (tuổi, covariance, Ping), scripts/ping_altimeter.py (seed), test/check_thrusters.py (SIGINT, nhóm tiến trình). external/rov2_keyboard.py thêm phím 5 có kiểm tra PHDS_ACTION. Các phím 1–5 tương ứng Manual 19, Stabilize 0, Depth Hold 2, Position Hold 16, PosHoldDistance 22. Xác nhận chuyển mode bằng MAVLink. Chưa thử phím 5 trực tiếp trên GUI.
4. tools/final chứa runner, bàn thử, các bước dựng hình và xuất báo cáo. 12_source_code/*.patch, workspace.sha256 và 14_summary/verification.csv phục vụ đối chiếu. Mỗi manifest ghi phiên bản và hash lúc chạy. Gốc workspace không có Git HEAD hợp lệ, không khởi tạo lại. Giữ metadata từng repo. Bản cài install_humble đã được đồng bộ có chọn lọc. Mã Classic, rov2_core, tham số hình học, cản và gain không chỉnh.

## Khởi động, dừng và rollback

Chỉ dùng máy mô phỏng. Xem DEMO_GUIDE.md để chạy tự động. Để mở launch thủ công riêng, dùng một terminal đã source /opt/ros/humble/setup.bash, install_humble/setup.bash và src/rov2_gazebo/scripts/setup_harmonic_local.bash. Chỉ chạy một lệnh launch tại một thời điểm.

```bash
ros2 launch rov2_gazebo rov2_ardusub.launch.py firmware:=fresh dvl:=true current:=true gui:=false camera:=false
ros2 launch rov2_gazebo rov2_ardusub.launch.py firmware:=custom dvl:=true ping:=true ping_address:=127.0.0.1 current:=true ping_test_wall:=true gui:=false camera:=false
```

Tường mặc định ở x=5 m, runner dùng dịch vụ set_pose để tạo điều kiện đầu. Domain thủ công mặc định 43. Đảm bảo một chủ thể phát lệnh. Nhả cần, xác nhận disarm rồi Ctrl+C đúng terminal và kiểm tra tiến trình/cổng. Các thư mục external/sitl-run/gazebo[-dvl], fresh-gazebo-dvl và custom-gazebo-dvl dùng trạng thái khác nhau. Các lượt tự động dùng thư mục tạm riêng.

Để quay lại binary cũ, dùng firmware:=stock hoặc bỏ tham số firmware. Muốn phục hồi cả adapter, dừng phiên, giải nén backups/final-pre/source.tar.gz và install.tar.gz **vào hai thư mục tạm riêng**, so sánh từng tệp trong workspace.patch và bản cài, sao lưu thay đổi mới rồi phục hồi đúng tệp đã sửa. Hai cấu hình thêm mới có thể để ngoài đường dẫn launch cũ. Không ghi đè toàn bộ src, EEPROM hoặc firmware. Giữ stock.patch, stock.params, dvl.params và sha256 trong backup để đối chiếu. Không xóa repo Custom hoặc dữ liệu cũ khi quay lại Stock.

## Giới hạn cần công bố

Mỗi cấu hình chủ yếu có một lượt. Không chứng minh hiệu quả ngoài hiện trường, không tách hết khác biệt hai nền firmware. Đích sâu phát một lần không đạt yêu cầu bậc xa. Mất bottom lock có thể vẫn báo mode 16 hoặc 22. Khoảng cách đại diện một hướng nhìn. Contact không đo lực. Cảm biến âm học, ảnh, lực đẩy và mô hình dòng chưa hiệu chuẩn. QGC có kiểm tra cũ, FINAL dùng MAVLink và Ping Protocol headless. Không xác nhận thao tác GUI mới, thời gian thực ARM, tính an toàn khi kết nối phần cứng hoặc tỷ lệ tránh va chạm.

Bước đối chiếu tương lai cần commit, target và ABI BlueOS, file .param, DataFlash, tlog, Ping, DVL, mốc chuẩn, điều kiện dòng và video. Bảng trống [field_template.csv](11_sim_to_real/field_template.csv) dành cho nhóm. Không có bước nạp firmware trong bàn giao.
