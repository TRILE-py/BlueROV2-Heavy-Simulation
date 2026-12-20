# 08 · Kiểm toán dữ liệu lịch sử

## Có thể trích dẫn đến đâu

Quét đệ quy từ gốc workspace kể cả thư mục ẩn truy cập được, không theo liên kết thư mục ra ngoài. Đếm theo đuôi không phân biệt hoa thường trước khi tạo báo cáo. Có 22 CSV, 4 PDF, 19 tlog, 519 bin, 352 parm, 41 param, 214 log, 516 PNG, 191 JPG, 6 JPEG và 1 BMP kể cả SDK, firmware, tài nguyên UI, ví dụ và fixture. Không thấy .bag, .db3, .mcap hay metadata.yaml của rosbag2. Không suy rằng mọi .bin là log bay. Không tìm trong kho nén backup hoặc ngoài workspace.

Bằng chứng thực nghiệm chính là 14 CSV, 2 PDF, 54 DataFlash BIN, 17 tlog QGC. Hai tlog khác thuộc test pymavlink. CSV/PDF ngoài sitl-run gồm fixture Ruby, environmental_data.csv mẫu Gazebo, bảng phân vùng ESP32, ví dụ waf và tài liệu phụ thuộc. Bảng cuối liệt kê từng ứng viên của dự án, gồm cả ảnh, log liên quan và defaults. Dấu vân tay tính ngày kiểm toán, không chứng minh lịch sử chỉnh sửa.

| Nhóm | Đã đối chiếu | Cách dùng |
|---|---|---|
| external/sitl-run/control-check | telemetry.csv có thời gian, GT, ước lượng, áp suất và pha. controller-parameters.csv có EK3_SRC1_POSXY/VELXY=3/3. external/README.md liên kết gazebo/logs/00000016.BIN, đọc MODE 0,0,2, firmware 4.7.2 fb773567, GPS1_TYPE=1. control-plots.pdf 5 trang | Báo cáo lịch sử profile GPS. Chưa có manifest SDF/plugin, mã tái tạo toàn bộ kịch bản và biểu đồ điều khiển tương ứng. Chạy lại trước khi dùng làm số chính |
| external/sitl-run/dvl-check | mavlink.csv ghi GPS1_TYPE=0, VELXY=6 và delay=30. Có gazebo, dvl, ekf, lock, range, global, camera, aligned và metrics. dvl-ekf3.pdf 3 trang. Chưa có khóa ghép duy nhất tới một BIN | Dùng mô tả phương pháp và tái phân tích lịch sử. Không dùng làm kết quả Position Hold |
| gazebo và gazebo-dvl | Đọc cấu hình đầu log và toàn bộ MODE trong 23 và 31 BIN. Tất cả báo 4.7.2 fb773567. Nhóm đầu 2/1/3, nhóm sau 2/0/6 theo frame/GPS1/VELXY. Có mode 16 trong 4 và 27 log tương ứng | Có chuyển mode, thiếu cặp GT và đích đồng bộ riêng từng bài giữ ngang. Không đủ chứng minh giữ đúng điểm |
| QGC Telemetry, camera-check, keyboard-ui, bridge-previews và turbidity-previews | tlog có heartbeat và một phần thông tin firmware. Ảnh không kèm chuỗi lệnh, mốc đồng hồ và cấu hình đầy đủ | Minh họa có chú thích “ảnh phiên cũ”. Không suy FPS, khoảng cách, xác suất phát hiện hay NTU thực địa từ ảnh |
| README.md:90 trở đi và external/README.md | Có số tóm tắt gia tốc, cản, Coriolis, Manual, mất kết nối, dòng và khảo sát. Không xác định được bộ dữ liệu gốc đủ ghép từng số với đúng phiên bản | Giữ làm giả thuyết kiểm tra. Không dựng lại đồ thị từ số tổng hợp |

**Chênh lệch phiên bản.** Lượt điều khiển chính ngày 03-12-2026 trong tài liệu có trước mtime binary ArduSub 04-12 và libArduPilotPlugin.so 05-12 trên máy. Mtime chỉ là chỉ dấu. Không có mã băm build cũ hoặc diff lịch sử để chứng minh tương đương. Cùng chuỗi fb773567 không cho biết bản vá pre-arm đã có hay chưa. Không gán cấu hình hiện tại cho tlog thiếu PARAM_VALUE.

## Tái phân tích từ mẫu lưu

- control-check/metrics.csv:2–7 ghi thời gian xác lập roll/pitch 0,44/0,48 s trong ±1°, bias heading −2,508°, depth 1/2/3 m trong ±0,05 m lần lượt 1,28/2,40/2,70 s. Chưa tái xác lập tiêu chí cửa sổ từ raw. Đã hồi quy áp suất trực tiếp ở [04](04_SENSOR_EKF_AUDIT.md). Không dùng pha đầu có NaN như giá trị 0.
- G/test/dvl_check.py:85–94,132–176 định thời pha bằng monotonic, dùng mode 19 rồi 2, dịch đáy trong underwater, tự arm/disarm. G/test/dvl_report.py:58–102 tính vận tốc tại đầu DVL với đòn bẩy, đạo hàm tâm ±0,02 s, căn boot bằng trung vị receipt−boot, dịch gốc một lần từ 20 mẫu stationary đầu. Các phép căn này ảnh hưởng độ chính xác, không cho phép khớp lại theo từng pha.
- Đã tính lại từ dvl-aligned.csv và ekf-aligned.csv, lọc vector hữu hạn, $RMSE=\sqrt{\sum_i\|e_i\|_2^2/n}$. Lấy vận tốc FLU trừ true_v từng trục, dùng velocity_error và position_error NED cho EKF. Đã chạy lại G/test/dvl_report.py trong thư mục tạm với bốn đầu vào gazebo.csv, dvl.csv, ekf.csv và camera.csv. cmp xác nhận metrics.csv, dvl-aligned.csv và ekf-aligned.csv khớp từng byte với bản lưu. Điều này xác nhận khả năng tái tạo xử lý bằng chính script, chưa kiểm định độc lập tính đúng của phép nội suy.

| Pha | DVL m/s | EKF m/s | EKF m | n DVL / EKF |
|---|---:|---:|---:|---:|
| stationary đến settle gồm cả coast_forward, coast_reverse, coast_vertical |0,007530|0,007803|0,024670|359 / 718|
| chỉ stationary, forward, reverse, right, left, dive, rise, yaw, combined |0,007650|0,008170|0,024254|294 / 591|
| bottom_lock_lost |không đại diện, 1 mẫu|0,040935|0,081427|1 / 102|
| bottom_lock_recovered |0,006952|0,010888|0,253483|79 / 154|

Dòng đầu tái tạo đúng số làm tròn trong external/README.md:289–298. Khi mất khóa chỉ 1/89 mẫu DVL hữu hạn, trôi ngang cuối trừ đầu 0,16697 m theo metrics.csv. Sau khóa lại, vị trí vẫn lệch dù tốc độ tốt hơn. Không dùng RMSE chỉ trên mẫu hợp lệ để che mất dữ liệu. Đọc số cũ RTF khoảng 0,44–0,63, FPS ROS khoảng 5,6–10,6 theo wall time, không suy ra FPS Viewer. Dữ liệu mới của giai đoạn này chỉ là kiểm tra chức năng ở 03, 04, 05 và 07.

## Danh mục bằng chứng

Mỗi SHA là 16 chữ số hex đầu của SHA-256. Dùng pymavlink đọc tối đa 5000 bản tin đầu mỗi BIN/tlog cho phiên bản và FRAME_CONFIG,GPS1_TYPE,EK3_SRC1_VELXY. Đọc tiếp toàn bộ trường MODE riêng cho BIN, theo thứ tự có thể lặp. Với tlog chỉ liệt kê các custom_mode thấy trong heartbeat phương tiện loại 12 ở đoạn đầu. 0 Stabilize, 2 Depth Hold, 16 Position Hold, 19 Manual theo A/ArduSub/mode.h. Dấu ? nghĩa thiếu bằng chứng. CSV đếm dòng sau header. Chưa ghép phiên nghĩa không xác định độc lập được revision và cấu hình gốc từ file.

| File | Byte | SHA | Nội dung hoặc firmware / cấu hình / mode |
|---|---:|---|---|
| `external/bridge-previews/01-tong-the.png` | 270179 | 7f5331acf0ce96d7 | minh họa |
| `external/bridge-previews/02-coc-duoi-nuoc.png` | 298303 | f8295084102f5c05 | minh họa |
| `external/bridge-previews/03-camera-rov.jpg` | 61302 | 46f0712d94397dd9 | minh họa |
| `external/bridge-previews/04-ping360-after.png` | 305013 | 5a6a7fae7d36804c | minh họa |
| `external/bridge-previews/04-ping360-before.png` | 45550 | f70f3f605a2d3b30 | minh họa |
| `external/bridge-previews/04-ping360.png` | 39840 | b155f6af0beb242f | minh họa |
| `external/qgroundcontrol/profile/files/Telemetry/2026-12-03 15-36-02.tlog` | 2176000 | d7047ce8ec225c72 | ArduSub V4.7.2 (fb773567) / ?,?,? / [19] |
| `external/qgroundcontrol/profile/files/Telemetry/2026-12-03 15-52-30.tlog` | 1013944 | ca7fb46ef7e75b32 | ArduSub V4.7.2 (fb773567) / ?,?,? / [0, 19] |
| `external/qgroundcontrol/profile/files/Telemetry/2026-12-03 15-59-38.tlog` | 817802 | 2ccec7627c283a6d | ArduSub V4.7.2 (fb773567) / ?,?,? / [0, 2, 19] |
| `external/qgroundcontrol/profile/files/Telemetry/2026-12-03 16-10-01.tlog` | 3789674 | ae10fb1a764831cb | ArduSub V4.7.2 (fb773567) / ?,?,? / [19] |
| `external/qgroundcontrol/profile/files/Telemetry/2026-12-03 20-17-33.tlog` | 5046069 | d80be5e7ff119133 | ArduSub V4.7.2 (fb773567) / ?,?,? / [0, 2, 19] |
| `external/qgroundcontrol/profile/files/Telemetry/2026-12-03 20-27-16.tlog` | 978114 | 6190ff1ea79ae6cf | ArduSub V4.7.2 (fb773567) / ?,?,? / [19] |
| `external/qgroundcontrol/profile/files/Telemetry/2026-12-03 20-37-40.tlog` | 964973 | f47b66fb210a1abf | ArduSub V4.7.2 (fb773567) / ?,?,? / [2, 19] |
| `external/qgroundcontrol/profile/files/Telemetry/2026-12-03 20-43-22.tlog` | 1460322 | 801a3b04edf56e03 | ArduSub V4.7.2 (fb773567) / ?,?,? / [19] |
| `external/qgroundcontrol/profile/files/Telemetry/2026-12-03 21-00-01.tlog` | 915866 | bbcfe79ed79f23f7 | ArduSub V4.7.2 (fb773567) / ?,?,? / [2, 16, 19] |
| `external/qgroundcontrol/profile/files/Telemetry/2026-12-03 21-11-50.tlog` | 755286 | e1f80ae0402a3e2b | ArduSub V4.7.2 (fb773567) / ?,?,? / [2, 19] |
| `external/qgroundcontrol/profile/files/Telemetry/2026-12-03 21-19-26.tlog` | 817690 | e4a371b6b99e0a5e | ArduSub V4.7.2 (fb773567) / ?,?,? / [16, 19] |
| `external/qgroundcontrol/profile/files/Telemetry/2026-12-03 21-25-53.tlog` | 843399 | 9797458562e36ae1 | ArduSub V4.7.2 (fb773567) / ?,?,? / [19] |
| `external/qgroundcontrol/profile/files/Telemetry/2026-12-03 21-29-20.tlog` | 812799 | 636d18d5ff35b99c | ArduSub V4.7.2 (fb773567) / ?,?,? / [19] |
| `external/qgroundcontrol/profile/files/Telemetry/2026-12-04 09-31-08.tlog` | 568211 | bbfa3e5d49268d77 | ArduSub V4.7.2 (fb773567) / ?,?,? / [19] |
| `external/qgroundcontrol/profile/files/Telemetry/2026-12-04 09-39-08.tlog` | 573665 | 029d8c51dd05c529 | ArduSub V4.7.2 (fb773567) / ?,?,? / [19] |
| `external/qgroundcontrol/profile/files/Telemetry/2026-12-04 21-12-54.tlog` | 1539410 | 6f3f1dd748665778 | ArduSub V4.7.2 (fb773567) / ?,?,? / [16, 19] |
| `external/qgroundcontrol/profile/files/Telemetry/2026-12-05 11-18-55.tlog` | 1093391 | bd738f638699cbdd | ArduSub V4.7.2 (fb773567) / ?,?,? / [19] |
| `external/sitl-run/build.log` | 65747 | 0cb28c8bb6a216bb | chưa ghép phiên |
| `external/sitl-run/camera-check/480p.log` | 2358 | 84bf3c049e3f1bd2 | chưa ghép phiên |
| `external/sitl-run/camera-check/720p-rtx.log` | 2239 | 69a642650e21216c | chưa ghép phiên |
| `external/sitl-run/camera-check/720p.log` | 2010 | f247c8d472c8b234 | chưa ghép phiên |
| `external/sitl-run/camera-check/armed.png` | 10911 | ed4a7f917c59ee24 | minh họa |
| `external/sitl-run/camera-check/decoded.png` | 25145 | 1d21bca30ed78394 | minh họa |
| `external/sitl-run/camera-check/default-launch.log` | 24551 | 412d928d9768e963 | chưa ghép phiên |
| `external/sitl-run/camera-check/disarmed.png` | 12849 | 19e44e97fa2d6f46 | minh họa |
| `external/sitl-run/camera-check/dive.png` | 12896 | 056e22e808cfbcbc | minh họa |
| `external/sitl-run/camera-check/dive_neutral.png` | 12822 | c4153cd902311a6a | minh họa |
| `external/sitl-run/camera-check/final-launch.log` | 24625 | 0a062a0188b55374 | chưa ghép phiên |
| `external/sitl-run/camera-check/forward.png` | 10302 | e334f0b9362e4888 | minh họa |
| `external/sitl-run/camera-check/forward_neutral.png` | 10416 | 643bd787bfb421fa | minh họa |
| `external/sitl-run/camera-check/gpu-launch.log` | 34768 | 71b22f6bdc27cf80 | chưa ghép phiên |
| `external/sitl-run/camera-check/gpu.log` | 97 | dc16440276ba0e9e | chưa ghép phiên |
| `external/sitl-run/camera-check/keyboard.log` | 90 | eeb0ddc8e1fa279d | chưa ghép phiên |
| `external/sitl-run/camera-check/launch.log` | 32696 | 0f7cd16992408d21 | chưa ghép phiên |
| `external/sitl-run/camera-check/measurements.log` | 2010 | f247c8d472c8b234 | chưa ghép phiên |
| `external/sitl-run/camera-check/qgc.log` | 0 | e3b0c44298fc1c14 | chưa ghép phiên |
| `external/sitl-run/camera-check/qgroundcontrol.png` | 1188337 | 5c4820254b6f2751 | minh họa |
| `external/sitl-run/camera-check/reset_recovery.png` | 11241 | 2d6c1eb824ce4f2e | minh họa |
| `external/sitl-run/camera-check/reverse.png` | 9462 | 85d9f29687871e58 | minh họa |
| `external/sitl-run/camera-check/reverse_neutral.png` | 9980 | f2b0ea216cb52142 | minh họa |
| `external/sitl-run/camera-check/rise.png` | 13231 | 45e20b983465e657 | minh họa |
| `external/sitl-run/camera-check/rise_neutral.png` | 13040 | 91fdadd05f0029f5 | minh họa |
| `external/sitl-run/camera-check/tilt_center.png` | 10943 | 35482e6a1bd55270 | minh họa |
| `external/sitl-run/camera-check/tilt_center_hold.png` | 10948 | 2d5e6f055866f718 | minh họa |
| `external/sitl-run/camera-check/tilt_down.png` | 10957 | 2733f0dffa812ab5 | minh họa |
| `external/sitl-run/camera-check/tilt_down_hold.png` | 10107 | 45e12a586f83da8a | minh họa |
| `external/sitl-run/camera-check/tilt_up.png` | 5211 | fbc8964271bf342d | minh họa |
| `external/sitl-run/camera-check/tilt_up_hold.png` | 5211 | fbc8964271bf342d | minh họa |
| `external/sitl-run/camera-check/warm.png` | 10686 | 9fc997c73f68cf5a | minh họa |
| `external/sitl-run/camera-check/yaw.png` | 10619 | c6323d29fa8296ea | minh họa |
| `external/sitl-run/camera-check/yaw_neutral.png` | 12403 | 79cc321331c3cd87 | minh họa |
| `external/sitl-run/control-check/analysis.log` | 1910 | f578d4d69df55599 | chưa ghép phiên |
| `external/sitl-run/control-check/control-plots.pdf` | 137454 | 50b1ac810d7c44a5 | minh họa |
| `external/sitl-run/control-check/controller-parameters.csv` | 1619 | 34421378663afc55 | 68 dòng dữ liệu |
| `external/sitl-run/control-check/launch.log` | 16513 | dfe1aa8b61ef89b8 | chưa ghép phiên |
| `external/sitl-run/control-check/metrics.csv` | 1221 | 47b954880a85d5f3 | 11 dòng dữ liệu |
| `external/sitl-run/control-check/run.log` | 1580 | 96a56aa34bb79d24 | chưa ghép phiên |
| `external/sitl-run/control-check/telemetry.csv` | 2762943 | f0a340fa55f17cd6 | 6323 dòng dữ liệu |
| `external/sitl-run/control-check/ui-check.log` | 230 | 29aa08455f55c7ec | chưa ghép phiên |
| `external/sitl-run/control-check/ui-launch.log` | 20617 | 0c772e328cb98c40 | chưa ghép phiên |
| `external/sitl-run/control-check/ui-qgc.log` | 6980 | c7f9b862eaa45a41 | chưa ghép phiên |
| `external/sitl-run/dvl-check/camera.csv` | 34560 | f68beb9db83b65f5 | 1003 dòng dữ liệu |
| `external/sitl-run/dvl-check/dvl-aligned.csv` | 111166 | fedcd8d5d0031135 | 679 dòng dữ liệu |
| `external/sitl-run/dvl-check/dvl-ekf3.pdf` | 59934 | 3fa3512cc6ee60d2 | minh họa |
| `external/sitl-run/dvl-check/dvl.csv` | 67152 | d197337bb90ea62c | 679 dòng dữ liệu |
| `external/sitl-run/dvl-check/ekf-aligned.csv` | 545404 | f9fe823aeb235d52 | 1244 dòng dữ liệu |
| `external/sitl-run/dvl-check/ekf.csv` | 211375 | 1614e38021f4f7e2 | 1244 dòng dữ liệu |
| `external/sitl-run/dvl-check/gazebo.csv` | 600532 | 1e13e4ea2bcae789 | 3380 dòng dữ liệu |
| `external/sitl-run/dvl-check/global.csv` | 15864 | ed7cb1bc2ec5d685 | 339 dòng dữ liệu |
| `external/sitl-run/dvl-check/launch.log` | 37665 | 2b24e8b1cd1b6e71 | chưa ghép phiên |
| `external/sitl-run/dvl-check/lock.csv` | 22789 | 939e31074e1d444e | 679 dòng dữ liệu |
| `external/sitl-run/dvl-check/mavlink.csv` | 9323 | d95802c1a9415da6 | 67 dòng dữ liệu |
| `external/sitl-run/dvl-check/metrics.csv` | 4407 | fbf9d9408f69ad5e | 18 dòng dữ liệu |
| `external/sitl-run/dvl-check/qgc.log` | 529 | 834e791df4a858c2 | chưa ghép phiên |
| `external/sitl-run/dvl-check/qgroundcontrol-ekf.png` | 136893 | 92a77c48439d893b | minh họa |
| `external/sitl-run/dvl-check/qgroundcontrol.png` | 136846 | 65c8c1593f3f4f00 | minh họa |
| `external/sitl-run/dvl-check/range.csv` | 24044 | 9ed677e62ada7030 | 679 dòng dữ liệu |
| `external/sitl-run/dvl-check/test.log` | 2640 | 425d40e03503f498 | chưa ghép phiên |
| `external/sitl-run/gazebo/eeprom.bin` | 16384 | bd77c251dce59d95 | trạng thái lưu |
| `external/sitl-run/gazebo/logs/00000001.BIN` | 188928 | 5da746463612f38e | ArduSub V4.7.2 (fb773567) / 2,1,3 / [19,19] |
| `external/sitl-run/gazebo/logs/00000002.BIN` | 991232 | 0edc0229b05be9f8 | ArduSub V4.7.2 (fb773567) / 2,1,3 / [19,19,19] |
| `external/sitl-run/gazebo/logs/00000003.BIN` | 983040 | a7760491e7c1416b | ArduSub V4.7.2 (fb773567) / 2,1,3 / [19,19,19] |
| `external/sitl-run/gazebo/logs/00000004.BIN` | 1429504 | 3583e26d61ae3eb5 | ArduSub V4.7.2 (fb773567) / 2,1,3 / [19,19,19] |
| `external/sitl-run/gazebo/logs/00000005.BIN` | 532480 | 62c2a04cdfd324e9 | ArduSub V4.7.2 (fb773567) / 2,1,3 / [19,19] |
| `external/sitl-run/gazebo/logs/00000006.BIN` | 339968 | 7f9280ea0ad017ff | ArduSub V4.7.2 (fb773567) / 2,1,3 / [19,19] |
| `external/sitl-run/gazebo/logs/00000007.BIN` | 1028096 | aa9c1585fd6d9390 | ArduSub V4.7.2 (fb773567) / 2,1,3 / [19,19] |
| `external/sitl-run/gazebo/logs/00000008.BIN` | 507904 | 2b5ff3fa8e891240 | ArduSub V4.7.2 (fb773567) / 2,1,3 / [19,19] |
| `external/sitl-run/gazebo/logs/00000009.BIN` | 1196032 | ccbbbba4fb40554f | ArduSub V4.7.2 (fb773567) / 2,1,3 / [19,19,19] |
| `external/sitl-run/gazebo/logs/00000010.BIN` | 462848 | a7136f024272852f | ArduSub V4.7.2 (fb773567) / 2,1,3 / [19,19] |
| `external/sitl-run/gazebo/logs/00000011.BIN` | 4515042 | 26d036e26ce6e171 | ArduSub V4.7.2 (fb773567) / 2,1,3 / [19,19] |
| `external/sitl-run/gazebo/logs/00000012.BIN` | 5428537 | 5dcf28f0470848e1 | ArduSub V4.7.2 (fb773567) / 2,1,3 / [0,0,2,2,2] |
| `external/sitl-run/gazebo/logs/00000013.BIN` | 2102880 | 6d5b6980a6a6f5ac | ArduSub V4.7.2 (fb773567) / 2,1,3 / [19,19,19,0,2,16,19,19,19] |
| `external/sitl-run/gazebo/logs/00000014.BIN` | 24895488 | 49de804e04d5b3c0 | ArduSub V4.7.2 (fb773567) / 2,1,3 / [19,19,4,19,1,2,1,0,19,19,4,4,19,19,19,16] |
| `external/sitl-run/gazebo/logs/00000015.BIN` | 4378624 | 1a7377b3c4dfe0b8 | ArduSub V4.7.2 (fb773567) / 2,1,3 / [0,0,2] |
| `external/sitl-run/gazebo/logs/00000016.BIN` | 4968448 | e226fcfee925989a | ArduSub V4.7.2 (fb773567) / 2,1,3 / [0,0,2] |
| `external/sitl-run/gazebo/logs/00000017.BIN` | 3387392 | d3252300025d58ec | ArduSub V4.7.2 (fb773567) / 2,1,3 / [19,19,0,2,16] |
| `external/sitl-run/gazebo/logs/00000018.BIN` | 1039652 | 888c1fd4d89b0bc1 | ArduSub V4.7.2 (fb773567) / 2,1,3 / [19,19] |
| `external/sitl-run/gazebo/logs/00000019.BIN` | 1057763 | fbc0c26fcbd11782 | ArduSub V4.7.2 (fb773567) / 2,1,3 / [19,19] |
| `external/sitl-run/gazebo/logs/00000020.BIN` | 671744 | 611a3b00c6a4c0e0 | ArduSub V4.7.2 (fb773567) / 2,1,3 / [19,19] |
| `external/sitl-run/gazebo/logs/00000021.BIN` | 1021896 | bc28351ce2abfd9f | ArduSub V4.7.2 (fb773567) / 2,1,3 / [19,19] |
| `external/sitl-run/gazebo/logs/00000022.BIN` | 1156420 | 6b9a00a0696b3acc | ArduSub V4.7.2 (fb773567) / 2,1,3 / [19,19] |
| `external/sitl-run/gazebo/logs/00000023.BIN` | 3936256 | 625d0d77f0212e23 | ArduSub V4.7.2 (fb773567) / 2,1,3 / [19,19,16] |
| `external/sitl-run/gazebo-dvl/eeprom.bin` | 16384 | 99c0a07656e39850 | trạng thái lưu |
| `external/sitl-run/gazebo-dvl/logs/00000001.BIN` | 2774476 | cb185835ae754cd9 | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19] |
| `external/sitl-run/gazebo-dvl/logs/00000002.BIN` | 3276347 | 2f86af6607a853c7 | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,2] |
| `external/sitl-run/gazebo-dvl/logs/00000003.BIN` | 2490368 | aa51295c51af103b | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,16] |
| `external/sitl-run/gazebo-dvl/logs/00000004.BIN` | 3928064 | 894f78112063888d | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,2,16,2,16,2,16,2,16,16] |
| `external/sitl-run/gazebo-dvl/logs/00000005.BIN` | 2677226 | 793b7aeac06beaea | ArduSub V4.7.2 (fb773567) / 2,0,6 / [2,2,16,2,16,2,16] |
| `external/sitl-run/gazebo-dvl/logs/00000006.BIN` | 2168482 | 02855541f5aae473 | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,2,16] |
| `external/sitl-run/gazebo-dvl/logs/00000007.BIN` | 1521095 | 5deff6fc6ca71f5c | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,2,16] |
| `external/sitl-run/gazebo-dvl/logs/00000008.BIN` | 593920 | d2481c1e25b3fbca | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19] |
| `external/sitl-run/gazebo-dvl/logs/00000009.BIN` | 3883008 | 147c5ff4cb2f7123 | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,16,16] |
| `external/sitl-run/gazebo-dvl/logs/00000010.BIN` | 532480 | 1e5d4cf2df57d0f0 | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,0,2,16] |
| `external/sitl-run/gazebo-dvl/logs/00000011.BIN` | 528384 | 398f99f446b95046 | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,0,2,16] |
| `external/sitl-run/gazebo-dvl/logs/00000012.BIN` | 376832 | d7918a0092cfa734 | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,0,2,16] |
| `external/sitl-run/gazebo-dvl/logs/00000013.BIN` | 376832 | 666e137993de8ee5 | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,0,2,16] |
| `external/sitl-run/gazebo-dvl/logs/00000014.BIN` | 385024 | 9dcbaefc7bcdd8e1 | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,0,2,16] |
| `external/sitl-run/gazebo-dvl/logs/00000015.BIN` | 438272 | f4badd9164f9a78f | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,0,2,16] |
| `external/sitl-run/gazebo-dvl/logs/00000016.BIN` | 495616 | ac5ba6eea93544e6 | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,0,2,16] |
| `external/sitl-run/gazebo-dvl/logs/00000017.BIN` | 561152 | 7bc681daf3a36d68 | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,0,2,16] |
| `external/sitl-run/gazebo-dvl/logs/00000018.BIN` | 483328 | febfc6aee09a119c | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,0,2,16] |
| `external/sitl-run/gazebo-dvl/logs/00000019.BIN` | 528384 | fdec1b7ebf271bfe | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,0,2,16] |
| `external/sitl-run/gazebo-dvl/logs/00000020.BIN` | 2871296 | 97d30712d696639f | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,19,16] |
| `external/sitl-run/gazebo-dvl/logs/00000021.BIN` | 2260992 | e00cef590f984de9 | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,16] |
| `external/sitl-run/gazebo-dvl/logs/00000022.BIN` | 176640 | 5971eebba275a070 | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19] |
| `external/sitl-run/gazebo-dvl/logs/00000023.BIN` | 1222778 | 1439529e078f1ec5 | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,2,16] |
| `external/sitl-run/gazebo-dvl/logs/00000024.BIN` | 532480 | 4043ec4b933c0ecf | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,2,16] |
| `external/sitl-run/gazebo-dvl/logs/00000025.BIN` | 5554176 | d64661577fe5a5ff | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,16,2] |
| `external/sitl-run/gazebo-dvl/logs/00000026.BIN` | 5271552 | c37a3b78a2e4de8d | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,16,2,19,16,2,2,16,2] |
| `external/sitl-run/gazebo-dvl/logs/00000027.BIN` | 319488 | 0e910fc73914a852 | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,0,2,16] |
| `external/sitl-run/gazebo-dvl/logs/00000028.BIN` | 327680 | 6b1a2d842678b2e6 | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,0,2,16] |
| `external/sitl-run/gazebo-dvl/logs/00000029.BIN` | 315392 | 6ee57660ea8d74c0 | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,0,2,16] |
| `external/sitl-run/gazebo-dvl/logs/00000030.BIN` | 11845632 | 2b9abcafd8b525d3 | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,19,16,19] |
| `external/sitl-run/gazebo-dvl/logs/00000031.BIN` | 3477504 | ccc43c6fed92e3d2 | ArduSub V4.7.2 (fb773567) / 2,0,6 / [19,19,16] |
| `external/sitl-run/keyboard-ui.png` | 27399 | b45f77841fa49f7c | minh họa |
| `external/sitl-run/manual/eeprom.bin` | 16384 | 12b870eabf03b413 | trạng thái lưu |
| `external/sitl-run/mavlink-smoke-final.log` | 980 | f7a1ab6f3a0d5eaf | chưa ghép phiên |
| `external/sitl-run/mavlink-smoke.log` | 693 | 5df0e780d36ea12b | chưa ghép phiên |
| `external/sitl-run/smoke/console.log` | 474 | ec862385db3a1713 | chưa ghép phiên |
| `external/sitl-run/smoke/eeprom.bin` | 16384 | a7765572a5c1fd5d | trạng thái lưu |
| `external/turbidity-previews/000-ntu.png` | 259040 | ae5a9984c1d5d18f | minh họa |
| `external/turbidity-previews/010-ntu.png` | 211891 | e42ff5916b2399c1 | minh họa |
| `external/turbidity-previews/025-ntu.png` | 168025 | 97f95b858bb278cd | minh họa |
| `external/turbidity-previews/050-ntu.png` | 125577 | b128e815e0f7a438 | minh họa |
| `external/turbidity-previews/100-ntu.png` | 78544 | 3af8abf34d782633 | minh họa |
| `external/turbidity-previews/200-ntu.png` | 38585 | 211c91263585fdb4 | minh họa |
| `external/turbidity-previews/500-ntu.png` | 8340 | fc48ac2ff70093e9 | minh họa |
| `src/rov2_gazebo/config/ardusub_dvl.parm` | 215 | f8b78dd9d65d654a | defaults hiện tại |
| `src/rov2_gazebo/config/ardusub_gazebo.parm` | 470 | 21ab717169f6cd90 | defaults hiện tại |
| `src/rov2_gazebo/config/ardusub_lights.parm` | 142 | 0272e484a8367f4c | defaults hiện tại |
