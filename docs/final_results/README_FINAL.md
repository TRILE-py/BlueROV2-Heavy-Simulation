# Hồ sơ Đồ án 2 • BlueROV2 Heavy

Mở [bàn giao](FINAL_HANDOVER.md), [báo cáo](FINAL_TECHNICAL_REPORT.md), [bảng kết quả](FINAL_TEST_RESULTS.md), [hướng dẫn demo](DEMO_GUIDE.md) và [41 câu phản biện](DEFENSE_GUIDE.md). Các phân tích chi tiết nằm tại [đối chứng](ALGORITHM_ANALYSIS.md), [Custom](CUSTOM_MODE_ANALYSIS.md) và [Navigator](SIM_TO_REAL_DEPLOYMENT.md). Tài liệu final_audit mô tả trạng thái trước FINAL.

## Tái lập từ dữ liệu

Từ gốc workspace hoặc gốc ZIP đã giải nén, dùng Python 3.10, NumPy, SciPy, Matplotlib và Pillow. Thư mục src, build_humble/rov2_gazebo/ArduPilotPlugin.cc và external đầy đủ chỉ cần để dựng lại hình mã từ nguồn. Trong ZIP giữ SDF để tính ma trận và giữ sẵn ảnh mã. Không chạy mô phỏng để xem lại số liệu.

```bash
export MPLCONFIGDIR=$(mktemp -d)
for step in evaluate distance figures metrics bridge; do python3 "tools/final/$step.py"; done
python3 tools/final/results.py
PYTHONPATH=/tmp/rovfinal-py python3 tools/final/office.py
bash tools/final/render.bash
```

Môi trường xuất dùng python-docx 1.2.0, python-pptx 1.0.2, Pillow và LibreOffice. Nếu thiếu có thể chuẩn bị riêng bằng `python3 -m pip install --target /tmp/rovfinal-py python-docx==1.2.0 python-pptx==1.0.2`. Các bước xử lý thay tệp dẫn xuất cùng tên. Dùng bản sao giải nén khi muốn giữ nguyên checksum bàn giao. Trong workspace đầy đủ, `bash tools/final/update.bash` còn trích DataFlash có sẵn và tạo ảnh mã. `python3 tools/final/provenance.py` cần backup gốc.

## Tái lập mô phỏng có chọn lọc

Dùng môi trường cũ ở ~/rov2_ws với ROS 2 Humble, Gazebo Harmonic, install_humble và các binary kiểm tra bằng `sha256sum -c docs/final_results/11_sim_to_real/binary.sha256`. Sau chỉnh mã Python có thể đồng bộ bằng `bash tools/final/sync.bash`. Mỗi lượt dùng một tên mới, không xóa kết quả cũ. Chạy lần lượt trong subshell. Các lệnh dưới đây là ví dụ độc lập, không yêu cầu chạy lại.

```bash
(source tools/final/env.bash && python3 tools/final/pressure.py ardupilot static_old_new)
(source tools/final/env.bash && python3 tools/final/pressure.py stock_fresh static_fresh_new)
(source tools/final/env.bash && python3 tools/final/dynamics.py comparison_new)
(source tools/final/env.bash && python3 tools/final/run.py depth depth_new)
(source tools/final/env.bash && python3 tools/final/run.py custom wall_new 0 0 90 15 450)
```

Xem 14_summary/runs.csv. Thay run.py bằng docs/final_results/12_source_code/run_*.py khi cột runner ghi phiên bản lưu trữ. Truyền nguyên cột arguments, đổi tên thử thứ hai. Riêng near02/near15 chọn vị trí theo tên, nên tái lập chính xác trong bản sao workspace không có thư mục kết quả tương ứng. Tên cũ được bảo vệ bằng mkdir độc quyền. Dùng tools/final/series.bash cho loạt chạy nối tiếp, script bỏ qua thư mục đã có kể cả lượt dở. Không dùng đồng thời với phiên khác. Các biểu đồ dùng tên chuẩn, muốn phân tích tên mới cần cập nhật bộ chọn hoặc dùng bản sao workspace. Khi tái lập hãy kiểm tra từng pha, exit code, marker và log. Không tự dùng kết quả mới thay báo cáo.

## Quy ước

- raw.csv ghi một hàng theo /odom, thường 50 Hz. t là giây mô phỏng, wall là giây máy từ lúc mở observer. x,y,z theo ENU (m), góc FLU độ, u,v,w m/s và p,q,r rad/s. n,e,d và vn,ve,vd theo LOCAL_POSITION_NED. boot là giây firmware tại mẫu vị trí mới nhất. pressure Pa, pwm1…8 µs. rx,ry,rz và các kênh điều khiển là lệnh giao thức. current m/s và heading độ chỉ báo cấu hình được chấp nhận. flags là EKF_STATUS_REPORT.
- ping (m), ping_t, dvl_t (s) và dx,dy,dz (m/s) là mẫu ROS mới nhất. Giá trị lặp giữa hai lần phát không phải mẫu độc lập. NaN là không có, ±inf ngoài tầm, −0,01 trong PHDS là sentinel. range có thể trống do telemetry RANGEFINDER không phát. Dùng PHDS.csv để kiểm tra dữ liệu thực sự vào firmware. Thời gian DataFlash TimeUS tính bằng µs. params.json là snapshot trước thay đổi động, kiểm tra PARAM_VALUE trong events.txt, Sel và Cont sau đó.
- Mỗi lượt có manifest.json gắn lệnh launch, commit, SHA và đường dẫn thư mục tạm tại thời điểm chạy. Không dùng đường dẫn tạm làm phụ thuộc tái lập. 14_summary/verification.csv so khớp từng hash, cột mismatches trống là khớp. 14_summary/phases.csv ghi cuối pha, không thay cho chi tiết raw.csv. 12_source_code/index.csv ghi nguồn từng hình. 14_summary/files.csv liệt kê dữ liệu và đồ thị.
- Một lượt mỗi điều kiện trừ khi ghi khác. Gói không chứa pilot before/original/corrected, depth01 dang dở, cache, .BIN, EEPROM hoặc binary. Các bản gốc vẫn ở workspace. Đối chiếu các kết luận với dữ liệu, không suy rộng ra phần cứng.
