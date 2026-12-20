# 10 · Kế hoạch thí nghiệm chính thức để duyệt

Đây là đề xuất cho giai đoạn sau, chưa thực hiện. Mục tiêu là đánh giá khả năng kiểm thử điều khiển bằng mô phỏng và chỉ ra giới hạn. Ngưỡng dưới đây là tiêu chí kỹ thuật đề xuất, không phải chuẩn nhà sản xuất hoặc kết quả đạt. Chốt trước khi thu số liệu. Không thay đổi PID, EKF hay cơ khí giữa các lượt cùng nhóm.

## Hồ sơ từng lượt

- Tạo ID duy nhất, thư mục mới, không tái dùng đường dẫn kết quả cũ. Lưu OS, ROS, Gazebo, CPU/GPU, HEAD và diff, SHA binary, plugin, bản vá, model, world đã sinh trước cleanup, config, launch arguments, seed nếu có, EEPROM ban đầu và bản đọc tham số hiệu lực. Ghi mã script xử lý.
- Tách H (Harmonic trực tiếp, lực N), A (SITL mặc định GPS, chỉ tham chiếu), D (SITL DVL tắt cả hai GPS). Một tiến trình cấp lệnh motor và một nguồn pilot, partition, domain, UDP cùng runtime cách ly. Xác nhận disarm, neutral, watchdog và khả năng dừng trước xung. Dừng nếu sai profile, nhiều writer, không còn clock hoặc lệnh không về 0. Không có phần cứng.
- Ghi /clock, /odom, /joint_states, lệnh T1–T8, current, DVL velocity/range/status, cảm biến, heartbeat, mode, EKF_STATUS_REPORT, LOCAL_POSITION_NED, attitude, áp suất, PWM, trạng thái arm và failsafe. Lưu DataFlash có đích ATT, rate, PSC, PID, cờ giới hạn và innovation khi có. Thiếu đích nội bộ thì không gọi lệnh cần là đích vòng trong. Ghi video, stamp RGB/depth, cài đặt sonar ở bài khảo sát.
- Phân biệt thời gian thu, nhận và wall monotonic. Đặt epoch mới khi reset, không nội suy qua mất khóa hay clock lùi. Dùng NED/FRD và SI sau đổi frame, giữ dữ liệu gốc. Đo cùng một mốc trên thân, bù $\omega\times r$ đúng một lần. GT chỉ dùng sinh phép đo và đánh giá.
- Đề xuất ≥3 lần độc lập mỗi điều kiện, ≥5 lần cho chỉ số chính nếu có nhiễu. Giữ thứ tự pha trong lượt, đảo thứ tự điều kiện giữa lượt, ghi mọi lần lỗi. Dùng headless camera tắt cho động lực, 480p cho bài hình ảnh, 720p riêng cho tải. Không coi nhiều mẫu trong một lượt là nhiều lần lặp.

## Ma trận bắt buộc trước khi chốt kết luận tương ứng

| ID / profile | Kích thích và dữ liệu | Tiêu chí dự kiến |
|---|---|---|
| E0 H/A/D | Kiểm startup, reset, ngắt publisher, ngắt JSON, mất pilot và tiếp tục sau kết nối. Ghi zero, neutral, arm, PID host và topic sau dừng | Không lệnh cũ tái xuất, không còn nhóm launch, thời gian rõ theo từng watchdog. Không chạy bước sau nếu còn writer |
| E1 D rồi A | So h GT, P, h suy baro và EKF tại 0,5/1/2/3 m trong underwater, giữ ổn định ≥10 s sim mỗi mức, đi xuống rồi lên. Dùng h thực đo làm biến độc lập, không buộc thân bằng GT trong bộ điều khiển | Fit $P=a+bh$, báo intercept, sai số dốc, hysteresis, mốc hiệu chuẩn. Đề xuất sai số hệ số ≤1% nếu tuyên bố đo tuyệt đối. Không đạt thì công bố bias riêng |
| E2 H | Nổi tự do, reset, thả nghiêng ±roll/pitch, xung ±8 N từng T, sáu mẫu ±5 N cả hai chiều, đo mọi thành phần, test deadband và kẹp | Đúng dấu 8/8, hạng 6, không kích sai kênh. Theo test hiện có z cuối (−0,08;−0,01) m và dao động 2 s <0,02 m, sai tốc độ quay khi kẹp <4% |
| E3 H | Thả trôi tịnh tiến/quay hai dấu ở ≥3 vận tốc, thử surge kèm yaw và dòng 0/0,15/0,30 m/s theo 0/90/180/270°. Tách vùng ngập hết, không va | Công cản tương đối ≤0, chiều dòng đúng, so residual gia tốc sáu trục với 02. Không gọi đây là nhận dạng thực nghiệm xe thật |
| E4 D Manual | Xung từng cần hai dấu ở 25/50/75%, sau đó phối hợp tới chuẩn hóa mixer. Ghi PWM, lực, gia tốc ngang và yaw, heave khi roll/pitch | Đúng dấu sau đổi frame, không vượt giới hạn. So N/Y với −0,005 m từ lực, báo riêng yaw động. Không chia khi Y gần 0 |
| E5 D Stabilize | Roll/pitch ban đầu khoảng ±10°, nhả về 0, yaw hai chiều qua biên ±180°, so với Manual cùng điều kiện đầu. Theo dõi ≥10 s sau nhả | Đề xuất cuối ±1° roll/pitch, ±3° yaw trong 3 s. Tách 250 ms hãm, drift thực và lỗi AHRS |
| E6 D Depth Hold | Bậc 1→2→3→2→1 m, nhả cần lên/xuống, nhiễu thẳng đứng lặp cùng thời lượng, ghi đích nội bộ và h GT. A là đối chứng tách riêng | Đề xuất dải ±0,05 m trong 3 s cuối. Báo cả lỗi bám EKF và lỗi thực, overshoot, bão hòa, hồi phục. Lỗi E1 không được che bằng dịch từng đoạn |
| E7 D DVL/EKF | Đứng yên, tiến/lùi, ngang, lên/xuống, roll/pitch, yaw, phối hợp. Mất đáy 9 s sim ở underwater và trả lại, thử riêng mất bản tin | Đề xuất ≥95% valid khi trong tầm, ≥9 Hz sim, p95 tuổi <100 ms, RMSE vận tốc ≤0,03 m/s lúc lock. Khi mất phải phân biệt NO_DATA/NO_BOTTOM_LOCK, không gửi vận tốc 0 giả. Báo drift và thời gian fuse lại |
| E8 D Position Hold | Xác nhận mode 16 và position_ok, giữ sâu 2 m, lệnh vận tốc hai hướng rồi nhả, giữ 30 s. Lặp với dòng 0/0,15/0,30 và mất khóa ở vùng trống. Kiểm từ chối vào lại khi chưa hợp lệ | Đề xuất RMSE ngang ≤0,20 m khi lock ở nước tĩnh, báo bán kính cực đại và trôi theo dòng. Đo đích dừng thực, tách đoạn fallback dù mode vẫn 16 |
| E9 D bridge | Tiếp cận dãy cọc ở khoảng cách an toàn, thử riêng contact cọc/đáy trong mô phỏng. So hình học đài trên mặt nước. Ping trước ở 0,5/1/2/4 m, Ping360 10 m, ghi mất echo và góc | So cự ly tại gốc sensor với tia tới bề mặt, báo bias, RMSE, tỷ lệ phát hiện và vật bị che. Không xuyên proxy. Không đánh đồng chi tiết visual với contact |
| E10 D bridge | Cùng cảnh và góc, 0/10/25/50/100/200/500 NTU, đèn tắt và một mức cố định, tilt giữa/hai biên, kiểm ROS/QGC/Viewer. Ghi CPU, GPU, RAM, FPS giải mã và RTF | Đối chiếu truyền qua mô hình trên ROI cố định, 0 NTU đèn tắt là chuẩn. Kiểm mất frame, bão hòa ảnh, phục hồi sau reset và độ trễ. Không suy NTU thật từ RGB |

## Xử lý và điều kiện công bố

Đặt $e_c=r-\hat x$, $e_s=\hat x-x_{GT}$, $e_{GT}=e_c+e_s$. Sai số heading dùng atan2(sin Δ, cos Δ). Tính $RMSE=\sqrt{\sum\|e_i\|^2/n}$ trên cửa sổ định trước. Khi mẫu không đều, báo thêm $\sqrt{\sum\|e_i\|^2\Delta t_i/\sum\Delta t_i}$ trong từng đoạn liên tục. Báo bias, p95, đỉnh, số mẫu hữu hạn/tổng kỳ vọng và thời gian không dữ liệu.

Thời gian lên từ 10% đến 90% bước. Thời gian xác lập là thời điểm đầu vào dải và không ra lại đến cuối cửa sổ, còn ít nhất 3 s. Nếu thiếu thì ghi chưa xác lập. Quá điều chỉnh $100\max(0,\max[(x-r_f)sign(\Delta r)])/|\Delta r|$ chỉ dùng cho bước khác 0. Với nhả cần, báo quãng hãm, trôi và độ lệch điểm dừng. Không lấy điểm cuối làm setpoint.

Tỷ lệ bão hòa tính theo thời gian từng kênh tại biên thuận/nghịch, kèm thời gian chuẩn hóa nhóm mixer, $\int\sum|f_i|dt$ theo N·s là chỉ số dùng lực, không phải năng lượng. RTF = Δsim/Δwall. Ghi jitter $\Delta t-1/f$, p50/p95/p99, chu kỳ quá hạn và CPU/RAM. Báo từng lần cùng trung vị và khoảng biến thiên, giữ các lần không đạt. Chỉ tạo đồ thị từ chuỗi thời gian có nguồn. Không gộp dữ liệu trước và sau bất kỳ sửa đổi nào.

Giai đoạn 1 dừng ở kế hoạch. Kiểm thử ARM64 thuộc bước riêng trước khi cân nhắc thiết bị thật.
