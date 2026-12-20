# Hướng dẫn phát triển BlueROV2 Heavy

## Phạm vi workspace

- Phát triển trong workspace hiện tại. Duy trì các luồng Harmonic, ArduSub SITL và Classic đang có. Tránh tạo lại dự án, dùng Docker hoặc sao chép mã nguồn khi có thể dùng lại.
- Xem [README.md](README.md) và [external/README.md](external/README.md) để chạy và kiểm thử các chức năng hiện có. Xem [docs/SIM_TO_REAL.md](docs/SIM_TO_REAL.md) cho kiến trúc và lộ trình.
- Dùng Git để quản lý thay đổi. Ghi phiên bản, nguồn gốc và bản vá của phụ thuộc. Giữ build, log, trạng thái phiên chạy và runtime cục bộ ngoài thay đổi mã nguồn.
- Giai đoạn chuẩn hóa dùng CMake độc lập tại `src/rov2_core`. Tái cấu trúc, thay ArduSub, Mode 22, driver Navigator thật và build toàn workspace nằm ngoài phạm vi giai đoạn này.

## Phát triển Sim-to-Real

- Đặt điều khiển, ước lượng và phân bổ lực dùng chung trong lõi C++ có thể biên dịch và kiểm thử bằng CMake độc lập trên x86-64 và ARM64. Giữ ROS 2, Gazebo, SITL, MAVLink, Ping Protocol và API Navigator tại các adapter. Tránh đường dẫn tuyệt đối gắn với máy phát triển và phụ thuộc nặng.
- Dùng hợp đồng dữ liệu có đơn vị SI, hệ trục, mốc tọa độ, dấu, thứ tự T1–T8, thời điểm lấy mẫu, chu kỳ và độ tin cậy xác định. Chuyển hệ trục tại adapter. Phân biệt mẫu quá hạn, mất dữ liệu và giá trị đo bằng 0.
- Dùng cảm biến và trạng thái ước lượng làm đầu vào thuật toán. Dành Ground Truth cho mô hình phát sinh phép đo và luồng đánh giá. Tách cấu hình vật lý, cảm biến, hiệu chuẩn và phần cứng khỏi logic thuật toán. Ghi nguồn và trạng thái đo đạc của từng bộ tham số.
- Giữ ArduSub làm tham chiếu. Mỗi phiên chỉ cấp quyền phát lệnh tới tám động cơ cho một backend. Đặt arm/disarm, dừng khẩn, watchdog, giới hạn đầu ra, xử lý lỗi và quyền giành lại điều khiển ở tầng vận hành phù hợp với backend.
- Xác minh cấu hình Pi 4, Navigator, cảm biến, ESC và sơ đồ đấu nối trước khi viết driver. Chỉ cấp quyền điều khiển động cơ thật sau khi cơ chế an toàn và kiểm thử tương ứng đạt yêu cầu.

## Kiểm chứng theo giai đoạn

- Xác định mục tiêu, giới hạn, dữ liệu bắt buộc và tiêu chí đạt trước khi tích hợp thuật toán. Kiểm thử lõi độc lập trước, sau đó kiểm thử tích hợp có chọn lọc với cảm biến, nhiễu, mất dữ liệu và world Cầu Mới. Đối chiếu ArduSub khi có kịch bản tương đương.
- Đo sai số, đáp ứng, bão hòa, tải tính toán và độ ổn định chu kỳ. Kiểm tra ARM64 trước khi lập kế hoạch chạy thử phần cứng. Dùng headless và profile camera nhẹ khi phù hợp. Giới hạn bài chạy theo mục tiêu của từng giai đoạn.
