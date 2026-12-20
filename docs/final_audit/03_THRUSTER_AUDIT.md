# 03 · Tám T200 và phân bổ lực

Đường dẫn theo [01](01_SYSTEM_ARCHITECTURE.md). Tính độc lập từ S bằng cách đọc link/pose theo thứ tự T1–T8, joint/axis/xyz trong hệ khớp, kiểm parent base_link và child tương ứng. Không dùng bảng hướng trong test để tạo B. Đặt $d_i=R_z(yaw)R_y(pitch)R_x(roll)a_i/\|a_i\|$, $B_i=[d_i;r_i\times d_i]$. Mốc O là base_link FLU, vị trí m, $s=1/\sqrt{2}$. Dấu quay theo chiều dương khớp khi lệnh lực dương, nhìn từ đầu dương trục về gốc. Tên cánh đối chiếu src/rov2_description/urdf/rov2.xacro:15–76. Đảo lực đảo chiều quay.

| T | Dòng S pose / axis / K | r | d | Cánh và dấu ω | SERVO_FUNCTION |
|---|---|---|---|---|---|
|1|46/225/339|0.140,−0.092,0|s,s,0|CCW +|33|
|2|68/239/349|0.140,0.092,0|s,−s,0|CCW +|34|
|3|90/253/359|−0.140,−0.102,0|−s,s,0|CW −|35|
|4|112/267/369|−0.140,0.102,0|−s,−s,0|CW −|36|
|5|134/281/379|0.118,−0.215,0.064|0,0,1|CCW +|37|
|6|156/295/389|0.118,0.215,0.064|0,0,1|CW −|38|
|7|178/309/399|−0.118,−0.215,0.064|0,0,1|CW −|39|
|8|200/323/409|−0.118,0.215,0.064|0,0,1|CCW +|40|

## Ma trận tính lại

$\tau=Bf$, $f$ tính bằng N. Ba hàng đầu không thứ nguyên, ba hàng cuối tính bằng m. Làm tròn phần dư số gần 0.

```text
         T1        T2        T3        T4        T5     T6     T7     T8
X       .707107   .707107  -.707107  -.707107     0      0      0      0
Y       .707107  -.707107   .707107  -.707107     0      0      0      0
Z       0         0         0         0           1      1      1      1
K       0         0         0         0         -.215   .215  -.215   .215
M       0         0         0         0         -.118  -.118   .118   .118
N       .164049  -.164049  -.171120   .171120     0      0      0      0
```

SVD số trong SI cho 2, 1,414232, 1,414214, 0,430000, 0,335164, 0,236000. Hạng 6, không gian nhân hai chiều. Không dùng tỷ số cực trị làm chỉ số điều khiển nếu chưa chuẩn hóa chiều dài. Quanh CG thay r bằng r−rG, tức $K_G=K_O-0.010947Y$, $M_G=M_O+0.010947X$. Không bao gồm mô-men phản lực chân vịt đã hiệu chuẩn.

## Đối chiếu mixer

Đo ở SITL sạch FRAME_CONFIG=2, VECTORED_6DOF, MOT_1_DIRECTION đến MOT_8_DIRECTION đều +1, kênh 1–8 như bảng. F/AP_Motors/AP_Motors6DOF.cpp:156–165,230–277,289–295,477–546. Gọi H là mixer trước giới hạn. Các hàng dưới là $H^T$ theo tiến, phải, lên, roll FRD, pitch FRD, yaw FRD.

```text
 -1 -1  1  1  0  0  0  0
  1 -1  1 -1  0  0  0  0
  0  0  0  0 -1 -1 -1 -1
  0  0  0  0  1 -1  1 -1
  0  0  0  0 -1 -1  1  1
  1 -1 -1  1  0  0  0  0
```

Tách RPT (roll, pitch, throttle) và YFL (yaw, forward, lateral). Mỗi nhóm chia cho max(1, max trị tuyệt đối trong nhóm), cộng, nhân direction và kẹp ±1. Throttle hai chiều bị giới hạn riêng. L:301–310 đặt multiplier −1. Với phép so sánh tuyến tính mỗi kênh 1 N, $-BH$ có đường chéo (2,828427, −2,828427, 4, 0,86, −0,472, −0,670337), ngoài chéo duy nhất đáng kể là hàng yaw cột phải +0,014142 m. Dấu đúng sau đổi trục.

**Yaw khi sway.** Cho lệnh trái $f=t(1,-1,1,-1,0,0,0,0)$, $Y=4st$, $N=2st[(0.140+0.092)-(0.140+0.102)]=-0.005Y$. Tại 5 N mỗi kênh, Y=14,142 N và N=−0,07071 N·m. Độ ghép so với lệnh yaw cùng biên độ là 2,11%. Nguyên nhân là chênh 10 mm giữa độ lệch ngang trước và sau. Đổi mốc theo z không xóa yaw này. Chưa xác nhận vị trí thật bằng CAD hoặc đo. Không dịch động cơ.

## Đường PWM và phi tuyến

J:1368–1394,1785–1792 và S:334–414. Với p tính bằng µs, $u=clip(-(p-1500)/400,-1,1)$, $f=51.48u$ nếu u≥0, $40.21u$ nếu u<0. 1100 → +51,48 N, 1500 → 0, 1900 → −40,21 N. Vùng chết 0,196 N tương đương khoảng 1,52 và 1,95 µs hai phía trong ánh xạ này. Không đồng nhất với vùng chết ESC thật. Mốc [T200 16 V](https://bluerobotics.com/store/thrusters/t100-t200-thrusters/t200-thruster-r2-rp/) 5,25/4,10 kgf quy đổi gần các giới hạn. Nội suy tuyến tính, không có đường cong điện áp, sụt pin hay trễ ESC đo được.

$|\omega|=\sqrt{|f|/(\rho |K|D^4)}$, dấu theo Kf, $RPM=60\omega/(2\pi)$, D=0,076 m, ρ=1000 kg/m³, K=±0,0113 xấp xỉ hiển thị theo quy ước rad/s. Khi so với hệ số theo vòng/s phải đổi hệ số theo $(2\pi)^2$. Lệnh lực trực tiếp không suy từ RPM đo.

Tính tĩnh riêng từng cột dương của H ở biên chuẩn hóa 1, bỏ qua giới hạn vận hành bổ sung. Tiến 129,67 N, phải −129,67 N kèm yaw +0,648 N·m, lên 205,92 N, xuống −160,84 N. Roll +39,427 N·m hoặc pitch −21,639 N·m đều kèm +22,54 N lên vì hai lực thuận lớn hơn hai lực nghịch. Yaw −30,732 N·m. Không dùng một hệ số N/PWM chung để đánh giá bão hòa.

J:417–419,1241–1250,1596–1622,1679–1729 đặt chờ trung tính khi reset, mất gói hoặc quá 250 ms steady clock tại bước không pause, có bộ đếm mất gói riêng. Lệnh giống nhau được phát lại sau khoảng 20 ms. Khi chính tiến trình phát biến mất phải thử riêng, đường trực tiếp có thể giữ lệnh cuối.

## Đo mới

G/test/check_thrusters.py:95–211, domain 88, không SITL, exit 0. Xung đơn ±8 N và mẫu ±5 N trong 0,26 s, kiểm chiều và khớp nhàn rỗi. Đây là biến thiên tốc độ thân, không đo lực trên load cell. Lượt domain 89 trước bị ngắt do giới hạn 75 s, xem 09. Trích stdout lượt hoàn tất.

```text
Buoyancy at startup: z=-0.0515 m, 2 s variation 0.0160 m
Buoyancy after Reset World: z=-0.0515 m, 2 s variation 0.0160 m
T1: +8 N Δv=+0.121 m/s, ω=+145.7 rad/s; −8 N Δv=-0.121 m/s, ω=-145.7 rad/s
T2: +8 N Δv=+0.121 m/s, ω=+145.7 rad/s; −8 N Δv=-0.121 m/s, ω=-145.7 rad/s
T3: +8 N Δv=+0.121 m/s, ω=-145.7 rad/s; −8 N Δv=-0.121 m/s, ω=+145.7 rad/s
T4: +8 N Δv=+0.121 m/s, ω=-145.7 rad/s; −8 N Δv=-0.120 m/s, ω=+145.7 rad/s
T5: +8 N Δv=+0.128 m/s, ω=+145.7 rad/s; −8 N Δv=-0.088 m/s, ω=-145.7 rad/s
T6: +8 N Δv=+0.128 m/s, ω=-145.7 rad/s; −8 N Δv=-0.088 m/s, ω=+145.7 rad/s
T7: +8 N Δv=+0.128 m/s, ω=-145.7 rad/s; −8 N Δv=-0.088 m/s, ω=+145.7 rad/s
T8: +8 N Δv=+0.128 m/s, ω=+145.7 rad/s; −8 N Δv=-0.088 m/s, ω=-145.7 rad/s
Surge: +0.227 m/s
Sway: +0.198 m/s
Heave: +0.290 m/s
Roll: +1.737 rad/s
Pitch: +1.010 rad/s
Yaw: +1.005 rad/s
T1 clamp +100 N: |ω|=369.5 rad/s
T1 clamp -100 N: |ω|=326.6 rad/s
T1 deadband: 0.1 N produces no propeller rotation
```
