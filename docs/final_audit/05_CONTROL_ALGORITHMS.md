# 05 · Điều khiển ArduSub 4.7.2

Dựa trên checkout [fb773567](https://github.com/ArduPilot/ardupilot/tree/fb773567896014da007bca58358704d4a0d8516f/ArduSub) và bản vá pre-arm ở [01](01_SYSTEM_ARCHITECTURE.md). Trong chương này đường dẫn mode tính từ A/ArduSub, AC từ F/AC_AttitudeControl. Phân tích dưới đây là đọc code và đo tham số disarm. Chưa chạy lại vòng kín khi arm.

## Thứ tự thực thi

Sub.cpp:86–110,182–200 đặt INS update → run_rate_controller → motors_output → AHRS → inertial nav → xử lý reset yaw → update_flight_mode → phát hiện mặt/đáy. SCHED_LOOP_RATE=400 Hz tức 2,5 ms danh định cho fast task, RC 50 Hz. Vòng rate dùng đích đã tạo trước đó. Không suy 400 Hz thực tế từ cấu hình, đặc biệt khi JSON không lockstep. Bàn phím external/rov2_keyboard.py:15–16,520–579 nhịp 50 ms, timeout link 2,5 s. MANUAL_CONTROL là giao thức đầu vào cho nhiều mode.

```mermaid
flowchart LR
 P[Phi công] --> X[Chọn mode và tạo đích]
 X -->|Manual| M[Mixer 6DOF]
 X -->|góc và yaw| Q[Sai số quaternion và tạo tốc độ]
 Q --> R[PID tốc độ thân]
 R --> M
 X -->|độ sâu| Z[P vị trí D → P vận tốc → PI gia tốc]
 Z -->|throttle| M
 X -->|vận tốc ngang| N[P vị trí NE → PI vận tốc]
 N --> H[Góc tương đương → tiến và ngang]
 H --> M
 M --> T[PWM và lực T1 đến T8]
 T --> G[Động lực và cảm biến]
 G --> E[AHRS và EKF3]
 G -->|gyro| R
 E --> Q
 E --> Z
 E --> N
```

mode.cpp:74–112,157–170 kiểm mode tồn tại, yêu cầu position_ok, baro khi chuyển sang mode cần độ cao và kết quả init. Mode cũ không bị thay nếu init thất bại. system.cpp:197–267 cho phép ước lượng tuyệt đối hoặc tương đối khi visual odometry bật. Disarm có thể dùng cờ predicted, arm cần cờ hợp lệ và loại CONST_POS_MODE. mode.h:344–356 cho thấy Poshold kế thừa Althold. Tên requires_GPS() ở đây biểu thị yêu cầu vị trí, nên DVL có thể đáp ứng.

## Bốn đường điều khiển

| Mode, init và run | Tạo đích, phản hồi và đầu ra | Khi mất hiệu lực |
|---|---|---|
| Manual, mode_manual.cpp:4–12,17–34 | Xóa đích U, trung tính. Với $c_i$ là norm_input, roll/pitch/forward/lateral bằng $c_i$, yaw $c_y g_{acro}/ACRO\_YAW\_P$, throttle $(c_t+1)/2$. Vào mixer trực tiếp. Sub.cpp:182–187 bỏ vòng rate. Không có PID giữ tư thế. | Disarm chọn ground idle, neutral và relax. Không cần position_ok. |
| Stabilize, mode_stabilize.cpp:4–10,13–68 | Lưu yaw AHRS. Cần roll/pitch tạo góc giới hạn, yaw ngoài vùng chết đặt tốc độ và cập nhật hướng. Trong 250 ms sau nhả đặt tốc độ yaw 0 và tiếp tục lấy yaw hiện tại, sau đó giữ góc đã chốt. Tư thế qua vòng góc và rate. Throttle, tiến và ngang vẫn do phi công. | Disarm cập nhật heading và relax. Không giữ sâu, không đòi DVL. Bias hướng có thể làm yaw thực lệch dù sai số điều khiển nhỏ. |
| Depth Hold, mode_althold.cpp:4–29,32–106,108–130 | Kiểm baro, đặt tốc độ và gia tốc giới hạn, D_init_controller, chốt yaw. run_pre điều khiển tư thế, có nhánh SET_ATTITUDE_TARGET gần nhất trong 5 s. control_depth chuyển cần thành tốc độ lên, run_post đưa ngang trực tiếp. | run_pre disarm relax D và thái độ rồi trả về hàm gọi. run vẫn đi tiếp control_depth và run_post, vì vậy cần xét cả spool và armed ở đầu ra. Lỗi depth xem failsafe.cpp:67–99. |
| Position Hold, mode_poshold.cpp:10–35,40–97,100–132 | Cần position_ok, khởi tạo NE tại điểm dừng và D, relax, chốt yaw. Điều khiển góc như Stabilize, gọi control_depth kế thừa. Cần ngang → tốc độ thân → NE qua yaw → input_vel_accel_NE_cm, gia tốc đặt ngoài bằng 0. Nhả cần yêu cầu hãm rồi giữ điểm dừng. | Disarm khởi tạo lại NE. Nếu position_ok sai khi đang chạy, forward/lateral lấy tốc độ yêu cầu chia pilot_speed. Có thể còn tên mode nhưng không giữ ngang. Khi NE hết active sẽ khởi tạo lại. |

## Các vòng trong

**Góc.** AC/AC_AttitudeControl.cpp:989–1048,1345 trở đi tách sai số hướng trục lực và heading từ quaternion. Dạng gần cân bằng $\omega^*\simeq K_R e_R+R_{t\to b}\omega_{ff}$. Ba ATC_ANG_*_P=6 s⁻¹. Có giới hạn tốc độ, điều chỉnh feedforward theo sai lệch nghiêng và nhánh căn bậc hai khi có giới hạn gia tốc. ATC_INPUT_TC=0,1 s, ATC_ANGLE_MAX=30°, ATC_RATE_Y_MAX=180°/s. Giá trị max roll/pitch 0 không có nghĩa cấm quay. Không áp trực tiếp hiệu góc Euler qua biên ±π.

**Tốc độ góc.** AC/AC_AttitudeControl_Sub.cpp:421–433 lấy gyro mới nhất và gọi update_all từng trục. F/AC_PID/AC_PID.cpp:196–309,340–352. Với $e=LPF_e(LPF_t(\omega^*)-\omega)$, $D=K_d LPF_d((e_k-e_{k-1})/\Delta t)$, $I_k=clip(I_{k-1}+K_ie\Delta t,\pm I_{max})$ khi không limit hoặc khi sai số giúp xả I. Tổng trả về P+I+D, FF và DFF ghi riêng. Các hệ số FF rate đo được bằng 0. Lọc gyro INS_GYRO_FILTER=20 Hz. Đầu ra không thứ nguyên, giới hạn cuối ở mixer.

| Vòng, đơn vị vào → ra | P | I | D | IMAX | Lọc đích / lỗi / D (Hz) |
|---|---:|---:|---:|---:|---|
| Rate roll, pitch rad/s → lệnh |0,135|0,09|0,0036|0,444|30 / 0 / 30|
| Rate yaw rad/s → lệnh |0,18|0,018|0|0,222|5 / 0 / 5|
| D vận tốc m/s → m/s² |8|0|0|10|— / 5 / 5|
| D gia tốc m/s² → lệnh |0,05|0,01|0|0,1 ban đầu|0 / 20 / 0|
| NE vận tốc m/s → m/s² |6|0,5|0|10|— / 5 / 5|

Giá trị 0 ở cutoff nghĩa bỏ lọc tương ứng. IMAX cùng đơn vị đầu ra, P có đơn vị đầu ra/đầu vào, I thêm s⁻¹, D thêm s. Không gọi yaw rate hay vòng gia tốc đứng là PID đủ ba thành phần ở cấu hình này.

**Đứng.** Attitude.cpp:90–116,157–163 xử lý deadband có gain, giới hạn ±100 cm/s do PILOT_SPEED_DN=0 kế thừa UP, PILOT_ACCEL_Z=100 cm/s². mode_althold.cpp:111–129 giảm trần gần mặt theo $0.1+0.9\,clip((surface-z_U)/100,0,1)$ với cm. Khi nhả cần, chặn đích tại SURFACE_DEPTH=−10 cm hoặc cách đáy 10 cm theo detector. Chú thích 5 cm trong code không phải tham số vừa đo.

AC/AC_PosControl.cpp:1072–1150 dùng D dương xuống, chuyển cm sang SI ở ranh giới. Bỏ các offset địa hình để viết gọn
$$v_D^*=v_{ff}+s_zP_s(D^*-\hat D),\quad a_D^*=a_{ff}+s_zP_v(v_D^*-\hat v_D),\quad T=T_{hover}-PI_a(a_D^*-\hat a_D)-FF_a.$$
$s_z$ là hệ số AHRS, PSC_D_POS_P=3 s⁻¹, PSC_D_JERK=50 m/s³. F/AC_PID/AC_P_1D.cpp:26–41 và AC_P_2D.cpp:26–37 dùng sqrt_controller. Với giới hạn a dương, ngưỡng $e_0=a/k^2$, phần tuyến tính $ke$ chuyển sang $sign(e)\sqrt{2a(|e|-e_0/2)}$ ngoài ngưỡng. Đích còn chịu giới hạn động học. Vòng vận tốc dùng AC_PID_Basic.cpp:77–145 với cờ trên/dưới. Vòng gia tốc nâng IMAX ít nhất bằng hover (đọc 0,5) khi chạy, có nhánh chống rung. AC_AttitudeControl_Sub.cpp:367–375 truyền throttle và cutoff, không gọi get_throttle_boosted tại đó.

**Ngang.** AC/AC_PosControl.cpp:697–775 và F/AC_PID/AC_PID_2D.cpp:70–144. Dạng rút gọn $v^*_{NE}=v_{ff}+P_s(p^*-\hat p)$, $a^*_{NE}=a_{ff}+PI(v^*-\hat v)$ với PSC_NE_POS_P=1 s⁻¹, JERK=5 m/s³, pilot_speed=200 cm/s. Giới hạn chuẩn gia tốc, I không tăng theo hướng giới hạn và bị chặn độ dài. Từ gia tốc suy góc tương đương rồi motors.cpp:180–195 lấy $l=clip(roll/angle_{max})$, $f=clip(-pitch/angle_{max})$ trong ±1. Đây là kênh tịnh tiến ROV. mode_poshold.cpp:121–124 lấy kết quả trước khi NE_update_controller cập nhật, cần tính đến độ trễ một lượt trong phân tích.

**Mixer và chống tích lũy.** [03](03_THRUSTER_AUDIT.md) trình bày đủ ma trận. F/AP_Motors/AP_Motors6DOF.cpp:500–545 xóa cờ, đặt cờ throttle khi vượt trần nội bộ, chuẩn hóa nhóm RPT/YFL mà không đặt lại cờ roll/pitch/yaw tương ứng ở hai nhánh chuẩn hóa. Vì thế PID có cơ chế chống tích lũy nhưng không đảm bảo nhận ra mọi lần co tỷ lệ. Cần log PID.I, limit và PWM chung khi phối hợp trục.

**Mất tín hiệu.** Sub.cpp:190–200,296–306, failsafe.cpp:67–151,171–199,305–366 và defines.h:86–92,102,136. Đọc FS_PILOT_INPUT=2, timeout 3 s, FS_GCS_ENABLE=2, timeout 5 s, hành động disarm khi điều kiện tương ứng thỏa. Lỗi depth trong mode cần độ sâu có nhánh chuyển Manual, thất bại thì disarm. FS_EKF_ACTION=0 tắt failsafe kiểm phương sai này, vẫn có position_ok và kiểm pre-arm. Không suy an toàn từ tên mode hoặc heartbeat. Chưa kích lỗi khi arm.

## Trích tham số đo mới

Hai cột là PARAM_VALUE từ EEPROM trống, mặc định và DVL Cầu Mới. Đây là mẫu lúc khởi động, trước khi controller có thể thay giới hạn. Dấu ? nghĩa không thu được.

| Tên | Mặc định | DVL |
|---|---:|---:|
| `AHRS_EKF_TYPE` | 3.0 | 3.0 |
| `ATC_ANGLE_BOOST` | 1.0 | 1.0 |
| `ATC_ANGLE_MAX` | 30.0 | 30.0 |
| `ATC_ANG_LIM_TC` | 1.0 | 1.0 |
| `ATC_ANG_PIT_P` | 6.0 | 6.0 |
| `ATC_ANG_RLL_P` | 6.0 | 6.0 |
| `ATC_ANG_YAW_P` | 6.0 | 6.0 |
| `ATC_INPUT_TC` | 0.1 | 0.1 |
| `ATC_RATE_FF_ENAB` | 1.0 | 1.0 |
| `ATC_RATE_P_MAX` | 0.0 | 0.0 |
| `ATC_RATE_R_MAX` | 0.0 | 0.0 |
| `ATC_RATE_WPY_MAX` | 60.0 | 60.0 |
| `ATC_RATE_Y_MAX` | 180.0 | 180.0 |
| `ATC_RAT_PIT_D` | 0.0036 | 0.0036 |
| `ATC_RAT_PIT_D_FF` | 0.0 | 0.0 |
| `ATC_RAT_PIT_FF` | 0.0 | 0.0 |
| `ATC_RAT_PIT_FLTD` | 30.0 | 30.0 |
| `ATC_RAT_PIT_FLTE` | 0.0 | 0.0 |
| `ATC_RAT_PIT_FLTT` | 30.0 | 30.0 |
| `ATC_RAT_PIT_I` | 0.09 | 0.09 |
| `ATC_RAT_PIT_IMAX` | 0.444 | 0.444 |
| `ATC_RAT_PIT_NEF` | 0.0 | 0.0 |
| `ATC_RAT_PIT_NTF` | 0.0 | 0.0 |
| `ATC_RAT_PIT_P` | 0.135 | 0.135 |
| `ATC_RAT_PIT_PDMX` | 0.0 | 0.0 |
| `ATC_RAT_PIT_SMAX` | 0.0 | 0.0 |
| `ATC_RAT_RLL_D` | 0.0036 | 0.0036 |
| `ATC_RAT_RLL_D_FF` | 0.0 | 0.0 |
| `ATC_RAT_RLL_FF` | 0.0 | 0.0 |
| `ATC_RAT_RLL_FLTD` | 30.0 | 30.0 |
| `ATC_RAT_RLL_FLTE` | 0.0 | 0.0 |
| `ATC_RAT_RLL_FLTT` | 30.0 | 30.0 |
| `ATC_RAT_RLL_I` | 0.09 | 0.09 |
| `ATC_RAT_RLL_IMAX` | 0.444 | 0.444 |
| `ATC_RAT_RLL_NEF` | 0.0 | 0.0 |
| `ATC_RAT_RLL_NTF` | 0.0 | 0.0 |
| `ATC_RAT_RLL_P` | 0.135 | 0.135 |
| `ATC_RAT_RLL_PDMX` | 0.0 | 0.0 |
| `ATC_RAT_RLL_SMAX` | 0.0 | 0.0 |
| `ATC_RAT_YAW_D` | 0.0 | 0.0 |
| `ATC_RAT_YAW_D_FF` | 0.0 | 0.0 |
| `ATC_RAT_YAW_FF` | 0.0 | 0.0 |
| `ATC_RAT_YAW_FLTD` | 5.0 | 5.0 |
| `ATC_RAT_YAW_FLTE` | 0.0 | 0.0 |
| `ATC_RAT_YAW_FLTT` | 5.0 | 5.0 |
| `ATC_RAT_YAW_I` | 0.018 | 0.018 |
| `ATC_RAT_YAW_IMAX` | 0.222 | 0.222 |
| `ATC_RAT_YAW_NEF` | 0.0 | 0.0 |
| `ATC_RAT_YAW_NTF` | 0.0 | 0.0 |
| `ATC_RAT_YAW_P` | 0.18 | 0.18 |
| `ATC_RAT_YAW_PDMX` | 0.0 | 0.0 |
| `ATC_RAT_YAW_SMAX` | 0.0 | 0.0 |
| `BARO_SPEC_GRAV` | 1.0 | 1.0 |
| `EK3_ENABLE` | 1.0 | 1.0 |
| `EK3_SRC1_POSXY` | 3.0 | 0.0 |
| `EK3_SRC1_POSZ` | 1.0 | 1.0 |
| `EK3_SRC1_VELXY` | 3.0 | 6.0 |
| `EK3_SRC1_VELZ` | 0.0 | 6.0 |
| `EK3_SRC1_YAW` | 1.0 | 1.0 |
| `FRAME_CONFIG` | 2.0 | 2.0 |
| `FS_EKF_ACTION` | 0.0 | 0.0 |
| `FS_EKF_THRESH` | 0.8 | 0.8 |
| `FS_GCS_ENABLE` | 2.0 | 2.0 |
| `FS_GCS_TIMEOUT` | 5.0 | 5.0 |
| `FS_PILOT_INPUT` | 2.0 | 2.0 |
| `FS_PILOT_TIMEOUT` | 3.0 | 3.0 |
| `GPS1_TYPE` | 1.0 | 0.0 |
| `GPS2_TYPE` | 0.0 | 0.0 |
| `INS_GYRO_FILTER` | 20.0 | 20.0 |
| `MOT_1_DIRECTION` | 1.0 | 1.0 |
| `MOT_2_DIRECTION` | 1.0 | 1.0 |
| `MOT_3_DIRECTION` | 1.0 | 1.0 |
| `MOT_4_DIRECTION` | 1.0 | 1.0 |
| `MOT_5_DIRECTION` | 1.0 | 1.0 |
| `MOT_6_DIRECTION` | 1.0 | 1.0 |
| `MOT_7_DIRECTION` | 1.0 | 1.0 |
| `MOT_8_DIRECTION` | 1.0 | 1.0 |
| `MOT_PWM_MAX` | 1900.0 | 1900.0 |
| `MOT_PWM_MIN` | 1100.0 | 1100.0 |
| `MOT_PWM_TYPE` | 0.0 | 0.0 |
| `MOT_THST_HOVER` | 0.5 | 0.5 |
| `PILOT_ACCEL_Z` | 100.0 | 100.0 |
| `PILOT_SPEED` | 200.0 | 200.0 |
| `PILOT_SPEED_DN` | 0.0 | 0.0 |
| `PILOT_SPEED_UP` | 100.0 | 100.0 |
| `PILOT_THR_FILT` | 0.0 | 0.0 |
| `PSC_D_ACC_D` | 0.0 | 0.0 |
| `PSC_D_ACC_D_FF` | 0.0 | 0.0 |
| `PSC_D_ACC_FF` | 0.0 | 0.0 |
| `PSC_D_ACC_FLTD` | 0.0 | 0.0 |
| `PSC_D_ACC_FLTE` | 20.0 | 20.0 |
| `PSC_D_ACC_FLTT` | 0.0 | 0.0 |
| `PSC_D_ACC_I` | 0.01 | 0.01 |
| `PSC_D_ACC_IMAX` | 0.1 | 0.1 |
| `PSC_D_ACC_NEF` | 0.0 | 0.0 |
| `PSC_D_ACC_NTF` | 0.0 | 0.0 |
| `PSC_D_ACC_P` | 0.05 | 0.05 |
| `PSC_D_ACC_PDMX` | 0.0 | 0.0 |
| `PSC_D_ACC_SMAX` | 0.0 | 0.0 |
| `PSC_D_JERK` | 50.0 | 50.0 |
| `PSC_D_POS_P` | 3.0 | 3.0 |
| `PSC_D_VEL_D` | 0.0 | 0.0 |
| `PSC_D_VEL_FF` | 0.0 | 0.0 |
| `PSC_D_VEL_FLTD` | 5.0 | 5.0 |
| `PSC_D_VEL_FLTE` | 5.0 | 5.0 |
| `PSC_D_VEL_I` | 0.0 | 0.0 |
| `PSC_D_VEL_IMAX` | 10.0 | 10.0 |
| `PSC_D_VEL_P` | 8.0 | 8.0 |
| `PSC_NE_JERK` | 5.0 | 5.0 |
| `PSC_NE_POS_P` | 1.0 | 1.0 |
| `PSC_NE_VEL_D` | 0.0 | 0.0 |
| `PSC_NE_VEL_FF` | 0.0 | 0.0 |
| `PSC_NE_VEL_FLTD` | 5.0 | 5.0 |
| `PSC_NE_VEL_FLTE` | 5.0 | 5.0 |
| `PSC_NE_VEL_I` | 0.5 | 0.5 |
| `PSC_NE_VEL_IMAX` | 10.0 | 10.0 |
| `PSC_NE_VEL_P` | 6.0 | 6.0 |
| `SCHED_LOOP_RATE` | 400.0 | 400.0 |
| `SERVO1_FUNCTION` | 33.0 | 33.0 |
| `SERVO2_FUNCTION` | 34.0 | 34.0 |
| `SERVO3_FUNCTION` | 35.0 | 35.0 |
| `SERVO4_FUNCTION` | 36.0 | 36.0 |
| `SERVO5_FUNCTION` | 37.0 | 37.0 |
| `SERVO6_FUNCTION` | 38.0 | 38.0 |
| `SERVO7_FUNCTION` | 39.0 | 39.0 |
| `SERVO8_FUNCTION` | 40.0 | 40.0 |
| `SIM_GPS1_ENABLE` | 1.0 | 0.0 |
| `SIM_GPS2_ENABLE` | 0.0 | 0.0 |
| `SURFACE_DEPTH` | -10.0 | -10.0 |
| `SURFACE_MAX_THR` | 0.1 | 0.1 |
| `VISO_DELAY_MS` | ? | 30.0 |
| `VISO_POS_Z` | ? | 0.16 |
| `VISO_TYPE` | 0.0 | 1.0 |
