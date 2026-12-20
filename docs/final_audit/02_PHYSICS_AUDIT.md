# 02 · Động lực học sáu bậc tự do

Ký hiệu đường dẫn theo [01](01_SYSTEM_ARCHITECTURE.md). Theo [Fossen](https://www.fossen.biz/html/marineCraftModel.html), đặt $\eta=(x,y,z,\phi,\theta,\psi)$, $\nu=(u,v,w,p,q,r)$ ứng với surge, sway, heave, roll, pitch, yaw. $R$ đưa thân ra world, $\dot\eta=J(\eta)\nu$ với phần góc dùng biến đổi tốc độ Euler, không đồng nhất p,q,r với đạo hàm Euler. So sánh tại gốc thân O với dòng tịnh tiến đều

$$\nu_r=\nu-\begin{bmatrix}R^Tv_c\\0_3\end{bmatrix},\quad M_{RB}\dot\nu+C_{RB}(\nu)\nu+M_A\dot\nu_r+C_A(\nu_r)\nu_r+D(\nu_r)\nu_r+g(\eta)=Bf+\tau_{contact}.$$

World ENU sang NED qua $(y,x,-z)$, FLU sang FRD qua $(x,-y,-z)$, áp dụng cả lực và mô-men. $R_{NED,FRD}=T_{NE}R_{ENU,FLU}T_{BF}^T$. Độ sâu hình học $h=-z$ cho mặt nước 0. Tất cả số dưới đây là cấu hình hoặc tính lại, chưa có nhận dạng bể thử.

| Hạng và phương trình | Hiện thực | Giá trị, đơn vị và nguồn | Kiểm chứng |
|---|---|---|---|
| $m=\sum m_i$, $r_G=\sum m_ir_i/m$ | S:5–25,46–210 | 13 + 8×0,002 = 13,016 kg, CG (0,0,−0.01094714) m. Khối lượng giả định theo README:31–43 | Đã cộng từ link, cần cân xe |
| $I_G=\sum(R_iI_iR_i^T+m_i S_i^TS_i)$ với $S_i=[r_i-r_G]_\times$ | S cùng dòng | thân diag(0,26 / 0,23 / 0,37), rotor đẳng hướng 0,000003 mỗi trục. Tổng diag(0,2605152 / 0,2303381 / 0,3707375) kg·m² | Tính trục song song, cần đo con lắc |
| $W=mg$, $F_B=g\sum\rho_j V_j$ | G/worlds/underwater.sdf:4,24–42 và bridge.sdf:4–42, S:36–43 | g=9,81 m/s², nước 1000, khí 1 kg/m³. Hộp 0,457×0,575×0,05023309 m, 0,0132 m³, CB (0,0,0.020) m khi ngập. Giả định | W=127,687 N, nổi 129,492 N, dư 1,805 N. Thử nổi và reset ở 03 |
| $\tau_B=(r_B-r_G)\times R^T(0,0,F_B)$ quanh CG | S:6,37, G/src/buoyancy_metadata.cpp:32–62 | cánh tay 0,030947 m, độ cứng góc nhỏ ngập hết khoảng 4,01 N·m/rad theo roll, pitch, yaw bằng 0 | Thả nghiêng riêng hai trục, so dấu và chu kỳ |
| $M_A$ | S:18–25,415–419, world:27–29 | diag(2,4,5 kg và 0,08 / 0,10 / 0,12 kg·m²), giả định dương | Xung riêng gần đứng yên, gia tốc surge lý tưởng 20/15,016 ≈1,332 m/s² bỏ ghép |
| $C_{RB},C_A$ | engine DART và [Hydrodynamics Harmonic](https://gazebosim.org/api/sim/8/theory_hydrodynamics.html), S:415–419 | khối lượng nước ở inertial, disable_added_mass=true ở plugin, không có dãy đạo hàm khối lượng thứ hai | Kiểm năng lượng $\nu^TC\nu=0$ trong bài cô lập, thử quay kèm dòng. Chưa đo riêng hiệu chỉnh dòng |
| $\tau_D=-d_1\nu_r-d_2\lvert\nu_r\rvert\nu_r$ theo phần tử | S:420–431 | d1 tịnh tiến (5,8,5) N·s/m, quay (1,1,2) N·m·s/rad. d2 (8,12,8) N·s²/m² và (0,30 / 0,35 / 0,45) N·m·s²/rad², giả định | XML dùng hệ số âm cho lực cản. Công suất tương đối không dương. Đo thả trôi hai chiều |
| $v_c$ | G/src/ocean_current.cpp:22–65 | ENU m/s, xem 06 | Đối chiếu với vận tốc tương đối, DVL đo theo đáy |

Với $S_Gx=r_G\times x$, ma trận vật rắn tương đương khi khóa rotor là
$$M_{RB,O}=\begin{bmatrix}mI&-mS_G\\mS_G&I_G-mS_G^2\end{bmatrix}.$$
Hai khối ngoài đường chéo khác 0. Đặt $[a;b]=M\nu$, một biểu diễn Coriolis tương đương là $C=\left[\begin{smallmatrix}0&-[a]_\times\\-[a]_\times&-[b]_\times\end{smallmatrix}\right]$. Đây là đối chiếu giải tích, DART xử lý nhiều link có khớp. Chưa xác minh từng hạng bên trong thư viện nhị phân.

Không thấy cấu hình nhân đôi nổi, cản hay added mass trong từng launch chuẩn. BuoyancyMetadata chỉ bổ sung Volume và CenterOfVolume thiếu sau reset. Hộp nổi cũng là envelope va chạm rất mỏng, không bao kín động cơ, đèn và sonar. Khi nhô lên, thể tích từng lớp thay đổi nhưng added mass và cản không giảm tương ứng. Thiếu hệ số chéo thực nghiệm, sóng, dây tether, dòng rối cục bộ, tương tác chân vịt và đáy. Không suy ra độ chính xác xe thật từ ổn định số ở bước 1 ms. Sai khác áp suất giữa hai mô hình ở 04.
