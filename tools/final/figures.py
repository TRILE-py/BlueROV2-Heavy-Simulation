"""Additional plots from measured histories, and annotated functional diagrams."""
from evaluate import *
from matplotlib.patches import FancyBboxPatch
plt.rcParams.update({'font.size':11,'axes.prop_cycle':plt.cycler(color=['#007c83','#e46d30','#305885','#944975','#538425','#6d5c31'])})
def diagram(name,title,boxes,feedback):
 f,ax=plt.subplots(figsize=(12,5));ax.axis('off');ax.set(xlim=(0,12),ylim=(0,5))
 for i,(h,l) in enumerate(boxes):
  x=0.2+4*(i if i<3 else 5-i);y=2.89 if i<3 else .86
  ax.add_patch(FancyBboxPatch((x,y),3.6,1.15,boxstyle='round,pad=0.06,rounding_size=0.13',fc='#123951' if i<3 else '#076f73',ec='none'))
  ax.text(x+1.8,y+.77,h,ha='center',va='center',fontsize=14,color='white',weight='bold')
  ax.text(x+1.8,y+.33,l,ha='center',va='center',fontsize=11,color='white')
 def arrow(x,y,u,v):
  ax.annotate('',(u,v),(x,y),arrowprops=dict(arrowstyle='-|>',color='#e28347',lw=2.4,mutation_scale=18))
 for x in [3.84,7.84]:
  arrow(x,3.46,x+.32,3.46);arrow(x+.32,1.43,x,1.43)
 arrow(10,2.86,10,2.05)
 if name!='transfer':arrow(2,2.05,2,2.86)
 ax.text(6,4.58,title,ha='center',fontsize=18,weight='bold',color='#123951')
 ax.text(6,.24,feedback,ha='center',fontsize=12,color='#123951')
 for e in ['png','pdf']:f.savefig(D(1)/(name+'.'+e),bbox_inches='tight',dpi=210)
 plt.close(f)
diagram('system','Vòng kín Gazebo và ArduSub SITL',[('ArduSub','Lệnh lái + trạng thái EKF3'),('Mixer Heavy','8 PWM • JSON backend'),('Gazebo Harmonic','T200 → động lực học DART'),('Cảm biến','IMU, áp suất SITL, tia sonar'),('Adapter','JSON và ROS 2 → MAVLink'),('Ước lượng','EKF3 + khoảng cách PHDS')],'Odometry → bộ đánh giá ngoại tuyến     •     Ping phía trước → RangeFinder → Mode 22')
diagram('control','Các vòng điều khiển nối tầng',[('Giá trị đặt','Góc, độ sâu, tọa độ NE'),('Vòng ngoài','Sai lệch → tốc độ đặt'),('Vòng trong','Tốc độ → mô-men, gia tốc'),('Chấp hành','Mixer → PWM → lực T1–T8'),('Chuyển động','Mν̇ + Cν + Dν + g = Bf'),('Phản hồi','Gyro, EKF3, áp suất, DVL')],'Mode 22 giới hạn tốc độ dọc trước khâu NE   •   Manual đi thẳng tới mixer')
diagram('transfer','Một nguồn Custom, hai đích biên dịch',[('Nguồn b1b9f6a','Mode 22 + AP_CustomEKF'),('AP_HAL_SITL','x86-64 • JSON'),('Gazebo','Đã kiểm thử vòng kín'),('Đối chiếu dự kiến','Cùng kịch bản và mốc đo'),('Pi 4 + Navigator','Chưa vận hành trên bo'),('AP_HAL_Linux','Đã dịch chéo ELF32 ARM')],'Cùng cây mã → AP_HAL_Linux     •     Nhánh dưới là kế hoạch đối chiếu, chưa có dữ liệu ROV')
diagram('limit','PosHoldDistance • PHDS_ACTION = 0',[('Cần tiến và Ping','v lái, d, cờ hợp lệ'),('Chọn tín hiệu','Raw / KF / KF + vận tốc'),('Giới hạn dọc','Vùng đệm 1,00–1,30 m'),('PosHold','Thân → NE → mixer'),('Phương tiện','Quán tính và dòng chảy'),('Đo phản hồi','Ping, AHRS có DVL')],'Khi d < 1 m và hợp lệ, luật yêu cầu lùi   •   Khi mất đo, chặn yêu cầu tiến')
a=read(D(7)/'flows01/raw.csv');a=a[(a.t>32)&(a.phase!='disarm')]
f,ax=fig(2)
ax[0].plot(a.t,np.gradient(a.x,a.t),label='GT tại O');ax[0].plot(a.t,a.ve,label='EKF3')
rot=Rotation.from_euler('xyz',np.c_[a.roll,a.pitch,a.yaw],degrees=True)
v=rot.apply(np.c_[a.dx,a.dy,a.dz]);ax[0].plot(a.t,v[:,0],alpha=.7,label='DVL tại đầu đo')
ax[0].set_ylabel('Vận tốc Đông (m/s)');ax[1].plot(a.t,a.x-a.x[0],label='GT');ax[1].plot(a.t,a.e-a.e[0],label='EKF3');ax[1].set_ylabel('Dịch chuyển Đông (m)')
save(f,D(6)/'velocity','flows01 • vận tốc và vị trí, mẫu gần nhất tại thời điểm ghi')
a=read(D(7)/'depth02/raw.csv');a=a[(a.t>67)&(a.arm==1)&(a.phase!='disarm')]
f,ax=fig(2)
ax[0].plot(a.t,-a.z,label='GT');ax[0].plot(a.t,a.d,label='EKF3');ax[0].axhline(2,ls='--',color='k');ax[0].set_ylabel('Độ sâu (m)')
ax[1].plot(a.t,forces(a)[:,4:].mean(1),label='Trung bình T5–T8');ax[1].set_ylabel('Lệnh lực (N)')
for axis in ax:axis.axvspan(a.t[a.phase=='force'][0],a.t[a.phase=='force'][-1],color='#e28347',alpha=.18)
save(f,D(5)/'force','Lệnh nhiễu +8 N theo trục đứng • vùng tô là pha quan sát')
a=read(D(2)/'comparison/nominal.csv');f,ax=fig(2)
b=a[a.phase=='float'];ax[0].plot(b.t,b.z,label='Thả tự do');ax[0].set_ylabel('Cao độ ENU (m)')
c=read(D(3)/'sway_yaw.csv');ax[1].plot(c.t-c.t[0],c.r,label='Tốc độ yaw khi ra lệnh sway');ax[1].set_ylabel('Yaw rate (rad/s)')
save(f,D(2)/'float','ROV ngập nước • thả tự do và xung ngang riêng biệt','Thời gian trong pha (s)')
f,ax=fig(2)
b=read(D(8)/'raw01/raw.csv');b=b[(b.t>=36)&(b.t<56)]
ax[0].plot(b.t,3-b.x,label='GT xấp xỉ khi thẳng');ax[0].plot(b.t,b.ping,label='Ping')
ax[0].axhline(1,color='k',ls='--');ax[0].set_ylabel('Khoảng cách (m)')
ax[1].plot(b.t,np.gradient(b.x,b.t),label='Vận tốc Đông (m/s)');ax[1].plot(b.t,b.rx/1000,label='Lệnh x / 1000')
ax[1].set_ylabel('m/s hoặc tỷ lệ')
save(f,D(8)/'reverse','raw01 • tiến, tự lùi, nhả và lùi bằng tay')
f,ax=fig(2)
for i,name in enumerate(['raw15','kf01','fused01','stockwall','push10','push30','away30','cross10','fast01']):
 if not (D(8)/name/'complete.txt').exists():continue
 b=read(D(8)/name/'raw.csv');b=b[np.isin(b.phase,['approach','release'])]
 axis=ax[int(i>3)];axis.plot(b.t-b.t[0],3-b.x,label=name)
for axis in ax:
 axis.axhline(1,color='k',ls='--');axis.set_ylabel('d ≈ 3 − x (m)')
ax[0].set_ylim(-.1,3.2);ax[1].set_xlim(5,18);ax[1].set_ylim(.65,2.25)
save(f,D(8)/'comparison','Cùng vách • so sánh firmware và ảnh hưởng dòng, tốc độ','Thời gian kể từ lệnh tiến (s)')
