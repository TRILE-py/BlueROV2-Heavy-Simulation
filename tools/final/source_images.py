"""Render verifiable line-numbered source listings without retyping them."""
from PIL import Image,ImageDraw,ImageFont
from pathlib import Path
import hashlib,textwrap,csv
out=Path('docs/final_results/12_source_code')
base='src/rov2_gazebo/'
stock='external/ardupilot/'
custom='external/bluerov_custommode/'
sdf=base+'models/bluerov2_heavy/model.sdf'
ac=stock+'libraries/AC_AttitudeControl/AC_AttitudeControl'
ph=custom+'ArduSub/mode_poshold_dist.cpp'
dvl=base+'scripts/dvl_mavlink.py'
items=[
('Khối lượng và quán tính',sdf,4,15,'m, I → động lượng • p = Mν'),
('Added Mass',sdf,16,25,'Gia tốc tương đối → phản lực quán tính • −Mₐ ν̇ᵣ'),
('Cản thủy động',sdf,415,432,'Vận tốc nước tương đối → lực cản • X = −5u − 8|u|u'),
('Áp suất nước ngọt','external/stock_fresh/libraries/AP_Baro/AP_Baro_SITL.cpp',121,133,'Độ cao SITL → áp suất • P = P₀ − 9810z'),
('PWM sang lực','build_humble/rov2_gazebo/ArduPilotPlugin.cc',1368,1381,'Lệnh chuẩn hóa → N • f = k± u'),
('Mixer Heavy',stock+'libraries/AP_Motors/AP_Motors6DOF.cpp',156,166,'Sáu lệnh → tám kênh • m ≈ Hu trước giới hạn'),
('Điều khiển góc',ac+'.cpp',987,1001,'Sai lệch tư thế → tốc độ đặt • ω* ≈ Kθ eθ + bù trước'),
('PID vận tốc góc',ac+'_Sub.cpp',421,433,'Gyro, ω* → yêu cầu mô-men • P + I + D và bù trước'),
('Stabilize',stock+'ArduSub/mode_stabilize.cpp',32,44,'Cần lái → góc và tốc độ yaw • e = θ* − θ'),
('Depth Hold',stock+'ArduSub/mode_althold.cpp',117,130,'Độ sâu, vận tốc đặt → lệnh đứng • e = h* − h'),
('Position Hold',stock+'ArduSub/mode_poshold.cpp',110,127,'Vận tốc thân → vận tốc NE → lệnh ngang • vNE = R vB'),
('DVL qua MAVLink',dvl,88,102,'v FLU, covariance → Δs FRD • Δs = diag(1,−1,−1)vΔt'),
('EKF3',stock+'libraries/AP_NavEKF3/AP_NavEKF3_PosVelFusion.cpp',1941,1956,'Đổi mới vận tốc → hiệu chỉnh trạng thái • Δx = Kν'),
('Mã chế độ',custom+'ArduSub/mode.h',46,56,'Định danh → số mode • POSHOLD_DIST = 22'),
('Đăng ký mode',custom+'ArduSub/mode.cpp',44,57,'Mã số → đối tượng • 22 ↦ mode_poshold_dist'),
('Giảm tốc',ph,181,196,'d, vận tốc lái → trần tốc độ • V(d−1)/0,3'),
('Tự lùi',ph,166,181,'Độ xâm nhập → tốc độ âm • max(−V/2, −100(1−d)) cm/s'),
('Dự báo Kalman',custom+'libraries/AP_CustomEKF/AP_CustomKF_Ping.cpp',25,39,'d, v, a → trạng thái dự báo • d⁺ = d − vΔt − aΔt²/2'),
('Cập nhật vận tốc',custom+'libraries/AP_CustomEKF/AP_CustomEKF_Distance.cpp',3,16,'Vận tốc AHRS → hiệu chỉnh d, v • H = [0 1]'),
('Contact',ph,243,261,'Cần tiến, v thấp và thời gian → chốt • t ≥ STALL_T'),
('Ping qua MAVLink',dvl,58,72,'Range hợp lệ → DISTANCE_SENSOR • cm = round(100d)'),
('Navigator',custom+'libraries/AP_HAL_Linux/hwdef/navigator/hwdef.dat',1,12,'IMU thô → hệ thân • vB = R vS theo cấu hình bo'),
('Manual',stock+'ArduSub/mode_manual.cpp',27,35,'Kênh RC → mixer • ga = (u + 1)/2'),
('Kiểm thử', 'tools/final/run.py',78,86,'Kịch bản → lệnh MAVLink • đích z = −h'),
('Vận tốc bộ lọc',ph,73,87,'v NED → vận tốc dọc • vₓ = [Rᵀv]ₓ')]
font=ImageFont.truetype('DejaVuSansMono.ttf',23)
head=ImageFont.truetype('DejaVuSans-Bold.ttf',28)
small=ImageFont.truetype('DejaVuSans.ttf',23)
rows=[]
for i,(title,path,start,end,desc) in enumerate(items,1):
 p=Path(path);sha=hashlib.sha256(p.read_bytes()).hexdigest()
 version='Stock fb77356' if path.startswith(stock) else 'Custom b1b9f6a' if path.startswith(custom) else 'Stock fb77356 + FINAL' if i==4 else 'Kiểm thử FINAL' if i==24 else 'Tích hợp FINAL' if path==dvl else 'Mô phỏng'
 code=p.read_text().splitlines();assert end<=len(code),(p,len(code))
 lines=[]
 for no in range(start,end+1):
  for j,s in enumerate(textwrap.wrap(code[no-1].expandtabs(4),104,drop_whitespace=False) or ['']):
   lines.append((str(no) if not j else '↳',s))
 img=Image.new('RGB',(1640,183+34*len(lines)),'#102436');draw=ImageDraw.Draw(img)
 draw.text((30,16),f'{i:02}   {title}    /    {version}    /    SHA256 {sha[:12]}',font=head,fill='#68e5cb')
 draw.text((30,61),f'{path}   L{start}–{end}',font=small,fill='#adc9e0')
 for j,(num,s) in enumerate(lines):
  y=110+j*34;draw.text((25,y),num,font=font,fill='#72a0bd')
  draw.text((109,y),s,font=font,fill='#a1bfcd' if s.strip().startswith('//') else '#f9fbff')
 draw.text((30,img.height-50),desc,font=small,fill='#ffd589')
 file=f'code_{i:02}.png';img.save(out/file)
 rows.append([file,title,path,start,end,version,sha,desc])
with (out/'index.csv').open('w') as file:
 w=csv.writer(file);w.writerow('image title path first last version SHA256 io_formula'.split());w.writerows(rows)
