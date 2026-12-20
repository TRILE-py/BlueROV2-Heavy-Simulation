from pathlib import Path
import csv
R=Path('docs/final_results')
def D(n):return next(R.glob(f'{n:02}_*'))
def data(n,file):
 with (D(n)/(file+'.csv')).open() as f:return list(csv.DictReader(f))
def fmt(v):
 try:return f'{float(v):.4f}'.replace('.',',')
 except ValueError:return v
def table(n,name,indices=None):
 a=data(n,name);fields=list(a[0]);keys=fields if not indices else [fields[i] for i in indices]
 return '\n'.join(['| '+' | '.join(keys)+' |','|'+'---|'*len(keys)]+['| '+' | '.join(fmt(row[k]) for k in keys)+' |' for row in a])
wall=data(8,'wall');runs=data(14,'runs')
summary=[['Đại lượng','Điều kiện','Kết quả','Đơn vị','Nguồn']]
for n,name,k,v,unit,label in [(2,'mass',0,1,'m/s²','Gia tốc surge'),(5,'gradient',0,1,'Pa/m','Gradient'),(5,'gradient',0,4,'m','RMSE EKF tĩnh'),(4,'angles',0,3,'s','Thời gian xác lập'),(5,'steps',1,4,'m','Bias cuối bậc từ t'),(6,'dvl',0,4,'m/s','RMSE DVL'),(7,'flows',0,1,'m','RMS ngang'),(8,'wall',0,2,'m','Khoảng cách nhỏ nhất'),(9,'filters',1,4,'m','RMSE raw01')]:
 for row in data(n,name):
  if n==9 and row['trial']!='raw01':continue
  a=list(row.values());summary.append([label,a[k],a[v],unit,D(n).name+'/'+name+'.csv'])
with (D(14)/'indicators.csv').open('w') as f:csv.writer(f).writerows(summary)
groups=[
('Tín hiệu và mốc','Đối chiếu sơ đồ system, control, limit, transfer với ALGORITHM_ANALYSIS.md. Nét nối biểu diễn đường tín hiệu, không biểu diễn thời gian thực thi.'),
('Động lực học','Thử trực tiếp Gazebo, không có firmware. Đặt lại trạng thái giữa xung, so cùng lực và cản. Điều kiện mong đợi là tăng quán tính làm giảm gia tốc, sau ngắt thì tốc độ và góc giảm. Đáp ứng phù hợp. Xem comparison/*.sdf và *.csv.\n\n'+table(2,'mass')+'\n\n'+table(2,'free',[0,1,2,3,4,5,6,7])),
('Tám động cơ','Dấu vận tốc chính và chiều joint phải phù hợp cột B. Dữ liệu pulses.csv là thay đổi sau xung ±8 N từ thử trực tiếp, T1–T4 điều khiển ngang và T5–T8 đứng. Tọa độ và bảng lực trong ALGORITHM_ANALYSIS.md. manual.csv là thay đổi vận tốc theo từng lệnh nối tiếp stock01, không reset giữa các kênh.\n\n'+table(3,'B')+'\n\n'+table(3,'pulses')+'\n\n'+table(3,'manual')),
('Stabilize','stock01, nước đứng, xung roll và pitch đồng thời trong 2 s rồi nhả 5 s. Dải góc ±1°, yaw ±3° quanh trung bình giây cuối. Cần còn ít nhất 3 s trong dải. Giá trị yaw bằng 0 s chỉ cho thấy đã nằm trong dải so với mốc hậu nghiệm ngay lúc nhả.\n\n'+table(4,'angles')),
('Áp suất và Depth Hold','Bàn JSON riêng cho gradient, không arm. Mỗi bậc dùng 80 mẫu. So hệ số hồi quy với 9810 Pa/m. Sau sửa, hệ số khớp trong độ phân giải phép đo. Độ sâu suy ra và EKF tính riêng.\n\n'+table(5,'gradient')+'\n\n'+table(5,'pressure')+'\n\nTrong Gazebo, depth02 phát lại cùng đích và ngừng phát 2 s cuối. RMSE bám dùng toàn pha, sai số e = −z − h*, sai số ước lượng D + z. Bias lấy 3 s cuối. Xác lập ±5 cm trong phần còn lại dài ít nhất 3 s. Độ vượt tính theo chiều bước. Khác stock01 phát đích một lần. Không đổi PID.\n\n'+table(5,'steps')+'\n\nPha force gửi yêu cầu +8 N, sau đó clear. Không có phép đo tải riêng. Lệnh shell đồng bộ gây khoảng trống ghi tối đa 0,26 s.\n\n'+table(5,'disturbance')),
('DVL và EKF3','flows01 không GPS. Mỗi stamp DVL dùng một lần. Đạo hàm vị trí đầu đo đặt cách gốc 0,16 m theo −z rồi quay về thân. Vận tốc EKF đối chiếu tại gốc. Dùng offset thời gian trung vị giữa boot và t, bù dịch chuyển gốc ban đầu. drift_xy là thay đổi sai số từ đầu đến cuối nhóm, kể cả khi nhóm gồm nhiều pha. Mẫu biên trước/sau mất khóa có thể còn hợp lệ.\n\n'+table(6,'dvl')+'\n\n'+table(6,'faults')+'\n\nMất đáy làm cờ 303 về 167 trong khi mode 16 vẫn arm. FS_EKF_ACTION=0. GCS_Common.cpp 7452–7457 ghi nhận MANUAL_CONTROL như heartbeat, nên ngừng riêng HEARTBEAT 7 s trong flows01 không gây disarm. stock01 ngừng cần 5 s, mất arm sau khoảng 3 s theo FS_PILOT_INPUT=2. Không đồng nhất với đóng ứng dụng QGC. adapter_test.txt là unit test biên dùng mẫu từ raw01 và lỗi đầu vào có chủ đích.'),
('Giữ vị trí','Mỗi pha tính r = hypot(x−x₀,y−y₀) trong 8 s đầu, độ sâu so với 1,5 m. Dòng hướng Đông. hold là mode 16, drift là mode 2. Các pha nối tiếp. Không có lợi thế rõ ở nước đứng. Khi có dòng, mode 16 giảm dịch chuyển. mean_sum là trung bình tổng trị tuyệt đối lệnh lực, sat_fraction là tỷ lệ mẫu-kênh chạm biên mô hình.\n\n'+table(7,'flows')),
('Vách và Mode 22','Đặt vách tâm x = 3,4 m, near02 dùng 2,4 m và near15 dùng 1,9 m. Khoảng cách chuẩn d = x_vách − 0,15 − x_ROV − [R r_ping]ₓ với tọa độ theo mét và offset ba thành phần (0.25, 0, −0.015). Đánh giá từ lúc tiến đến hết nhả. Điểm đo có thể đi qua mặt phẳng trong khi vỏ va chạm còn bên ngoài. intrusion = max(0,1−min(d)). brake là thời gian từ khi d < 1,3 đến lần đầu tốc độ dọc thế giới có độ lớn dưới 0,02 m/s trong vùng. Không yêu cầu duy trì tốc độ đó. end_release là cuối 3 s nhả.\n\n'+table(8,'wall',[0,1,2,3,4,5,6,7,8])+'\n\n'+table(8,'wall',[0,9,10,11,12,13])+'\n\nstockwall là Stock 16. Các lượt còn lại là Custom 22. raw15, kf01, fused01 dùng lệnh 450 trong 15 s. raw01 và fast01 dùng 450 và 700 trong 12 s. push10/30 có dòng hướng Đông 0,10/0,30 m/s, away30 hướng Tây, cross10 hướng Bắc. Không thấy xu hướng đơn điệu với tốc độ dòng. Cả ba lựa chọn đều vượt 1 m về phía gần trong thử chuẩn. Contact và counter01 dùng ACTION=1, không tính là phép thử đạt bảo vệ. Tại contact01, firmware báo chốt 8% ở 54,48 s, nhả cần vẫn chốt, kéo lùi thoát lúc 60,06 s. Chưa đo lực tiếp xúc. Xem fault.csv cho mất tia, phục hồi, lùi và các pha phụ.'),
('Bộ lọc','So đồng thời trong một lượt, trên các lần phát bộ ba NAMED_VALUE_INT hợp lệ, xem aligned.csv. Nội suy GT theo boot kể từ khởi động mô phỏng, không dịch để tối ưu RMSE báo cáo. Độ trễ biểu kiến là dịch chuyển tối ưu trong [−0,30,0,50] s bước 10 ms. std_last2 là độ lệch chuẩn phần dư 2 s cuối, không tách hoàn toàn chuyển động. Tín hiệu đã lượng tử cm.\n\n'+table(9,'filters').splitlines()[0]+'\n'+table(9,'filters').splitlines()[1]+'\n'+'\n'.join(l for l in table(9,'filters').splitlines() if l.startswith('| raw01 '))+'\n\nĐối chiếu DataFlash 10 Hz chưa lượng tử thành số nguyên cm, dùng cờ RawOk và FiltOk. Không gộp các kịch bản hoặc coi các kênh đồng thời là ba lần lặp. Sai số trên đoạn tiếp xúc chỉ tính phần còn đo được.\n\n'+table(9,'dataflash')),
('Cầu và cảm biến khảo sát','bridge01 bắt đầu ở (−7,4, −0,8) m, vào mode 22, tiến 12 s, Ping giảm từ khoảng 4,28 xuống 1,95 m rồi nhả. Không dùng lượt này làm bằng chứng đạt 1 m. Ghi 344 scan, 401 giá trị/scan, lưu cực tiểu mỗi scan. UDP localhost phản hồi gói 1300 và 2300 đúng checksum. Gói 2300 dài 14 byte payload chỉ xác nhận giao thức. Chưa kiểm tra toàn bộ giao diện Ping Viewer hoặc video QGC trong FINAL.\n\n'+table(10,'frames')+'\n\nTrung bình và độ lệch chuẩn toàn bộ kênh RGB trên thang 0–1. Lệnh đèn chung tăng 1100 lên 1600 µs. Ảnh khác thời điểm, không dùng để hiệu chuẩn NTU hoặc hiệu suất từng đèn. Xem camera.png, bridge.png và events.txt.'),
('Navigator','Xem SIM_TO_REAL_DEPLOYMENT.md, binary.sha256 và log. Mẫu hiện trường chờ dữ liệu.'),
('Nguồn','index.csv liên kết 25 ảnh với công thức, đầu vào, đầu ra, dòng nguồn và SHA. Các file patch được tính từ bản sao trước FINAL hoặc commit gốc.'),
('Demo','Dùng DEMO_GUIDE.md. Không mở hai backend hoặc dùng liên kết tới thiết bị thật.'),
('Tổng hợp','indicators.csv cho tra cứu nhanh, runs.csv ghi tham số, phiên bản và tỷ số thời gian mô phỏng/thời gian máy gồm cả khởi động. Đây không phải phép đo tải CPU. phases.csv ghi trạng thái cuối từng pha.')]
text=['# Kết quả kiểm chứng','Mỗi cấu hình chính chạy một lượt. Dữ liệu Stock dùng nhánh fresh trừ before_static. Các chỉ tiêu là quan sát mô phỏng. RMSE = √mean(e²). Xem README_FINAL.md về lệnh tái lập, mốc và dữ liệu gốc. Điều kiện phân tích và công thức chi tiết tại ALGORITHM_ANALYSIS.md và CUSTOM_MODE_ANALYSIS.md.']
for i,(name,body) in enumerate(groups,1):
 heading=f'{i:02}. {name}'
 (D(i)/'README.md').write_text('# '+heading+'\n\n'+body+'\n\n[Xem lệnh tái lập, phiên bản và quy ước](../README_FINAL.md) · [Danh sách lượt](../14_summary/runs.csv) · [Bảng kết quả](../FINAL_TEST_RESULTS.md)\n')
 text.extend(['## '+heading,body])
extra=R/'OBSERVATIONS.md'
if extra.exists():text.append(extra.read_text())
(R/'FINAL_TEST_RESULTS.md').write_text('\n\n'.join(text)+'\n')
