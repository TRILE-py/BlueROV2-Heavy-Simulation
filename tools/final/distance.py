"""Only post-process ground truth. ENU wall normal and horizontal sonar."""
from evaluate import *
rows=[];filters=[];fault=[]
f,ax=fig(2)
for marker in sorted(D(8).glob('*/complete.txt')):
 p=marker.parent;name=p.name
 a=read(p/'raw.csv')
 b=a[np.isin(a.phase,['approach','release'])]
 if len(b)<2:continue
 assert (b.mode==(16 if name=='stockwall' else 22)).all()
 def distance(b):
  r=Rotation.from_euler('xyz',np.c_[b.roll,b.pitch,b.yaw],degrees=True)
  return {'near02':2.25,'near15':1.75}.get(name,3.25)-b.x-r.apply([.25,0,-.015])[:,0]
 d=distance(b);t=b.t-b.t[0];u=np.gradient(b.x,b.t)
 j=np.where(d<1.3)[0];k=np.where((d<1.3)&(abs(u)<.02))[0]
 end=b.phase=='approach';F=forces(b)
 rows.append([name,d[0],d.min(),max(0,1-d.min()),d[end][-1],d[-1],t[k[0]]-t[j[0]] if k.size else np.nan,u.max(),u[end].min(),rms(b.z+1.5),rms(b.yaw),np.nanmean(abs(F).sum(1)),np.mean((F>=51.47)|(F<=-40.2)),max(abs(b.y))])
 if name not in ('raw01','contact01'):
  ax[0].plot(t,d,label=name);ax[1].plot(t,u)
 if name=='stockwall':continue
 for c in phases(a):
  if c.phase[0] in ['lost_ping','recover_ping','lost_dvl','recover_dvl','intrusion','offaxis','reverse','far_release']:
   fault.append([name,c.phase[0],c.mode[-1],c.arm[-1],c.x[-1]-c.x[0],c.ping[0],c.ping[-1],c.PHDS_Raw[-1],c.PHDS_EKF[-1],c.beams[-1],c['flags'][-1]])
 # Use common publication epoch from the three consecutive messages
 records={};last=None
 for l in (p/'events.txt').read_text().splitlines():
  m=re.search(r'time_boot_ms : (\d+), name : PHDS_(\w+), value : (-?\d+)',l)
  if not m:continue
  ts,key,z=m.groups()
  if key=='Raw':last=int(ts)/1000;records[last]={}
  if last is not None and abs(int(ts)/1000-last)<.05:records[last][key]=int(z)/100
 keys=['Raw','KF','EKF']
 samples=np.array([[s,*[rec[k] for k in keys]] for s,rec in records.items() if set(keys)<=rec.keys() and b.t[0]<=s<=b.t[-1] and min(rec.values())>0])
 if len(samples)<5:continue
 s=samples[:,0];gt=np.interp(s,b.t,d)
 write(p/'aligned.csv','boot_s GT_m Raw_m KF_m EKF_m',zip(s,gt,*samples[:,1:].T))
 if name=='raw01':
  g,y=fig(2);y[0].plot(s,gt,'k--',label='GT')
 for k,v in zip(keys,samples[:,1:].T):
  lag=np.arange(-.3,.51,.01);err=[rms(v-np.interp(s-h,b.t,d)) for h in lag]
  filters.append([name,k,len(v),1/np.median(np.diff(s)),rms(v-gt),np.mean(v-gt),np.std((v-gt)[s>s[-1]-2]),round(lag[np.argmin(err)],2)])
  if name=='raw01':
   y[0].plot(s,v,label=k);y[1].plot(s,100*(v-gt),label=k)
 if name=='raw01':
  y[0].set_ylabel('Khoảng cách (m)');y[1].set_ylabel('Sai số (cm)')
  save(g,D(9)/'filters','Cùng dữ liệu Mode 22 • raw01, nước tĩnh','Thời gian firmware (s)')
ax[0].axhline(1,color='k',ls='--');ax[0].set_ylabel('Khoảng cách pháp tuyến (m)');ax[1].set_ylabel('Vận tốc Đông (m/s)')
save(f,D(8)/'wall','Tiến rồi nhả cần • vách phẳng, ngưỡng 1 m','Từ lúc bắt đầu tiến (s)')
write(D(8)/'wall.csv','trial initial_m min_m intrusion_m end_cmd_m end_release_m brake_s peak_mps min_cmd_mps rms_depth_m rms_yaw_deg mean_sum_N sat_frac max_abs_y_m',rows)
write(D(8)/'fault.csv','trial phase mode armed delta_x ping_first ping_end Raw_end EKF_end beams_end flags_end',fault)
write(D(9)/'filters.csv','trial channel n Hz RMSE_m bias_m std_last2_m apparent_lag_s',filters)
