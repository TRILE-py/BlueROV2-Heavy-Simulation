"""Python 3, NumPy, SciPy, Matplotlib. Read only the selected raw data."""
from pathlib import Path
import csv,json,math,sys,re,hashlib
import numpy as np
from scipy.spatial.transform import Rotation
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from xml.etree import ElementTree as ET
R=Path('docs/final_results')
D=lambda i:next(R.glob('%02d_*'%i))
def read(p):
 return np.genfromtxt(p,delimiter=',',names=True,dtype=None,encoding='utf8').view(np.recarray)
def write(p,head,rows):
 with p.open('w',newline='') as f:
  w=csv.writer(f);w.writerow(head.split());w.writerows(rows)
def rms(x):return np.sqrt(np.mean(np.square(x)))
def fig(n=1):
 f,a=plt.subplots(n,1,figsize=(10,3.1*n+1),layout='constrained',squeeze=False)
 return f,a[:,0]
def save(f,p,title,x='Thời gian mô phỏng (s)'):
 f.suptitle(title,fontsize=15,fontweight='bold',color='#0e415a')
 for a in f.axes:
  a.grid(alpha=.23);a.spines[['right','top']].set_visible(False)
  if a.get_legend_handles_labels()[0]:a.legend(ncol=4,fontsize=9)
 f.axes[-1].set_xlabel(x)
 for ext in ['.png','.pdf']:f.savefig(str(p)+ext,dpi=230)
 plt.close(f)
def phases(a):
 return np.split(a,np.flatnonzero(a.phase[1:]!=a.phase[:-1])+1)
def settle(t,e,b):
 i=np.flatnonzero(abs(e)>b)
 k=i[-1]+1 if len(i) else 0
 return t[k]-t[0] if k<len(t) and t[-1]-t[k]>=3 else np.nan
def forces(a):
 p=np.array([a['pwm'+str(i)] for i in range(1,9)],float).T
 p[(p<1100)|(p>1900)]=np.nan
 u=(1500-p)/400;f=u*np.where(u<0,40.21,51.48);f[abs(f)<.196]=0
 return f
def hydro():
 m=ET.parse('src/rov2_gazebo/models/bluerov2_heavy/model.sdf').find('model')
 r=np.array([np.fromstring(l.findtext('pose'),sep=' ') for l in m.findall('link')[1:]])
 a=np.array([np.fromstring(j.findtext('axis/xyz'),sep=' ') for j in m.findall('joint')])
 d=Rotation.from_euler('xyz',r[:,3:]).apply(a);d/=np.linalg.norm(d,axis=1)[:,None]
 B=np.c_[d,np.cross(r[:,:3],d)].T
 assert np.linalg.matrix_rank(B)==6
 write(D(3)/'B.csv','axis T1 T2 T3 T4 T5 T6 T7 T8',[[n,*row] for n,row in zip('XYZKMN',B)])
 pwm=np.arange(1100,1901);u=(1500-pwm)/400;F=np.where(u<0,40.21,51.48)*u;F[abs(F)<.196]=0
 write(D(3)/'pwm.csv','pwm_us model_N',zip(pwm,F))
 f,(ax,)=fig();ax.plot(pwm,F,label='Lệnh sau multiplier −1');ax.set_ylabel('Lực đặt (N)')
 save(f,D(3)/'pwm','T200 • mô hình tĩnh 16 V, chưa hiệu chuẩn bể thử','PWM (µs)')
 base=D(2)/'comparison'
 if not (base/'nominal.csv').exists():return
 f,axes=fig(2);rows=[]
 for name in ['nominal','no_added']:
  a=read(base/(name+'.csv'))
  b=a[(a.phase=='Surge')&(a.T1>0)]
  if len(b)<5:return
  t=b.t[0];c=a[(a.phase=='Surge_free')&(a.t>t)]
  x=b.t<t+.18
  slope=np.polyfit(b.t[x],b.u[x],1)[0]
  rows.append((name,slope,b.u[-1],c.u[-1]))
  axes[0].plot(b.t-t,b.u,label=name);axes[1].plot(c.t-t,c.u,label=name)
  for ax in axes:ax.set_ylabel('Surge (m/s)')
 write(D(2)/'mass.csv','condition acceleration_m_s2 peak_m_s end_m_s',rows)
 save(f,D(2)/'mass','Surge • tổng lực 20 N rồi ngắt, từ lúc phát lệnh')
 a=read(base/'nominal.csv')
 f,axes=fig(2)
 for ax,n in zip(axes,['Roll','Pitch']):
  b=a[a.phase==n+'_free'];ax.plot(b.t-b.t[0],b[n.lower()],label=n);ax.set_ylabel('Góc (°)')
 save(f,D(2)/'restoring','Tắt lực sau xung nghiêng • phục hồi tự do')
 f,axes=fig(2)
 for i,n in enumerate(['Surge','Sway','Heave','Roll','Pitch','Yaw']):
  b=a[(a.phase==n)&(sum(abs(a['T'+str(j)]) for j in range(1,9))>0)]
  if len(b)==0:continue
  val=b['uvwpqr'[i]];axes[i//3].plot(b.t-b.t[0],val-val[0],label=n)
  if i==1:write(D(3)/'sway_yaw.csv','t v r Y N',zip(b.t,b.v,b.r,*((B@np.array([b['T'+str(j)] for j in range(1,9)]))[[1,5]])))
 axes[0].set_ylabel('Δv (m/s)');axes[1].set_ylabel('Δω (rad/s)')
 save(f,D(3)/'dof','Sáu mẫu lực • surge 20 N tổng, các trục còn lại ±5 N/kênh','Thời gian từ lệnh (s)')
def pressure():
 f,ax=fig(2);rows=[];fits=[]
 for stem,label in [('before_static','Gốc'),('after_static','Nước ngọt')]:
  a=read(D(5)/stem/'samples.csv');v=[]
  for i in range(5):
   b=a[(a.t>=56+i*13)&(a.t<60+i*13)]
   h=b.gt.mean();p=b.pa.mean();e=b.ekf.mean()
   if i==0:p0=p
   z=(p-p0)/(9800*b.spec.mean());v.append([h,p,z,e,z-h,e-h]);rows.append([stem,len(b),*v[-1]])
  h,p,z,e,ez,ee=np.array(v).T;grad,off=np.polyfit(h,p,1);fits.append([stem,grad,off,rms(ez),rms(ee)])
  ax[0].plot(h,(p-p0)/1000,'o-',label=f'{label} · {grad:.2f} Pa/m')
  ax[1].plot(h,100*ez,'o-',label='Áp suất '+label);ax[1].plot(h,100*ee,'s--',label='EKF '+label)
 ax[0].set_ylabel('ΔP (kPa)');ax[1].set_ylabel('Sai số (cm)')
 save(f,D(5)/'pressure','Bàn thử JSON • trung bình 4 s cuối mỗi bậc','Độ sâu chuẩn (m)')
 write(D(5)/'pressure.csv','version n gt_m pa inferred_m ekf_m err_baro_m err_ekf_m',rows)
 write(D(5)/'gradient.csv','version Pa_per_m intercept_Pa baro_RMSE_m ekf_RMSE_m',fits)
def control():
 a=read(D(7)/'stock01/raw.csv');b=a[np.isin(a.phase,['tilt','release','turn','yaw_release'])]
 f,ax=fig(2)
 for key in ['roll','pitch','yaw']:ax[0].plot(b.t,b[key],label=key)
 ax[0].set_ylabel('Góc FLU (°)');ax[1].plot(b.t,forces(b));ax[1].set_ylabel('Lệnh T1–T8 (N)')
 save(f,D(4)/'stabilize','Stabilize • nhả cần và hãm yaw, nước tĩnh')
 rows=[]
 for k in ['roll','pitch','yaw']:
  c=a[a.phase==('yaw_release' if k=='yaw' else 'release')]
  y=c[k];ref=np.mean(y[-50:]) if k=='yaw' else 0
  rows.append([k,y[0],ref,settle(c.t,y-ref,3 if k=='yaw' else 1),np.mean(y[-100:])-ref,max(0,np.max((ref-y)*np.sign(y[0]-ref)))])
 write(D(4)/'angles.csv','axis start_deg reference_deg settling_s bias_deg overshoot_deg',rows)
 write(D(3)/'manual.csv','phase delta_u delta_v delta_w delta_p delta_q delta_r max_abs_N',[[b.phase[0],*[b[k][-1]-b[k][0] for k in 'uvwpqr'],np.nanmax(abs(forces(b)))] for b in phases(a) if b.phase[0].startswith('manual_')])
 if not (D(7)/'depth02/complete.txt').exists():return
 a=read(D(7)/'depth02/raw.csv');f,ax=fig(2);rows=[]
 for b in phases(a):
  if not b.phase[0].startswith('depth'):continue
  h=float(b.phase[0][5:]);e=-b.z-h;end=b.t>b.t[-1]-3
  rows.append([h,b.t[0],rms(e),rms(b.d+b.z),e[end].mean(),settle(b.t,e,.05),max(0,np.max(e*np.sign(h+b.z[0])))])
  ax[0].plot(b.t,b.t*0+h,'k--',lw=1)
 b=a[a.t>=rows[0][1]]
 ax[0].plot(b.t,-b.z,label='GT');ax[0].plot(b.t,b.d,label='EKF3');ax[0].set_ylabel('Độ sâu (m)');ax[0].invert_yaxis()
 ax[1].plot(b.t,forces(b)[:,4:].mean(axis=1),label='Trung bình T5–T8');ax[1].set_ylabel('Lực đặt (N)')
 save(f,D(5)/'depth','Depth Hold • đích nét đứt, ngoại lực cuối lượt')
 write(D(5)/'steps.csv','target_m t0 RMSE_tracking_m RMSE_est_m bias_last3_m settling_s overshoot_m',rows)
def holds():
 if not (D(7)/'flows01/complete.txt').exists():return
 a=read(D(7)/'flows01/raw.csv')
 rows=[];f,ax=fig(2)
 for b in phases(a):
  if not b.phase[0].startswith(('hold_','drift_')):continue
  b=b[b.t<b.t[0]+8];x=b.x-b.x[0];y=b.y-b.y[0];r=np.hypot(x,y);F=forces(b)
  rows.append([b.phase[0],rms(r),r.max(),rms(b.z+1.5),rms(b.yaw-b.yaw[0]),np.mean(abs(F).sum(1)),np.mean((F>=51.47)|(F<=-40.2))])
  ax[0].plot(x,y,label=b.phase[0]);ax[1].plot(b.t-b.t[0],r)
 ax[0].set_xlabel('ΔE (m)');ax[0].set_ylabel('ΔN (m)');ax[1].set_ylabel('Dịch chuyển (m)')
 save(f,D(7)/'flows','Position Hold và Depth Hold • dòng về Đông, cửa sổ 8 s','Thời gian trong pha (s)')
 write(D(7)/'flows.csv','phase rms_xy_m max_xy_m rms_h_m rms_yaw_deg mean_sum_N sat_fraction',rows)
 b=a[(a.t>32)&(a.phase!='disarm')];f,ax=fig(2)
 ax[0].plot(b.t,b.x-b.x[0],label='GT Đông');ax[0].plot(b.t,b.e-b.e[0],label='EKF Đông');ax[0].set_ylabel('ΔE (m)')
 ax[1].step(b.t,b.beams,label='Tia khóa');ax[1].step(b.t,(b['flags'].astype(int)&8)>0,label='Cờ vị trí tương đối');ax[1].set_ylabel('Tia / cờ')
 save(f,D(6)/'lock','DVL và EKF3 • thay đổi dòng rồi hạ đáy')
 # Align latest received measurements to sample times rather than repeated 50 Hz rows.
 xyz=np.c_[a.x,a.y,a.z];vel=np.gradient(xyz,a.t,axis=0)
 rot=Rotation.from_euler('xyz',np.c_[a.roll,a.pitch,a.yaw],degrees=True)
 sensor=xyz+rot.apply([0,0,-.16])
 sv=np.gradient(sensor,a.t,axis=0)
 def interp(t,y):return np.stack([np.interp(t,a.t,c) for c in y.T],axis=1)
 offset=np.nanmedian(b.t-b.boot)
 data=[]
 for name in ['hold','drift','lost','recover']:
  c=b[np.char.startswith(b.phase,name)]
  if not len(c):continue
  _,idx=np.unique(c.dvl_t,return_index=True);d=c[idx];tr=interp(d.dvl_t,sv);rr=Rotation.from_euler('xyz',interp(d.dvl_t,np.c_[a.roll,a.pitch,a.yaw]),degrees=True)
  err=np.c_[d.dx,d.dy,d.dz]-rr.inv().apply(tr);ok=np.isfinite(err).all(1)
  _,idx=np.unique(c.boot,return_index=True);e=c[idx];t=e.boot+offset
  ev=np.c_[e.ve,e.vn,-e.vd]-interp(t,vel);ep=np.c_[e.e,e.n,-e.d]-interp(t,xyz)-[b.e[0]-b.x[0],b.n[0]-b.y[0],-b.d[0]-b.z[0]]
  data.append([name,len(d),sum(ok),np.median(d.t-d.dvl_t)*1000,rms(np.linalg.norm(err[ok],axis=1)) if sum(ok)>2 else np.nan,rms(np.linalg.norm(ev,axis=1)),rms(np.linalg.norm(ep,axis=1)),np.linalg.norm(ep[-1,:2]-ep[0,:2])])
 write(D(6)/'dvl.csv','phase n valid median_ms rms_dvl_mps rms_ekf_mps rms_pos_m drift_xy_m',data)
if __name__=='__main__':
 pressure();control();holds();hydro()
