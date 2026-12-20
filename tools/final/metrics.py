"""Run after archive.py, evaluate.py and distance.py from the project root."""
from evaluate import *
a=read(D(2)/'comparison/nominal.csv');out=[]
for c in phases(a):
 name=c.phase[0]
 if name!='float' and not name.endswith('_free'):continue
 out.append([name,c.t[-1]-c.t[0],c.z[0],c.z[-1],c.roll[0],c.roll[-1],c.pitch[0],c.pitch[-1],c.u[0],c.u[-1]])
write(D(2)/'free.csv','phase duration z0 z1 roll0 roll1 pitch0 pitch1 u0 u1',out)
a=read(D(7)/'depth02/raw.csv');rows=[]
for c in phases(a):
 if c.phase[0] not in ('force','recovery'):continue
 rows.append([c.phase[0],c.t[0],c.t[-1],min(-c.z),max(-c.z),-c.z[-1],rms(c.z+2),rms(c.z+c.d)])
write(D(5)/'disturbance.csv','phase start end min_h max_h end_h rms_gt rms_est',rows)
a=read(D(7)/'flows01/raw.csv')
rows=[]
for c in phases(a):
 if c.phase[0] not in ('lost','recover','gcs_loss'):continue
 rows.append([c.phase[0],c.t[0],c.t[-1],c.mode[-1],c.arm[-1],c.beams[-1],c['flags'][-1],np.hypot(c.x[-1]-c.x[0],c.y[-1]-c.y[0])])
write(D(6)/'faults.csv','phase start end mode arm beams flags shift_xy_m',rows)
data=[];summary=[];changes=[]
for marker in sorted(R.glob('*/*/complete.txt')):
 p=marker.parent;manifest=json.loads((p/'manifest.json').read_text());args=manifest['args'][1:]
 params=json.loads((p/'params.json').read_text())
 files=[Path('tools/final/run.py'),*D(12).glob('run_*.py')]
 runner=next(i for i in files if hashlib.sha256(i.read_bytes()).hexdigest()==manifest['sha']['tools/final/run.py'])
 a=read(p/'raw.csv');assert a.arm[-1]==0 and np.all(np.diff(a.t)>0)
 actual={}
 for l in (p/'events.txt').read_text().splitlines():
  m=re.search(r'param_id : (PHDS_\w+), param_value : ([^,]+)',l)
  if m:actual[m[1]]=float(m[2])
 summary.append([p.name,manifest['git'][:10],runner.name,' '.join(args),actual.get('PHDS_USE_EKF',''),actual.get('PHDS_ACTION',''),a.t[-1],a.wall[-1],a.t[-1]/a.wall[-1],len(a),np.max(np.diff(a.t)),a.arm[-1]])
 for c in phases(a):
  changes.append([p.name,c.phase[0],c.t[0],c.t[-1],c.mode[-1],c.arm[-1],c['flags'][-1],c.beams[-1],c.x[-1],c.y[-1],-c.z[-1],c.ping[-1],c.current[-1],c.heading[-1]])
 if not (p/'PHDS.csv').exists() or not (p/'aligned.csv').exists():continue
 b=read(p/'PHDS.csv');assert np.all(b.Sel==int(args[2]))
 c=a[np.isin(a.phase,['approach','release'])];ts=b.TimeUS*1e-6
 ok=(ts>=c.t[0])&(ts<=c.t[-1])&(b.RawOk>0)&(b.FiltOk>0)
 r=Rotation.from_euler('xyz',np.c_[c.roll,c.pitch,c.yaw],degrees=True)
 d={'near02':2.25,'near15':1.75}.get(p.name,3.25)-c.x-r.apply([.25,0,-.015])[:,0]
 gt=np.interp(ts[ok],c.t,d)
 if len(gt):
  data.append([p.name,len(gt),int(b.Sel[0]),*[rms(b[k][ok]-gt) for k in ['Raw','KF','EKF']],np.max(b.Cont)])
 if p.name=='contact01':
  f,y=fig(2);y[0].plot(a.t,3-a.x,label='GT ≈ 3 − x');y[0].set_ylabel('Khoảng cách (m)')
  y[1].step(ts,b.Cont,label='PHDS Cont');y[1].plot(a.t,a.rx/1000,label='Cần x / 1000');y[1].set_ylabel('Cờ và tỷ lệ')
  y[1].set_xlim(c.t[0]-1,a.t[-1]);y[0].set_xlim(c.t[0]-1,a.t[-1])
  save(f,D(8)/'contact','Contact • trạng thái từ DataFlash, chỉ thử mô phỏng')
write(D(9)/'dataflash.csv','trial n selected raw_RMSE_m kf_RMSE_m fused_RMSE_m contact_max',data)
write(D(14)/'runs.csv','trial commit runner arguments use_ekf action sim_s wall_s ratio n max_gap_s armed_end',summary)
write(D(14)/'phases.csv','trial phase start_s end_s mode_end arm_end flags_end beams_end x_end y_end depth_end ping_end speed heading',changes)
