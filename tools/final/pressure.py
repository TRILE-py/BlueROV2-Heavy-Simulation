"""Static JSON sensor bench. No arm or actuator inputs. Run after env.bash."""
from pathlib import Path
import subprocess as sp, sys, socket, json, time, csv, tempfile, hashlib
from pymavlink import mavutil as mv
root=Path.cwd()
version=sys.argv[1]
firm=root/'external'/version/'build/sitl/bin/ardusub'
out=root/'docs/final_results/05_depth_hold'/sys.argv[2]
out.mkdir()
params=[root/'external/ardupilot/Tools/autotest/default_params/sub-6dof.parm',root/'src/rov2_gazebo/config/ardusub_gazebo.parm']
if version!='ardupilot':params.append(root/'src/rov2_gazebo/config/freshwater.parm')
m=mv.mavlink_connection('udpin:127.0.0.1:14786',source_system=255)
s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);s.bind(('127.0.0.1',9186));s.settimeout(6)
cmd=[str(firm),'--model','JSON:127.0.0.1','--home','-35.363262,149.165237,0,90','--defaults',','.join(map(str,params)),'--instance','41','--sim-port-out','9186','--serial0','udpclient:127.0.0.1:14786','--serial1','none','--serial2','none','--speedup','5']
(out/'manifest.json').write_text(json.dumps(dict(cmd=cmd,sha={str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [firm,*params,Path(__file__).resolve()]}),indent=2))
p=sp.Popen(cmd,cwd=tempfile.mkdtemp(),stdout=open(out/'run.log','w'),stderr=sp.STDOUT)
try:
 with open(out/'samples.csv','x') as f,open(out/'messages.txt','x') as log:
  w=csv.writer(f);w.writerow(['t','target','gt','pa','ekf','flags','baro_alt','spec'])
  vals={};h=0.;last=0
  for i in range(400*112):
   data,addr=s.recvfrom(256);t=i/400;target=[0,.5,1,2,3][min(4,max(0,int((t-47)//13)))]
   vel=min(.24,max(0,(target-h)*2));h+=vel/400
   if abs(target-h)<1e-4:h=float(target);vel=0.
   state=dict(timestamp=t,imu=dict(gyro=[0,0,0],accel_body=[0,0,-9.80665]),position=[0,0,h],quaternion=[1,0,0,0],velocity=[0,0,vel],no_time_sync=True)
   s.sendto(('\n'+json.dumps(state)+'\n').encode(),addr)
   if i%400==0 and m.target_system:
    m.mav.heartbeat_send(6,8,0,0,0)
    for k in [29,32,193,74]:m.mav.command_long_send(1,1,511,0,k,50000,0,0,0,0,0)
    m.mav.param_request_read_send(1,1,b'BARO_SPEC_GRAV',-1)
   while (a:=m.recv_match(blocking=False)) is not None:
    k=a.get_type()
    if k in ['STATUSTEXT','PARAM_VALUE']:print(t,a,file=log)
    if k=='PARAM_VALUE' and a.param_id=='BARO_SPEC_GRAV':vals['spec']=a.param_value
    if k=='LOCAL_POSITION_NED':vals['ekf']=a.z
    if k=='VFR_HUD':vals['baro_alt']=a.alt
    if k=='EKF_STATUS_REPORT':vals['flags']=a.flags
    if k=='SCALED_PRESSURE':w.writerow([t,target,h,a.press_abs*100,*[vals.get(x,'nan') for x in ['ekf','flags','baro_alt','spec']]])
finally:
 p.send_signal(2)
 try:p.wait(4)
 except sp.TimeoutExpired:p.kill();p.wait()
