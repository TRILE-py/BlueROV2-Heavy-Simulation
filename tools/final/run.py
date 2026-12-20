"""One isolated Gazebo/JSON SITL trial. Run from root after sourcing env.bash."""
import os,sys,math,time,csv,json,hashlib,signal,tempfile,shutil,subprocess as sp
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TwistWithCovarianceStamped
from sensor_msgs.msg import Range,Image,LaserScan
from diagnostic_msgs.msg import DiagnosticArray
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter
from pymavlink import mavutil as mv
from scipy.spatial.transform import Rotation
root=Path.cwd()
case,trial=sys.argv[1:3]
custom=case in ['custom','contact','bridge','gap']
firm='custom' if custom else 'fresh'
folder='bluerov_custommode' if custom else 'stock_fresh'
area='10_sonar_camera' if case in ('bridge','gap') else '08_custom_mode' if custom or case=='wall' else '07_position_hold'
out=root/'docs/final_results'/area/trial
out.mkdir()
ws=Path(tempfile.mkdtemp());(ws/'external').mkdir()
for name in ['ardupilot',folder,'.sitl-python','.gazebo-deps']:
 (ws/'external'/name).symlink_to(root/'external'/name)
part=os.environ['GZ_PARTITION']
assert part.startswith('rovfinal_') and os.environ['ROS_LOCALHOST_ONLY']=='1'
world='bridge' if case in ('bridge','gap') else 'underwater'
wall=case in ['custom','contact','wall']
cmd=['ros2','launch','rov2_gazebo','rov2_ardusub.launch.py','workspace:='+str(ws),'firmware:='+firm,'partition:='+part,'ros_domain_id:='+os.environ['ROS_DOMAIN_ID'],'world:='+world,'gui:=false','camera:=false','dvl:=true','current:=true','ping_address:=127.0.0.1']
if wall or custom:cmd+=['ping:=true']
if wall:cmd+=['ping_test_wall:=true']
if case=='bridge':cmd.remove('camera:=false');cmd+=['camera:=true','camera_profile:=480p','lights:=true','turbidity:=true','ping360:=true']
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
files=[Path(__file__).resolve(),root/'external'/folder/'build/sitl/bin/ardusub',root/'external/ardupilot/Tools/autotest/default_params/sub-6dof.parm']
files += [p for p in (root/'install_humble/rov2_gazebo').rglob('*') if p.is_file() and p.suffix in ['.sdf','.py','.so','.json','.parm','.yaml','.xml','']]
meta=dict(args=sys.argv,cmd=cmd,ws=str(ws),git=sp.check_output(['git','-C','external/'+folder,'rev-parse','HEAD'],text=True).strip(),sha={str(p.relative_to(root)):sha(p) for p in files})
(out/'manifest.json').write_text(json.dumps(meta,indent=2))
rclpy.init();node=rclpy.create_node('final_observer')
m=mv.mavlink_connection('udpin:127.0.0.1:14679',source_system=255)
log=open(out/'events.txt','x',buffering=1)
csvfile=open(out/'raw.csv','x',buffering=1)
fields='phase t wall x y z roll pitch yaw u v w p q r boot n e d vn ve vd pressure mode arm flags ping ping_t dvl_t dx dy dz beams PHDS_Raw PHDS_KF PHDS_EKF range rx ry rz yaw_cmd pitch_cmd roll_cmd current heading'.split()+['pwm'+str(i) for i in range(1,9)]
writer=csv.DictWriter(csvfile,fields,restval='nan');writer.writeheader()
v=dict(phase='init',t=0,current=0,heading=90)
params={};t0=time.monotonic();hb=pilot=-99;latest=0
def stamp(a):return a.header.stamp.sec+a.header.stamp.nanosec*1e-9
def odom(a):
 b=a.pose.pose;pos=b.position;q=b.orientation;u=a.twist.twist
 r,h,y=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_euler('xyz',degrees=True)
 v.update(t=stamp(a),wall=time.monotonic()-t0,x=pos.x,y=pos.y,z=pos.z,roll=r,pitch=h,yaw=y,u=u.linear.x,v=u.linear.y,w=u.linear.z,p=u.angular.x,q=u.angular.y,r=u.angular.z)
 writer.writerow(v)
def dvl(a):
 b=a.twist.twist.linear
 v.update(dx=b.x,dy=b.y,dz=b.z,dvl_t=stamp(a))
def lock(a):
 if a.status:v.update(beams=a.status[0].values[0].value)
def capture(a):
 if not hasattr(capture,'last') or stamp(a)-capture.last>=3:
  from PIL import Image as PI
  PI.frombytes('RGB',(a.width,a.height),bytes(a.data)).save(out/f"frame_{v['phase']}_{stamp(a):.2f}.png")
  capture.last=stamp(a)
node.create_subscription(Odometry,'/odom',odom,qos)
node.create_subscription(TwistWithCovarianceStamped,'/rov2/dvl/velocity',dvl,qos)
node.create_subscription(DiagnosticArray,'/rov2/dvl/status',lock,qos)
node.create_subscription(Range,'/rov2/altimeter/range',lambda a:v.update(ping=a.range,ping_t=stamp(a)),qos)
if case=='bridge':
 node.create_subscription(Image,'/rov2/camera/image_raw',capture,qos)
 node.create_subscription(LaserScan,'/rov2/ping360/scan',lambda a: print('scan',stamp(a),len(a.ranges),min(a.ranges),file=log),qos)
service=node.create_client(SetParameters,'/rov2_ocean_current/set_parameters')
launch=sp.Popen(cmd,stdout=open(out/'launch.log','x'),stderr=sp.STDOUT,start_new_session=True)
def command(k,*args):m.mav.command_long_send(1,1,k,0,*args,*([0]*(7-len(args))))
def stage(name,sec,x=0,y=0,z=500,yaw=0,pitch=0,roll=0,send=True,gcs=True):
 global hb,pilot
 start=v['t'];deadline=time.monotonic()+max(85,sec*16) if case=="bridge" else time.monotonic()+max(35,sec*8)
 v.update(phase=name,rx=x,ry=y,rz=z,yaw_cmd=yaw,pitch_cmd=pitch,roll_cmd=roll)
 while v['t']<start+sec:
  now=time.monotonic()
  if now>deadline or launch.poll()!=None:raise RuntimeError('stalled '+name)
  if m.target_system and gcs and now-hb>.45:
   m.mav.heartbeat_send(6,8,0,0,0);hb=now
  if m.target_system and send and now-pilot>.04:
   m.mav.manual_control_send(1,x,y,z,yaw,(1<<14) if name=="light_up" else 0,0,3,pitch,roll);pilot=now
  if name.startswith('depth') and v['t'] < start+sec-2 and now-getattr(stage,'set_sent',-100)>.1:
   m.mav.set_position_target_global_int_send(0,1,1,6,0xffb,0,0,-float(name[5:]),0,0,0,0,0,0,0,0)
   stage.set_sent=now
  rclpy.spin_once(node,timeout_sec=.003)
  for _ in range(70):
   a=m.recv_match(blocking=False)
   if not a:break
   if a.get_srcComponent()!=1:continue
   k=a.get_type()
   if k=='HEARTBEAT':
    if a.type!=12:raise RuntimeError('not submarine')
    v.update(mode=a.custom_mode,arm=int(bool(a.base_mode&128)))
   elif k=='PARAM_VALUE':params[a.param_id]=a.param_value
   elif k=='EKF_STATUS_REPORT':v.update(flags=a.flags)
   elif k=='LOCAL_POSITION_NED':v.update(boot=a.time_boot_ms*.001,n=a.x,e=a.y,d=a.z,vn=a.vx,ve=a.vy,vd=a.vz)
   elif k=='SCALED_PRESSURE':v.update(pressure=a.press_abs*100)
   elif k=='SERVO_OUTPUT_RAW' and a.port==0:v.update({'pwm'+str(i):getattr(a,'servo%d_raw'%i) for i in range(1,9)})
   elif k=='NAMED_VALUE_INT' and a.name in fields:v[a.name]=a.value/100
   elif k=='RANGEFINDER':v.update(range=a.distance)
   if case=='bridge' and k=='SERVO_OUTPUT_RAW':print('lamp',v['t'],a.servo9_raw,file=log)
   if k in ['COMMAND_ACK' ,'STATUSTEXT','NAMED_VALUE_INT','PARAM_VALUE']:print(v['t'],a,file=log)
 print(name,*(round(float(v.get(k,math.nan)),3) for k in 't mode arm x y z d flags beams ping PHDS_Raw'.split()),flush=True)
def mode(n):
 command(176,1,n);stage('mode'+str(n),1.6)
 if v.get('mode')!=n:raise RuntimeError('mode rejected '+str(n))
def depth(d,sec=8):
 m.mav.set_position_target_global_int_send(0,1,1,6,0xffb,0,0,-float(d),0,0,0,0,0,0,0,0)
 stage('depth'+str(d),sec)
def current(speed,heading=90.):
 req=SetParameters.Request()
 req.parameters=[Parameter(k,value=a).to_parameter_msg() for k,a in [('speed',float(speed)),('heading',float(heading)),('enabled',True)]]
 f=service.call_async(req);stage('current_switch',.5)
 assert f.done() and all(a.successful for a in f.result().results)
 v.update(current=speed,heading=heading)
def pose(model,x,y,z):
 result=sp.run(['gz','service','-s','/world/'+world+'/set_pose','--reqtype','gz.msgs.Pose','--reptype','gz.msgs.Boolean','--timeout','2000','--req',f'name: "{model}", position: {{x:{x},y:{y},z:{z}}}, orientation: {{w:1}}'],text=True,capture_output=True,timeout=4)
 assert 'data: true' in result.stdout,result
def param(k,val):
 m.mav.param_set_send(1,1,k.encode(),val,9);stage('param_'+k,.6)
 assert abs(params[k]-val)<.001
try:
 stage('startup',5)
 assert m.target_system==1 and (ws/'external/sitl-run'/('custom-gazebo-dvl' if custom else 'fresh-gazebo-dvl')).exists()
 m.mav.param_request_list_send(1,1)
 for mid in [32,29,36,193,173,252]:command(511,mid,50000)
 stage('warmup',14)
 (out/'params.json').write_text(json.dumps(params,sort_keys=True,indent=1))
 for key,value in dict(GPS1_TYPE=0,GPS2_TYPE=0,SIM_GPS1_ENABLE=0,SIM_GPS2_ENABLE=0,EK3_SRC1_VELXY=6,FRAME_CONFIG=2).items():assert params.get(key)==value,key
 assert v.get('beams')=='4' and 'fusing odometry' in (out/'events.txt').read_text()
 if custom:
  assert params['RNGFND1_TYPE']==10 and params['RNGFND1_ORIENT']==0 and params['PHDS_DIST_MIN']==1
  if len(sys.argv)>3:param('PHDS_USE_EKF',int(sys.argv[3]))
 mode(19);command(400,1);stage('arm',2)
 assert v['arm']==1
 stage('dive',1.5,z=320);mode(2);depth(1.5,7)
 if case=='depth':
  for d in [1,2,3,2]:depth(d,9)
  def wrench(clear):
   topic='/world/underwater/wrench/'+('clear' if clear else 'persistent')
   message='name: "bluerov2_heavy", type: MODEL'
   if not clear:message='entity: {'+message+'}, wrench: {force: {z: 8}}'
   sp.run(['gz','topic','-t',topic,'-m','gz.msgs.Entity' if clear else 'gz.msgs.EntityWrench','-p',message],check=True,timeout=3)
  wrench(False);stage('force',1.5);wrench(True);stage('recovery',6)
 elif case=='gap':
  mode(22);stage('lateral',4,y=-450);stage('stabilize',2)
  stage('opening',15,x=700);stage('neutral',3);mode(2)
 elif case=='safety':
  import re
  pid=int(re.search(r'\[ardusub-\d+\]: process started with pid \[(\d+)\]',(out/'launch.log').read_text())[1])
  assert os.getpgid(pid)==launch.pid and Path(f'/proc/{pid}/exe').resolve()==files[1].resolve()
  observers=[]
  try:
   for n in (1,5):
    observers.append(sp.Popen(['gz','topic','-e','-t',f'/model/bluerov2_heavy/joint/thruster{n}_joint/cmd_thrust'],stdout=open(out/f'T{n}.txt','x')))
   stage('drive',2,x=450)
   os.kill(pid,signal.SIGSTOP)
   try:stage('offline',2,send=False,gcs=False)
   finally:os.kill(pid,signal.SIGCONT)
   stage('resumed',3)
  finally:
   for child in observers:
    child.terminate();child.wait()
  stage('link_loss',8,send=False,gcs=False)
 elif case=='controls':
  mode(19)
  for axis,value in [('x',300),('y',300),('z',420),('yaw',220),('roll',140),('pitch',140)]:
   stage('manual_'+axis,.36,**{axis:value});stage('neutral',.4)
  mode(0);stage('level',3);stage('tilt',2,roll=360,pitch=280);stage('release',5)
  stage('turn',1,yaw=300);stage('yaw_release',4)
  mode(2)
  for d in [1,2,3,2]:depth(d,9)
  stage('pilot_loss',5,send=False)
 elif case=='holds':
  for speed in [0,.05,.1,.2,.3]:
   mode(16);current(speed);stage('hold_'+str(speed),12)
   if speed in [0,.1,.3]:
    mode(2);stage('drift_'+str(speed),8)
   current(0);stage('settle',4)
  mode(16);pose('sea_bottom',0,0,-70);stage('lost',10);pose('sea_bottom',0,0,-10);stage('recover',8)
  stage('gcs_loss',7,gcs=False)
 elif case=='bridge':
  import socket,struct
  with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
   sock.settimeout(.2)
   for port,mid in [(9090,1300),(9092,2300)]:
    packet=struct.pack('<2sHHBBH',b'BR',2,6,255,0,mid)
    sock.sendto(packet+struct.pack('<H',sum(packet)&65535),('127.0.0.1',port))
    try:
     response=sock.recv(4096)
     print('PingProtocol',port,struct.unpack_from('<2sHHBB',response),sum(response[:-2])%65536==int.from_bytes(response[-2:],'little'),file=log)
     (out/('udp%d.hex'%port)).write_text(response.hex())
    except socket.timeout:print('no response',port,file=log)
  mode(22);stage('pier',12,x=450);stage('release',4)
  srv=node.create_client(SetParameters,'/rov2_turbidity/set_parameters')
  for ntu in [0,100]:
   req=SetParameters.Request();req.parameters=[Parameter('ntu',value=ntu).to_parameter_msg()]
   pending=srv.call_async(req);stage('ntu'+str(ntu),4)
   print('ntu',ntu,pending.result() if pending.done() else 'pending',file=log)
  for _ in range(5):
   stage('light_up',.25);stage('pause',.3)
  stage('lit',4);mode(2)
 else:
  wall_x={'near02':2.4,'near15':1.9}.get(trial,3.4)
  pose('ping_test_wall',wall_x,0,-3)
  if case=='contact':param('PHDS_ACTION',1)
  mode(22 if custom else 16)
  stage('far_release',2)
  if len(sys.argv)>4:current(float(sys.argv[4]),float(sys.argv[5]))
  stage('approach',float(sys.argv[6]) if len(sys.argv)>6 else 12,x=int(sys.argv[7]) if len(sys.argv)>7 else 450)
  stage('release',3);stage('reverse',2,x=-350);stage('brake',3)
  if case=='custom':
   pose('ping_test_wall',40,0,-3);stage('lost_ping',2,x=300)
   pose('ping_test_wall',wall_x,0,-3);stage('recover_ping',3)
   if trial=='near15':
    pose('ping_test_wall',1.65,0,-3);stage('intrusion',5)
    pose('sea_bottom',0,0,-70);stage('lost_dvl',10)
    pose('sea_bottom',0,0,-10);stage('recover_dvl',8)
    stage('rotate',2,yaw=500);stage('offaxis',3)
  mode(2)
 command(400,0);stage('disarm',2);assert v['arm']==0
 (out/'complete.txt').write_text('Disarmed. Inspect individual phases before interpreting results.\n')
finally:
 try:
  if m.target_system:command(400,0)
 finally:
  if launch.poll() is None:
   os.killpg(launch.pid,signal.SIGINT)
   try:launch.wait(15)
   except sp.TimeoutExpired:os.killpg(launch.pid,signal.SIGKILL);launch.wait()
  csvfile.close();log.close();m.close();node.destroy_node();rclpy.shutdown()
