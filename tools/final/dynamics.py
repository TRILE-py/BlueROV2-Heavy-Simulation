"""Use the existing direct bridge test fixture with a temporary world."""
import sys,os,csv,subprocess as sp,tempfile,hashlib
from pathlib import Path
import xml.etree.ElementTree as ET
import rclpy
from scipy.spatial.transform import Rotation
base=Path('src/rov2_gazebo').resolve()
sys.path.insert(0,str(base/'test'))
from check_thrusters import ThrusterTest,MOTIONS
out=Path('docs/final_results/02_dynamics')/sys.argv[1];out.mkdir()
class Trial(ThrusterTest):
 def __init__(self,added):
  self.name='nominal' if added else 'no_added'
  self.phase='float';self.forces=[0.]*8
  self.f=open(out/(self.name+'.csv'),'x',buffering=1)
  self.rows=csv.writer(self.f);self.rows.writerow('phase,t,x,y,z,roll,pitch,yaw,u,v,w,p,q,r,T1,T2,T3,T4,T5,T6,T7,T8'.split(','))
  super().__init__()
  self.environment=dict(os.environ,GZ_PARTITION='direct_'+self.name+str(os.getpid()),ROS_LOG_DIR=str(self.logs))
  tree=ET.parse(base/'worlds/underwater.sdf');world=tree.find('world');inc=world.find('include')
  model=ET.parse(base/'models/bluerov2_heavy/model.sdf').find('model')
  model.insert(0,inc.find('pose'));world.remove(inc);world.append(model)
  if not added:
   inertia=model.find('link/inertial');inertia.remove(inertia.find('fluid_added_mass'))
  path=(out/(self.name+'.sdf')).resolve();tree.write(path)
  launcher=self.logs/'experiment.launch.py'
  launcher.write_text("from runpy import run_path\ndef generate_launch_description():\n    return run_path("+repr(str(base/'launch/rov2_sim.launch.py'))+")['gazebo_launch'](world="+repr(str(path))+")\n")
  self.launch=sp.Popen(['ros2','launch',str(launcher),'gui:=false'],env=self.environment,stdout=open(out/(self.name+'.log'),'x'),stderr=sp.STDOUT,start_new_session=True)
 def on_odom(self,msg):
  super().on_odom(msg)
  a=msg.pose.pose.position;q=msg.pose.pose.orientation
  angles=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_euler('xyz',degrees=True)
  self.rows.writerow([self.phase,self.sim_time,a.x,a.y,a.z,*angles,*self.velocity,*self.forces])
 def send(self,forces):
  self.forces=forces;super().send(forces)
 def collect(self,added):
  self.wait_for(lambda:self.odom is not None and len(self.joints)==8 and all(p.get_subscription_count() for p in self.publishers),timeout=20)
  self.wait_for(lambda:self.sim_time>2)
  for name,axis,pattern in MOTIONS:
   if not added and axis:continue
   self.phase=name
   force=20/(8**.5) if axis==0 else 5
   self.pulse([force*x for x in pattern],1.0 if axis==0 else .26)
   self.phase=name+'_free';end=self.sim_time+(4 if axis in (0,3,4) else 1)
   self.wait_for(lambda:self.sim_time>=end)
  if added:
   for i in range(8):
    for f in (8,-8):
     self.phase='T%d_%d'%(i+1,f);a,b=self.pulse([f if i==j else 0 for j in range(8)],.26)
     print(self.phase,*a,b['thruster%d_joint'%(i+1)],flush=True)
rclpy.init()
for added in (False,True):
 t=Trial(added)
 try:t.collect(added)
 finally:t.stop_simulator();t.node.destroy_node();t.f.close()
rclpy.shutdown()
