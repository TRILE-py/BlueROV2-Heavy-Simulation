"""Offline boundary checks. No network, no ROS graph, no hardware."""
import sys,time,csv,math
from pathlib import Path
from types import SimpleNamespace as NS
sys.path.insert(0,'src/rov2_gazebo/scripts')
from dvl_mavlink import DvlMavlink
from unittest.mock import Mock
p=Path('docs/final_results')
with (p/'08_custom_mode/raw01/raw.csv').open() as f:
 a=next(r for r in csv.DictReader(f) if r['phase']=='approach' and float(r['beams'])==4)
m=Mock();v=NS(link=NS(mav=m),previous=None,last_ping=None,last_heartbeat=time.monotonic())
def timestamp(t):
 t=round(t*1e6);return NS(sec=t//10**6,nanosec=(t%10**6)*1000)
def now(t):v.get_clock=lambda:NS(now=lambda:NS(nanoseconds=round(t*1e9)))
t=float(a['ping_t']);now(t+.04)
r=NS(header=NS(stamp=timestamp(t),frame_id='rov2_ping_link'),range=float(a['ping']),min_range=.3,max_range=8.,field_of_view=.1)
DvlMavlink.ping(v,r);assert m.distance_sensor_send.call_count==1 and m.distance_sensor_send.call_args.args[3]==round(r.range*100)
DvlMavlink.ping(v,r);assert m.distance_sensor_send.call_count==1
r.header.stamp=timestamp(t+.1);now(t+.12)
for bad in [0.,-.5,math.nan,math.inf,-math.inf,8.01]:
 r.range=bad;DvlMavlink.ping(v,r)
r.range=float(a['ping']);now(t+.41);DvlMavlink.ping(v,r)
assert m.distance_sensor_send.call_count==1
print('PASS Ping conversion, duplicate, zero, negative, NaN, ±inf, high and stale rejection')
t=float(a['dvl_t']);x,y,z=map(float,(a['dx'],a['dy'],a['dz']))
cov=[0.]*36
for i in [0,7,14]:cov[i]=.25
r=NS(header=NS(stamp=timestamp(t)),twist=NS(twist=NS(linear=NS(x=x,y=y,z=z)),covariance=cov))
def feed(dt,age=.04):
 now(t+dt+age);r.header.stamp=timestamp(t+dt);DvlMavlink.forward(v,r)
feed(0);feed(.1)
args=m.vision_position_delta_send.call_args.args
assert args[1]==100000 and args[3]==(x*.1,-y*.1,-z*.1) and args[4]==50.
feed(.1);feed(.2,.31);feed(.3);cov[0]=-1;feed(.4)
assert m.vision_position_delta_send.call_count==1
print('PASS DVL FLU to FRD, dt, quality at sigma=0.5, duplicate, stale and negative covariance rejection')
