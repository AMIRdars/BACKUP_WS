"""Independent, read-only finger F/T recorder including source header stamps."""
import argparse,csv,signal,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import WrenchStamped
from rosgraph_msgs.msg import Clock
p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args()
rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
n=Node('revalidation_finger_observer',enable_rosout=False);alive=[True];sim=[None]
for s in (signal.SIGINT,signal.SIGTERM):signal.signal(s,lambda *_:alive.__setitem__(0,False))
clock=n.create_subscription(Clock,'/clock',lambda m:sim.__setitem__(0,m.clock.sec+m.clock.nanosec*1e-9),qos_profile_sensor_data)
with a.output.open('w',newline='') as f:
 w=csv.writer(f);w.writerow(['robot','side','source_stamp_s','receipt_sim_s','receipt_monotonic_s','frame','fx_N','fy_N','fz_N','tx_Nm','ty_Nm','tz_Nm'])
 def cb(robot,side,m):
  v=m.wrench
  w.writerow([robot,side,m.header.stamp.sec+m.header.stamp.nanosec*1e-9,sim[0],time.monotonic(),m.header.frame_id,v.force.x,v.force.y,v.force.z,v.torque.x,v.torque.y,v.torque.z])
 subs=[n.create_subscription(WrenchStamped,f'/{robot}/finger_{side}_wrench',lambda m,r=robot,s=side:cb(r,s,m),qos_profile_sensor_data) for robot in ('leader','follower') for side in ('left','right')]
 last=time.monotonic()
 while alive[0]:
  rclpy.spin_once(n,timeout_sec=.1)
  if time.monotonic()-last>1:f.flush();last=time.monotonic()
n.destroy_node();rclpy.shutdown()
