"""Static camera check only: real VIO, synthetic PX4 attitude and clock."""
import os,time,math
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from px4_msgs.msg import (VehicleAttitude, VehicleOdometry, VehicleStatus,
                          VehicleLocalPosition,EstimatorStatusFlags)
assert os.listdir('/sys/class/net')==['lo'] and os.environ['ROS_DOMAIN_ID']=='84'
rclpy.init()
n=rclpy.create_node('fake_disarmed_static')
def pub(kind,name):
    return n.create_publisher(kind,'/fmu/out/'+name,5)
a=pub(VehicleAttitude,'vehicle_attitude')
s=pub(VehicleStatus,'vehicle_status')
l=pub(VehicleLocalPosition,'vehicle_local_position')
e=pub(EstimatorStatusFlags,'estimator_status_flags')
out=[]
n.create_subscription(VehicleOdometry,'/ov_bridge/preview',out.append,qos)
start=time.monotonic()
slow=start
while time.monotonic()-start<52:
    now=time.monotonic()
    stamp=int((100+now-start)*1e6)
    a.publish(VehicleAttitude(timestamp=stamp,q=[1.,0.,0.,0.]))
    if now>=slow:
        slow=now+.05
        s.publish(VehicleStatus(timestamp=stamp,arming_state=1))
        l.publish(VehicleLocalPosition(timestamp=stamp))
        e.publish(EstimatorStatusFlags(timestamp=stamp))
    rclpy.spin_once(n,timeout_sec=.006)
    time.sleep(.003)
assert not any(x.startswith('/fmu/in/') for x,_ in n.get_topic_names_and_types())
assert len(out)>600, len(out)
gaps=[(y.timestamp-x.timestamp)/1e3 for x,y in zip(out,out[1:])]
hz=(len(out)-1)*1e6/(out[-1].timestamp-out[0].timestamp)
print("camera frames",len(out),"Hz",hz,"max gap ms",max(gaps),
      "max age ms",max(x.timestamp-x.timestamp_sample for x in out)/1e3)
assert min(gaps)>0 and max(gaps)<=160 and 29<hz<31
assert all(x.timestamp>=x.timestamp_sample and x.quality>=50 for x in out)
assert out[-1].timestamp>151700000
print("PASS D455 + OpenVINS static isolated preview; no real FC")
