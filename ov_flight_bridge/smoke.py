"""Synthetic ROS 2 inputs; run only inside the offline test container."""
import os, time, math
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import Image
from px4_msgs.msg import (VehicleStatus, VehicleAttitude, VehicleOdometry,
                         VehicleLocalPosition, EstimatorStatusFlags)

assert os.listdir('/sys/class/net') == ['lo'] and os.environ['ROS_DOMAIN_ID']=='84'
rclpy.init()
n=rclpy.create_node('isolated_fixture')
def pub(kind,topic):
    return n.create_publisher(kind,topic,5)
a=pub(VehicleAttitude,'/fmu/out/vehicle_attitude')
s=pub(VehicleStatus,'/fmu/out/vehicle_status')
l=pub(VehicleLocalPosition,'/fmu/out/vehicle_local_position')
e=pub(EstimatorStatusFlags,'/fmu/out/estimator_status_flags')
p=pub(PoseWithCovarianceStamped,'/openvins/poseimu')
cams=[pub(Image,f'/camera/infra{i}/image_rect_raw') for i in [1,2]]
out=[]
n.create_subscription(VehicleOdometry,'/ov_bridge/preview',out.append,qos)
image=Image(width=640,height=360,step=640,encoding='mono8')
image.data=bytes([0]*6+[255]*6)*19200
pose=PoseWithCovarianceStamped()
pose.header.frame_id='global'
pose.pose.pose.orientation.w=.5
pose.pose.pose.orientation.x=-.5
pose.pose.pose.orientation.y=.5
pose.pose.pose.orientation.z=-.5
for j in range(6): pose.pose.covariance[j*7]=.0025
start=time.monotonic()
next_frame=start
while time.monotonic()-start<9:
    now=time.monotonic()
    t=now-start
    stamp=int((100+t)*1e6)
    a.publish(VehicleAttitude(timestamp=stamp,q=[1.,0.,0.,0.]))
    if now>=next_frame:
        next_frame=max(next_frame+1/30,now+.015)
        s.publish(VehicleStatus(timestamp=stamp,arming_state=1 if t<5 else 2))
        l.publish(VehicleLocalPosition(timestamp=stamp))
        e.publish(EstimatorStatusFlags(timestamp=stamp))
        if t<7 or t>7.5:
            image.header.stamp=pose.header.stamp=n.get_clock().now().to_msg()
            for c in cams: c.publish(image)
            p.publish(pose)
    for _ in range(2): rclpy.spin_once(n,timeout_sec=.001)
    time.sleep(.003)
assert not any(x.startswith('/fmu/in/') for x,_ in n.get_topic_names_and_types())
writers = n.get_publishers_info_by_topic('/ov_bridge/preview')
assert len(writers)==1 and writers[0].qos_profile.reliability==qos.reliability
print('preview frames',len(out))
assert len(out)>65, 'missing preview'
hz=(len(out)-1)*1e6/(out[-1].timestamp_sample-out[0].timestamp_sample)
print("observed Hz",hz)
assert 29<hz<31
assert all(x.pose_frame==2 and abs(x.q[0])>.999 and math.isnan(x.velocity[0]) for x in out)
assert all(x.timestamp>=x.timestamp_sample>0 for x in out)
assert all(y.timestamp_sample>x.timestamp_sample for x,y in zip(out,out[1:]))
assert 106500000<out[-1].timestamp<107200000, 'arming or gap handling'
print('PASS preview, simulated arm transition, gap lock, no FC input topics')
