"""No FC path. ROS localhost preview plus independent DDS reader."""
import os,sys,time,glob,json,math
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from rclpy.serialization import serialize_message,deserialize_message
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import Image,PointCloud2
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleOdometry as VO
from std_msgs.msg import String
from isolation import check,TOPIC
from gate import Gate

def main():
    check(os.listdir('/sys/class/net'),glob.glob('/dev/tty[A-Za-z]*'),sys.argv[1:])
    if not os.path.isfile('/.dockerenv') or os.getenv('ROS_DOMAIN_ID')!='84' or os.getenv('ROS_LOCALHOST_ONLY')!='1':
        raise RuntimeError('not bench')
    rclpy.init(args=[])
    n=rclpy.create_node('ov_preview',use_global_arguments=False)
    rx=rclpy.create_node('preview_receiver',use_global_arguments=False)
    pub=n.create_publisher(VO,TOPIC,5)
    check(topic=pub.topic_name)
    diag=n.create_publisher(String,'/bench/ov/health',2)
    gate=Gate()
    stats=dict(rx=0,errors=0,points=None,odom=0,mode='nominal_optical_sim_clock',tracking='texture_proxy')
    def accept(m):
        if not (stats.get('sample',0)<m.timestamp_sample<=m.timestamp and 0<m.quality<=100 and
                m.pose_frame==2 and abs(math.hypot(*m.q)-1)<.001 and all(map(math.isnan,m.velocity))):
            stats['errors']+=1
        stats.update(rx=stats['rx']+1,sample=m.timestamp_sample,age_us=m.timestamp-m.timestamp_sample,
                     quality=m.quality,reset=m.reset_counter,pos=m.position.tolist(),quat=m.q.tolist())
    rx.create_subscription(VO,TOPIC,accept,10)
    def receive(k,m):
        now=time.time()
        s=m.header.stamp
        t=s.sec+s.nanosec*1e-9
        if k=='o':
            stats['odom']+=1
            return
        if k=='points':
            stats['points']=m.width*m.height
            return
        if k=='p':
            if m.header.frame_id!='global':
                gate.trip('frame',now)
                return
            p=m.pose.pose.position
            q=m.pose.pose.orientation
            result=gate.update((k,t,now,p.x,p.y,p.z,q.x,q.y,q.z,q.w,*m.pose.covariance))
            if result:
                out=VO(**result)
                if len(gate.sent)==1:
                    if deserialize_message(serialize_message(out),VO).timestamp_sample!=out.timestamp_sample:
                        raise RuntimeError('serialization')
                pub.publish(out)
        else:
            if m.encoding not in ('mono8','8UC1') or (m.width,m.height)!=(640,360):
                gate.trip('image_format',now)
                return
            a=np.frombuffer(m.data,np.uint8).reshape(m.height,m.step)[::6,::6]
            value=round(float(np.abs(np.diff(a.astype(float),axis=1)).mean()),2)
            stats[k]=value
            gate.update((k,t,now,value))
    for k,c,topic in [('p',PoseWithCovarianceStamped,'/openvins/poseimu'),
                       ('o',Odometry,'/openvins/odomimu'),('points',PointCloud2,'/openvins/points_msckf'),
                       ('l',Image,'/camera/infra1/image_rect_raw'),('r',Image,'/camera/infra2/image_rect_raw')]:
        n.create_subscription(c,topic,lambda m,key=k:receive(key,m),qos)
    def status():
        topics=[s for s,_ in n.get_topic_names_and_types()]
        if any(s.startswith('/fmu/') for s in topics):
            raise RuntimeError('unexpected topic')
        record=json.dumps(dict(**gate.summary(),**stats,now=time.time(),topics=topics if not stats['rx'] else [],fmu=False))
        diag.publish(String(data=record))
        print('REPORT '+record,flush=True)
    n.create_timer(.025,lambda:gate.tick(time.time()))
    n.create_timer(1.,status)
    ex=rclpy.executors.SingleThreadedExecutor()
    ex.add_node(n)
    ex.add_node(rx)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass

if __name__=='__main__':
    main()
