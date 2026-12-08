import sys, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
d=sys.argv[1]; out=sys.argv[2]
r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=d+'/bag',storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
types={t.name:t.type for t in r.get_all_topics_and_types()}
D={k:[] for k in ['cam','imu','pwm','fb','odom','seg']}; segs=[]
while r.has_next():
    tp,data,tb=r.read_next(); tb*=1e-9
    m=deserialize_message(data,get_message(types[tp]))
    if tp=='/usv5/camera_pose':
        st=m.header.stamp.sec+m.header.stamp.nanosec*1e-9; q=m.pose.orientation
        D['cam'].append([tb,st,m.pose.position.x,m.pose.position.y,2*np.arctan2(q.z,q.w)])
    elif tp=='/usv5/imu/data':
        st=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        D['imu'].append([tb,st,m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z,m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z])
    elif tp=='/usv5/pwm_out':
        D['pwm'].append([tb]+list(m.data)[:4])
    elif tp=='/usv5/motor_feedback':                 # commands the Arduino writes to the ESCs (30 Hz)
        D['fb'].append([tb]+list(m.data)[:4])
    elif tp=='/usv5/odometry/filtered':
        st=m.header.stamp.sec+m.header.stamp.nanosec*1e-9; q=m.pose.pose.orientation
        psi=np.arctan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y**2+q.z**2))
        D['odom'].append([tb,st,m.pose.pose.position.x,m.pose.pose.position.y,psi,m.twist.twist.linear.x,m.twist.twist.linear.y,m.twist.twist.angular.z])
    elif tp=='/usv5/ident/segment':
        segs.append((tb,m.data))
np.savez(out,**{k:np.array(v).reshape(-1, 5 if k in ('pwm','fb') else (len(v[0]) if v else 1)) for k,v in D.items()},segs=np.array([s[1] for s in segs]),segt=np.array([s[0] for s in segs]))
for k,v in D.items():
    v=np.array(v); print(k,v.shape, 'dt med %.4f'%np.median(np.diff(v[:,0])) if len(v)>1 else '')
for t,s in segs: print('%.2f'%t,s[:150])
