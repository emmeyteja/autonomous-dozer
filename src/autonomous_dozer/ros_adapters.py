"""Optional real ROS 2 adapters. Importing this module does not require ROS.

Trajectory wheel angles are unused; tracked controls use TwistStamped, never
Autoware's Ackermann Lateral. Authorization/expiry belongs to a future gate.
"""
import math
import numpy as np
from .domain import Grid, positive
from .motion import Pose2, Drive, VehicleState, advance, wrap
from .freespace import Costmap, motion_phases


def seconds(stamp):
    return stamp.sec+stamp.nanosec*1e-9


def set_seconds(stamp,value):
    if not math.isfinite(value) or value<0:
        raise ValueError('Invalid timestamp')
    ticks=round(value*1e9)
    stamp.sec,stamp.nanosec=divmod(ticks,1_000_000_000)


def quaternion_yaw(q):
    values=(q.x,q.y,q.z,q.w)
    if not all(math.isfinite(v) for v in values) or abs(sum(v*v for v in values)-1)>1e-3:
        raise ValueError('Invalid quaternion')
    roll=math.atan2(2*(q.w*q.x+q.y*q.z),1-2*(q.x*q.x+q.y*q.y))
    pitch=math.asin(max(-1,min(1,2*(q.w*q.y-q.z*q.x))))
    if abs(roll)>1e-3 or abs(pitch)>1e-3:
        raise ValueError('Planar navigation adapter rejects nonplanar attitude')
    return wrap(2*math.atan2(q.z,q.w))


def pose_from_ros(pose):
    if not math.isfinite(pose.position.z) or abs(pose.position.z)>1e-3:
        raise ValueError('Planar navigation adapter requires z=0 in local planning frame')
    return Pose2(pose.position.x,pose.position.y,quaternion_yaw(pose.orientation))


def state_from_odometry(msg):
    # Odometry twist is in child_frame_id. Require an explicit body frame.
    if msg.child_frame_id!='base_link' or abs(msg.twist.twist.linear.y)>1e-3:
        raise ValueError('Need base_link body twist without unmodeled lateral motion')
    return VehicleState(pose_from_ros(msg.pose.pose),
                        Drive(msg.twist.twist.linear.x,msg.twist.twist.angular.z),
                        seconds(msg.header.stamp),msg.header.frame_id)


def costmap_from_occupancy(msg,revision=0,lethal_threshold=65):
    if not 1<=lethal_threshold<=100:
        raise ValueError('Invalid lethal threshold')
    if abs(quaternion_yaw(msg.info.origin.orientation))>1e-6 or abs(msg.info.origin.position.z)>1e-6:
        raise ValueError('Rotated/nonplanar occupancy origins need explicit reprojection')
    g=Grid(int(msg.info.width),int(msg.info.height),msg.info.resolution,
           msg.info.origin.position.x,msg.info.origin.position.y,msg.header.frame_id)
    data=np.asarray(msg.data,dtype=float)
    if data.size!=g.nx*g.ny or np.any(data< -1) or np.any(data>100):
        raise ValueError('Invalid occupancy values/size')
    data=data.reshape(g.shape)
    cost=np.where(data<0,np.nan,np.where(data>=lethal_threshold,1,data/100))
    return Costmap(g,cost,revision,seconds(msg.header.stamp))


def trajectory_samples(plan,period_s=0.1):
    """Acceleration-bounded constant-curvature phases; stop at each phase join.

    Returns (time, pose, speed, yaw rate, magnitude acceleration). The deliberate
    stop joins are conservative; no unvalidated path smoothing is performed.
    """
    positive('period_s',period_s)
    output=[(0.0,plan.start,0.0,0.0,0.0)];elapsed=0.0
    m=plan.mobility
    for phase in motion_phases(plan):
        v,w=phase.drive.speed_mps,phase.drive.yaw_rate_rps
        alpha=min(m.max_accel_mps2/max(abs(v),1e-12),
                  m.max_yaw_accel_rps2/max(abs(w),1e-12))
        ta=min(1/alpha,math.sqrt(phase.duration_s/alpha))
        peak=alpha*ta
        cruise=max(0,(phase.duration_s-alpha*ta*ta)/peak)
        total=2*ta+cruise
        n=max(2,math.ceil(total/period_s))
        for i in range(1,n+1):
            t=total*i/n
            if t<=ta:
                u=.5*alpha*t*t;scale=alpha*t;acc=alpha
            elif t<ta+cruise:
                u=.5*alpha*ta*ta+peak*(t-ta);scale=peak;acc=0
            else:
                remain=total-t
                u=phase.duration_s-.5*alpha*remain*remain;scale=alpha*remain;acc=-alpha
            p=advance(phase.start,phase.drive,max(1e-12,u))
            output.append((elapsed+t,p,v*scale,w*scale,abs(v)*acc))
        elapsed+=total
    return tuple(output)


def trajectory_to_ros(plan,stamp_s=None):
    from autoware_planning_msgs.msg import Trajectory,TrajectoryPoint
    msg=Trajectory();msg.header.frame_id=plan.frame_id
    set_seconds(msg.header.stamp,plan.stamp_s if stamp_s is None else stamp_s)
    for t,p,v,w,a in trajectory_samples(plan):
        point=TrajectoryPoint();set_seconds(point.time_from_start,t)
        point.pose.position.x=float(p.x_m);point.pose.position.y=float(p.y_m)
        point.pose.orientation.z=math.sin(p.yaw_rad/2);point.pose.orientation.w=math.cos(p.yaw_rad/2)
        point.longitudinal_velocity_mps=float(v);point.heading_rate_rps=float(w)
        point.acceleration_mps2=float(a)
        # Wheel angles stay zero, meaning unused in this tracked configuration.
        msg.points.append(point)
    return msg


def drive_to_twist(command,frame_id,stamp_s):
    from geometry_msgs.msg import TwistStamped
    if not frame_id: raise ValueError('Frame required')
    msg=TwistStamped();msg.header.frame_id=frame_id;set_seconds(msg.header.stamp,stamp_s)
    msg.twist.linear.x=float(command.speed_mps);msg.twist.angular.z=float(command.yaw_rate_rps)
    return msg
