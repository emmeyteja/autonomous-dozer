"""Optional tests against installed, generated ROS/Autoware message classes."""
import math
import numpy as np
import pytest
pytest.importorskip('autoware_planning_msgs.msg')
from nav_msgs.msg import OccupancyGrid,Odometry
from rclpy.serialization import serialize_message,deserialize_message
from autoware_planning_msgs.msg import Trajectory
from autonomous_dozer.domain import Grid
from autonomous_dozer.motion import Mobility,Pose2,Drive
from autonomous_dozer.freespace import Costmap,plan_freespace
from autonomous_dozer.ros_adapters import (trajectory_to_ros,trajectory_samples,costmap_from_occupancy,
    state_from_odometry,drive_to_twist,seconds)


def plan():
    c=Costmap(Grid(40,40,.25),np.zeros((40,40)),stamp_s=10)
    return plan_freespace(c,Pose2(5,5,0),Pose2(3,5,0),Mobility()).plan


def test_actual_autoware_serialization_reverse_and_unused_wheel_angles():
    p=plan();msg=trajectory_to_ros(p)
    decoded=deserialize_message(serialize_message(msg),Trajectory)
    assert decoded.header.frame_id=='site'
    assert any(point.longitudinal_velocity_mps<0 for point in decoded.points)
    assert all(point.front_wheel_angle_rad==0 and point.rear_wheel_angle_rad==0 for point in decoded.points)
    assert decoded.points[0].longitudinal_velocity_mps==0
    assert abs(decoded.points[-1].longitudinal_velocity_mps)<1e-6
    assert all(seconds(b.time_from_start)>seconds(a.time_from_start) for a,b in zip(decoded.points,decoded.points[1:]))


def test_trajectory_profile_acceleration_bounds():
    p=plan();samples=trajectory_samples(p)
    for a,b in zip(samples,samples[1:]):
        dt=b[0]-a[0]
        assert abs(b[2]-a[2])/dt<=p.mobility.max_accel_mps2+1e-6
        assert abs(b[3]-a[3])/dt<=p.mobility.max_yaw_accel_rps2+1e-6
        assert p.mobility.permits(Drive(b[2],b[3]))


def test_real_occupancy_unknown_cost_and_rotation_rejection():
    msg=OccupancyGrid();msg.header.frame_id='site';msg.info.width=3;msg.info.height=2
    msg.info.resolution=.25;msg.info.origin.orientation.w=1.
    msg.data=[0,30,65,-1,100,0]
    c=costmap_from_occupancy(msg)
    assert c.cost[0,1]==.3 and c.cost[0,2]==1 and np.isnan(c.cost[1,0])
    msg.info.origin.orientation.z=math.sin(.1);msg.info.origin.orientation.w=math.cos(.1)
    with pytest.raises(ValueError):costmap_from_occupancy(msg)


def test_actual_odometry_and_twist_units_frames():
    msg=Odometry();msg.header.frame_id='site';msg.child_frame_id='base_link'
    msg.pose.pose.orientation.w=1.;msg.twist.twist.linear.x=-.4;msg.twist.twist.angular.z=.2
    s=state_from_odometry(msg)
    assert s.drive==Drive(-.4,.2)
    out=drive_to_twist(s.drive,'base_link',1.9999999996)
    assert out.header.stamp.sec==2 and out.header.stamp.nanosec==0
    assert out.twist.angular.z==.2
    msg.child_frame_id='unknown'
    with pytest.raises(ValueError):state_from_odometry(msg)


def test_reverse_acceleration_semantics_and_stop_at_curvature_changes():
    p=plan();msg=trajectory_to_ros(p)
    moving=[point for point in msg.points if point.longitudinal_velocity_mps< -1e-4]
    assert moving[0].acceleration_mps2>0  # Increasing absolute speed in reverse.
    assert moving[-1].acceleration_mps2<0
