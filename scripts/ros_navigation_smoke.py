"""Actual ROS topic-loop smoke test with an uncalibrated tracked plant.

Run after sourcing Jazzy with Autoware messages. Uses only local research topics;
there is no CAN or hydraulic publisher. A unique ROS_DOMAIN_ID is recommended.
"""
import json
import time
from dataclasses import replace
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import PoseStamped,TwistStamped
from nav_msgs.msg import OccupancyGrid,Odometry
from autoware_planning_msgs.msg import Trajectory
from std_msgs.msg import String
from autonomous_dozer.ros_navigation_node import create_node
from autonomous_dozer.motion import Drive,Pose2,VehicleState,Mobility,TrackPlant
from autonomous_dozer.ros_adapters import set_seconds


class Harness(Node):
    def __init__(self):
        super().__init__('dozer_navigation_smoke_plant')
        self.command=Drive();self.state=VehicleState(Pose2(2,2,0));self.count=0
        self.trajectories=0;self.references=0;self.statuses=[];self.trajectory_goals=[]
        self.plant=TrackPlant();self.mobility=Mobility()
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub=self.create_publisher(OccupancyGrid,'/dozer/costmap',qos)
        self.odom_pub=self.create_publisher(Odometry,'/localization/kinematic_state',1)
        self.goal_pub=self.create_publisher(PoseStamped,'/planning/goal_pose',1)
        self.create_subscription(TwistStamped,'/dozer/control/reference',self.on_reference,1)
        self.create_subscription(Trajectory,'/planning/trajectory',self.on_trajectory,1)
        self.create_subscription(String,'/dozer/navigation/status',self.on_status,10)
        self.create_timer(.1,self.step)

    def on_reference(self,msg):
        self.command=Drive(msg.twist.linear.x,msg.twist.angular.z);self.references+=1
        assert self.mobility.permits(self.command)

    def on_trajectory(self,msg):
        assert msg.header.frame_id=='site' and len(msg.points)>2
        self.trajectories+=1;self.trajectory_goals.append(msg.points[-1].pose.position.x)

    def on_status(self,msg):self.statuses.append(json.loads(msg.data)['status'])

    def step(self):
        now=self.get_clock().now().nanoseconds*1e-9
        self.state=self.plant.step(self.state,self.command,self.mobility,.1)
        m=OccupancyGrid();m.header.frame_id='site';set_seconds(m.header.stamp,now)
        m.info.width=24;m.info.height=24;m.info.resolution=.25;m.info.origin.orientation.w=1.
        m.data=[0]*576;self.map_pub.publish(m)
        o=Odometry();o.header=m.header;o.child_frame_id='base_link'
        o.pose.pose.position.x=self.state.pose.x_m;o.pose.pose.position.y=self.state.pose.y_m
        import math
        o.pose.pose.orientation.z=math.sin(self.state.pose.yaw_rad/2)
        o.pose.pose.orientation.w=math.cos(self.state.pose.yaw_rad/2)
        o.twist.twist.linear.x=self.state.drive.speed_mps;o.twist.twist.angular.z=self.state.drive.yaw_rate_rps
        self.odom_pub.publish(o)
        if self.count in (5,10):
            goal=PoseStamped();goal.header=m.header;goal.pose.position.x=3.5;goal.pose.position.y=2.
            goal.pose.orientation.w=1.;self.goal_pub.publish(goal)
        self.count+=1


def main():
    rclpy.init();nav=create_node();h=Harness();executor=SingleThreadedExecutor()
    executor.add_node(nav);executor.add_node(h);begin=time.monotonic()
    try:
        while time.monotonic()-begin<20 and 'complete' not in h.statuses:
            executor.spin_once(timeout_sec=.05)
        report={'complete':'complete' in h.statuses,'trajectory_messages':h.trajectories,
                'reference_messages':h.references,'final_x_m':h.state.pose.x_m,
                'final_y_m':h.state.pose.y_m,'statuses':h.statuses,'trajectory_goals_x':h.trajectory_goals,'final_speed':h.state.drive.speed_mps}
        print(json.dumps(report))
        assert report['complete'] and h.trajectories>0 and h.references>0,report
        assert abs(h.state.pose.x_m-3.5)<.3 and abs(h.state.pose.y_m-2)<.15
    finally:
        executor.shutdown();nav.destroy_node();h.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
