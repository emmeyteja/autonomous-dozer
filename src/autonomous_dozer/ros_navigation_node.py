"""Research ROS 2 free-space navigation node; never writes CAN or hydraulics."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import fields, replace
import json
import math
import numpy as np
from .motion import Mobility, Drive
from .freespace import plan_freespace, SearchConfig
from .tracking import TrackedController
from .ros_adapters import (state_from_odometry,costmap_from_occupancy,pose_from_ros,
                           drive_to_twist,trajectory_to_ros)


def create_node():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
    from nav_msgs.msg import OccupancyGrid,Odometry
    from geometry_msgs.msg import PoseStamped,TwistStamped
    from autoware_planning_msgs.msg import Trajectory
    from std_msgs.msg import String

    class NavigationNode(Node):
        def __init__(self):
            super().__init__('dozer_navigation')
            values={}
            for f in fields(Mobility):
                values[f.name]=self.declare_parameter(f.name,getattr(Mobility(),f.name)).value
            self.mobility=Mobility(**values)
            self.dt=float(self.declare_parameter('control_period_s',0.1).value)
            if not .02<=self.dt<=.5: raise ValueError('Control period out of range')
            self.pool=ThreadPoolExecutor(max_workers=1)
            self.future=None;self.request_id=0;self.pending_key=None
            self.state=None;self.map=None;self.goal=None;self.controller=None;self.input_error=None
            self.last_status=None;self.last_command=Drive()
            self.reference=self.create_publisher(TwistStamped,'/dozer/control/reference',1)
            self.trajectory=self.create_publisher(Trajectory,'/planning/trajectory',1)
            self.status=self.create_publisher(String,'/dozer/navigation/status',10)
            map_qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(OccupancyGrid,'/dozer/costmap',self.on_map,map_qos)
            self.create_subscription(Odometry,'/localization/kinematic_state',self.on_state,qos_profile_sensor_data)
            self.create_subscription(PoseStamped,'/planning/goal_pose',self.on_goal,1)
            self.create_timer(self.dt,self.tick)

        def on_map(self,msg):
            try:
                if msg.info.width*msg.info.height>1_000_000:
                    raise ValueError('Map resource limit exceeded')
                new=costmap_from_occupancy(msg)
                revision=0 if self.map is None else self.map.revision
                changed=self.map is None or new.grid!=self.map.grid or not np.array_equal(new.cost,self.map.cost,equal_nan=True)
                self.map=replace(new,revision=revision+int(changed))
                if changed:self.controller=None;self.request_id+=1
                self.input_error=None
            except (ValueError,TypeError) as e:
                self.input_error=str(e);self.map=None;self.controller=None

        def on_state(self,msg):
            try:self.state=state_from_odometry(msg)
            except (ValueError,TypeError) as e:self.input_error=str(e);self.state=None

        def on_goal(self,msg):
            try:
                self.goal=(pose_from_ros(msg.pose),msg.header.frame_id)
                self.request_id+=1;self.controller=None
            except (ValueError,TypeError) as e:
                self.input_error=str(e);self.goal=None;self.controller=None

        def brake(self):
            v,w=self.last_command.speed_mps,self.last_command.yaw_rate_rps
            factors=[1.0]
            if abs(v)>1e-10:factors.append(self.mobility.max_accel_mps2*self.dt/abs(v))
            if abs(w)>1e-10:factors.append(self.mobility.max_yaw_accel_rps2*self.dt/abs(w))
            factor=max(0,1-min(factors))
            return Drive(v*factor,w*factor)

        def emit(self,command,status):
            self.last_command=command
            now=self.get_clock().now().nanoseconds*1e-9
            self.reference.publish(drive_to_twist(command,'base_link',now))
            if status!=self.last_status:
                from std_msgs.msg import String
                self.status.publish(String(data=json.dumps({'status':status,'detail':self.input_error})))
                self.last_status=status

        def tick(self):
            now=self.get_clock().now().nanoseconds*1e-9
            if self.state is None or self.map is None or self.goal is None:
                self.emit(Drive(),'waiting_for_valid_inputs');return
            if (self.state.frame_id!=self.map.grid.frame_id or self.goal[1]!=self.map.grid.frame_id):
                self.emit(Drive(),'frame_mismatch');return
            if not 0<=now-self.state.stamp_s<=.5 or not 0<=now-self.map.stamp_s<=1:
                self.emit(Drive(),'stale_input_stop_required');return
            key=(self.request_id,self.map.revision)
            if self.future is not None and self.future.done():
                future=self.future;self.future=None
                try:
                    result=future.result()
                    if self.pending_key==key:
                        if result.plan is None:
                            self.emit(Drive(),'planning_'+result.status);self.goal=None;return
                        self.controller=TrackedController(result.plan)
                        self.trajectory.publish(trajectory_to_ros(result.plan,now))
                except Exception as e:
                    self.input_error=str(e);self.goal=None
                    self.emit(Drive(),'planning_error');return
            if self.controller is not None:
                decision=self.controller.update(self.state,self.map,now,self.dt)
                self.emit(decision.command,decision.status)
                return
            # Cancel/reconcile before replacing a plan, including new goals/maps.
            if abs(self.state.drive.speed_mps)>.025 or abs(self.state.drive.yaw_rate_rps)>.03:
                self.emit(self.brake(),'replan_stop_required');return
            if self.future is None:
                self.pending_key=key
                self.future=self.pool.submit(plan_freespace,self.map,self.state.pose,self.goal[0],self.mobility,
                                             SearchConfig(timeout_s=2.0,max_expansions=10000))
            self.emit(Drive(),'planning')

        def destroy_node(self):
            self.pool.shutdown(wait=True,cancel_futures=True)
            return super().destroy_node()
    return NavigationNode()


def main():
    import rclpy
    rclpy.init()
    node=create_node()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.emit(Drive(),'shutdown_stop_required')
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
