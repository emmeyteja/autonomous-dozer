"""Deterministic sampled receding-horizon control of tracked body twists.

Constant-control shooting baseline, not MPPI or force MPC. Direction and pivot
changes require measured stops. Outputs are reference demands, not a certified
hardware gate. No bicycle or Ackermann equations.
"""
from dataclasses import dataclass
import math
import numpy as np
from .motion import Drive, VehicleState, TrackPlant, advance, wrap
from .domain import positive
from .freespace import motion_phases


@dataclass(frozen=True)
class TrackerConfig:
    horizon_s: float = 1.2
    lookahead_m: float = 0.8
    position_tolerance_m: float = 0.15
    yaw_tolerance_rad: float = 0.18
    stopped_speed_mps: float = 0.025
    stopped_yaw_rate_rps: float = 0.03
    actuator_lag_s: float = 0.15
    max_state_age_s: float = 0.5
    max_map_age_s: float = 1.0

    def __post_init__(self):
        for name,value in self.__dict__.items():
            positive(name,value)


@dataclass(frozen=True)
class ControlDecision:
    command: Drive
    status: str
    phase_index: int


class TrackedController:
    def __init__(self, plan, config=TrackerConfig()):
        self.plan,self.config=plan,config
        self.phase=0
        self.progress=0
        self.settling=False
        self.last_command=Drive()
        self.phases=[]
        for segment in motion_phases(plan):
            mode=(segment.gear,0 if segment.gear else (1 if segment.drive.yaw_rate_rps>0 else -1))
            self.phases.append((mode,[],[]))
            points,refs=self.phases[-1][1:]
            n=max(1,math.ceil(max(abs(segment.drive.speed_mps)*segment.duration_s/0.1,
                                  abs(segment.drive.yaw_rate_rps)*segment.duration_s/0.05)))
            for i in range(n):
                points.append(segment.start if i==0 else advance(segment.start,segment.drive,segment.duration_s*i/n))
                refs.append(segment.drive)
            points.append(segment.end);refs.append(segment.drive)

    def _brake(self, state):
        m=self.plan.mobility
        v,w=self.last_command.speed_mps,self.last_command.yaw_rate_rps
        ratios=[1.0]
        if abs(v)>1e-10: ratios.append(m.max_accel_mps2*self.dt/abs(v))
        if abs(w)>1e-10: ratios.append(m.max_yaw_accel_rps2*self.dt/abs(w))
        scale=max(0,1-min(ratios))
        command=Drive(v*scale,w*scale)
        return command if m.permits(command) else Drive()

    def update(self, state, costmap, now_s, dt_s):
        positive('dt_s',dt_s)
        if not math.isfinite(now_s) or now_s<0:
            raise ValueError('Invalid current time')
        self.dt=dt_s
        m,c=self.plan.mobility,self.config
        def stop(reason):
            self.last_command=self._brake(state)
            return ControlDecision(self.last_command,reason,self.phase)
        if state.frame_id!=self.plan.frame_id or costmap.grid.frame_id!=self.plan.frame_id:
            return stop('frame_mismatch')
        if state.stamp_s>now_s+1e-6 or now_s-state.stamp_s>c.max_state_age_s:
            return stop('stale_state')
        if costmap.stamp_s>now_s+1e-6 or now_s-costmap.stamp_s>c.max_map_age_s:
            return stop('stale_map')
        if costmap.revision!=self.plan.map_revision:
            return stop('replan_required')
        if not math.isfinite(costmap.footprint_cost(state.pose,m)):
            return stop('footprint_blocked')
        stopped=abs(state.drive.speed_mps)<=c.stopped_speed_mps and abs(state.drive.yaw_rate_rps)<=c.stopped_yaw_rate_rps
        if self.phase>=len(self.phases):
            return stop('complete' if stopped else 'stopping')
        mode,points,refs=self.phases[self.phase]
        end=points[-1]
        distance=math.hypot(end.x_m-state.pose.x_m,end.y_m-state.pose.y_m)
        yaw_error=abs(wrap(end.yaw_rad-state.pose.yaw_rad))
        if distance<=c.position_tolerance_m/2 and yaw_error<=c.yaw_tolerance_rad/2:
            self.settling=True
        if self.settling:
            if not stopped:
                return stop('stopping')
            if distance>c.position_tolerance_m or yaw_error>c.yaw_tolerance_rad:
                return stop('settled_outside_tolerance_replan_required')
            self.phase+=1;self.progress=0;self.settling=False
            self.last_command=Drive()
            return ControlDecision(Drive(),'complete' if self.phase==len(self.phases) else 'phase_stopped',self.phase)
        gear=mode[0]
        if gear==0:
            desired=Drive(0,max(-m.max_yaw_rate_rps,min(m.max_yaw_rate_rps,2*wrap(end.yaw_rad-state.pose.yaw_rad))))
        else:
            last=min(len(points),self.progress+40)
            self.progress=min(range(self.progress,last),key=lambda i:(points[i].x_m-state.pose.x_m)**2+(points[i].y_m-state.pose.y_m)**2)
            target_index=self.progress
            length=0.0
            while target_index+1<len(points) and length<c.lookahead_m:
                a,b=points[target_index:target_index+2]
                length+=math.hypot(b.x_m-a.x_m,b.y_m-a.y_m);target_index+=1
            target=points[target_index]
            speed=min(m.max_forward_mps if gear>0 else m.max_reverse_mps,
                      math.sqrt(2*m.max_accel_mps2*distance))
            heading=math.atan2(target.y_m-state.pose.y_m,target.x_m-state.pose.x_m)
            travel_heading=state.pose.yaw_rad+(math.pi if gear<0 else 0)
            alpha=wrap(heading-travel_heading)
            desired=Drive(gear*speed,2*speed*math.sin(alpha)/max(0.2,math.hypot(target.x_m-state.pose.x_m,target.y_m-state.pose.y_m)))
        dv=m.max_accel_mps2*dt_s;dw=m.max_yaw_accel_rps2*dt_s
        v0,w0=self.last_command.speed_mps,self.last_command.yaw_rate_rps
        speeds=np.linspace(v0-dv,v0+dv,3)
        turns=np.linspace(w0-dw,w0+dw,5)
        candidates=[Drive(float(v),float(w)) for v in speeds for w in turns]
        candidates.extend([desired,self._brake(state),state.drive])
        if gear:
            reference=refs[min(self.progress,len(refs)-1)]
            for v in speeds:
                candidates.append(Drive(float(v),float(v)*reference.yaw_rate_rps/reference.speed_mps))
        else:
            candidates.extend(Drive(0,float(w)) for w in turns)
        best=None;best_cost=math.inf
        for u in candidates:
            v,w=u.speed_mps,u.yaw_rate_rps
            if not m.permits(u) or abs(v-v0)>dv+1e-8 or abs(w-w0)>dw+1e-8:
                continue
            if (gear==0 and abs(v)>1e-8) or (gear and (v*gear< -1e-8 or (abs(v)<1e-8 and abs(w)>1e-8))):
                continue
            # Predict actuator lag and collision-check the complete braking tail.
            predicted=state;demand=u;risk=0.0
            model=TrackPlant(lag_s=c.actuator_lag_s)
            step=c.horizon_s/6
            forecast=[]
            for _ in range(6):forecast.append(u)
            stop_steps=math.ceil((max(abs(v)/m.max_accel_mps2,abs(w)/m.max_yaw_accel_rps2)+5*c.actuator_lag_s)/step)+1
            for _ in range(stop_steps):
                factors=[1.0]
                if abs(demand.speed_mps)>1e-10:factors.append(m.max_accel_mps2*step/abs(demand.speed_mps))
                if abs(demand.yaw_rate_rps)>1e-10:factors.append(m.max_yaw_accel_rps2*step/abs(demand.yaw_rate_rps))
                factor=max(0,1-min(factors))
                demand=Drive(demand.speed_mps*factor,demand.yaw_rate_rps*factor)
                forecast.append(demand)
            pred=state.pose
            for j,demand in enumerate(forecast):
                following=model.step(predicted,demand,m,step)
                mid=Drive((predicted.drive.speed_mps+following.drive.speed_mps)/2,
                          (predicted.drive.yaw_rate_rps+following.drive.yaw_rate_rps)/2)
                risk=max(risk,costmap.swept_cost(predicted.pose,mid,step,m))
                predicted=following
                if j==5:pred=predicted.pose
                if not math.isfinite(risk):break
            radius=math.hypot(m.length_m/2+m.clearance_m,m.width_m/2+m.clearance_m)
            tail=c.actuator_lag_s*(abs(predicted.drive.speed_mps)+radius*abs(predicted.drive.yaw_rate_rps))
            risk=max(risk,costmap.footprint_cost(predicted.pose,m,tail))
            if not math.isfinite(risk):continue
            if gear==0:
                score=5*wrap(end.yaw_rad-pred.yaw_rad)**2+0.1*(w-desired.yaw_rate_rps)**2
            else:
                score=(4*((pred.x_m-target.x_m)**2+(pred.y_m-target.y_m)**2)
                       +0.7*wrap(target.yaw_rad-pred.yaw_rad)**2+0.2*(v-desired.speed_mps)**2)
            score+=0.04*((v-v0)**2+(w-w0)**2)+risk
            if score<best_cost:
                best,best_cost=u,score
        if best is None:
            return stop('blocked_stop_required')
        self.last_command=best
        return ControlDecision(best,'tracking',self.phase)


def rollout(plan, costmap, *, plant=TrackPlant(), dt_s=0.2, max_steps=1000):
    """Static simulator map explicitly republished fresh; not real sensor data."""
    from dataclasses import replace
    controller=TrackedController(plan)
    state=VehicleState(plan.start,stamp_s=costmap.stamp_s,frame_id=plan.frame_id)
    history=[]
    for _ in range(max_steps):
        fresh=replace(costmap,stamp_s=state.stamp_s)
        decision=controller.update(state,fresh,state.stamp_s,dt_s)
        history.append((state,decision))
        if decision.status=='complete':
            return state,tuple(history),'complete'
        if decision.status not in ('tracking','stopping','phase_stopped'):
            return state,tuple(history),decision.status
        state=plant.step(state,decision.command,plan.mobility,dt_s)
        if not math.isfinite(fresh.footprint_cost(state.pose,plan.mobility)):
            return state,tuple(history),'plant_collision'
    return state,tuple(history),'step_limit'
