"""Bounded SE(2) Hybrid-A* using tracked constant-twist motion primitives."""
from dataclasses import dataclass
import heapq
import itertools
import math
import time
import numpy as np
from .domain import Grid, positive
from .motion import Pose2, Drive, Mobility, advance, wrap


@dataclass(frozen=True)
class Costmap:
    grid: Grid
    cost: np.ndarray  # [0,1); 1 or NaN means blocked, including unknown.
    revision: int = 0
    stamp_s: float = 0.0

    def __post_init__(self):
        data = np.array(self.cost, dtype=float, copy=True)
        if data.shape != self.grid.shape or np.any(np.isinf(data)) or np.any(data[np.isfinite(data)] < 0) or np.any(data[np.isfinite(data)] > 1):
            raise ValueError('Costmap must contain [0,1] or unknown NaN')
        if type(self.revision) is not int or self.revision < 0 or not math.isfinite(self.stamp_s) or self.stamp_s < 0:
            raise ValueError('Invalid map revision/time')
        data.flags.writeable = False
        object.__setattr__(self, 'cost', data)

    def footprint_cost(self, pose, mobility, padding_m=0.0):
        """Conservative OBB-vs-cell SAT, including cells touched by the box."""
        c, s = math.cos(pose.yaw_rad), math.sin(pose.yaw_rad)
        hl = mobility.length_m/2+mobility.clearance_m+padding_m
        hw = mobility.width_m/2+mobility.clearance_m+padding_m
        ex, ey = abs(c)*hl+abs(s)*hw, abs(s)*hl+abs(c)*hw
        b, r = self.grid.bounds, self.grid.resolution_m
        if pose.x_m-ex < b.xmin_m or pose.x_m+ex > b.xmax_m or pose.y_m-ey < b.ymin_m or pose.y_m+ey > b.ymax_m:
            return math.inf
        x0=max(0,int(math.floor((pose.x_m-ex-b.xmin_m)/r))-1)
        x1=min(self.grid.nx,int(math.floor((pose.x_m+ex-b.xmin_m)/r))+2)
        y0=max(0,int(math.floor((pose.y_m-ey-b.ymin_m)/r))-1)
        y1=min(self.grid.ny,int(math.floor((pose.y_m+ey-b.ymin_m)/r))+2)
        dx = b.xmin_m+(np.arange(x0,x1)+0.5)*r-pose.x_m
        dy = b.ymin_m+(np.arange(y0,y1)+0.5)*r-pose.y_m
        dx,dy=np.meshgrid(dx,dy)
        mask=((np.abs(dx)<=ex+r/2+1e-10)&(np.abs(dy)<=ey+r/2+1e-10)
              &(np.abs(c*dx+s*dy)<=hl+r/2*(abs(c)+abs(s))+1e-10)
              &(np.abs(-s*dx+c*dy)<=hw+r/2*(abs(c)+abs(s))+1e-10))
        values=self.cost[y0:y1,x0:x1][mask]
        if values.size == 0 or np.any(~np.isfinite(values)) or np.any(values>=1):
            return math.inf
        return float(values.max())

    def swept_cost(self, start, drive, duration_s, mobility):
        """Inflate samples by a bound on corner motion between samples."""
        radius=math.hypot(mobility.length_m/2+mobility.clearance_m,
                          mobility.width_m/2+mobility.clearance_m)
        travel=(abs(drive.speed_mps)+radius*abs(drive.yaw_rate_rps))*duration_s
        n=max(1,math.ceil(travel/(self.grid.resolution_m/3)))
        padding=travel/(2*n)
        result=0.0
        for i in range(n+1):
            p=start if i==0 else advance(start,drive,duration_s*i/n)
            result=max(result,self.footprint_cost(p,mobility,padding))
            if not math.isfinite(result):
                break
        return result


def elevation_costmap(grid, height_m, observed, std_m, *, max_slope_deg=15,
                      max_std_m=0.1, revision=0, stamp_s=0.0):
    """Measured-only local terrain cost. Not obstacle perception or stability."""
    h=np.asarray(height_m,dtype=float)
    seen=np.asarray(observed,dtype=bool)
    std=np.broadcast_to(np.asarray(std_m,dtype=float),grid.shape)
    if h.shape!=grid.shape or seen.shape!=grid.shape or np.any(std<0):
        raise ValueError('Elevation/mask/uncertainty shape or value invalid')
    if not 0<max_slope_deg<90:
        raise ValueError('Invalid slope limit')
    positive('max_std_m',max_std_m)
    valid=seen & np.isfinite(h) & np.isfinite(std) & (std<=max_std_m)
    slope=np.zeros(grid.shape)
    # Require known cardinal neighbors. Unknown is never filled with zero height.
    supported=valid.copy()
    for axis in (0,1):
        first=[slice(None)]*2;second=first.copy()
        first[axis]=slice(None,-1);second[axis]=slice(1,None)
        a,b=tuple(first),tuple(second)
        diff=np.abs(h[a]-h[b])/grid.resolution_m
        slope[a]=np.maximum(slope[a],np.nan_to_num(diff,nan=np.inf))
        slope[b]=np.maximum(slope[b],np.nan_to_num(diff,nan=np.inf))
        supported[a]&=valid[b];supported[b]&=valid[a]
    ratio=slope/math.tan(math.radians(max_slope_deg))
    cost=np.where(supported,np.minimum(1,0.6*ratio+0.2*std/max_std_m),np.nan)
    cost[supported & (ratio>=1)]=1
    return Costmap(grid,cost,revision,stamp_s)


@dataclass(frozen=True)
class Segment:
    start: Pose2
    end: Pose2
    drive: Drive
    duration_s: float

    def __post_init__(self):
        positive('duration_s',self.duration_s)
        expected=advance(self.start,self.drive,self.duration_s)
        if math.hypot(expected.x_m-self.end.x_m,expected.y_m-self.end.y_m)>1e-7 or abs(wrap(expected.yaw_rad-self.end.yaw_rad))>1e-7:
            raise ValueError('Segment endpoint does not match tracked motion')

    @property
    def gear(self):
        return 0 if abs(self.drive.speed_mps)<1e-9 else (1 if self.drive.speed_mps>0 else -1)


@dataclass(frozen=True)
class MotionPlan:
    segments: tuple[Segment,...]
    start: Pose2
    requested_goal: Pose2
    achieved_goal: Pose2
    frame_id: str
    map_revision: int
    stamp_s: float
    mobility: Mobility
    position_tolerance_m: float
    yaw_tolerance_rad: float


    def __post_init__(self):
        object.__setattr__(self,'segments',tuple(self.segments))
        positive('position_tolerance_m',self.position_tolerance_m)
        positive('yaw_tolerance_rad',self.yaw_tolerance_rad)
        if not self.frame_id or type(self.map_revision) is not int or self.map_revision<0 or not math.isfinite(self.stamp_s) or self.stamp_s<0:
            raise ValueError('Invalid plan provenance')
        previous=self.start
        for segment in self.segments:
            if segment.start!=previous or not self.mobility.permits(segment.drive):
                raise ValueError('Discontinuous or capability-infeasible plan')
            previous=segment.end
        if previous!=self.achieved_goal:
            raise ValueError('Achieved goal does not match path')
        if (math.hypot(previous.x_m-self.requested_goal.x_m,previous.y_m-self.requested_goal.y_m)>self.position_tolerance_m+1e-8
                or abs(wrap(previous.yaw_rad-self.requested_goal.yaw_rad))>self.yaw_tolerance_rad+1e-8):
            raise ValueError('Plan endpoint does not satisfy declared goal tolerance')


@dataclass(frozen=True)
class SearchConfig:
    primitive_length_m: float = 0.5
    heading_bins: int = 32
    max_expansions: int = 30000
    timeout_s: float = 10.0
    position_tolerance_m: float = 0.2
    yaw_tolerance_rad: float = 0.15
    reverse_penalty: float = 1.3
    switch_penalty_s: float = 1.0
    cost_weight: float = 3.0

    def __post_init__(self):
        for name in ('primitive_length_m','timeout_s','position_tolerance_m','yaw_tolerance_rad','reverse_penalty'):
            positive(name,getattr(self,name))
        if type(self.heading_bins) is not int or self.heading_bins<8 or type(self.max_expansions) is not int or self.max_expansions<1:
            raise ValueError('Invalid search bounds')
        if self.reverse_penalty<1 or any(not math.isfinite(v) or v<0 for v in (self.switch_penalty_s,self.cost_weight)):
            raise ValueError('Invalid search penalties')


@dataclass(frozen=True)
class SearchResult:
    status: str
    plan: MotionPlan | None
    expansions: int
    runtime_s: float


def plan_freespace(costmap, start, goal, mobility, config=SearchConfig()):
    """Continuous poses, discretized search keys; bounded, not completeness proof."""
    begin=time.monotonic()
    def result(status,plan=None,n=0):
        return SearchResult(status,plan,n,time.monotonic()-begin)
    if not math.isfinite(costmap.footprint_cost(start,mobility)):
        return result('invalid_start')
    if not math.isfinite(costmap.footprint_cost(goal,mobility)):
        return result('invalid_goal')
    def reached(p):
        return (math.hypot(p.x_m-goal.x_m,p.y_m-goal.y_m)<=config.position_tolerance_m
                and abs(wrap(p.yaw_rad-goal.yaw_rad))<=config.yaw_tolerance_rad)
    def heuristic(p):
        return math.hypot(p.x_m-goal.x_m,p.y_m-goal.y_m)/max(mobility.max_forward_mps,mobility.max_reverse_mps)
    angle=2*math.pi/config.heading_bins
    def key(p,gear):
        r=costmap.grid.resolution_m
        return (round((p.x_m-costmap.grid.origin_x_m)/r),round((p.y_m-costmap.grid.origin_y_m)/r),round(p.yaw_rad/angle)%config.heading_bins,gear)
    actions=[]
    for gear in ((1,-1) if mobility.allow_reverse else (1,)):
        speed=gear*(mobility.max_forward_mps if gear>0 else mobility.max_reverse_mps)
        for curvature in (0,-1,-0.5,0.5,1):
            w=speed*curvature/mobility.min_moving_radius_m
            scale=min(1,mobility.max_yaw_rate_rps/max(abs(w),1e-12),mobility.max_track_mps/max(abs(t) for t in mobility.tracks(Drive(speed,w))))
            u=Drive(speed*scale,w*scale)
            if mobility.permits(u):
                actions.append((u,config.primitive_length_m/abs(u.speed_mps),gear))
    if mobility.allow_pivot:
        w=min(mobility.max_yaw_rate_rps,2*mobility.max_track_mps/mobility.effective_track_spacing_m)
        for sign in (-1,1):
            actions.append((Drive(0,sign*w),angle/w,0))
    # Store immutable node records by ID; never rewrite an existing parent chain.
    nodes=[(start,-1,None,0,1)]
    best={key(start,1):0.0};closed=set();queue=[];ids=itertools.count()
    heapq.heappush(queue,(heuristic(start),next(ids),0))
    expanded=0
    while queue:
        if time.monotonic()-begin>=config.timeout_s:
            return result('timeout',n=expanded)
        if expanded>=config.max_expansions:
            return result('expansion_limit',n=expanded)
        _,_,node_id=heapq.heappop(queue)
        p,parent,incoming,g,gear=nodes[node_id]
        k=key(p,gear)
        if k in closed or g>best.get(k,math.inf)+1e-9:
            continue
        if reached(p):
            chain=[];i=node_id
            while nodes[i][1]>=0:
                chain.append(nodes[i][2]);i=nodes[i][1]
            plan=MotionPlan(tuple(reversed(chain)),start,goal,p,costmap.grid.frame_id,costmap.revision,
                            costmap.stamp_s,mobility,config.position_tolerance_m,config.yaw_tolerance_rad)
            return result('success',plan,expanded)
        closed.add(k);expanded+=1
        for u,duration,next_gear in actions:
            endpoint=advance(p,u,duration)
            nk=key(endpoint,next_gear)
            if nk in closed:
                continue
            terrain_cost=costmap.swept_cost(p,u,duration,mobility)
            if not math.isfinite(terrain_cost):
                continue
            cost=g+duration*(config.reverse_penalty if next_gear<0 else 1)*(1+config.cost_weight*terrain_cost)
            if next_gear!=gear:
                cost+=config.switch_penalty_s
            if cost>=best.get(nk,math.inf)-1e-10:
                continue
            best[nk]=cost
            segment=Segment(p,endpoint,u,duration)
            nodes.append((endpoint,node_id,segment,cost,next_gear))
            heapq.heappush(queue,(cost+heuristic(endpoint),next(ids),len(nodes)-1))
    return result('no_path',n=expanded)


def motion_phases(plan):
    """Merge identical twists; conservative stop at every change of curvature."""
    phases=[]
    for s in plan.segments:
        if phases and s.drive==phases[-1].drive:
            p=phases[-1]
            phases[-1]=Segment(p.start,s.end,p.drive,p.duration_s+s.duration_s)
        else:
            phases.append(s)
    return tuple(phases)
