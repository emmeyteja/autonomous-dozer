"""Repeatable, uncalibrated tracked free-space planning/control experiments."""
import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
import time
import numpy as np
from .domain import Grid
from .motion import Mobility,Pose2,TrackPlant,wrap
from .freespace import Costmap,SearchConfig,plan_freespace
from .tracking import rollout


def scenario(name,vehicle='synthetic'):
    d61=vehicle=='d61-envelope'
    scale=4 if d61 else 1
    g=Grid(48,40,.25*scale)
    data=np.zeros(g.shape)
    m=Mobility()
    if d61:
        # Conservative box from the existing EU brochure configuration.
        # Motion limits and origin-at-envelope-center are scenario assumptions.
        m=Mobility(length_m=5.55,width_m=3.25,effective_track_spacing_m=1.9,
                   min_moving_radius_m=4,max_track_mps=1.2,clearance_m=.15)
    start=Pose2(2*scale,2*scale,0)
    if name=='reverse':goal=Pose2(1*scale,2*scale,0);start=Pose2(4*scale,2*scale,0)
    elif name=='pivot':
        start=Pose2(5*scale,5*scale,0);goal=Pose2(start.x_m,start.y_m,math.pi/2)
        m=Mobility(**{**asdict(m),'allow_pivot':True,'allow_counter_rotation':True})
    elif name=='turn':goal=Pose2(6*scale,5*scale,math.pi/2)
    elif name=='obstacle':
        data[:23,20:23]=1
        goal=Pose2(9*scale,7*scale,0)
    elif name=='blocked':
        data[:,20:23]=1
        goal=Pose2(9*scale,2*scale,0)
    else:goal=Pose2(7*scale,2*scale,0)
    return Costmap(g,data),start,goal,m


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--scenario',choices=('straight','reverse','pivot','turn','obstacle','blocked'),default='turn')
    p.add_argument('--vehicle',choices=('synthetic','d61-envelope'),default='synthetic')
    p.add_argument('--plot',action='store_true')
    a=p.parse_args(argv)
    if a.output.exists():raise FileExistsError(a.output)
    c,start,goal,m=scenario(a.scenario,a.vehicle)
    config=SearchConfig(primitive_length_m=.5 if a.vehicle=='synthetic' else 1,
                        timeout_s=10,max_expansions=10000)
    search=plan_freespace(c,start,goal,m,config)
    report={'schema_version':1,'scenario':a.scenario,'vehicle':a.vehicle,'calibrated':False,
            'map_source':'synthetic known free/blocked occupancy; not lidar/camera',
            'mobility':asdict(m),'search_config':asdict(config),'grid':asdict(c.grid),
            'start':asdict(start),'goal':asdict(goal),'planning_status':search.status,
            'planning_runtime_s':search.runtime_s,'expansions':search.expansions,
            'tracking_status':'not_run','fuel_or_energy_prediction':None}
    history=();planned=np.empty((0,3));actual=np.empty((0,5))
    if search.plan is not None:
        plan=search.plan
        planned=np.array([[plan.start.x_m,plan.start.y_m,plan.start.yaw_rad]]+
                         [[s.end.x_m,s.end.y_m,s.end.yaw_rad] for s in plan.segments])
        begin=time.perf_counter()
        final,history,status=rollout(plan,c,plant=TrackPlant(),max_steps=1500)
        elapsed=time.perf_counter()-begin
        actual=np.array([[s.pose.x_m,s.pose.y_m,s.pose.yaw_rad,s.drive.speed_mps,s.drive.yaw_rate_rps] for s,d in history])
        report.update(tracking_status=status,tracking_walltime_s=elapsed,
            simulated_duration_s=final.stamp_s,steps=len(history),
            final_state=asdict(final),position_error_to_requested_goal_m=math.hypot(final.pose.x_m-goal.x_m,final.pose.y_m-goal.y_m),
            yaw_error_to_requested_goal_rad=abs(wrap(final.pose.yaw_rad-goal.yaw_rad)),
            command_capability_violations=sum(not m.permits(d.command) for _,d in history),
            pivot_segments=sum(s.gear==0 for s in plan.segments),
            reverse_segments=sum(s.gear<0 for s in plan.segments),
            stopped_phase_transitions=sum(d.status=='phase_stopped' for _,d in history))
    a.output.mkdir(parents=True)
    (a.output/'navigation.json').write_text(json.dumps(report,indent=2)+'\n')
    np.savez_compressed(a.output/'navigation.npz',cost=c.cost,planned=planned,actual=actual,
                        commands=np.array([[d.command.speed_mps,d.command.yaw_rate_rps] for _,d in history],dtype=float).reshape(-1,2))
    if a.plot:
        import matplotlib.pyplot as plt
        from matplotlib.patches import Rectangle
        fig,ax=plt.subplots(figsize=(9,7),layout='constrained')
        b=c.grid.bounds
        ax.imshow(c.cost,origin='lower',extent=[b.xmin_m,b.xmax_m,b.ymin_m,b.ymax_m],cmap='Greys',vmin=0,vmax=1)
        if len(planned):ax.plot(planned[:,0],planned[:,1],'--',label='Planned center path')
        if len(actual):
            ax.plot(actual[:,0],actual[:,1],label='Lagged tracked plant')
            for x,y,yaw,_,_ in actual[::max(1,len(actual)//10)]:
                from matplotlib.transforms import Affine2D
                box=Rectangle((-m.length_m/2,-m.width_m/2),m.length_m,m.width_m,fill=False,alpha=.4)
                box.set_transform(Affine2D().rotate(yaw).translate(x,y)+ax.transData);ax.add_patch(box)
        ax.scatter([start.x_m,goal.x_m],[start.y_m,goal.y_m],marker='x',label='Start / requested goal')
        ax.set(xlabel='Site x (m)',ylabel='Site y (m)',aspect='equal',title=f'Tracked navigation: {a.scenario} | {search.status} / {report["tracking_status"]}')
        ax.legend();fig.savefig(a.output/'navigation.png',dpi=160);plt.close(fig)
    print(json.dumps({k:report[k] for k in ('planning_status','tracking_status','expansions')}))
    return 0 if search.plan is not None and report['tracking_status']=='complete' else 2


if __name__=='__main__':raise SystemExit(main())
