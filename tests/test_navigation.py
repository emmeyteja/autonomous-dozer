from dataclasses import replace
import math
import numpy as np
import pytest
from autonomous_dozer.domain import Grid
from autonomous_dozer.motion import Mobility, Pose2, Drive, TrackPlant, VehicleState, advance
from autonomous_dozer.freespace import Costmap, SearchConfig, plan_freespace, elevation_costmap
from autonomous_dozer.tracking import TrackedController, rollout


def world():
    return Costmap(Grid(48,40,0.25),np.zeros((40,48)))


def test_tracked_exact_arc_and_track_signs():
    m=Mobility(allow_pivot=True,allow_counter_rotation=True)
    assert m.tracks(Drive(0,0.8))==pytest.approx((-0.2,0.2))
    p=advance(Pose2(0,0,0),Drive(1,1),math.pi/2)
    assert (p.x_m,p.y_m,p.yaw_rad)==pytest.approx((1,1,math.pi/2))
    assert not Mobility().permits(Drive(0,0.2))
    assert not Mobility().permits(Drive(0.1,0.5))
    assert not Mobility(allow_reverse=False).permits(Drive(-0.1,0))
    with pytest.raises(ValueError): Mobility(allow_pivot=True)


def test_box_checks_corner_and_unknown():
    c=world();data=c.cost.copy();data[10,10]=1;c=replace(c,cost=data)
    m=Mobility(length_m=2,width_m=1,clearance_m=0)
    assert math.isinf(c.footprint_cost(Pose2(2,2,math.pi/4),m))
    assert math.isinf(c.footprint_cost(Pose2(0,0,0),m))
    data[:]=np.nan
    assert math.isinf(replace(c,cost=data).footprint_cost(Pose2(5,5,0),m))


def test_swept_collision_not_only_endpoints():
    c=world();a=c.cost.copy();a[:,20]=1;c=replace(c,cost=a)
    m=Mobility(length_m=.4,width_m=.3,clearance_m=0)
    assert math.isfinite(c.footprint_cost(Pose2(3,5,0),m))
    assert math.isfinite(c.footprint_cost(Pose2(7,5,0),m))
    assert math.isinf(c.swept_cost(Pose2(3,5,0),Drive(1,0),4,m))


def test_measured_elevation_unknown_slope_and_uncertainty():
    g=Grid(8,8,.25);h=np.zeros(g.shape);seen=np.ones(g.shape,dtype=bool)
    seen[2,2]=False;h[5:,5:]=2
    c=elevation_costmap(g,h,seen,0.02)
    assert np.isnan(c.cost[2,2]) and np.isnan(c.cost[2,3])
    assert c.cost[4,5]==1
    assert c.cost[0,0]<1
    assert np.isnan(elevation_costmap(g,h,seen,.2).cost).all()


@pytest.mark.parametrize('reverse',[False,True])
def test_straight_search_and_closed_loop(reverse):
    c=world();start=Pose2(3,4,0);goal=Pose2(6 if not reverse else 1.5,4,0)
    r=plan_freespace(c,start,goal,Mobility())
    assert r.status=='success'
    assert all(r.plan.mobility.permits(s.drive) for s in r.plan.segments)
    if reverse: assert any(s.gear<0 for s in r.plan.segments)
    end,history,status=rollout(r.plan,c,max_steps=200)
    assert status=='complete', (status,end,len(history))
    assert math.hypot(end.pose.x_m-goal.x_m,end.pose.y_m-goal.y_m)<.4


def test_pivot_plan_and_execution():
    c=world();m=Mobility(allow_pivot=True,allow_counter_rotation=True)
    r=plan_freespace(c,Pose2(5,5,0),Pose2(5,5,math.pi/2),m)
    assert r.status=='success'
    assert any(s.gear==0 for s in r.plan.segments)
    end,h,status=rollout(r.plan,c,max_steps=200)
    assert status=='complete', (status,end,len(h))


def test_no_pivot_turn_and_execution():
    c=world();m=Mobility()
    r=plan_freespace(c,Pose2(2,2,0),Pose2(6,5,math.pi/2),m,SearchConfig(timeout_s=20))
    assert r.status=='success'
    assert all(s.gear!=0 for s in r.plan.segments)
    end,h,status=rollout(r.plan,c,max_steps=400)
    assert status=='complete', (status,end,len(h))


def test_budget_invalid_goal_and_stale_map():
    c=world();m=Mobility();s=Pose2(2,2,0);g=Pose2(8,6,0)
    assert plan_freespace(c,s,g,m,SearchConfig(max_expansions=1)).status=='expansion_limit'
    assert plan_freespace(c,s,Pose2(0,0,0),m).status=='invalid_goal'
    p=plan_freespace(c,s,Pose2(4,2,0),m).plan;controller=TrackedController(p)
    state=VehicleState(s)
    assert controller.update(state,c,2,.2).status=='stale_state'
    assert controller.update(replace(state,stamp_s=2),c,2,.2).status=='stale_map'
    assert controller.update(state,replace(c,revision=1),0,.2).status=='replan_required'
    assert controller.update(replace(state,frame_id='wrong'),c,0,.2).status=='frame_mismatch'


def test_track_lag_and_gain_are_explicit_not_instant_velocity():
    m=Mobility();s=VehicleState(Pose2(3,3,0))
    out=TrackPlant(left_gain=.9,right_gain=.9).step(s,Drive(.5,0),m,.1)
    assert 0<out.drive.speed_mps<.5
    assert out.stamp_s==.1
    assert s.drive==Drive()


def test_obstacle_route_checks_every_swept_primitive():
    from autonomous_dozer.navigation_cli import scenario
    c,s,g,m=scenario('obstacle')
    r=plan_freespace(c,s,g,m,SearchConfig(timeout_s=20))
    assert r.status=='success'
    assert all(math.isfinite(c.swept_cost(p.start,p.drive,p.duration_s,m)) for p in r.plan.segments)
    assert any(p.end.y_m>6 for p in r.plan.segments)


def test_blocked_map_returns_no_executable_partial_plan():
    c=world();data=c.cost.copy();data[:,20:23]=1;c=replace(c,cost=data)
    r=plan_freespace(c,Pose2(2,2,0),Pose2(9,2,0),Mobility(),SearchConfig(max_expansions=100))
    assert r.status=='expansion_limit' and r.plan is None


def test_model_rejects_nonfinite_contracts_and_impossible_pivots():
    for value in (float('nan'),float('inf'),-1):
        with pytest.raises(ValueError):Mobility(max_forward_mps=value)
    with pytest.raises(ValueError):Pose2(0,0,float('nan'))
    with pytest.raises(ValueError):Drive(float('inf'),0)
    m=Mobility(min_moving_radius_m=.1,effective_track_spacing_m=1)
    assert not m.permits(Drive(.1,1))  # Counter-rotating tracks forbidden.


def test_yaw_curvature_and_rate_limits_during_transitions():
    c=world();m=Mobility();p=plan_freespace(c,Pose2(2,2,0),Pose2(5,4,1.0),m).plan
    _,history,status=rollout(p,c,max_steps=600)
    assert status=='complete'
    previous=Drive()
    for state,decision in history:
        u=decision.command
        assert m.permits(u)
        assert abs(u.speed_mps-previous.speed_mps)<=m.max_accel_mps2*.2+1e-8
        assert abs(u.yaw_rate_rps-previous.yaw_rate_rps)<=m.max_yaw_accel_rps2*.2+1e-8
        if decision.status=='phase_stopped':
            assert abs(state.drive.speed_mps)<=.025 and abs(state.drive.yaw_rate_rps)<=.03
        previous=u


def test_plan_contract_rejects_discontinuity_and_false_goal():
    from autonomous_dozer.freespace import Segment
    c=world();p=plan_freespace(c,Pose2(2,2,0),Pose2(4,2,0),Mobility()).plan
    with pytest.raises(ValueError):replace(p,achieved_goal=Pose2(0,0,0))
    with pytest.raises(ValueError):replace(p,requested_goal=Pose2(9,9,0))
    with pytest.raises(ValueError):Segment(Pose2(0,0,0),Pose2(2,0,0),Drive(.5,0),1)


def test_zero_length_goal_and_future_timestamp_are_explicit():
    c=world();s=Pose2(2,2,0);p=plan_freespace(c,s,s,Mobility()).plan
    assert p.segments==()
    controller=TrackedController(p)
    assert controller.update(VehicleState(s),c,0,.1).status=='complete'
    assert controller.update(VehicleState(s,stamp_s=1),c,0,.1).status=='stale_state'


@pytest.mark.parametrize('plant',[TrackPlant(lag_s=.3),TrackPlant(left_gain=.95,right_gain=1.)])
def test_feedback_tracking_with_lag_or_asymmetric_gain_mismatch(plant):
    c=world();p=plan_freespace(c,Pose2(2,3,0),Pose2(6,3,0),Mobility()).plan
    end,history,status=rollout(p,c,plant=plant,max_steps=400)
    assert status=='complete'
    assert math.hypot(end.pose.x_m-6,end.pose.y_m-3)<.2
    assert all(p.mobility.permits(decision.command) for _,decision in history)


def test_navigation_cli_artifacts_and_no_overwrite(tmp_path):
    import json
    from autonomous_dozer.navigation_cli import main
    output=tmp_path/'navigation'
    assert main(['--scenario','straight','--output',str(output)])==0
    report=json.loads((output/'navigation.json').read_text())
    assert report['tracking_status']=='complete' and not report['calibrated']
    assert report['fuel_or_energy_prediction'] is None
    assert report['command_capability_violations']==0
    assert np.load(output/'navigation.npz')['commands'].shape[1]==2
    with pytest.raises(FileExistsError):
        main(['--scenario','straight','--output',str(output)])


def test_planning_deadline_returns_no_partial_path():
    c=world()
    r=plan_freespace(c,Pose2(2,2,0),Pose2(8,6,0),Mobility(),SearchConfig(timeout_s=1e-9))
    assert r.status=='timeout' and r.plan is None


def test_forward_only_turn_uses_no_reverse_or_pivot_primitives():
    c=world();m=Mobility(allow_reverse=False)
    r=plan_freespace(c,Pose2(5,5,0),Pose2(4,7,math.pi),m,SearchConfig(timeout_s=20))
    assert r.status=='success'
    assert all(s.drive.speed_mps>0 for s in r.plan.segments)


def test_measured_stop_before_forward_reverse_cusp():
    from autonomous_dozer.freespace import Segment,MotionPlan
    m=Mobility();start=Pose2(3,3,0);middle=Pose2(4,3,0);end=Pose2(3.5,3,0)
    p=MotionPlan((Segment(start,middle,Drive(.5,0),2),Segment(middle,end,Drive(-.5,0),1)),
                 start,end,end,'site',0,0,m,.2,.15)
    final,history,status=rollout(p,world(),max_steps=300)
    assert status=='complete'
    assert any(d.command.speed_mps>0 for _,d in history) and any(d.command.speed_mps<0 for _,d in history)
    assert any(d.status=='phase_stopped' and abs(s.drive.speed_mps)<=.025 for s,d in history)
    assert abs(final.pose.x_m-end.x_m)<.15
