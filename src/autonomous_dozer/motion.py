"""Planar tracked/skid-steer contracts. SI units; x forward, y left, yaw CCW.

This is a nominal kinematic model with a separately parameterized lag/slip plant,
not a force-based terramechanics solver. No bicycle/steering-angle equations.
"""
from dataclasses import dataclass
import math
from .domain import positive


def wrap(angle):
    return (angle+math.pi) % (2*math.pi)-math.pi


@dataclass(frozen=True)
class Pose2:
    x_m: float
    y_m: float
    yaw_rad: float

    def __post_init__(self):
        if not all(math.isfinite(v) for v in (self.x_m, self.y_m, self.yaw_rad)):
            raise ValueError('Pose must be finite')
        object.__setattr__(self, 'yaw_rad', wrap(self.yaw_rad))


@dataclass(frozen=True)
class Drive:
    speed_mps: float = 0.0
    yaw_rate_rps: float = 0.0

    def __post_init__(self):
        if not all(math.isfinite(v) for v in (self.speed_mps, self.yaw_rate_rps)):
            raise ValueError('Drive must be finite')


@dataclass(frozen=True)
class Mobility:
    # Reference origin is the center of a conservative chassis + implement box.
    length_m: float = 1.0
    width_m: float = 0.6
    effective_track_spacing_m: float = 0.5
    allow_reverse: bool = True
    allow_pivot: bool = False
    allow_counter_rotation: bool = False
    min_moving_radius_m: float = 1.0
    max_forward_mps: float = 0.8
    max_reverse_mps: float = 0.5
    max_track_mps: float = 1.2
    max_yaw_rate_rps: float = 0.8
    max_accel_mps2: float = 0.6
    max_yaw_accel_rps2: float = 1.2
    clearance_m: float = 0.05

    def __post_init__(self):
        for name, value in self.__dict__.items():
            if name.startswith('allow_'):
                if type(value) is not bool:
                    raise ValueError(f'{name} must be bool')
            elif name == 'clearance_m':
                if not math.isfinite(value) or value < 0:
                    raise ValueError('clearance must be nonnegative')
            else:
                positive(name, value)
        if self.allow_pivot and not self.allow_counter_rotation:
            raise ValueError('Pivot requires counter-rotating tracks')

    def tracks(self, drive):
        offset = self.effective_track_spacing_m*drive.yaw_rate_rps/2
        return drive.speed_mps-offset, drive.speed_mps+offset

    def permits(self, drive, tolerance=1e-8):
        v, w = drive.speed_mps, drive.yaw_rate_rps
        left, right = self.tracks(drive)
        if v < -tolerance and not self.allow_reverse:
            return False
        if not (-self.max_reverse_mps-tolerance <= v <= self.max_forward_mps+tolerance):
            return False
        if abs(w) > self.max_yaw_rate_rps+tolerance or max(abs(left), abs(right)) > self.max_track_mps+tolerance:
            return False
        if abs(v) <= tolerance:
            return abs(w) <= tolerance or self.allow_pivot
        if abs(w) > abs(v)/self.min_moving_radius_m+tolerance:
            return False
        return self.allow_counter_rotation or left*right >= -tolerance


def advance(pose, drive, dt_s):
    """Exact constant body-twist integration for differential/tracked motion."""
    positive('dt_s', dt_s)
    v, w, yaw = drive.speed_mps, drive.yaw_rate_rps, pose.yaw_rad
    if abs(w) < 1e-10:
        return Pose2(pose.x_m+v*dt_s*math.cos(yaw), pose.y_m+v*dt_s*math.sin(yaw), yaw)
    end = yaw+w*dt_s
    return Pose2(pose.x_m+v/w*(math.sin(end)-math.sin(yaw)),
                 pose.y_m-v/w*(math.cos(end)-math.cos(yaw)), end)


@dataclass(frozen=True)
class VehicleState:
    pose: Pose2
    drive: Drive = Drive()
    stamp_s: float = 0.0
    frame_id: str = 'site'

    def __post_init__(self):
        if not math.isfinite(self.stamp_s) or self.stamp_s < 0 or not self.frame_id:
            raise ValueError('State needs valid time and frame')


@dataclass(frozen=True)
class TrackPlant:
    lag_s: float = 0.15
    left_gain: float = 1.0
    right_gain: float = 1.0
    lateral_slip_mps: float = 0.0

    def __post_init__(self):
        for name in ('lag_s', 'left_gain', 'right_gain'):
            positive(name, getattr(self, name))
        if not math.isfinite(self.lateral_slip_mps):
            raise ValueError('Slip must be finite')

    def step(self, state, command, mobility, dt_s):
        if not mobility.permits(command):
            raise ValueError('Command violates mobility capabilities')
        positive('dt_s', dt_s)
        old = mobility.tracks(state.drive)
        desired = mobility.tracks(command)
        alpha = -math.expm1(-dt_s/self.lag_s)
        tracks = tuple(a+alpha*(b*gain-a) for a,b,gain in
                       zip(old, desired, (self.left_gain,self.right_gain)))
        actual = Drive(sum(tracks)/2, (tracks[1]-tracks[0])/mobility.effective_track_spacing_m)
        # Midpoint twist approximates the continuously changing actuator speed.
        mid = Drive((actual.speed_mps+state.drive.speed_mps)/2,
                    (actual.yaw_rate_rps+state.drive.yaw_rate_rps)/2)
        p = advance(state.pose, mid, dt_s)
        p = Pose2(p.x_m-math.sin(p.yaw_rad)*self.lateral_slip_mps*dt_s,
                  p.y_m+math.cos(p.yaw_rad)*self.lateral_slip_mps*dt_s, p.yaw_rad)
        return VehicleState(p, actual, state.stamp_s+dt_s, state.frame_id)
