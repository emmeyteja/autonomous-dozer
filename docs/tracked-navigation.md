# Capability-aware tracked free-space navigation

Implemented under #16, 19 December 2026. A planar research navigation slice of #7/#8/#9/#11; not full earthwork planning, calibrated terramechanics, hardware control or an RL policy. See [method-selection review](earthmoving-method-selection.md) for the broader research direction.

## Why these algorithms

Use pose-aware Hybrid-A* or a precomputed state lattice for constrained point-A-to-B navigation. Two-dimensional point A* alone cannot establish that a long dozer can turn or clear its corners. The current implementation is **bounded continuous-pose Hybrid-A*** with quantized XY/yaw/direction keys and tracked constant-twist primitives. It is not a precomputed lattice, an optimality guarantee or a Nav2 plugin. Upstream [Smac planning documentation](https://github.com/ros-navigation/navigation2/blob/main/nav2_smac_planner/README.md) provides a production-oriented integration/comparison candidate.

The deterministic controller is **sampled receding-horizon shooting MPC**: enumerate bounded body-twist demands, predict first-order actuator lag, reject collision/capability violations including a braking tail, and score path/heading progress and command change. It includes a pure-pursuit-style lookahead to form the nominal demand; it is not bicycle-model tracking. It is not stochastic MPPI, nonlinear force MPC or learning. Later compare against Nav2 MPPI with an appropriate identified tracked model; [MPPI reference](https://github.com/ros-navigation/navigation2/blob/main/nav2_mppi_controller/README.md).

`motion.py` uses `v=(vR+vL)/2`, `w=(vR-vL)/b_effective` and exact constant-twist SE(2) integration. No tire steering angle or wheelbase is used. The effective track spacing is an identification parameter. Actual tracked turning involves lateral shearing, slip and steering resistance: the included lag/per-track gain/lateral drift plant is only an explicit approximation. It does not implement the force dynamics of Wong/Chiang or calculate fuel.

## Machine capabilities

`Mobility` independently specifies pivot permission, reverse permission, counter-rotation permission, minimum **moving** turn radius, forward/reverse/track/yaw-rate limits, acceleration limits, conservative rectangular footprint and clearance. Counter-rotation permission is required for pivoting, but does not require using pivots. A physical pivot capability can be disabled in loaded/soil-sensitive operating profiles.

Moving-turn radius and no-counter-rotation constraints are checked on both planning primitives and controller outputs. Full footprint tests use oriented-box versus raster-cell separating axes; swept nominal arcs add an inflation bound between samples, including rotation of corners. Unknown, occupied or out-of-map cells block navigation. This is geometric collision checking on a static planar raster, not rollover, support or dynamic-person safety validation.

The planner returns success with explicit achieved/requested goal and tolerance, or `invalid_start`, `invalid_goal`, `no_path`, `timeout` or `expansion_limit` with **no partial executable plan**. Discretization/budget failure is not proof no physical path exists. It does not silently join the last point to the requested pose. Search keys are approximate; completeness/optimality is not claimed.

Identical constant-twist segments are merged into phases. The conservative baseline stops at curvature changes, pivot/translation changes and forward/reverse cusps. Serialized trajectories use acceleration-bounded triangular/trapezoidal time profiles with zero speed at phase joins. The controller follows the same phases using measured state and a latched stopping phase; it reports settled-outside-tolerance rather than driving indefinitely after overshoot. This stop-and-go baseline is intentionally less efficient than a future validated continuous-curvature optimizer.

## Run without ROS

```bash
python -m autonomous_dozer.navigation_cli --scenario obstacle --output outputs/nav-obstacle --plot
python -m autonomous_dozer.navigation_cli --scenario pivot --output outputs/nav-pivot --plot
python -m autonomous_dozer.navigation_cli --scenario turn --output outputs/nav-no-pivot --plot
python -m autonomous_dozer.navigation_cli --vehicle d61-envelope --scenario straight --output outputs/nav-d61 --plot
```

Other scenarios: `straight`, `reverse`, `blocked`. Output directories must be new. JSON contains the entire mobility/search configuration, map source, planner result, tracking result, final errors and constraint counts. NPZ contains costmap, planned poses, actual states and commands. Optional PNG shows the paths and footprints. Exit 2 indicates planning/tracking failure. Fuel/energy is explicitly null. Synthetic small-vehicle cases do not demonstrate full-size dozer performance.

The D61 option uses the existing sourced European overall length, blade width and track-spacing metadata as a **fixed neutral-blade box envelope**. Its origin, moving-turn limits, lag and speed settings are uncalibrated scenario assumptions. Pivot capability is never inferred from the OEM dimensions. `assets/d61-envelope.obj` is project-authored meter-scale box geometry, **not OEM CAD**, with provenance/limitations in `assets/d61-envelope.json`. It has no calibrated inertia, COM or cylinder linkage. The planner box is unsuitable for an angled/raised implement unless replaced by a verified enclosing envelope.

## Elevation-to-costmap boundary

`elevation_costmap` consumes measured height, observed mask and uncertainty arrays, rejecting high-uncertainty/unknown support and excessive cardinal-neighbor slope. It does not invoke the unpromoted cone/ridge estimator or expose hidden truth to perception. It is a small terrain-cost adapter, not a complete elevation mapper, camera/lidar renderer, 3D obstacle detector or stability model. Unknown cardinal neighbors remain blocked. Keep obstacle/exclusion perception and implement self-filtering separate.

The navigation demos deliberately use labeled synthetic occupancy ground truth. `rollout` explicitly republishes the static simulator map as fresh; runtime users must supply genuinely current observations. This helper must not be used to refresh timestamps of stale real sensor data.

## Real ROS 2 / Autoware interfaces

The optional `ros_navigation_node` imports ROS only when started. Verified locally against installed ROS 2 Jazzy and `autoware_planning_msgs` 1.13.0; the interface manifest records message hashes. It is not a full Autoware workspace lock or a compatibility claim for every release.

- Input `/dozer/costmap`: `nav_msgs/OccupancyGrid`, reliable transient-local map QoS. Values -1 unknown; >=65 blocked by default; other values retain soft cost. Axis-aligned map origin only, with explicit rejection of rotated grids.
- Input `/localization/kinematic_state`: `nav_msgs/Odometry`, sensor-data QoS. Frame must match the map; body twist must be in `base_link`. The current planar adapter explicitly rejects nonzero z, roll/pitch and lateral velocity; it does not silently flatten real uneven-ground motion. A future 2.5D state adapter must preserve attitude/support for implement control.
- Input `/planning/goal_pose`: `geometry_msgs/PoseStamped`, in the same local planning frame. No implicit TF conversion.
- Output `/planning/trajectory`: real `autoware_planning_msgs/Trajectory` with stamped frame, time, signed speed, heading rate and acceleration. Wheel-angle fields are unused zero for this tracked configuration; incompatible Ackermann consumers must not interpret them as meaningful steering references.
- Output `/dozer/control/reference`: `geometry_msgs/TwistStamped`, body linear.x (m/s), angular.z (rad/s). This is a **research reference**, not a production command envelope. It deliberately does not publish to an Ackermann control-command topic or write CAN.
- Output `/dozer/navigation/status`: JSON carried in `std_msgs/String` for diagnostics. A typed work/execution interface is still part of #9/#10.

Stop the competing planning publisher before using this standalone node on `/planning/trajectory`. It has a single reference writer. Bounded planning runs in a worker so the ROS control timer is not synchronously blocked by search. Map content/frame changes or a new goal invalidate the controller; the node requests a stop and waits for measured standstill before adopting a new plan. Unchanged map content can arrive with fresh acquisition timestamps without changing geometry revision. Frame mismatch, missing/stale inputs, invalid maps and planning failure emit stop references/status. Downstream authority/expiry/watchdog behavior is still required; ordinary stamped Twist is not that guarantee.

```bash
source /opt/ros/jazzy/setup.bash
# Use a Python environment compatible with the installed ROS Python ABI.
python -m autonomous_dozer.ros_navigation_node
# A local-only actual ROS topic smoke loop, with no hardware adapter:
ROS_DOMAIN_ID=77 python scripts/ros_navigation_smoke.py
python -m pytest tests/test_ros_navigation.py -q
```

The smoke loop starts the real node and a simulated tracked plant, exchanges actual map/odometry/goal/trajectory/reference/status messages, replaces a goal while moving, stops/replans, then checks goal completion. Use an unused ROS domain. CPU CI skips ROS tests when generated messages are not installed; that skip is not a ROS integration pass. No CAN, hydraulic output, Trimble changes or safety certification are claimed.

## Universal architecture and remaining work

Share calibrated sensing/terrain, spatial job definitions, phase-aware work contracts, evaluation and supervision across dozer and loader research. Keep **motion-model-specific** planning primitives/tracking and **tool-specific** blade/bucket controllers behind their own adapters. An articulated loader needs articulation state/limits and its own model; it must not be forced into these tracked equations. Current modules implement the tracked adapter only.

A policy/optimizer proposes attack XY/yaw, pass order, cut depth/length and implement reference profiles. The shared validator/executor retains authority. Soil backends must return terrain change, tool/body reaction wrench, material carried/spilled, timestamps and validity; sensor backends must expose actual point clouds/images with pose/intrinsic calibration and acquisition time. MuJoCo, Isaac/Newton or Chrono integration should implement these boundaries. Avoid double-counting forces or allowing two engines to integrate the same rigid body. Simulator truth remains available only to training/evaluation branches.

Still planned: convex-polygon/spatial-surface grading jobs; dynamic obstacles and verified terrain support; validated dynamic-pass blade execution; load-dependent dynamics identification; actual lidar/camera simulation; calibrated fuel/hydraulic/soil energy; ROS command envelopes/gates; learned models and end-to-end policies. Current free-space results are the locomotion baseline, not completed autonomous earthmoving.
