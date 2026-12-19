# Retrofit dozer architecture and publication plan

Design proposal, 13 December 2026. Existing implementation ends at independent CPU perception/estimation/evaluation and heightmap transport modules. This document specifies future work; it does not describe an implemented Autoware or CAN integration.

## Decision and research scope

Build an Autoware-integrated earthwork extension with a ROS-independent algorithm core. Use a Komatsu D61EX-24 as the initial geometric reference, separate machine capabilities from algorithms, and retain the existing dual-GNSS Trimble solution as the initial hydraulic blade authority. A different physical retrofit remains possible by replacing the machine profile and verified hardware adapter.

The proposed research question is: **Can uncertainty-aware, receding-horizon selection of attack poses and material-transfer passes improve target-surface convergence under partial observations while respecting tracked-vehicle, blade and command-authority constraints?** Autoware integration is a reproducibility and deployment contribution; interface reuse by itself is not the scientific novelty. These are hypotheses, not established novelty or results. Prior grading work already covers learning, localization uncertainty, blade optimization and maneuver generation.

A first paper can study deterministic receding-horizon pass generation and execution with observation uncertainty. Add hierarchical RL only after that baseline is measurable. Do not delay a coherent first study for a full hydraulic-control replacement. A possible later paper title is *Uncertainty-Aware Receding-Horizon Earthwork Planning with Learned Attack-Pose Selection for Retrofitted Tracked Dozers*.

## Research basis and machine choice

- **D61 reference:** retain the existing European Stage V profile: 3.250 m blade width, 1.195 m blade face height, 3.4 m³ rated blade capacity, 1.900 m track center spacing and 18,550 kg configured operating mass. These belong to the cited configuration, not every D61 or an identified retrofit. Rated volume is not calibrated effective carrying capacity. Do not combine regional dimensions or assume an EX is an EXi. [Official EU brochure](https://www.komatsu.eu/Assets/GetBrochureByProductName.aspx?id=D61EX%2FPX-24&langID=en).
- **Blade sensing/control precedent:** Komatsu's 2013 D61EXi/PXi-23 report describes GNSS/IMU and lift/tilt/angle cylinder-stroke sensing. It supports the architecture, not D61-24 linkage parameters or a retrofit CAN protocol. It is an older verified reference, not confirmation of the recent paper previously mentioned. [Komatsu report](https://www.komatsu.jp/en/-/media/home/aboutus/innovation/technology/techreport/2013/en/166_e02.pdf?hash=7289DB874EA97EA8781398CC0D056A07&rev=0dd9c6347d9c4780a5e4b6ac408be5fb).
- **Online elevation and load feedback:** Mononen et al., AIM 2022, combine online lidar terrain mapping and blade-load control on a commercial machine, while the operator drives. This supports terrain-preview and load-aware blade references, not a claim of full autonomous navigation. [Research record](https://researchportal.tuni.fi/en/publications/semi-autonomous-bulldozer-blade-control-using-real-time-terrain-m/).
- **Learning precedents:** Miron et al.'s real-world grading study and AG2U use simulation/scaled prototypes; AG2U explicitly studies localization uncertainty. They are required baselines/related work. Neither is evidence of a public calibrated D61 digital twin. [IROS study](https://arxiv.org/abs/2206.06091), [AG2U](https://arxiv.org/abs/2208.02595).
- **Higher-fidelity blade model:** Zhang et al., published January 2026, use Chrono::Vehicle/FSI data, a neural reduced-order model and gradient optimization of blade height/pitch. The paper's vehicle is a four-wheel Gator with a blade, not a tracked D61; its method is relevant but actuator ranges and dynamics must not be copied. This method is not RL. [Author paper, section 2.1](https://uwsbel.github.io/Autonomous-Leveling/assets/paper.pdf), [code](https://github.com/uwsbel/Autonomous-Leveling/).
- **Other essential comparisons:** Kuzu et al. optimize grading paths using a genetic algorithm and a sand model; Bettemir's 2026 electric-dozer study generates excavation/transport/dump/return maneuvers with power limits. Gao et al.'s 2026 scene-graph DRL paper concerns transition navigation, a different task from choosing a soil attack. [Kuzu](https://www.jstage.jst.go.jp/article/ieejjia/9/5/9_497/_article), [Bettemir](https://doi.org/10.1002/rob.70167), [Gao](https://doi.org/10.1016/j.autcon.2025.106617).

The reviewed sources justify a D61-based research reference with separately calibrated soil and drive models; they do not establish that D61 has the largest open RL dataset among all OEMs. CAT D6N remains an alternative profile. Do not fork the planning algorithm for each brand.

## End-to-end data flow

```mermaid
flowchart TD
  S[Lidar, cameras, GNSS, IMU, machine telemetry] --> P[Time alignment, calibration and self filtering]
  P --> L[Localization and blade-edge state]
  P --> O[Objects, obstacles and exclusion zones]
  P --> M[Measured elevation map and uncertainty]
  L --> M
  M --> W[Versioned world model]
  O --> W
  L --> W
  J[Design surface and job boundaries] --> W
  W --> E[Cut/fill allocation and next-pass candidates]
  R[Optional RL attack-pose proposals] --> E
  E --> V[Material, terrain and full-footprint validation]
  V --> X[Work executor and authority supervisor]
  X --> T[Timed vehicle trajectory]
  X --> B[Blade intent along path]
  T --> C[Tracked trajectory controller]
  C --> G[Tracked command gate]
  B --> A[Single blade authority adapter]
  G --> H[Vehicle CAN adapter and retrofit ECU]
  A --> TR[Current: external Trimble controller]
  A -. exclusive future mode .-> HY[Future: cylinder-feedback controller]
  H --> F[Measured execution feedback]
  TR --> F
  HY --> F
  F --> L
  F --> X
  F --> M
  SAFE[Independent stop/override hardware] --> H
```

The supervisor controls authorization, not perception truth. The machine feedback path is mandatory: command acceptance, achieved state and task completion are different observations.

## Perception, localization and elevation maps

Use time-synchronized lidar, front/rear obstacle sensing, GNSS/IMU, track telemetry and blade state. Cameras can support object semantics; pile geometry must not depend on a camera classifier alone. Remove returns from the machine/blade using its current geometry; deskew scans. Separate people, vehicles, overhangs and vertical obstructions from the ground representation. A 2.5D map alone cannot establish free 3D space.

Maintain `map` in a surveyed site frame, continuous `odom`, `base_link`, sensor frames and blade/left-edge/right-edge frames. Record GNSS lever arms, antenna placement, vertical datum and design-surface transform. Two antennas do not by themselves supply every degree of body/blade attitude. Existing Trimble blade antennas must not silently be treated as a body GNSS pair. Fuse body IMU and appropriate localization measurements with covariance; reject frame/datum inconsistencies.

Use a rolling local multilevel grid and tiled persistent site map. Proposed starting resolutions are 0.10 m locally and 0.25 m for site planning, to be tuned against sensing, latency and job tolerance. Resolution is not grade accuracy. Store measured elevation, variance, observation/validity mask, measurement age, surface-change epoch, slope, roughness, traversability, exclusion mask, target elevation and grade error. Keep inferred and predicted post-pass terrain in distinct layers with provenance. Store common localization bias/covariance separately from independent cell noise.

After blade contact, invalidate or age affected observations and rescan them; do not average pre-cut terrain into a changed surface. Unknown terrain is not zero elevation or known free space. Near the planned contact corridor, excessive uncertainty must trigger a new viewpoint, shortened pass or pause. Existing cone/ridge estimates can propose volume/shape information but have not passed promotion and cannot overwrite measurements. Handle arbitrary observed pile footprints directly; unsupported shape is not permission to assume a cone.

`grid_map` is a suitable representation candidate; its mapping reference incorporates pose and measurement uncertainty. Reuse its concepts/interfaces after verifying a ROS 2 build and version, rather than assuming the historical mapper is drop-in compatible. [Grid map](https://github.com/ANYbotics/grid_map), [elevation mapping reference](https://github.com/ANYbotics/elevation_mapping).

## Dynamic pass generation

Define the job as a spatial design surface `z_target(x,y)`, grading polygon, tolerance, forbidden cuts, disposal/import boundaries and machine limits. For current measured elevation `z`, estimate cut and fill separately: `V_cut = sum(max(z-z_target,0)*cell_area)` and `V_fill = sum(max(z_target-z,0)*cell_area)`, with uncertainty bounds. Distinguish loose volume, compacted design demand and measured density; do not assume compaction is mass loss or exact equal-volume balance. Report material shortage or insufficient disposal space explicitly.

For each fresh world-model revision:

1. Identify surplus patches, deficits, pile toes, feasible contact edges and return corridors. Allocate material to deficits/disposal with a bounded coarse transport-cost model.
2. Generate attack candidates from pile size, footprint, local slope, desired spread orientation and accessible headings. Each candidate defines contact XY/yaw, lateral offset, layer depth, push length and release profile. Blade pitch is included only when the machine has that controllable axis.
3. Generate **approach → align → engage → cut/push → spread/release → blade-clear → stop → reverse/return → rescan**. Work pushes initially stay straight or gently curved under validated limits; approach/return may curve. Do not generate an in-place loaded pivot merely because differential tracks permit one geometrically.
4. Jointly check the chassis, track-contact polygons, blade corners, overhangs, retreat/run-out room, slope, support, estimated slip/load, stroke/rate limits and bounded deposit headroom. Check time-varying obstacles and stopping distance, not just a path centerline. Predict the surface left under the following tracks as well as the material in front of the blade.
5. Rank feasible candidates by predicted grade improvement, time/distance, load/slip exposure, spill and uncertainty. Execute only the next accepted segment; never commit to an entire stale site plan.
6. Replan after each pass and upon significant terrain/obstacle/health changes. During a healthy push, apply bounded speed/load/reference adjustments; do not introduce discontinuous full-plan changes under load. Stop/reconcile before changing direction or authority.

For approach/return, start with a bounded SE(2) state-lattice search using calibrated forward/reverse track-motion primitives. Smooth only if full feasibility is rechecked. Under-load work segments initially use sampled straight/limited-curvature primitives with blade-clearance and material predictions; impose stop points at phase/direction changes. Time-parameterize against verified acceleration, braking and visible stopping distance. A compute deadline returns an explicit no-plan result, not a truncated executable path.

A dynamically generated path is a function of current terrain and target surface, not a replayed global lane pattern. Receding horizon does not require aggressive steering while buried in soil. Planned blade edge elevation is parameterized by path arc length, while the vehicle trajectory is time-parameterized; this keeps blade intent aligned if vehicle speed changes.

## Vehicle and blade control

The initial drive model is a calibrated planar tracked/skid-steer model with left/right effective track speed, actuator lag/deadband, load-dependent slip and bounded acceleration/yaw rate. Nominal equations are `v=(v_R+v_L)/2`, `yaw_rate=(v_R-v_L)/b`, `x_dot=v*cos(yaw)`, `y_dot=v*sin(yaw)`. Here `b` is a calibrated effective turning parameter, not automatically the measured track spacing; reverse and side-slip need validation. Add body pitch/roll and terrain support for collision/blade-edge prediction; do not pretend a planar integrator predicts stability.

Use deterministic tracking first, then constrained MPC if evidence justifies it. Track signed speed and yaw rate; stopping and reverse transitions are explicit executor states. The vehicle adapter maps these into the actual retrofit's supported command vocabulary: independently controllable tracks **or** speed/steering joystick/HST demand. Do not send both competing command representations.

Blade control is a separate adapter. Initially it submits only supported Trimble surface/offset/mode requests and observes readiness, reference acceptance, measured edge/grade and faults. Verify whether per-pass layers, offsets, release profiles or clearing modes are programmatically supported. If not, restrict the automated job to the operator-configured design surface; pause for a confirmed configuration change. Simulated blade references do not prove that Trimble accepts them.

For future custom hydraulics, transform the desired global blade-edge reference through body pose and verified linkage inverse kinematics to cylinder targets. A slower terrain/load outer loop modifies the blade reference, and a faster measured-stroke loop controls lift/tilt/angle valves with limits, deadband/rate compensation and anti-windup. Pressure estimates force/load; it is not length feedback. The D61 PAT equipment provides lift, tilt and angle; do not infer a separately actuated pitch axis from generic blade terminology or an RL paper. Mask unsupported axes and record fixed pitch if applicable.

Only one adapter owns hydraulic output at a time: Trimble or the future custom controller. Transition at a measured stopped/reconciled state; revoke old authorization and confirm the new owner before enabling output. Acknowledgement is not proof the blade reached target.

## Autoware integration contract

Use an off-road reference design with selected upstream sensing, localization, perception, diagnostics and tooling. Replace road mission/behavior planning with earthwork components and use a tracked controller. Do not fabricate lanelets to encode changing soil or feed a fake Ackermann steering angle into the road controller.

Public interface definitions were inspected at `autoware_msgs` revision `f9b65d66a1c542fe8facabde664a04c1bfce640f` (8 December 2026). This is a reference snapshot, not a tested workspace lock. The integration issue must pin a compatible full workspace, ROS distro, package versions and image digest; ROS 2 Jazzy is a proposed starting build target supported by the current upstream container documentation.

- Reuse `sensor_msgs/PointCloud2`, `sensor_msgs/Imu`, `sensor_msgs/NavSatFix`, `nav_msgs/Odometry`, `tf2` and diagnostics at their proper boundaries.
- Publish body state on `/localization/kinematic_state` as `nav_msgs/Odometry`; preserve covariance and frame semantics.
- Publish selected motion on `/planning/trajectory` using `autoware_planning_msgs/Trajectory`. Adapt pose, signed speed, time, acceleration and heading rate carefully. Wheel-angle fields are explicitly unused for the tracked profile; reject consumers that require tire-angle semantics. Trajectory alone cannot express cutting phases or blade authority.
- Reuse suitable `autoware_vehicle_msgs/VelocityReport`, `GearReport` and `ControlModeReport`; retain per-track/HST/implement feedback separately. `VelocityReport` supports signed longitudinal velocity and yaw rate. A report is not the CAN command protocol.
- Use a framed, stamped velocity/yaw-rate reference at the tracked-control boundary, with a separate command envelope for authority epoch, sequence, expiration and limits. `TwistStamped` alone does not carry those authorization fields. Do not pretend this is an unmodified Autoware Ackermann control pipeline.
- Add only justified earthwork contracts: `WorkJob`, `TerrainRevision`, `WorkPass`/`WorkSegment`, `BladeIntent`, `BladeState`, `MachineCapabilities` and `ExecutionStatus`. Reuse standard field types. The blade sidecar shares plan/segment identity with its trajectory and carries arc-length references, reference datum, readiness conditions and progress, not only "up/down".
- Reuse upstream validation/gate components only after testing their tracked assumptions. Keep one authoritative final tracked command gate with heartbeat, timeout, manual override, direction interlocks and limits. Adapt upstream operation-mode/AD API behavior; report vehicle motion readiness and blade/work readiness separately.

Autoware's current documentation describes generator–selector planning, but states that the selector is not running in the default 2.0.0 setup. Implement/test our dozer selector explicitly; do not assume upstream launch configuration already provides runtime learned/rule-based fallback. [Architecture](https://docs.autoware.org/main/design/), [planning interfaces](https://docs.autoware.org/main/design/autoware-architecture-v1/interfaces/components/planning/), [vehicle interface](https://docs.autoware.org/main/tutorials/integrating-autoware/creating-vehicle-interface-package/vehicle-interface/), [container support](https://github.com/autowarefoundation/autoware/blob/main/docker/README.md).

[Ackermann-specific lateral message](https://github.com/autowarefoundation/autoware_msgs/blob/f9b65d66a1c542fe8facabde664a04c1bfce640f/autoware_control_msgs/msg/Lateral.msg), [trajectory points](https://github.com/autowarefoundation/autoware_msgs/blob/f9b65d66a1c542fe8facabde664a04c1bfce640f/autoware_planning_msgs/msg/TrajectoryPoint.msg), [velocity report](https://github.com/autowarefoundation/autoware_msgs/blob/f9b65d66a1c542fe8facabde664a04c1bfce640f/autoware_vehicle_msgs/msg/VelocityReport.msg).

## Required CAN and retrofit telemetry

The accompanying [signal requirements](retrofit-signal-requirements.csv) specify semantic needs, not verified CAN IDs, PGNs/SPNs or an OEM DBC. Given the available CAN information, bind each requirement to its exact message, endianness, scale, unit, sign, sender, update period, invalid values, counter/CRC and timeout behavior. Do not assume all useful signals are on CAN or that a readable message is writable. GNSS, IMU, blade sensors and Trimble status may require separate interfaces bridged into the world model.

Vehicle control requires enable/disable, a supported drive-demand interface, direction/range selection, service stopping, parking hold, heartbeat and command-acceptance/fault feedback. Feedback must include manual override/interlocks, actual direction, braking/hold status, signed left/right track speed and an independent body speed/yaw estimate. Engine speed/load and HST pressures/displacements or equivalent torque information support power/slip/load constraints.

Current blade integration requires supported Trimble readiness/mode, target identity/acceptance, measured edge pose or grade error, GNSS quality and fault/override status. If unavailable, autonomous blade-dependent work remains blocked or restricted; the existence of vehicle CAN access does not resolve that capability gap. Future custom control additionally requires measured cylinder strokes, per-axis commands/enable, stroke/valve limits, pressure/load feedback and sensor/actuator health. Add sensors when signals cannot be obtained; pressure alone cannot close position control.

Proposed scheduling budgets are engineering starting targets: mapping 5–10 Hz, local checks 10–20 Hz, tracked control 50 Hz, retrofit watchdog/control 50–100 Hz, and pass selection on events or roughly 0.5–2 Hz. Actual CAN transmit periods follow the verified protocol. Feedback deadlines, braking envelope and maximum safe speed must come from end-to-end timing and machine tests; these rates are not OEM specifications or guarantees. No planning/data logging workload may delay a hardware stop/watchdog path.

## Software boundaries, scale and supervision

Keep current NumPy domain modules independent of ROS. Proposed packages are `dozer_world_model`, `dozer_elevation_mapping`, `dozer_earthwork_planner`, `dozer_trajectory_generator`, `dozer_work_executor`, `dozer_tracked_controller`, `dozer_autoware_adapter`, `dozer_vehicle_interface`, `dozer_blade_interface`, `dozer_supervisor`, `dozer_simulation` and `dozer_evaluation`. These are future boundaries; do not create empty packages merely to match the diagram. Start components in a few processes, isolate control/watchdog scheduling, and split further only for measured isolation or throughput needs.

World snapshots and work plans are immutable and versioned. Include site frame/datum, map/target/capability revisions, time, validity horizon, plan/segment IDs and authority epoch. Reject stale local contact terrain and incompatible transform epochs; a distant tile update need not cancel all motion. Controllers use latest-state queues with bounded age; avoid stale reliable-message backlogs. Preserve full logs/rosbags asynchronously for experiments. Tile the site map, update changed regions, bound candidate counts/compute time and define a deadline response.

States include manual, initializing, ready, approaching, engaging, pushing, releasing, returning, paused, fault and stopping. Policy timeout/NaN/infeasibility can fall back to a freshly validated deterministic candidate only when shared sensing, localization, blade and drive dependencies remain healthy. GNSS degradation, unknown contact corridor, person intrusion, stale CAN, failed actuator response or manual override requires pause/stop according to the validated operating envelope. Avoid automatic lifting/float/engine shutdown as a universal stop action: machine attitude, material support and the verified hydraulic behavior matter. The independent stop path must remain available when ROS or the planner fails.

## Hierarchical RL attack-pose interface

Treat each pass as a high-level option. Inputs are a measured local elevation crop, target surface/spread polygon, uncertainty/age/validity channels, pile footprint/volume features, machine/edge pose, carried-load estimate and capability mask. Do not expose hidden simulator truth to the deployed policy. An optional recurrent state can represent partial observability.

Initially the policy ranks a finite set of already generated feasible attacks. Later permit bounded continuous residuals in contact XY/yaw, lateral offset, push length, layer depth and release schedule. Pitch/tilt/angle actions exist only with the relevant verified authority and actuation. Distinguish attack heading relative to the pile from blade cutting pitch; they are different controls. Keep the deterministic low-level tracker and hydraulic owner unchanged.

Reward combines reduction of target-surface error and deficit/excess with time/travel, spill, energy/load/slip exposure and interventions. Hard footprint, authority, support and actuator constraints remain outside the reward. Select PPO as a candidate-ranking baseline, compare against heuristic ranking, and consider SAC only if continuous residual control is justified. Algorithm choice is experimental, not an assumption of superiority. A learned action cannot bypass the same independent validator used by the baseline.

Pretrain from deterministic rollouts if useful, then train with randomized pile shapes, target shapes, moisture/density/friction, localization bias, sensor occlusion, delay, slip and actuator uncertainty. Keep calibration, training, development and held-out evaluation independent by site/shape/material seeds. Train in the fast model only within its calibrated domain and validate on higher fidelity and physical data; uncalibrated heightmap performance alone is weak evidence of transfer.

## Publication experiments and evidence gates

A defensible contribution is the coupling of evolving elevation-map uncertainty, dynamic material-aware passes, capability-constrained attack choices and reproducible tracked execution through an Autoware boundary. Establish what differs from AG2U and existing maneuver/blade planners before claiming novelty. Architecture diagrams and unit-test counts are engineering evidence, not the paper's primary result.

Compare fixed-lane/open-loop passes, deterministic dynamic passes, an equal-budget sampling/optimization planner and the later learned attack selector under identical sensing, vehicle constraints and low-level control. Reproduce a suitable AGPNet/AG2U baseline when code/license permit; otherwise label the comparison an independently implemented approximation and document differences. Separate oracle-map upper bounds from observation-driven methods.

Ablations remove uncertainty/rescanning, online replanning, learned attacks, load-aware reference adjustment and independent candidate filtering. Unsafe ablations remain simulation-only. Hold-out scenes must include irregular/asymmetric/merged piles, multiple dumps, nonflat targets, material shortages, full disposal, narrow/reverse corridors, terrain occlusion, localization drift, delay and actuator/policy failures. Treat an entire job as the statistical unit; report independent training seeds for RL, paired scene evaluations, uncertainty intervals and all failures/timeouts. Do not count individual raster cells or correlated passes as independent trials.

Use an independent post-work terrain survey or withheld simulator truth for evaluation, not the planner's own estimated map as its ground truth. Record survey datum, uncertainty and coverage. Unknown/unmeasured cells and failed jobs must not silently disappear from success denominators.

Primary outcomes: final measured grade RMSE and high-percentile error, area within tolerance, residual excess/deficit, material moved/spilled, job success and completion time. Secondary outcomes: distance, pass count, energy or explicitly labeled proxy, peak/load/slip exposure, interventions, rejected candidates and rescan cost. Report planning/tracking latency distributions and deadline misses. Fix success thresholds and evaluation budgets before final held-out evaluation; do not reuse the current estimator test set for model tuning and still call it held-out.

Validation ladder: fast CPU material tests → tracked simulation/replay → small calibrated Chrono/soil experiments → ROS/Autoware closed loop → CAN/blade hardware-in-the-loop → scaled/controlled physical grading → supervised full-size trials if accessible. Chrono's M113 provides a tracked-template example, not a D61 model. [Chrono tracked model](https://api.projectchrono.org/group__vehicle__models__m113.html). Use licensed OEM geometry and independently measured dynamics when constructing the D61 approximation. A simulation-only paper must describe it as a D61-dimensioned surrogate, and physical claims require physical evidence.

The first complete research artifact should release reproducible scenarios, target surfaces, calibration provenance, configs, version locks, rosbag replay, metric definitions and benchmark scripts. Release signal semantics and a synthetic DBC where permitted; keep proprietary OEM CAN definitions/CAD outside the public repository. Venue selection follows available evidence and novelty, not a promised acceptance date.

## Next issue sequence

1. **#11 prerequisite slice:** freeze the D61 configuration, measured coarse footprint/sensor frames and machine capability manifest. Detailed inertia/linkage calibration remains open until sourced. Validate a coarse simulation profile without claiming hardware-grade geometry.
2. **#7:** introduce spatial target surfaces and measured-map planning contracts; generate per-pass approach/work/release/return paths and validate full swept footprints, support, disposal and stop room. The failed estimator promotion gate is not waived: use oracle mode for geometric algorithm development and validated observed regions for the observation path.
3. **#8:** add forward/reverse tracked tracking, lag/slip/load scenarios and measurable stop transitions.
4. **#9:** lock a compatible ROS/Autoware workspace, launch the actual graph and demonstrate trajectory/state/status exchange and replay. Message-only compatibility is an intermediate check, not completed integration.
5. **#10 and #13:** validate supervisor/fault transitions, the final command gate and the actual CAN/Trimble capability contract in replay/HIL. No machine motion in software-only tests.
6. **#12:** calibrate carrying, shedding, force/traction and model uncertainty against higher-fidelity and physical measurements. Capture the benchmark baseline for the first paper.
7. **#14:** train/rank attack candidates in shadow mode, run the declared baselines/ablations, then consider bounded simulated authority. RL is a later planner option; the deterministic path remains testable and usable independently.
8. **#15:** optional future stroke-sensor blade estimation and hydraulic control, with separate ownership and validation. Do not make it a prerequisite for the current Trimble-based paper.

Existing #5/#6 results are preliminary component results: supported-shape estimator quality 113/130, and uncalibrated single-stroke material conservation. They do not yet substantiate the proposed end-to-end research claims. This plan identifies additions to current issues; it does not close them or claim their acceptance criteria are met.

## 19 December implementation and research update

The tracked free-space slice is implemented under #16; see [navigation](tracked-navigation.md) for the exact supported contracts, real ROS topic tests and planar/uncalibrated limits. No bicycle/Ackermann model is used. The broader target is polygon-conditioned attack/pass/implement optimization (#18). Method selection (#17) compares calibrated analytical optimization, sampling, learned-world-model MPC and RL; RL is not a mandatory outcome. See the [historical and modern research review](earthmoving-method-selection.md). Current NVIDIA documentation also describes Newton/MPM support in Isaac; simulator choice must be version-specific and experimentally validated.
