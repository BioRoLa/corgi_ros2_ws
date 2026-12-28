# corgi_mpc

Convex MPC walking for the ABAD Corgi. `walk_closed` takes the leg trajectory from
`corgi_walk`'s `WalkGait`, solves a single-rigid-body MPC (OSQP) for the stance
ground reaction forces, and publishes them as feed-forward forces on
`/impedance/command`. `corgi_force_control` turns that into motor commands.

## Run

Start the simulator (or the real robot's motor driver) first, then:

```bash
# Simulation, Webots ground-truth position and velocity (use this one)
ros2 launch corgi_mpc walk_closed.launch.py environment:=sim state_source:=sim_driver

# Simulation, estimated state (ES-EKF) and measured contact (GMO); tested in Isaac Sim
ros2 launch corgi_mpc walk_closed.launch.py environment:=sim state_source:=esekf contact:=gmo

# Simulation, legacy odometry (flips over: see Known behaviour)
ros2 launch corgi_mpc walk_closed.launch.py environment:=sim

# Real robot
ros2 launch corgi_mpc walk_closed.launch.py environment:=real
```

The robot unfolds from wheel mode over 3 s, then waits for the trigger:

```bash
ros2 topic pub -r 20 /trigger corgi_msgs/msg/TriggerStamped "{enable: true}"
```

Trigger only after `[corgi_mpc]: Waiting for trigger ...`. With `esekf` or `gmo`
`corgi_leg_odom` prints the same words much earlier: a trigger while the legs
still unfold drops the robot off its support box and spoils the estimator's
start. The robot has to stand still until the trigger.

For Isaac Sim start the simulator like this (each command in its own terminal,
with `install/setup.bash` or `setup.zsh` sourced):

```bash
ros2 launch ~/corgi_ws/corgi_isaac/ros2/corgi_isaac.launch.py support_box:=true
```

The launch file starts `force_estimation_node`, `force_control_node` and
`walk_closed`; with `state_source:=odom_legacy` also legacy odometry
(`corgi_odometry_legacy`, `corgi_z_position_legacy`), with
`state_source:=esekf` or `contact:=gmo` also `corgi_odometry`'s
`corgi_leg_odom`, and on the real robot also `corgi_imu`'s `imu_node`.

| Argument | Default | Use |
|---|---|---|
| `environment` | `sim` | `sim` or `real` |
| `state_source` | `odom_legacy` | `odom_legacy`, `sim_driver` or `esekf` (the last two simulation only) |
| `contact` | `timing` | `timing`, `sim` or `gmo` (the last two simulation only): the parameter `contact_source` |
| `position` | `state` | `state`, or `sim` with `state_source:=esekf`: x, y and height from the simulator, for stairs (`position_source`) |
| `use_sim_time` | `auto` | follows `environment` |
| `stair` | `none` | `hXX_dYY`: body reference for corgi_sim's `Corgi_ABAD_stair_hXX_dYY.wbt`; needs the true position (`sim_driver`, or `position:=sim`) |
| `params_file` | empty | YAML with `walk_closed` parameters, under `corgi_mpc: ros__parameters:` |

`state_source:=sim_driver` reads `/tf` (`odom` to `base_link`) and
`sim/body/velocity` from the corgi_sim driver. The Webots floor is not at
z = 0, so the controller locates it once, from the leg kinematics at the first
MPC step while all four feet are down.

`state_source:=esekf` takes attitude, body rates, velocity and x, y from
corgi_odometry's ES-EKF (`/ekf`) and the body height from the standing legs
(`height_estimator.hpp`), nothing from the simulator's truth. x and y drift (some
10 cm in 20 s); the MPC does not weight them. The height assumes level ground
under the standing feet. The launch file starts `corgi_leg_odom` with
`config:=sim_abad` and motor speeds taken from the angles.

`contact:=gmo` adds corgi_odometry's measured contact to the gait's schedule
(`measured_contact.hpp`): a landing leg gets force from the MPC once it touches
(or after 150 ms), and a swinging leg that touches early becomes a stance leg.
Lift-off stays on the schedule. `mpc/contact` publishes the legs the MPC uses.

The walk does not start on an estimate older than 50 ms, and ends (all feet
down, then standing) when it gets older than 100 ms.

## Open loop (walk_open)

`walk_open` sends corgi_walk's `WalkGait` straight to `motor/command` as
position commands (kp 90, kd 1.75), with no MPC and no force control. Start-up
and stop match `walk_closed`: unfold over 3 s, wait for the trigger, 1 s ramp-up,
walk for `duration`, finish the step, then hold the pose.

```bash
# Simulation (start corgi_sim first)
ros2 launch corgi_mpc walk_open.launch.py environment:=sim

# Real robot (also starts imu, force estimation and legacy odometry for logging)
ros2 launch corgi_mpc walk_open.launch.py environment:=real
```

Then trigger it as above. The defaults are the same as `walk_closed`'s (0.25 m,
0.1 m/s, step length 0.3 m, step height 0.04 m, 20 s), so the two can be
compared directly; `gait:=h20_v10` gives the dev branch's height and speed.

| Argument | Default | Use |
|---|---|---|
| `environment` | `sim` | `sim` or `real` |
| `gait` | `h25_v10` | `hXX_vYY`: stand height XX cm, speed YY cm/s |
| `step_length` | 0.3 | hip travel per gait cycle (m) |
| `step_height` | 0.04 | swing height (m); at most stand height - 0.145 |
| `duration` | 20.0 | walking time, 1 s ramp-up included (s) |
| `use_sim_time` | `auto` | follows `environment` |
| `params_file` | empty | YAML under `corgi_walk_open: ros__parameters:` (for example `kp`, `kd`) |

The dev branch's `h20_v10` used a 0.08 m step, which the current leg model
does not allow at 0.20 m stand height (the gait needs stand height >= 0.145 m
foot radius + step height). In Webots, `h20_v10` with step length 0.2 m walks
1.77 m in 20 s (0.087 m/s).

## walk_closed parameters

| Parameter | Default | Use |
|---|---|---|
| `stand_height` | 0.25 | hip (ABAD axis) height above the ground (m) |
| `velocity` | 0.1 | cruise speed (m/s) |
| `step_length` | 0.3 | hip travel per gait cycle (m) |
| `step_height` | 0.04 | swing height (m), see the corgi_walk README |
| `swing_height_stair` | `step_height` | swing apex above lift-off (m) for blind stair walking, at most stand height - 0.145; the default leaves the gait unchanged |
| `contact_source` | `timing` | touchdown by WalkGait's schedule only (as before), or `sim`: contact events from `sim_contact_topic` (launch argument `contact:=sim`), or `gmo`: the schedule with corgi_odometry's contact on top, also for `plan.file` |
| `sim_contact_topic` | `sim/leg_contact` | simulator ground-truth contact (`corgi_msgs/SimLegContactStamped`) |
| `contact.early_ratio` | 0.5 | swing fraction before which contact is ignored (lift-off); later contact starts the stance at once |
| `contact.search_speed` | 0.2 | m/s the foot moves down after a planned touchdown without contact; 0.05 tested in Isaac Sim, 0.1 and 0.2 make the robot fall there |
| `swing.min_theta` | 20 | deg; swing commands stay above it. The leg's range ends at 17 and it has **no mechanical stop**, on the robot or in Isaac Sim: overshooting damages it |
| `swing.even_speed` | 0 (off) | 0 to 1; spread the joint motion evenly over the swing, same path and duration. 1 lowers the peak joint speed most |
| `swing.reach_theta` | 20 | deg; each swing is planned to stay above it: an apex the leg cannot reach (a stair step-up) is lowered, down to none. Flat walking never needs it |
| `contact.min_theta` | 25 | deg; contact on a leg folded below it (an edge or riser hit) does not start a stance |
| `contact.step_up_margin` | 0.01 | m; on a swing that steps up, contact with the measured foot (joint angles and body pose) more than this below and short of the planned foothold (the riser face or the floor before it) does not start a stance; 0 off. Flat walking never steps up |
| `sway.margin`, `sway.limit` | 0 (off), 0.10 | m; before each lift-off shift the body so the planned ZMP stays this far inside the triangle of the other three feet; largest shift |
| `duration` | 20.0 | walking time, 1 s ramp-up included (s) |
| `stance.*`, `swing.*` | k 2000, b 200 | impedance about the gait trajectory, world x / y / z; all `swing.*` 0: swing legs under force_control's joint position control. The impedance is mapped through the contact point, which a leg in the air does not have: folded and turned back, one motor's kp falls to ~0 |
| `stand_up.k`, `stand_up.b` | 0 (off), 100 | impedance on all axes while the legs unfold, until the MPC starts; k 0: the walking gains. With a soft `stance.kz` (200) a leg unfolding in the air is pushed over by the weight feed-forward |
| `state_source` | `odom_legacy` | as above |
| `position_topic`, `velocity_topic`, `height_topic`, `contact_topic` | legacy odometry topics | state inputs for `odom_legacy` |
| `config_path` | `~/corgi_ws/corgi_ros2_ws/src/corgi_mpc/config/config.yaml` | MPC weights, mass, force limits |
| `stair.first_riser`, `stair.riser`, `stair.tread`, `stair.steps` | 0.6, 0 (flat), 0.3, 3 | known stair along world +x (m) |
| `stair.smooth`, `stair.pitch_gain` | 0.3, 1.0 | ramp length per riser (m); body pitch share of the hip-to-hip slope |
| `stair.edge_footholds` | false | move footholds off riser edges (experimental, see Stairs) |
| `sway.track` | 0 (off) | feedback on the lateral body shift: extra shift per metre of shortfall, and swing feet land on their own track instead of drifting sideways. 2 tested |
| `stair.phase_gain` | 0 (off) | 1/m; stance legs speed up by this much per metre the body lags, so each cycle covers one tread (needs `step_length` = tread). 20 tested |
| `max_theta` | 0 (off) | deg; largest theta commanded while walking. There is no mechanical stop |
| `stair.start_x` | 0 (floor) | start standing on the stair with the body near this world x, tilted with it; the simulator must spawn the robot there (corgi_isaac `world:=stairs_mid`) |
| `plan.file` | "" (off) | play back a stair gait cycle found offline (corgi_walk `plans/*.plan`) instead of planning with `WalkGait`; needs the true position (`state_source:=sim_driver`, or `esekf` with `position:=sim`), `timing` or `gmo` contact, `step_length` = tread. Sets riser and tread; `stair.start_x` is where to start. See corgi_walk's README |
| `plan.track` | 2.0 | plan playback: extra body shift per metre of shortfall |
| `fall.max_tilt` | 45 | roll or pitch (deg) past which the walk stops |
| `fall.hold_scale` | 0.0 | swing gains applied to the legs after a fall (0: limp) |

**Stopping.** `WalkGait` advances the swing with the distance walked, so slowing
down keeps a leg in the air longer and at zero speed freezes it there. After
`duration` the robot keeps cruise speed until all four feet are down (3 s
timeout), then holds the last pose with an even share of the weight on each
leg and stance gains.

**Stairs (simulation).** With `stair.riser` > 0 the height and pitch reference
follow the stair under the body (include/stair_reference.hpp): the steps are
smoothed into ramps and sampled under the front and rear hips; height is the
stand height plus their mean, pitch the slope between them. Run it with
corgi_sim's stair worlds:

```bash
ros2 launch corgi_sim Corgi_launch_stair.py world:=Corgi_ABAD_stair_h5_d30.wbt
ros2 launch corgi_mpc walk_closed.launch.py environment:=sim state_source:=sim_driver stair:=h5_d30
```

`WalkGait` gets the same stair (`set_terrain`): each hip rides the stand
height above the smoothed stair under it, footholds are placed at the stair's
height, and a swing that steps up lifts its apex by the riser. The gait's x is
mapped to world x with the measured body position (`set_world_offset`).
Footholds are not yet chosen relative to the edges: on the 5 cm stair the
robot tracks height and pitch to within 1-2 cm and 2 deg onto the first steps,
then a foot catches a riser and it tips (x = 0.83 m at 12 s).
`stair.edge_footholds:=true` moves each touchdown out of the band where the
wheel would run into a riser or land on its edge, but with the walk's fixed
timing that stretches the leg past the foot arc and the robot falls sooner;
it is off by default. The reference publishes on `mpc/body_reference`
(x, ground height, z_ref, pitch_ref, z, pitch) and the footholds on
`walk/footholds` (world x, height per leg).

**Contact events** (`contact:=sim`, simulation). As MIT Cheetah 3's blind
locomotion: contact after `contact.early_ratio` of a swing starts that leg's
stance at once, from the measured pose (the foot stays where it touched);
no contact at the planned touchdown keeps the leg extending at
`contact.search_speed` and leaves it out of the MPC until contact. Lift-off
stays on the gait's schedule. `mpc/contact` publishes the stance flags the MPC
uses and `mpc/solved` whether each solve converged. `walk_closed` does not read
`contact_topic`: it only publishes all-true flags there for legacy odometry
before the walk.

**Falls.** Past `fall.max_tilt` the walk stops for good: no gait, no MPC
forces, zero foot force, legs at their measured pose with the swing gains
times `fall.hold_scale`. With the default 0, force_control holds the legs
with its plain joint PD (kp 50, kd 1).

## Simulation results

Webots, `Corgi_ABAD.wbt`, default parameters (20 s at 0.1 m/s, about 1.95 m
commanded):

| `state_source` | Distance | Sideways | Roll | Pitch |
|---|---|---|---|---|
| `sim_driver` | 1.57 m | −0.06 m | −1.5° to +2.8° | −1.8° to +1.4° |
| `odom_legacy` | 1.96 m* | −0.07 m | −2.9° to +4.1° | −1.8° to +2.0° |

\* Only with a 3D-foot height estimate in `corgi_z_position_legacy`, which is
not on this branch (see below). Use `state_source:=sim_driver` in simulation.

Isaac Sim, flat ground, default parameters, 2026-12-29:

| `state_source`, `contact` | Distance | Roll | Pitch | Body height range | Torque rms | Stance leg jitter (> 10 Hz) |
|---|---|---|---|---|---|---|
| `sim_driver`, `timing` | 1.80 m | −1.5° to +1.1° | −0.5° to +2.9° | 12 mm | 6.2 N·m | 0.42° to 0.48° |
| `esekf`, `gmo` | 1.92 m | −1.1° to +0.6° | −0.4° to +2.7° | 13 mm | 6.5 N·m | 0.11° to 0.26° |
| `sim_driver`, `timing`, b 100 | 1.91 m | −1.2° to +0.6° | −0.4° to +3.3° | 10 mm | 6.4 N·m | 0.53° to 0.55° |
| `esekf`, `gmo`, b 100 | 1.96 m | −1.8° to +0.7° | −0.2° to +3.4° | 11 mm | 6.5 N·m | 0.08° to 0.18° |

b 100: `stance.b*` and `swing.b*` at 100. The estimated state shakes less than the
true one because it reaches the MPC fresh; the other state topics still have a
queue of 10 and are about 10 ms old when used. The simulated IMU has no noise.

Isaac Sim, middle of a stair, corgi_walk's `plan.file` cycles, 50 s at 0.05 m/s,
`stance.b*` 100, swing legs under joint position control, one run each,
2026-12-29. The estimated runs use `state_source:=esekf contact:=gmo
position:=sim`, so x, y and height are still true:

| Stair (riser x tread) | State | Climbed | Roll | Torque rms | Largest theta | Stance leg jitter |
|---|---|---|---|---|---|---|
| 6 x 30 cm | true | 0.47 m | −1.6° to +1.2° | 6.6 N·m | 145° | not measured |
| 6 x 30 cm | estimated | 0.47 m | −1.6° to +1.1° | 6.5 N·m | 145° | 0.05° to 0.08° |
| 9 x 25 cm | true | 0.90 m | −0.9° to +2.4° | 7.0 N·m | 146° | 0.14° to 0.23° |
| 9 x 25 cm | estimated | 0.89 m | −0.9° to +2.5° | 6.7 N·m | 149° | 0.07° to 0.14° |

The position estimated without LiDAR drifted by 25 cm (6 x 30) and 33 cm (9 x 25)
along the stair in that time, more than one tread on the second.

Known behaviour:

- Standing on four feet before the walk, the MPC puts the load on one
  diagonal pair with about 30 N of sideways force. `R_weight` 1e-8 leaves the
  forces free; raising it to 1e-5 (with or without an even-share force
  reference) made the robot fall in both modes.
- `corgi_z_position_legacy` estimates the height with the old 2D rim model,
  which reads about 2.5 cm low on this foot. With `state_source:=odom_legacy`
  the MPC lifts the body until the robot flips in Webots. Using
  `contact_map_3d` (`-contact_p_3d[2]`) for the height fixes it.

None of this has been run on the real robot.
