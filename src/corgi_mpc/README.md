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
| `contact` | `timing` | `timing`, or `gmo` (simulation only): the parameter `contact_source` |
| `use_sim_time` | `auto` | follows `environment` |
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
| `duration` | 20.0 | walking time, 1 s ramp-up included (s) |
| `stance.*`, `swing.*` | k 2000, b 200 | impedance about the gait trajectory, world x / y / z |
| `state_source` | `odom_legacy` | as above |
| `position_topic`, `velocity_topic`, `height_topic`, `contact_topic` | legacy odometry topics | state inputs for `odom_legacy` |
| `config_path` | `~/corgi_ws/corgi_ros2_ws/src/corgi_mpc/config/config.yaml` | MPC weights, mass, force limits |

**Stopping.** `WalkGait` advances the swing with the distance walked, so slowing
down keeps a leg in the air longer and at zero speed freezes it there. After
`duration` the robot keeps cruise speed until all four feet are down (3 s
timeout), then holds the last pose with an even share of the weight on each
leg and stance gains.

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
