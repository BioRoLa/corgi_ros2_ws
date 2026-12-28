# corgi_walk

Walk and trot gait generation algorithms for Corgi quadruped robot.

## ROS 2 Status: ✅ FULLY CONVERTED

This package has been completely converted to ROS 2 Humble, including all libraries and executable nodes.

## Overview

`corgi_walk` provides quadruped locomotion algorithms for walking and trotting gaits. The package includes both reusable C++ libraries for gait generation and standalone ROS 2 nodes for testing and demonstration.

## Features

> **ABAD robot:** both gaits plan in the sagittal plane with the ABAD joints held
> at `gamma = 0`. The leg stands on its foot arc (centre `O_r`, radius 0.145 m),
> so `stand_height` is the hip (ABAD axis) height above the ground and must lie
> between `0.145 + step_height` and about 0.38 m. Touchdown is limited to
> `|beta| <= 40 deg`, which bounds the step length (`max_step_length`).

### Match with LegWheel

Both gaits follow the LegWheel planner (`GaitGenerator3D`, BioRoLa/LegWheel):

- **Stance:** the foot arc rolls under the hip, sweeping symmetrically about it.
- **Swing:** planned relative to the hip on the rim point that will touch the
  ground, with LegWheel's 12-point Bezier shape fitted to the lift-off and
  touchdown velocities (`corgi_utils/swing_planner.hpp`). `step_height` is the
  height of that rim point above its lift-off/touchdown line, so the foot
  clears the ground by more than `step_height` (about 0.10 m for walk at
  `stand_height` 0.25, `step_length` 0.3, `step_height` 0.04).
- **Walk timing:** legs lift off a quarter cycle apart (A, C, B, D).

LegWheel fits the swing shape with NLopt COBYLA; this package uses its own
optimizer, so swing angles can differ by a few degrees. Recorded on
`/motor/command` against LegWheel CSVs with the same settings (`stand_height`
0.25 m, 0.1 m/s, `step_length` 0.3 m, `step_height` 0.04 m, LegWheel stance duty
set to 0.8 for walk and 0.5 for trot, stability margin 0):

| Gait | Stance max error (theta / beta) | Swing max error (theta / beta) |
|---|---|---|
| Walk | 0.21 / 0.36 deg | 3.0 / 1.3 deg |
| Trot | 0.15 / 0.37 deg | 0.8 / 1.0 deg |

LegWheel CSVs use one beta sign for all legs. `walk_main`/`trot_main` publish
beta negated on A and D instead (the simulator convention), so negate B and C
beta of a LegWheel CSV before comparing or playing it in Webots.

### WalkGait Class
Generates stable walking gait trajectories using Bezier curve interpolation.

**Characteristics:**
- **Default velocity**: 0.1 m/s
- **Swing time**: 0.2 seconds
- **Default step length**: 0.3 m
- **Default step height**: 0.04 m
- **Stand height**: 0.25 m (adjustable)
- **Gait pattern**: Sequential leg lifting for stable walking
- **Turning**: Supports curvature-based turning (+ left, - right)

**Key Methods:**
```cpp
// Body dimensions default to the ABAD Corgi (corgi_utils/robot_params.hpp)
WalkGait(bool sim=true, double CoM_bias=0.0, int rate=1000,
         double BL=0.510, double BW=0.42335, double BH=0.138);
void initialize(double init_eta[8], double step_length=0.3);
std::array<std::array<double, 4>, 2> step();  // Returns [theta, beta] for 4 legs
void set_velocity(double velocity);
void set_stand_height(double height);
void set_step_length(double length);
void set_step_height(double height);
void set_curvature(double curvature);  // Turning radius control
bool if_touchdown();  // Check if leg is touching ground
std::array<double, 8> get_init_eta(double step_length);  // Standing pose for the current stand height
double max_step_length(double stand_height);             // Longest step the foot arc can cover
```

### TrotGait Class
Generates faster trotting gait with diagonal leg pairs moving together.

**Characteristics:**
- **Default velocity**: 0.4 m/s (faster than walk)
- **Swing time**: 0.5 seconds
- **Default step length**: 0.2 m
- **Default step height**: 0.04 m
- **Stand height**: 0.25 m (adjustable)
- **Gait pattern**: Diagonal pairs (LF+RH, RF+LH) alternate
- **Turning**: Supports curvature-based turning

**Key Methods:**
Same interface as WalkGait for consistent API.

## Dependencies

**ROS 2 Packages:**
- `rclcpp` - ROS 2 C++ client library
- `std_msgs`, `geometry_msgs` - Standard message types
- `corgi_msgs` - Custom Corgi robot messages (`MotorCmdStamped`)
- `corgi_utils` - Shared utilities (`leg_model`, `bezier`)

**External:**
- Eigen3 - Linear algebra library

## Building

```bash
cd ~/corgi_ws/corgi_ros_ws
colcon build --packages-select corgi_walk
source install/setup.bash
```

## Usage

### As a Library

Include the gait headers in your ROS 2 node:

```cpp
#include "walk_gait.hpp"
#include "trot_gait.hpp"

// Initialize walk gait generator
bool is_simulation = true;
double CoM_bias = 0.0;
int sampling_rate = 1000;  // Hz (1 kHz control loop)
double body_length = 0.444;  // meters
double body_width = 0.4;
double body_height = 0.2;

WalkGait walk_gait(is_simulation, CoM_bias, sampling_rate, 
                   body_length, body_width, body_height);

// Initialize with starting leg positions [theta0, beta0, theta1, beta1, ...]
double init_eta[8] = {1.857, 0.479, 1.605, 0.129, 1.605, -0.129, 1.857, -0.479};
walk_gait.initialize(init_eta);

// Configure gait parameters
walk_gait.set_velocity(0.2);      // m/s
walk_gait.set_stand_height(0.25);  // m
walk_gait.set_step_length(0.3);    // m
walk_gait.set_step_height(0.05);   // m
walk_gait.set_curvature(0.5);      // rad/m (positive = turn left)

// Generate trajectory at each timestep (1 kHz)
auto eta_list = walk_gait.step();  // Returns [[theta×4], [beta×4]]

// Extract theta-beta coordinates for each leg
for (int i = 0; i < 4; i++) {
    double theta = eta_list[0][i];
    double beta = eta_list[1][i];
    // Convert to motor commands and publish
}
```

### Standalone Executables

Three test nodes are provided for demonstration:

#### 1. walk_main - Basic Walking Demo
Simple walking gait with sinusoidal parameter variation:

```bash
ros2 run corgi_walk walk_main

# Straight walk with fixed parameters (also for trot_main)
ros2 run corgi_walk walk_main --ros-args -p vary_parameters:=false \
  -p stand_height:=0.25 -p velocity:=0.1 -p step_length:=0.3 -p step_height:=0.04
```

**Behavior** (default `vary_parameters:=true`; set it `false` to hold
`velocity`, `stand_height`, `step_length` and `step_height` constant):
- Velocity oscillates: `0.2 * cos(t)`
- Stand height oscillates: `0.25 + 0.05 * cos(t)`
- Step length alternates: 0.3 m / 0.1 m
- Step height alternates: 0.08 m / 0.04 m
- Curvature oscillates: `1.0 * sin(t)` (turning)
- Publishes to `/motor/command` at 1 kHz

#### 2. trot_main - Basic Trotting Demo
Similar to walk_main but uses TrotGait class for faster locomotion:

```bash
ros2 run corgi_walk trot_main
```

**Behavior:**
- Uses diagonal leg pair coordination
- Same parameter variation pattern as walk_main
- Publishes to `/motor/command` at 1 kHz

#### 3. walk_exp - State Machine Walking
Advanced walking demo with state machine control and trigger support:

```bash
ros2 run corgi_walk walk_exp
```

**Features:**
- Subscribes to `/trigger` topic for external control
- State machine: INIT → TRANSFORM → WAIT → WALK → END
- Transform phase: 5-second transition to legged mode
- Configurable initial leg positions for different swing times
- Higher PID gains (kp=150 vs 90)

**Topics:**
- Subscribes: `/trigger` (`corgi_msgs/TriggerStamped`)
- Publishes: `/motor/command` (`corgi_msgs/MotorCmdStamped`)

## Coordinate System

The robot uses **theta-beta coordinates** for leg control:

- **theta (θ)**: Leg spread angle (17° to 160°)
- **beta (β)**: Leg rotation angle
- **Module naming**: 
  - module_a: Left Front (LF)
  - module_b: Right Front (RF)
  - module_c: Right Hind (RH)
  - module_d: Left Hind (LH)

**Beta sign convention:**
- Modules B and C (right side): positive beta
- Modules A and D (left side): negative beta

## Integration Examples

This package is used by:

- **corgi_stair**: Stair climbing with walk gait trajectories
- **corgi_mpc**: Model Predictive Control with gait planning
- **corgi_sim**: Webots simulation integration
- Custom locomotion controllers requiring gait generation

## Tuning Guidelines

### Walking Gait Parameters

| Parameter | Default | Range | Effect |
|-----------|---------|-------|--------|
| velocity | 0.1 m/s | 0.05-0.3 | Walking speed |
| stand_height | 0.25 m | 0.20-0.30 | Ground clearance |
| step_length | 0.3 m | 0.1-0.4 | Stride distance |
| step_height | 0.04 m | 0.02-0.08 | Foot clearance |
| curvature | 0.0 | -2.0 to 2.0 | Turning radius |

### Trotting Gait Parameters

| Parameter | Default | Range | Effect |
|-----------|---------|-------|--------|
| velocity | 0.4 m/s | 0.2-0.6 | Trotting speed |
| stand_height | 0.25 m | 0.20-0.30 | Ground clearance |
| step_length | 0.2 m | 0.1-0.3 | Stride distance |
| step_height | 0.04 m | 0.02-0.08 | Foot clearance |

**Note:** Larger step lengths require higher velocities to maintain stability.

## Performance

- **Library size**: 37 KB (static library)
- **Control frequency**: 1000 Hz (1 ms timestep)
- **Memory footprint**: Minimal, suitable for real-time control
- **Computational cost**: < 0.1 ms per step() call on typical hardware

## Exported Files

**Headers:**
- `install/corgi_walk/include/walk_gait.hpp`
- `install/corgi_walk/include/trot_gait.hpp`

**Library:**
- `install/corgi_walk/lib/libcorgi_walk.a`

**Executables:**
- `install/corgi_walk/lib/corgi_walk/walk_main`
- `install/corgi_walk/lib/corgi_walk/trot_main`
- `install/corgi_walk/lib/corgi_walk/walk_exp`

## Stair plans (offline)

`optimize_stair_plan` finds one periodic gait cycle up a regular stair: body
path, footholds, swing timing and swing paths together, by least squares with
penalties on leg range, foot arc, tipping margin, wheel against stair, motor
speed and static torque. One setting serves all sizes: each limit has a value
to keep and some extra room that is wanted where the stair allows it. 192
starting points, the best nudged and solved again; about 15 s per stair.

```bash
ros2 run corgi_walk optimize_stair_plan 0.075 0.28 stair_7p5x28.plan           # riser, tread (m)
ros2 run corgi_walk optimize_stair_plan --start stair_7p5x28.plan 1.05 1.9     # spawn x,z,pitch
```

The limits are soft. The summary line (first line of the `.plan` file) says how
well they are kept: `OK`, `MARGINAL` or `OVER_LIMITS` (riser x tread in cm):

| riser | 25 | 28 | 30 | 35 |
|---|---|---|---|---|
| 3 | OK | OK | OK | OK |
| 6 | OK | OK | OK | OK |
| 7.5 | OK | OK | MARGINAL | MARGINAL |
| 9 | OK | OVER_LIMITS | OVER_LIMITS | OVER_LIMITS |
| 12 | OVER_LIMITS | OVER_LIMITS | OVER_LIMITS | OVER_LIMITS |

`stair_plan.hpp` has the plan and the leg poses; `walk_closed` plays it back
with `plan.file`. Isaac Sim, starting on the stair, known geometry, 50 s,
stance.b* 100, one run each: 6x30, 7.5x28, 7.5x35, 9x25 and 9x30 climbed, roll
within 1.5 deg (7.5x28 and 7.5x35 were never tuned for). `stair_12x25.plan` is
from an earlier, hand-set version and climbed with stance.b* 200; a 12x25 plan
from the common setting fell. What the runs taught the planner: a swinging foot
14 mm above the tread caught its edge (9x25), and a standing wheel that rolled
against the next riser pushed the body back (7.5x28).
Not for the robot yet: legs reach 142-152 deg, and there is no mechanical stop.
