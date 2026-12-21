# corgi_imu

ROS 2 driver for the MicroStrain CV7-AHRS on the Orin. This is the driver
the control panel starts on the robot, even though it sits under `legacy/`.

## Connection

| | |
|---|---|
| Orin port | `/dev/ttyTHS1` (the node's `port` parameter) |
| Baud | **921600**, hard-coded in `src/imu.cpp` and `src/imu_raw.cpp` |
| Physical pins | **not recorded yet**: which Orin connector and pins `ttyTHS1` is on, and where the CV7 gets its power, still need checking on the robot |
| Mounting | `mount_rpy_deg` parameter. The default `[0, 0, 0]` is MicroStrain's standard installation: connector (+x arrow) forward, label up |

- **The node does not set the CV7's baud rate.** The `writeUartBaudrate`
  call in `include/corgi_imu/cv7.hpp` is commented out, so the sensor must
  already have 921600 saved. Set it on a replacement or factory-reset CV7
  before using it here.
- **The port is not writable after a boot.** `scripts/imu_node.sh` runs
  `sudo chmod 777 /dev/ttyTHS1` and then starts `imu_node`. The control panel
  starts `imu_node` directly and only warns if the port isn't writable, so run
  the `chmod` once per boot.
- The panel's pre-start check reads `CORGI_IMU_PORT` (default
  `/dev/ttyTHS1`), but the variable doesn't reach the node. To move the IMU to
  another port, set the node's `port` parameter too.

## Executables

Only one node can hold the port at a time, so run either `imu_node` or
`imu_raw_node`, not both.

| Executable | Publishes | Notes |
|---|---|---|
| `imu_node` | `/imu` (`corgi_msgs/ImuStamped`) | sensor data at 1000 Hz, attitude filter at 500 Hz. `publish_raw:=true` also publishes `/imu_raw` |
| `imu_raw_node` | `/imu_raw` | raw sensor data for `corgi_odometry` |
| `imu_node_listener` | none | while `/trigger` is on with a filename, writes `/imu` to `~/corgi_ws/corgi_ros_ws/output_data/<filename>_imu_data.csv`. That's the old ROS 1 workspace's folder, not `corgi_ros2_ws` |
