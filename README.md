# Self-Balancing Robot (Gazebo + ROS 2 Jazzy)

Simulation of a two-wheeled self-balancing robot in Gazebo, controlled through ROS 2 Jazzy and `ros2_control`.
The project aims to balance the robot with three different controllers and compare them:

| Controller | Status |
|---|---|
| PID (cascaded: velocity loop + pitch loop) | Working, detailed tuning pending |
| LQR | Planned (separate branch) |
| Learning-based (RL) | Planned |

![Robot balancing in Gazebo](docs/images/balancing.png)

## Repository structure

```
src/
├── balance_bot_description   # Robot model, ros2_control config, RViz config, spawn launch
│   ├── description/          # xacro files: body, wheels, imu, gazebo, ros2_control, materials
│   ├── config/               # controllers.yaml, rviz_config.rviz
│   └── launch/               # spawn.launch.py, urdf.launch.py
├── balance_bot_world         # Gazebo worlds and ROS <-> Gazebo bridge
│   ├── worlds/               # warehouse.sdf, world_0.sdf
│   ├── config/               # bridge.yaml
│   └── launch/               # world.launch.py
└── balance_bot_control       # Balancing controller
    └── balance_bot_control/
        ├── pid_controller.py # Cascaded PID balancing node
        └── imu_monitor.py    # IMU debugging helper
```

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic (installed with `ros-jazzy-ros-gz`)

```bash
sudo apt update
sudo apt install \
  ros-jazzy-ros-gz \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-rviz2 \
  python3-scipy
```

## Build

```bash
mkdir -p ~/ros_ws/self_balancing_robot/src
cd ~/ros_ws/self_balancing_robot/src
git clone https://github.com/subhamctc3007/Self-Balancing-Robot.git .
cd ..
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Source the workspace (`source install/setup.bash`) in every new terminal below or just add it to `.bashrc`.

## Run

Use one terminal per step, in this order.

**1. Launch the Gazebo world and the ROS <-> Gazebo bridge**

```bash
ros2 launch balance_bot_world world.launch.py
```

**2. Open RViz with the provided config**

```bash
rviz2 -d src/balance_bot_description/config/rviz_config.rviz
```

**3. Spawn the robot and its controllers into the world**

```bash
ros2 launch balance_bot_description spawn.launch.py
```

The robot spawns lying down and does not balance yet. Check that the controllers are active:

```bash
ros2 control list_controllers
```

`joint_state_broadcaster` and `diff_drive_controller` should both be `active`.

**4. Start the balancing controller**

```bash
ros2 run balance_bot_control pid_controller
```

**5. Stand the robot up**

In the Gazebo window, use the Transform Control tool to rotate and lift the robot model to an upright pose.
Once it is close to vertical, the controller takes over and balances it.

## How the controller works

`pid_controller.py` runs at 100 Hz on simulation time and uses two nested loops:

1. **Outer loop (velocity -> pitch setpoint).** The measured wheel velocity from
   `/diff_drive_controller/odom` is compared with the target velocity (0 by default).
   A PID on this error produces a small pitch setpoint, so the robot leans against any drift.
2. **Inner loop (pitch -> wheel velocity).** A PID on the pitch error, using the IMU
   orientation for the angle and the gyro for the pitch rate, produces the forward
   velocity command sent to `/diff_drive_controller/cmd_vel`.

The integrators are clamped and held while the output is saturated (anti-windup), and they
reset when the robot tips past the tilt limit.

| Topic | Type | Direction |
|---|---|---|
| `/imu` | `sensor_msgs/Imu` | in |
| `/diff_drive_controller/odom` | `nav_msgs/Odometry` | in |
| `/diff_drive_controller/cmd_vel` | `geometry_msgs/TwistStamped` | out |

## Tuning

All gains and limits are plain variables at the top of `PID_Controller.__init__` in
`balance_bot_control/balance_bot_control/pid_controller.py`.
Edit them, stop the node with Ctrl+C, and run it again. The simulation does not need
to be restarted.

A reasonable order:
1. Get the inner loop alone to hold the robot upright (set `kv_p`, `kv_i` and `ki` to 0).
2. Add a small `ki`.
3. Add the outer loop, first `kv_p`, then `kv_i`.

## Notes and known issues

- Wheel velocity is limited to ±10 rad/s in `ros2_control.xacro`, which is 0.5 m/s with a
  0.05 m wheel radius. `max_velocity` in the controller matches that.
- If you remove the robot from the world and respawn it, stale controller nodes can stay
  behind. Restart the simulation cleanly before respawning.
- The controller node sets `use_sim_time` itself, so `/clock` must be bridged (see `bridge.yaml`).

## Roadmap

- [x] Robot model, world and bridge
- [x] PID balancing (cascaded)
- [ ] Teleop through `/cmd_vel` with a drivable velocity target
- [ ] Disturbance and sensor-noise robustness tests
- [ ] LQR controller
- [ ] Reinforcement learning controller
- [ ] One-command bringup launch file

## License

GPL-3.0. See [LICENSE](LICENSE).