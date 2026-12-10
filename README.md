# Robot x Quest 3 remote interface

ROS 2 Lyrical workspace for a Universal Robots UR3e or UR7e. Keyboard teleop moves the tool in Cartesian coordinates. The same keys drive a simulated arm or the real robot.

Coordinates are in the `base` frame. Each key tap moves the tool 10 mm. Holding a key repeats.

| Key | Motion |
|-----|--------|
| Q / W | −X / +X |
| A / S | −Y / +Y |
| Z / X | −Z / +Z |
| R | Snap the target back to the current tool pose |
| Ctrl-C | Quit the teleop |

The tool pose is published on `/pose_controller/current_pose`.

## Build

```bash
source /opt/ros/lyrical/setup.bash
cd ~/universal_ws
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Source both setup files in every new terminal.

## Simulated arm

Terminal 1 starts a mock UR3e. RViz shows the arm. Change `ur_type:=ur3e` to `ur_type:=ur7e` for the other model.

```bash
source /opt/ros/lyrical/setup.bash
source ~/universal_ws/install/setup.bash
ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur3e robot_ip:=0.0.0.0 use_mock_hardware:=true launch_dashboard_client:=false
```

Wait until the log says the joint trajectory controller is configured and activated.

Terminal 2 starts Cartesian control:

```bash
source /opt/ros/lyrical/setup.bash
source ~/universal_ws/install/setup.bash
ros2 launch ur_cartesian_control pose_controller.launch.py
```

Wait until it reports that inverse kinematics loaded.

Terminal 3 is the keyboard. It has to be a real terminal, not a launch file.

```bash
source /opt/ros/lyrical/setup.bash
source ~/universal_ws/install/setup.bash
ros2 run ur_cartesian_control cartesian_keyboard.py
```

Press a key only after `/pose_controller/current_pose` is publishing. The mock arm starts with a straight wrist, so the first move can be a little less exact than later ones.

## Real robot

Use the robot's IP address. On the teach pendant, load and press Play on the External Control program, and set the remote host to this computer.

Terminal 1:

```bash
source /opt/ros/lyrical/setup.bash
source ~/universal_ws/install/setup.bash
ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur3e robot_ip:=192.168.1.102
```

Terminal 2 and terminal 3 are the same pose controller and keyboard commands as the simulation. Keep someone at the pendant and stay inside a clear workspace. The controller limits motion to about 0.08 m/s and 0.4 rad/s.

Do not launch `view_ur.launch.py` while the driver is running. That display publishes its own joint states and will fight the driver.
