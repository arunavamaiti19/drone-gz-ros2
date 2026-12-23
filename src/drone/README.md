# drone

A simulated Parrot Bebop 2 drone in Gazebo, controlled from ROS 2 Jazzy.

The drone flies either through a list of points (waypoint mode) or just holds
a height that you change with the arrow keys (altitude mode).

## What each file does

| File | What it does |
| --- | --- |
| `drone/waypoint_controller.py` | Flies the drone to each waypoint in turn |
| `drone/plotter.py` | Records the flight and saves the graphs |
| `drone/controller_node.py` | Holds a target height (altitude mode) |
| `drone/teleop.py` | Up and down arrows change the target height |
| `launch/model.launch.py` | Starts Gazebo, the bridge and the chosen mode |
| `parameters/waypoints.yaml` | The waypoints and waypoint controller settings |
| `parameters/bridge_params.yaml` | Which topics are passed between ROS and Gazebo |
| `worlds/bebop1.sdf` | The world: ground, light, drone and its Gazebo plugins |
| `models/parrot_bebop_2/` | The drone model (shape and weight) |
| `setup.py`, `setup.cfg`, `package.xml` | Tell ROS how to install the package |
| `resource/drone` | Empty marker file that ROS needs to find the package |
| `test/` | Code style checks |

## Build

Run this after every change, including edits to the `.yaml` files:

```bash
cd ~/drone
colcon build --packages-select drone
source install/setup.bash
```

Run `source ~/drone/install/setup.bash` in every new terminal.

## Waypoint mode (the default)

```bash
ros2 launch drone model.launch.py
```

The drone visits each waypoint, then hovers at the last one.

## Altitude mode

In the first terminal:

```bash
ros2 launch drone model.launch.py mode:=altitude
```

In a second terminal:

```bash
ros2 run drone teleop
```

Up arrow raises the target height by 0.25 m, down arrow lowers it, `X` exits.
Teleop does nothing in waypoint mode.

Only one controller may run at a time, because both send commands to
`/bebop1/cmd_vel`. The launch file takes care of this.

## Graphs

Graphs are made in waypoint mode and saved in `~/drone/results` a few seconds
after the last waypoint is reached, or when you press Ctrl+C.

| File | What it shows |
| --- | --- |
| `phase_*.png` | Velocity against position, for x, y and z |
| `time_*.png` | Position, target and velocity over time |
| `path3d_*.png` | The flight path in 3D, showing the height changes |
| `topview_*.png` | The flight path seen from above |
| `flight_*.csv` | The recorded numbers |

## Editing the waypoints

Open `parameters/waypoints.yaml`. Every three numbers are one point, `x, y, z`,
in metres. The points are flown from top to bottom.

```yaml
waypoints: [0.0, 0.0, 1.0,
            1.0, 2.0, 2.0]
```

Keep the decimal points (`1.0`, not `1`), then build again.
