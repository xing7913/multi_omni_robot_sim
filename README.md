# multi_omni_robot_sim

ROS 2 + Gazebo Sim starter project for a 12-agent omnidirectional-robot simulation.

> **Scope of v0.1:** spawn and visualize 12 independent robot models, and expose one Gazebo ground-truth odometry topic per model. This milestone does **not** implement wheel actuation, a controller, distributed observers, CBF, or QP optimization.

## Target stack

- Ubuntu 26.04 (Resolute)
- ROS 2 Lyrical
- Gazebo Jetty
- `ros_gz_sim`, `ros_gz_bridge`, RViz2, `colcon`

Gazebo's official ROS integration guide recommends this ROS/Gazebo pairing. On an existing Ubuntu 24.04 + ROS 2 Jazzy system, use the Jazzy/Harmonic variant instead; this repository currently targets Lyrical/Jetty.

License is intentionally left as `TODO`; choose the project license before public distribution. Replace the placeholder maintainer email in `package.xml` before publishing.

## Install dependencies

```bash
sudo apt update
sudo apt install -y \
  ros-lyrical-ros-gz \
  ros-lyrical-rviz2 \
  python3-colcon-common-extensions
```

## Build

```bash
source /opt/ros/lyrical/setup.bash
mkdir -p ~/multi_omni_ws/src
cd ~/multi_omni_ws/src
git clone https://github.com/xing7913/multi_omni_robot_sim.git
cd ~/multi_omni_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Launch

```bash
ros2 launch multi_omni_sim multi_robot.launch.py
```

The default launch uses Qt's `xcb` backend and Mesa software rendering to
reduce flicker in VMware. Software rendering increases CPU usage. RViz is
off by default. To start it alongside Gazebo:

```bash
ros2 launch multi_omni_sim multi_robot.launch.py rviz:=true
```

The launch file sets `GZ_SIM_RESOURCE_PATH` so Gazebo can resolve `model://omni_robot` from the installed package share directory.

## Expected ROS interfaces

- `/clock`
- `/agent_01/odom` through `/agent_12/odom`
- `/tf` (all 12 model transforms, with unique child frame IDs)

Quick checks:

```bash
ros2 topic list | grep -E '^/agent_[0-9]{2}/odom$'
ros2 topic echo /agent_01/odom --once
ros2 topic hz /agent_12/odom
```

Or run:

```bash
bash $(ros2 pkg prefix multi_omni_sim)/share/multi_omni_sim/scripts/check_topics.sh
```

## Scene layout

The 12 models use the paper's initial positions: a regular dodecagon centered at `(100, 0)` with circumradius `100` in the paper's numerical coordinates. The exact initial positions and velocities are preserved in `config/paper_scenario.yaml`; the world file uses the positions for spawning. For this visualization milestone, paper coordinate values are mapped 1:1 to Gazebo length units; the paper excerpt does not establish a physical meter calibration. Each Gazebo entity is named `agent_01` ... `agent_12`. The model has a planar chassis and three omni-wheel visual elements. Wheel visuals are not yet physical joints and cannot be driven in v0.1.

## Paper scenario parameters

`config/paper_scenario.yaml` preserves the paper's reported 12-agent initial state, collision distance `D_s = 12`, and measurement-disturbance bound `d_bar = 0.05`. The initial velocities are retained as configuration data but are not injected into Gazebo in v0.1; the current acceptance target is scene generation, independent odometry, and TF. The paper describes a second-order double-integrator model, not a wheel-level differential-drive model.

## Odometry and TF semantics

The `gz::sim::systems::OdometryPublisher` plugin publishes Gazebo model-state odometry. The bridge remaps each model's Gazebo odometry topic to `/agent_XX/odom`, and each model pose stream to ROS `/tf`.

This is **simulator ground truth**, not wheel-encoder odometry, not a noisy sensor measurement, and not a distributed-observer input. Keep this distinction explicit when adding the paper's estimation/control pipeline.

See [`docs/architecture.md`](docs/architecture.md) for the plant/control boundary, topic contracts, and staged implementation plan.

## Repository layout

```text
multi_omni_robot_sim/
├── .gitignore
├── CMakeLists.txt
├── README.md
├── package.xml
├── config/bridge.yaml
├── config/paper_scenario.yaml
├── docs/architecture.md
├── launch/multi_robot.launch.py
├── models/omni_robot/{model.config,model.sdf}
├── rviz/multi_robot.rviz
├── scripts/check_topics.sh
├── test/test_world_structure.py
└── worlds/twelve_robots.sdf
```

## Known limitations / next milestone

1. Add a Gazebo plant plugin for world-frame planar acceleration and validate one agent against the double-integrator equations.
2. Load the paper's nonzero initial velocities and add a per-agent acceleration command interface.
3. Separate truth-state access from local sensing / neighbor communication.
4. Add observer and CBF-QP nodes only after the plant, sensing, and communication contracts are stable.
