# Line-Follower

## Description
ROS 2-based Line Follower robot simulation and control package featuring a custom 3D robot model (URDF/STL meshes with suction fan assembly), Gazebo world track, line sensor processing, intersection/turn handling, PID line-following controller, and velocity multiplexing (`twist_mux`).

## Repository Structure

```text
Line-Follower/
├── config/
│   ├── line_pid.yaml               # PID gains and speed parameters for line following
│   └── twist_mux.yaml              # Velocity command priority and multiplexing config
├── launch/
│   └── spawn_line_follower.launch.py # Main launch file for Gazebo, robot spawn, and nodes
├── meshes/                         # 3D CAD meshes (.stl) for robot chassis, wheels, and fan
├── scripts/
│   ├── line_pid.py                 # PID controller node for line tracking
│   ├── line_sensor_node.py         # Line sensor processing node
│   └── turn_node.py                # Sharp turn / intersection maneuver node
├── worlds/
│   ├── line_track.sdf              # Gazebo simulation world definition
│   └── track.png                   # Ground track texture/layout
├── Run_Line_Follower.txt           # Step-by-step execution notes and commands
├── Untitled.urdf                   # Robot URDF description (links, joints, sensors)
└── README.md
```

## Prerequisites
- **Ubuntu Linux** (22.04 or 24.04) with **ROS 2** (Humble or Jazzy Jalisco):
  [ROS 2 Installation Guide](https://docs.ros.org/)
- **Gazebo Simulator** (`ros_gz_sim` / Gazebo Classic depending on your ROS 2 distro) and `robot_state_publisher`
- **Twist Mux** and **ROS 2 Control / Teleop** packages:

  ```bash
  sudo apt update
  sudo apt install ros-$ROS_DISTRO-twist-mux ros-$ROS_DISTRO-xacro ros-$ROS_DISTRO-joint-state-publisher ros-$ROS_DISTRO-robot-state-publisher ros-$ROS_DISTRO-ros-gz-sim ros-$ROS_DISTRO-ros-gz-bridge
  ```

- **Python 3 dependencies** (if required by sensor/control scripts):

  ```bash
  pip install numpy
  ```

## Cloning the Repository

### Clone the Repository

```bash
git clone git@github.com:zmerrrrlem/Line-Follower.git
cd Line-Follower
```

*(Alternatively, using HTTPS:)*

```bash
git clone [https://github.com/zmerrrrlem/Line-Follower.git](https://github.com/zmerrrrlem/Line-Follower.git)
cd Line-Follower
```

### Pulling Commits from the Repository

```bash
git pull --rebase
```

The `--rebase` flag avoids creating unnecessary merge commits and keeps commit history linear. If conflicts occur (`CONFLICT`), resolve the affected files, stage them with `git add <file>`, and continue with `git rebase --continue`.

## Installation

### Setup inside a ROS 2 Workspace

1. Create a ROS 2 workspace (if you do not already have one) and place this repository inside `src/`:

   ```bash
   mkdir -p ~/ros2_ws/src
   cd ~/ros2_ws/src
   git clone [https://github.com/zmerrrrlem/Line-Follower.git](https://github.com/zmerrrrlem/Line-Follower.git)
   ```

2. Make sure all Python nodes in `scripts/` have executable permissions:

   ```bash
   chmod +x ~/ros2_ws/src/Line-Follower/scripts/*.py
   ```

3. Install any missing ROS dependencies via `rosdep`:

   ```bash
   cd ~/ros2_ws
   rosdep update
   rosdep install --from-paths src --ignore-src -y -r
   ```

4. Build the workspace:

   ```bash
   cd ~/ros2_ws
   colcon build --symlink-install
   ```

5. Source the workspace overlay:

   ```bash
   source ~/ros2_ws/install/setup.bash
   ```

   *(Optional)* Add the source command to your `~/.bashrc` so it loads automatically in every new terminal:

   ```bash
   echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
   ```

## Usage

### 1. Launching the Gazebo Simulation & Robot

Launch the simulation track (`worlds/line_track.sdf`) and spawn the robot (`Untitled.urdf`) using the main launch file:

```bash
ros2 launch line_follower spawn_line_follower.launch.py
```

*(Note: If running directly from the cloned folder without a package wrapper, refer to the exact standalone commands documented in `Run_Line_Follower.txt`.)*

### 2. Running Control & Sensor Nodes Manually (If Not Auto-Launched)

If you run nodes individually across separate terminals for debugging or tuning:

1. **Start the Line Sensor Node:**
   ```bash
   ros2 run line_follower line_sensor_node.py
   ```
2. **Start the Turn Handler Node:**
   ```bash
   ros2 run line_follower turn_node.py
   ```
3. **Start the PID Line-Following Node:**
   ```bash
   ros2 run line_follower line_pid.py --ros-args --params-file config/line_pid.yaml
   ```
4. **Start Twist Mux (Velocity Multiplexer):**
   ```bash
   ros2 run twist_mux twist_mux --ros-args --params-file config/twist_mux.yaml
   ```

### 3. Tuning PID & Multiplexer Parameters

- Edit `config/line_pid.yaml` to adjust proportional (`Kp`), integral (`Ki`), derivative (`Kd`) gains, and base forward velocity.
- Edit `config/twist_mux.yaml` to configure topic priorities between normal PID line following (`line_pid.py`), sharp turn overrides (`turn_node.py`), and manual teleoperation.

See [docs/ARCHITECTURE_AND_TUNING.md](docs/ARCHITECTURE_AND_TUNING.md) for detailed node descriptions and tuning guidelines.

## Contributing

If you would like to contribute, please fork the repository or create a feature branch, commit your changes cleanly, and open a Pull Request.

1. Fork the repository
2. Create your feature branch (`git checkout -b feature/improve-pid-tuning`)
3. Commit your changes (`git commit -m "Tune PID parameters for sharp corners"`)
4. Push to the branch (`git push origin feature/improve-pid-tuning`)
5. Open a Pull Request

## Acknowledgments

- Thanks to the ROS 2 and Gazebo open-source communities for simulation and control tools.
- Inspired by modular ROS 2 robotics workspace conventions.

## TODO

- [ ] Rename `Untitled.urdf` to a descriptive robot name (e.g., `line_follower.urdf`) and update launch references.
- [ ] Add `package.xml` and `CMakeLists.txt` / `setup.py` (if not yet packaged) for standard `colcon build` support.
- [ ] Remove committed Python bytecode (`launch/__pycache__/`) and add a `.gitignore` file.
- [ ] Add real-hardware motor driver interface (microcontroller / serial bridge) alongside Gazebo simulation.
